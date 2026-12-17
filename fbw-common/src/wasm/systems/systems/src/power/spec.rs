//! Layer 1 — the circuit description language.
//!
//! A [`CircuitSpec`] is static data: nodes (buses, sources, converter ports,
//! breaker branches), edges (wires, contactors, breakers, directed converter
//! transforms), consumers, relays (coil predicate + contacts) and controllers,
//! plus explicit, documented sequence pins where today's behavior depends on
//! non-confluent merge order or selective lag.
//!
//! Identity: spec string names are **the** identity for LVar export. The spec
//! builder registers an explicit bijective mapping for every element between
//! spec string names and dense [`crate::power::ids::NodeId`]s (W2). Bus names
//! derive from [`ElectricalBusType`]'s [`Display`](std::fmt::Display)
//! implementation; contactor/breaker spec names flow verbatim into export
//! names later (e.g. contactor `"10KA_AND_5KA"` ⇒
//! `ELEC_CONTACTOR_10KA_AND_5KA_IS_CLOSED`, composite names included).
//!
//! This module is the milestone M1 deliverable; see the rewrite plan §3.1.
//!
//! # How the DSL maps to the plan
//!
//! | DSL item                | Plan reference                                                                 |
//! |-------------------------|--------------------------------------------------------------------------------|
//! | [`CircuitSpec::bus`]    | §3.1 `.bus(...)`; `Sub(..)`/`Virtual(..)` buses are ordinary nodes             |
//! | [`CircuitSpec::source`] | §3.1 `.source(...)`; id only — the component is bound per tick (§3.3.2)       |
//! | [`CircuitSpec::converter`] | §3.1 `.converter(...)`; **input and output ports are two ordinary nodes** so backfeed through an unpowered output keeps it alive (semantic invariant 6) |
//! | [`CircuitSpec::wire`]   | §3.2.2 undirected always-conductive propagation edge                          |
//! | [`CircuitSpec::contactor`] | §3.1 `.contactor(...).between(..).driven_by(..)`; closed bit is a [`GateSlot`] |
//! | [`CircuitSpec::breaker`] | §3.4 CB scope A; the **branch is modeled as the consumer-side node** so branch current can be sampled |
//! | [`CircuitSpec::consumer`] | §3.3.6 reverse region; battery charging is an ordinary consumer (invariant 7) |
//! | [`CircuitSpec::relay`]  | §3.3.4 `Instant` / `OnDelay` / `OffDelay` timing; coil reads graph state **at its program position** (invariant 1) |
//! | [`CircuitSpec::controller`] | §3.3.4 state machines; live **outside** the inert plan — the spec stores them for the runtime, the plan keeps only slots (§3.5) |
//! | [`CircuitSpec::eval_after`] | §3.1 sequence pins; every pin **must** cite the today-code behavior it preserves (§6.2 risk 2) |
//! | [`CircuitSpec::validate`] | §3.2.1 validation pass                                                        |
//!
//! The declaration order in the spec **is** the candidate program order
//! (mirroring today's interleaved `flow`/`supplied_by`/`transform_in`/
//! `close_when` call order); every registration that becomes a program action
//! records a sequence number (see [`CircuitSpec::program`] and
//! [`CircuitSpec::action_sequence`]) so the M2 compiler can emit a linear
//! program preserving declaration order, reordering only where provably safe +
//! pinned (§3.2.3/4 — "the emitted order, after validation, **is** the
//! semantics").
//!
//! Unknown endpoints are impossible by construction: registration methods take
//! handles produced by this builder, never raw ids.
//!
//! The plan sketch's `delayed_feedback(|prev| ..)` is *device-internal*
//! state(t−1) (genuine controller latches, e.g. the BCL close path) and is
//! deliberately **not** a spec primitive: it belongs to the bound
//! [`Controller`]/component state, not to the topology description.

use std::any::Any;
use std::collections::HashMap;
use std::fmt;
use std::time::Duration;

use uom::si::electric_current::ampere;
use uom::si::f64::ElectricCurrent;

use crate::shared::{ElectricalBusType, PotentialOrigin};

use super::ids::{
    BreakerSlot, ConsumerSlot, ControllerSlot, ConverterSlot, GateSlot, NodeId, RelaySlot,
    SourceSlot,
};
use super::plan::GateRef;
use super::runtime::{CircuitView, Controller};

/// Identifier of a propagation edge (wire, contactor or breaker) in the spec's
/// edge table.
///
/// Defined here (not in `power/ids.rs`, which is integrator-owned) because the
/// edge table is a spec-level structure; the dense id is stable and reused by
/// the compiler just like the ids in [`crate::power::ids`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct WireId(pub u32);

/// A copyable typed reference to a node an edge or attachment may terminate at
/// (plan §3.1 sketch: `BUS(..)`, `SOURCE(..)`, converter in/out, consumer
/// branch). Produced only from registration handles, so it can never denote an
/// unknown node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endpoint {
    /// A bus node ([`CircuitSpec::bus`]).
    Bus(NodeId),
    /// The output point of a source ([`CircuitSpec::source`]).
    SourceOutput(NodeId),
    /// The input port of a converter ([`CircuitSpec::converter`]).
    ConverterInput(NodeId),
    /// The output port of a converter ([`CircuitSpec::converter`]).
    ConverterOutput(NodeId),
    /// The node a consumer is attached to ([`ConsumerNode::endpoint`]).
    ConsumerBranch(NodeId),
}

impl Endpoint {
    /// The dense node id this endpoint resolves to.
    #[inline]
    pub fn node_id(&self) -> NodeId {
        match self {
            Endpoint::Bus(id)
            | Endpoint::SourceOutput(id)
            | Endpoint::ConverterInput(id)
            | Endpoint::ConverterOutput(id)
            | Endpoint::ConsumerBranch(id) => *id,
        }
    }
}

/// The kind of a node in the plan's union-find state.
///
/// Buses, source output points and converter ports are all **ordinary**
/// members of the graph: a failed bus is a node cut checked at the union step
/// (invariant 6), and a converter's output stays conductive even while its
/// transform is suppressed, so DC-side backfeed through an unpowered TR output
/// still energizes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeKind {
    /// An exported or internal bus, named by its [`ElectricalBusType`]
    /// (`Sub(..)`/`Virtual(..)` included — those are simply not exported).
    Bus { bus_type: ElectricalBusType },
    /// The injection point of a power source.
    SourceOutput { source: SourceSlot },
    /// A converter's read side: the transform step reads this class **at its
    /// program position** (invariant 3).
    ConverterInput { converter: ConverterSlot },
    /// A converter's write side: the transform step injects the transformed
    /// potential here; backfeed may still energize it from the outside.
    ConverterOutput { converter: ConverterSlot },
}

/// A node as registered in the spec. Plain data for the M2 compiler.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeDecl {
    pub id: NodeId,
    pub kind: NodeKind,
    /// Human-readable name: the bus' `Display` string, or the owning element's
    /// spec name (converter ports are labeled `name[input]`/`name[output]`).
    pub name: String,
}

/// Registration handle for a bus ([`CircuitSpec::bus`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BusNode {
    id: NodeId,
    bus_type: ElectricalBusType,
}

impl BusNode {
    pub fn id(&self) -> NodeId {
        self.id
    }
    pub fn bus_type(&self) -> ElectricalBusType {
        self.bus_type
    }
}

impl From<BusNode> for Endpoint {
    fn from(node: BusNode) -> Self {
        Endpoint::Bus(node.id)
    }
}

/// Registration handle for a power source ([`CircuitSpec::source`]): the
/// source slot in the per-tick source table plus its injection node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SourceNode {
    slot: SourceSlot,
    node: NodeId,
}

impl SourceNode {
    pub fn slot(&self) -> SourceSlot {
        self.slot
    }
    pub fn id(&self) -> NodeId {
        self.node
    }
}

impl From<SourceNode> for Endpoint {
    fn from(node: SourceNode) -> Self {
        Endpoint::SourceOutput(node.node)
    }
}

/// Handle to a converter's input port node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConverterInputNode {
    converter: ConverterSlot,
    node: NodeId,
}

impl ConverterInputNode {
    pub fn converter(&self) -> ConverterSlot {
        self.converter
    }
    pub fn id(&self) -> NodeId {
        self.node
    }
}

impl From<ConverterInputNode> for Endpoint {
    fn from(node: ConverterInputNode) -> Self {
        Endpoint::ConverterInput(node.node)
    }
}

/// Handle to a converter's output port node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConverterOutputNode {
    converter: ConverterSlot,
    node: NodeId,
}

impl ConverterOutputNode {
    pub fn converter(&self) -> ConverterSlot {
        self.converter
    }
    pub fn id(&self) -> NodeId {
        self.node
    }
}

impl From<ConverterOutputNode> for Endpoint {
    fn from(node: ConverterOutputNode) -> Self {
        Endpoint::ConverterOutput(node.node)
    }
}

/// Registration handle returned by [`ConverterBuilder::build`]: the converter
/// slot plus its two port nodes (input **and** output are ordinary nodes —
/// invariant 6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConverterHandles {
    slot: ConverterSlot,
    input: ConverterInputNode,
    output: ConverterOutputNode,
}

impl ConverterHandles {
    pub fn slot(&self) -> ConverterSlot {
        self.slot
    }
    pub fn input(&self) -> ConverterInputNode {
        self.input
    }
    pub fn output(&self) -> ConverterOutputNode {
        self.output
    }
}

/// Registration handle for a contactor ([`CircuitSpec::contactor`]). The gate
/// slot is the contactor closed bit — the identity the exported discrete
/// `ELEC_CONTACTOR_{name}_IS_CLOSED` binds to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContactorNode {
    edge: WireId,
    gate: GateSlot,
}

impl ContactorNode {
    /// The gated propagation edge this contactor registered.
    pub fn edge(&self) -> WireId {
        self.edge
    }
    /// The contactor closed bit. Hand this to
    /// [`RelayBuilder::writes`] / [`CircuitSpec::controller`] `writes` to
    /// declare what drives the contactor.
    pub fn gate(&self) -> GateSlot {
        self.gate
    }
}

/// What closes a contactor: either a relay coil whose contact is wired to the
/// contactor's gate, or an externally written gate (the pattern where a
/// controller drives the closed bit directly). Multiple drivers on one gate
/// model composite contactors (A380 `"10KA_AND_5KA"`); how several producers
/// combine is runtime semantics (M3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContactorDriver {
    Relay(RelayNode),
    /// A gate written by a controller (or mirrored from another element's
    /// closed bit) drives this contactor.
    Gate(GateSlot),
}

impl From<RelayNode> for ContactorDriver {
    fn from(relay: RelayNode) -> Self {
        ContactorDriver::Relay(relay)
    }
}

impl From<GateSlot> for ContactorDriver {
    fn from(gate: GateSlot) -> Self {
        ContactorDriver::Gate(gate)
    }
}

/// Registration handle for a modelled circuit breaker
/// ([`CircuitSpec::breaker`], plan §3.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BreakerNode {
    slot: BreakerSlot,
    gate: GateSlot,
    edge: WireId,
    branch_node: NodeId,
}

impl BreakerNode {
    pub fn slot(&self) -> BreakerSlot {
        self.slot
    }
    /// The breaker closed bit (trip opens the edge on the next program pass).
    pub fn gate(&self) -> GateSlot {
        self.gate
    }
    /// The gated propagation edge bus-side ↔ branch-side.
    pub fn edge(&self) -> WireId {
        self.edge
    }
    /// The measured branch node (the consumer-side endpoint). Attach the
    /// branch's consumers here so their currents flow through this breaker.
    pub fn branch_node(&self) -> NodeId {
        self.branch_node
    }
}

/// Reset semantics of a modelled breaker (plan §3.4.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BreakerMode {
    /// Re-closes by itself once the thermal model has cooled.
    Automatic,
    /// Stays tripped until pulled/reset (input-event plumbing per §3.4.3).
    Manual,
}

/// Timing semantics of a relay coil (plan §3.3.4); timers advance by the tick
/// delta at the relay's program position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RelayTiming {
    /// Closed whenever the coil predicate holds.
    Instant,
    /// Requires the predicate to hold continuously for `delay` before closing.
    OnDelay(Duration),
    /// Opens only after the predicate has failed continuously for `delay`.
    OffDelay(Duration),
}

impl RelayTiming {
    /// The declared delay, if any.
    pub fn delay(&self) -> Option<Duration> {
        match self {
            RelayTiming::Instant => None,
            RelayTiming::OnDelay(d) | RelayTiming::OffDelay(d) => Some(*d),
        }
    }
}

/// A relay coil predicate: a pure read of graph state at the coil's program
/// position plus the aircraft's per-tick input bundle (downcast from
/// `dyn Any`). Coil predicates never mutate topology (plan §3.1).
pub type CoilPredicate = dyn Fn(&CircuitView<'_>, &dyn Any) -> bool + 'static;

/// Registration handle for a relay ([`CircuitSpec::relay`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RelayNode {
    slot: RelaySlot,
}

impl RelayNode {
    pub fn slot(&self) -> RelaySlot {
        self.slot
    }
}

/// Registration handle for a controller ([`CircuitSpec::controller`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControllerNode {
    slot: ControllerSlot,
}

impl ControllerNode {
    pub fn slot(&self) -> ControllerSlot {
        self.slot
    }
}

/// Registration handle for a consumer ([`CircuitSpec::consumer`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConsumerNode {
    slot: ConsumerSlot,
    node: Option<NodeId>,
}

impl ConsumerNode {
    pub fn slot(&self) -> ConsumerSlot {
        self.slot
    }
    /// The node the consumer was attached to, if any (an unattached consumer
    /// is a validation error — plan §3.2.1).
    pub fn node(&self) -> Option<NodeId> {
        self.node
    }
    /// The consumer's branch as an endpoint — available only once attached,
    /// which is why this is not a `From` impl (unknown endpoints must stay
    /// impossible by construction).
    pub fn endpoint(&self) -> Option<Endpoint> {
        self.node.map(Endpoint::ConsumerBranch)
    }
}

/// A source as registered in the spec.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceDecl {
    pub slot: SourceSlot,
    pub name: String,
    /// The origin this source contributes to class potential sets.
    pub origin: PotentialOrigin,
    pub node: NodeId,
    /// Registration sequence of the `Inject` action (plan §3.2.4).
    pub sequence: u32,
}

/// One of a converter's two transform endpoint slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConverterPort {
    Input,
    Output,
}

impl fmt::Display for ConverterPort {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConverterPort::Input => f.write_str("input"),
            ConverterPort::Output => f.write_str("output"),
        }
    }
}

/// A converter as registered in the spec: two port nodes plus the declared
/// directed transform endpoints. "Directed" means potential is **created** at
/// the output by the transform step at one program position; both port nodes
/// stay ordinary union-find members (plan §3.1, invariant 6).
#[derive(Debug, Clone, PartialEq)]
pub struct ConverterDecl {
    pub slot: ConverterSlot,
    pub name: String,
    pub input: NodeId,
    pub output: NodeId,
    /// Node whose class the transform reads at its program position.
    pub from: Option<Endpoint>,
    /// Node whose class the transform writes at its program position.
    pub to: Option<Endpoint>,
    /// Registration sequence of the `Transform` action; `None` until built.
    pub sequence: Option<u32>,
    /// Set when `.build()` registered the transform action.
    pub built: bool,
    /// `.from(..)` was supplied more than once (validation error).
    pub input_redeclared: bool,
    /// `.to(..)` was supplied more than once (validation error).
    pub output_redeclared: bool,
}

/// A contactor as registered in the spec.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactorDecl {
    pub name: String,
    pub edge: WireId,
    pub gate: GateSlot,
    /// Registration sequence of the gated `Union` action.
    pub sequence: u32,
}

/// A modelled breaker as registered in the spec (plan §3.4). The branch is
/// modeled as the consumer-side node so branch current can be measured there.
#[derive(Debug, Clone, PartialEq)]
pub struct BreakerDecl {
    pub slot: BreakerSlot,
    pub name: String,
    /// Trip rating; `None` until `.rated(..)`/`.rated_current(..)` — a
    /// validation error (a breaker without a rating cannot trip).
    pub rating: Option<ElectricCurrent>,
    pub mode: BreakerMode,
    pub gate: GateSlot,
    pub edge: WireId,
    /// Upstream (source-side) endpoint node.
    pub bus_node: NodeId,
    /// Measured branch node (consumer-side endpoint).
    pub branch_node: NodeId,
    /// Registration sequence of the gated `Union` action.
    pub sequence: u32,
}

/// A consumer as registered in the spec. Battery charging is an ordinary
/// consumer (invariant 7); consumption itself happens in the reverse region
/// (plan §3.3.6), which is why consumers carry no forward sequence number.
#[derive(Debug, Clone, PartialEq)]
pub struct ConsumerDecl {
    pub slot: ConsumerSlot,
    pub name: String,
    pub node: Option<NodeId>,
}

/// A relay as registered in the spec: coil predicate + contacts + declared
/// graph reads. Not `Clone` (the coil predicate is a boxed `dyn Fn`); the
/// spec owns exactly one declaration per relay.
pub struct RelayDecl {
    pub slot: RelaySlot,
    pub name: String,
    pub timing: RelayTiming,
    pub reads: Vec<NodeId>,
    pub writes: Vec<GateSlot>,
    /// Registration sequence of the `Coil` action.
    pub sequence: u32,
    coil: Option<Box<CoilPredicate>>,
}

impl RelayDecl {
    /// Whether a coil predicate was declared (validation requires one).
    pub fn has_coil(&self) -> bool {
        self.coil.is_some()
    }

    /// The coil predicate, for the runtime (M3) to evaluate at the coil's
    /// program position.
    pub fn coil(&self) -> Option<&CoilPredicate> {
        self.coil.as_deref()
    }
}

impl fmt::Debug for RelayDecl {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RelayDecl")
            .field("slot", &self.slot)
            .field("name", &self.name)
            .field("timing", &self.timing)
            .field("coil", &self.coil.as_ref().map(|_| "<coil predicate>"))
            .field("reads", &self.reads)
            .field("writes", &self.writes)
            .field("sequence", &self.sequence)
            .finish()
    }
}

/// A controller as registered in the spec. The [`Controller`] instance itself
/// lives outside the inert plan (§3.5): the spec stores it for the runtime
/// ([`CircuitSpec::take_controllers`]); only the slot and its declared reads
/// and writes appear in the compiled program.
#[derive(Debug, Clone, PartialEq)]
pub struct ControllerDecl {
    pub slot: ControllerSlot,
    pub name: String,
    pub reads: Vec<NodeId>,
    pub writes: Vec<GateSlot>,
    /// Registration sequence of the `Controller` action.
    pub sequence: u32,
}

/// Which element owns a gate slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateKind {
    Contactor,
    Breaker(BreakerSlot),
}

/// What writes a gate's closed bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateProducer {
    Relay(RelaySlot),
    Controller(ControllerSlot),
    /// A breaker writes its own closed bit (trip latch, plan §3.4.1).
    Breaker(BreakerSlot),
    /// Another gate's closed bit drives this gate (composite contactors).
    ExternalGate(GateSlot),
}

/// A gate slot: closed-bit plus the producers declared to write it. Edges
/// consult gates at their program position; the inventory lets the compiler
/// wire control edges and the export table bind contactor names.
#[derive(Debug, Clone, PartialEq)]
pub struct GateDecl {
    pub slot: GateSlot,
    pub kind: GateKind,
    pub producers: Vec<GateProducer>,
}

/// A propagation edge: undirected conductivity between two nodes, gated or
/// always-conductive. `left` is the legacy `flow` from-side where direction
/// is meaningful for merge order (invariant 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeDecl {
    pub id: WireId,
    pub left: NodeId,
    pub right: NodeId,
    pub gate: GateRef,
    /// Registration sequence of the `Union` action.
    pub sequence: u32,
}

/// A reference to a registered program action, used by sequence pins
/// ([`CircuitSpec::eval_after`]). Mirrors [`ProgramAction`] by handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActionRef {
    Inject(SourceSlot),
    Union(WireId),
    Transform(ConverterSlot),
    Coil(RelaySlot),
    Controller(ControllerSlot),
}

/// An action of the forward region that occupies one program step (mirrors
/// [`crate::power::plan::Step`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProgramAction {
    Inject { source: SourceSlot, node: NodeId },
    Union { edge: WireId },
    Transform { converter: ConverterSlot },
    Coil { relay: RelaySlot },
    Controller { controller: ControllerSlot },
}

/// A program action together with its registration sequence number. The
/// spec pushes these in registration order, so the slice order **is** the
/// candidate emission order (plan §3.2.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScheduledAction {
    pub sequence: u32,
    pub action: ProgramAction,
}

/// An explicit sequence pin: `subject` must be evaluated after `anchor`
/// (plan §3.1/§3.2.3). `cite` documents the today-code behavior preserved —
/// pins are reviewed individually and every pin must cite (plan §6.2 risk 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SequencePin {
    pub subject: ActionRef,
    pub anchor: ActionRef,
    pub cite: &'static str,
}

/// A debug-build invariant declared over two gate bits (plan §3.2.6: the
/// port of the legacy `debug_assert_invariants` — e.g. 15XE2 ⊻ 15XE1, 2XB
/// consistency, ESS-feed exclusivity). The M2 compiler lowers each
/// declaration into a [`crate::power::plan::InvariantCheck`] evaluated at the
/// end of every program run (debug builds).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvariantDecl {
    /// Invariant name used in assertion messages.
    pub name: &'static str,
    /// First gate bit of the pair.
    pub first: GateSlot,
    /// Second gate bit of the pair.
    pub second: GateSlot,
}

/// A named element of the description — the range of the bijective
/// name ↔ dense-id mapping (plan W2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpecElement {
    Bus(NodeId),
    Source(SourceSlot),
    Converter(ConverterSlot),
    Contactor(WireId),
    Breaker(BreakerSlot),
    Consumer(ConsumerSlot),
    Relay(RelaySlot),
    Controller(ControllerSlot),
}

/// A validation failure of the circuit description (plan §3.2.1). Unknown
/// endpoints cannot occur: the builder only accepts handles it produced.
#[derive(Debug, Clone, PartialEq)]
pub enum SpecError {
    /// The same spec string name is used by more than one element — the
    /// name↔id mapping must stay bijective (W2) and export names would
    /// collide.
    DuplicateName { name: String },
    /// The same [`ElectricalBusType`] was registered as two bus nodes.
    DuplicateBusType { bus_type: ElectricalBusType },
    /// A source whose injection node touches no edge — unreachable.
    SourceNotConnected { source: String },
    /// A converter with no `.from(..)` or `.to(..)` endpoint (plan §3.2.1
    /// "converter missing from/to").
    ConverterMissingEndpoint {
        converter: String,
        port: ConverterPort,
    },
    /// A converter whose builder was dropped before `.build()` — the `Transform`
    /// action was never registered, so the element would sit inert in the plan.
    ConverterNotBuilt { converter: String },
    /// A converter endpoint declared twice.
    DuplicateConverterEndpoint {
        converter: String,
        port: ConverterPort,
    },
    /// A converter whose input and output endpoints are the same node — the
    /// transform would write the class it reads.
    ConverterPortsAlias { converter: String },
    /// A converter output endpoint that is a source output point — potential
    /// is created by sources, never written into them by a transform.
    ConverterTargetIsSourceOutput { converter: String, target: String },
    /// A contactor whose closed-bit gate has no declared driver (neither
    /// `driven_by` nor a relay/controller writing the gate) — plan §3.2.1
    /// "contact without driver".
    ContactorWithoutDriver { contactor: String },
    /// A breaker with no rating — it could never trip.
    BreakerMissingRating { breaker: String },
    /// A relay that writes no gate — a coil that drives nothing
    /// (plan §3.2.1 "relay without contacts").
    RelayWithoutContacts { relay: String },
    /// A relay without a coil predicate — it could never move its contacts.
    RelayWithoutCoil { relay: String },
    /// A relay or controller declared to write a gate slot that no
    /// contactor/breaker allocated.
    UnknownGateWritten { element: String, gate: GateSlot },
    /// A consumer that was never attached with `.on(..)`.
    ConsumerNotAttached { consumer: String },
}

impl fmt::Display for SpecError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SpecError::DuplicateName { name } => {
                write!(f, "duplicate spec name '{name}': element names must be unique (name ↔ id mapping is bijective, W2)")
            }
            SpecError::DuplicateBusType { bus_type } => {
                write!(
                    f,
                    "duplicate bus type {bus_type}: each bus type may be registered once"
                )
            }
            SpecError::SourceNotConnected { source } => {
                write!(f, "source '{source}' is not connected to any edge: its injection node is unreachable")
            }
            SpecError::ConverterMissingEndpoint { converter, port } => {
                write!(
                    f,
                    "converter '{converter}' is missing its {port} transform endpoint"
                )
            }
            SpecError::ConverterNotBuilt { converter } => {
                write!(
                    f,
                    "converter '{converter}' was declared but never built: its transform action is not registered"
                )
            }
            SpecError::DuplicateConverterEndpoint { converter, port } => {
                write!(
                    f,
                    "converter '{converter}' had its {port} endpoint declared more than once"
                )
            }
            SpecError::ConverterPortsAlias { converter } => {
                write!(
                    f,
                    "converter '{converter}' has the same node on both transform endpoints"
                )
            }
            SpecError::ConverterTargetIsSourceOutput { converter, target } => {
                write!(f, "converter '{converter}' transforms into source output node '{target}': outputs belong to sources, a transform may not write one")
            }
            SpecError::ContactorWithoutDriver { contactor } => {
                write!(f, "contactor '{contactor}' has no driver: link a relay with driven_by(..) or a relay/controller writing its gate")
            }
            SpecError::BreakerMissingRating { breaker } => {
                write!(
                    f,
                    "breaker '{breaker}' has no rating: call .rated(..) or .rated_current(..)"
                )
            }
            SpecError::RelayWithoutContacts { relay } => {
                write!(
                    f,
                    "relay '{relay}' writes no gate: a relay without contacts drives nothing"
                )
            }
            SpecError::RelayWithoutCoil { relay } => {
                write!(f, "relay '{relay}' has no coil predicate: call .coil(..)")
            }
            SpecError::UnknownGateWritten { element, gate } => {
                write!(
                    f,
                    "{element} writes unknown gate slot {} (no contactor or breaker allocated it)",
                    gate.0
                )
            }
            SpecError::ConsumerNotAttached { consumer } => {
                write!(
                    f,
                    "consumer '{consumer}' is not attached to any node: call .on(..)"
                )
            }
        }
    }
}

impl std::error::Error for SpecError {}

/// A non-fatal validation finding (plan §3.2.1 keeps the compile going on
/// these). [`CircuitSpec::validate`] ignores warnings; call
/// [`CircuitSpec::warnings`] alongside it.
#[derive(Debug, Clone, PartialEq)]
pub enum SpecWarning {
    /// A breaker whose branch node has no consumer attached directly: nothing
    /// can ever make it carry current, so the trip machinery would be dead
    /// weight (plan §3.4.2 binds breakers only to branches with discrete
    /// modeled currents).
    BreakerBranchWithoutConsumer { breaker: String },
}

impl fmt::Display for SpecWarning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SpecWarning::BreakerBranchWithoutConsumer { breaker } => {
                write!(f, "breaker '{breaker}' has no consumer attached to its branch node: branch current can never be measured")
            }
        }
    }
}

impl std::error::Error for SpecWarning {}

/// The declarative circuit description (plan §3.1): static data consumed once
/// by the M2 compiler. Not a builder with side effects — after construction it
/// is read-only data; no topology mutation happens after build.
#[derive(Default)]
pub struct CircuitSpec {
    nodes: Vec<NodeDecl>,
    edges: Vec<EdgeDecl>,
    sources: Vec<SourceDecl>,
    converters: Vec<ConverterDecl>,
    contactors: Vec<ContactorDecl>,
    breakers: Vec<BreakerDecl>,
    consumers: Vec<ConsumerDecl>,
    relays: Vec<RelayDecl>,
    controllers: Vec<ControllerDecl>,
    controller_impls: Vec<(ControllerSlot, Box<dyn Controller>)>,
    gates: Vec<GateDecl>,
    pins: Vec<SequencePin>,
    invariants: Vec<InvariantDecl>,
    program: Vec<ScheduledAction>,
    names: HashMap<String, SpecElement>,
    name_table: Vec<(String, SpecElement)>,
    bus_types: HashMap<ElectricalBusType, NodeId>,
    duplicate_names: Vec<String>,
    duplicate_bus_types: Vec<ElectricalBusType>,
    next_sequence: u32,
}

impl fmt::Debug for CircuitSpec {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CircuitSpec")
            .field("nodes", &self.nodes)
            .field("edges", &self.edges)
            .field("sources", &self.sources)
            .field("converters", &self.converters)
            .field("contactors", &self.contactors)
            .field("breakers", &self.breakers)
            .field("consumers", &self.consumers)
            .field("relays", &self.relays)
            .field("controllers", &self.controllers)
            .field("gates", &self.gates)
            .field("pins", &self.pins)
            .field("invariants", &self.invariants)
            .field("program", &self.program)
            .finish()
    }
}

impl CircuitSpec {
    pub fn new() -> Self {
        Self::default()
    }

    // ---------------------------------------------------------------------
    // Element registration (plan §3.1)
    // ---------------------------------------------------------------------

    /// Registers a bus node. Its spec name is the [`ElectricalBusType`]
    /// `Display` string (the LVar base); duplicate bus types are reported by
    /// [`CircuitSpec::validate`].
    pub fn bus(&mut self, bus_type: ElectricalBusType) -> BusNode {
        let name = bus_type.to_string();
        // A duplicate bus type still yields a node so the caller keeps a
        // well-typed handle; validate() reports the duplication.
        let duplicate = self.bus_types.contains_key(&bus_type);
        let id = self.alloc_node(NodeKind::Bus { bus_type }, name.clone());
        if duplicate {
            self.duplicate_bus_types.push(bus_type);
        } else {
            self.bus_types.insert(bus_type, id);
            self.register_name(&name, SpecElement::Bus(id));
        }
        BusNode { id, bus_type }
    }

    /// Registers a power source: one injection node + a slot in the per-tick
    /// source table (the component itself is bound per evaluation call, plan
    /// §3.3.2). The `Inject` action sequence is the registration order.
    pub fn source(&mut self, name: &str, origin: PotentialOrigin) -> SourceNode {
        let slot = SourceSlot(self.sources.len() as u32);
        let node = self.alloc_node(NodeKind::SourceOutput { source: slot }, name.to_string());
        let sequence = self.next_sequence();
        self.sources.push(SourceDecl {
            slot,
            name: name.to_string(),
            origin,
            node,
            sequence,
        });
        self.program.push(ScheduledAction {
            sequence,
            action: ProgramAction::Inject { source: slot, node },
        });
        self.register_name(name, SpecElement::Source(slot));
        SourceNode { slot, node }
    }

    /// Starts a converter declaration (plan §3.1 `.converter(..)`): allocates
    /// the slot and **two ordinary nodes** (input and output ports — separate
    /// ids, like the legacy TR/static-inverter input and output identifiers)
    /// so backfeed stays possible (invariant 6). Finish with
    /// [`ConverterBuilder::from`] / [`ConverterBuilder::to`] / `.build()`,
    /// which registers the `Transform` action.
    pub fn converter(&mut self, name: &str) -> ConverterBuilder<'_> {
        let slot = ConverterSlot(self.converters.len() as u32);
        let input = self.alloc_node(
            NodeKind::ConverterInput { converter: slot },
            format!("{name}[input]"),
        );
        let output = self.alloc_node(
            NodeKind::ConverterOutput { converter: slot },
            format!("{name}[output]"),
        );
        self.converters.push(ConverterDecl {
            slot,
            name: name.to_string(),
            input,
            output,
            from: None,
            to: None,
            sequence: None,
            built: false,
            input_redeclared: false,
            output_redeclared: false,
        });
        self.register_name(name, SpecElement::Converter(slot));
        ConverterBuilder { spec: self, slot }
    }

    /// Registers an undirected always-conductive edge (plan §3.2.2). `left`
    /// is the legacy `flow` from-side; the merge order of the union step uses
    /// it (invariant 2).
    pub fn wire(&mut self, a: Endpoint, b: Endpoint) -> WireId {
        self.push_edge(a.node_id(), b.node_id(), GateRef::Always)
    }

    /// Starts a contactor declaration (plan §3.1 `.contactor(..)`). Finish
    /// with `.between(..)`, optionally `.driven_by(..)`, `.build()` — which
    /// allocates **one** [`GateSlot`] (the closed bit) and registers the
    /// gated edge.
    pub fn contactor(&mut self, name: &str) -> ContactorBuilder<'_> {
        ContactorBuilder {
            spec: self,
            name: name.to_string(),
        }
    }

    /// Starts a modelled breaker declaration (plan §3.4). `.build()`
    /// allocates a [`BreakerSlot`] + [`GateSlot`] and registers the gated
    /// edge; the branch is modeled as the consumer-side node so branch
    /// current can be measured (plan §3.3.6 samples it there).
    pub fn breaker(&mut self, name: &str) -> BreakerBuilder<'_> {
        BreakerBuilder {
            spec: self,
            name: name.to_string(),
            rating: None,
            mode: BreakerMode::Automatic,
        }
    }

    /// Starts a consumer declaration. `.on(..)` attaches the consumer slot to
    /// a bus node or a breaker branch node (the consumer-side node);
    /// unattached consumers fail validation.
    pub fn consumer(&mut self, name: &str) -> ConsumerBuilder<'_> {
        ConsumerBuilder {
            spec: self,
            name: name.to_string(),
            node: None,
        }
    }

    /// Starts a relay declaration (plan §3.1/§3.3.4): timing, coil predicate,
    /// **declared** graph reads and contact gates. `.reads(..)` is an honest
    /// declaration of the graph state the coil consults — the compiler builds
    /// control edges from it (plan §3.2.2); actual reads are validated
    /// against the declaration at runtime later (M3). `.writes(gate)` may be
    /// called once per contact; a relay that writes no gate is a validation
    /// error. `.build()` allocates the [`RelaySlot`] and registers the `Coil`
    /// action.
    pub fn relay(&mut self, name: &str) -> RelayBuilder<'_> {
        RelayBuilder {
            spec: self,
            name: name.to_string(),
            timing: RelayTiming::Instant,
            coil: None,
            reads: Vec::new(),
            writes: Vec::new(),
        }
    }

    /// Registers a controller (state machine such as BCL, source priority,
    /// emergency config, shed, galley; plan §3.3.4/§3.5). The [`Controller`]
    /// instance is stored **outside** the inert plan — the spec keeps it for
    /// the runtime; the compiled program refers to it by slot only.
    /// `reads`/`writes` are the declared graph accesses used for control
    /// edges (plan §3.2.2).
    pub fn controller(
        &mut self,
        name: &str,
        controller: Box<dyn Controller>,
        reads: &[NodeId],
        writes: &[GateSlot],
    ) -> ControllerNode {
        let slot = ControllerSlot(self.controllers.len() as u32);
        let sequence = self.next_sequence();
        for gate in writes {
            self.push_gate_producer(*gate, GateProducer::Controller(slot));
        }
        self.controller_impls.push((slot, controller));
        self.controllers.push(ControllerDecl {
            slot,
            name: name.to_string(),
            reads: reads.to_vec(),
            writes: writes.to_vec(),
            sequence,
        });
        self.program.push(ScheduledAction {
            sequence,
            action: ProgramAction::Controller { controller: slot },
        });
        self.register_name(name, SpecElement::Controller(slot));
        ControllerNode { slot }
    }

    /// Pins the evaluation position of a registered action: `subject` must be
    /// emitted after `anchor` (plan §3.1 sequence pins, §3.2.3). `cite` MUST
    /// quote the today-code behavior the pin preserves (plan §6.2 risk 2 —
    /// pins are reviewed individually).
    pub fn eval_after(&mut self, subject: ActionRef, anchor: ActionRef, cite: &'static str) {
        self.pins.push(SequencePin {
            subject,
            anchor,
            cite,
        });
    }

    /// Declares that two contactor gates must never be closed at the same
    /// time (plan §3.2.6 invariant checks — the port of the legacy
    /// `debug_assert_invariants`, e.g. 15XE2 ⊻ 15XE1). Pure bookkeeping at
    /// spec time; the M2 compiler lowers it into the plan's `invariants`
    /// table and the M3 runtime asserts it at the end of each program run in
    /// debug builds.
    pub fn never_both_closed(&mut self, name: &'static str, first: GateSlot, second: GateSlot) {
        self.invariants.push(InvariantDecl {
            name,
            first,
            second,
        });
    }

    // ---------------------------------------------------------------------
    // Validation (plan §3.2.1)
    // ---------------------------------------------------------------------

    /// Validates the description; returns **all** errors, not just the first.
    /// Unknown endpoints are impossible by construction (handles), so this
    /// checks: duplicate names/bus types, unconnected sources, converter
    /// endpoint misuse, contactors without driver, breaker ratings, relay
    /// contacts/coils/unknown gates, and unattached consumers. Warnings do
    /// not fail validation (see [`CircuitSpec::warnings`]).
    pub fn validate(&self) -> Result<(), Vec<SpecError>> {
        let mut errors = Vec::new();
        self.collect_duplicate_errors(&mut errors);
        self.collect_source_errors(&mut errors);
        self.collect_converter_errors(&mut errors);
        self.collect_switching_errors(&mut errors);
        self.collect_control_errors(&mut errors);
        self.collect_consumer_errors(&mut errors);
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Non-fatal findings (plan §3.2.1 "breaker with unmeasurable branch
    /// (warning)"). Computed live from the data; call alongside
    /// [`CircuitSpec::validate`], which keeps going on these.
    pub fn warnings(&self) -> Vec<SpecWarning> {
        self.breakers
            .iter()
            .filter(|b| self.consumer_count_at(b.branch_node) == 0)
            .map(|b| SpecWarning::BreakerBranchWithoutConsumer {
                breaker: b.name.clone(),
            })
            .collect()
    }

    fn collect_duplicate_errors(&self, errors: &mut Vec<SpecError>) {
        for name in &self.duplicate_names {
            errors.push(SpecError::DuplicateName { name: name.clone() });
        }
        for bus_type in &self.duplicate_bus_types {
            errors.push(SpecError::DuplicateBusType {
                bus_type: *bus_type,
            });
        }
    }

    fn collect_source_errors(&self, errors: &mut Vec<SpecError>) {
        for source in &self.sources {
            if !self.node_in_any_edge(source.node) {
                errors.push(SpecError::SourceNotConnected {
                    source: source.name.clone(),
                });
            }
        }
    }

    fn collect_converter_errors(&self, errors: &mut Vec<SpecError>) {
        for converter in &self.converters {
            if converter.from.is_none() {
                errors.push(SpecError::ConverterMissingEndpoint {
                    converter: converter.name.clone(),
                    port: ConverterPort::Input,
                });
            }
            if converter.to.is_none() {
                errors.push(SpecError::ConverterMissingEndpoint {
                    converter: converter.name.clone(),
                    port: ConverterPort::Output,
                });
            }
            if converter.input_redeclared {
                errors.push(SpecError::DuplicateConverterEndpoint {
                    converter: converter.name.clone(),
                    port: ConverterPort::Input,
                });
            }
            if converter.output_redeclared {
                errors.push(SpecError::DuplicateConverterEndpoint {
                    converter: converter.name.clone(),
                    port: ConverterPort::Output,
                });
            }
            if !converter.built {
                errors.push(SpecError::ConverterNotBuilt {
                    converter: converter.name.clone(),
                });
            }
            if let Some(to) = converter.to {
                if matches!(to, Endpoint::SourceOutput { .. }) {
                    errors.push(SpecError::ConverterTargetIsSourceOutput {
                        converter: converter.name.clone(),
                        target: self.node_label(to.node_id()),
                    });
                }
                if let Some(from) = converter.from {
                    if from.node_id() == to.node_id() {
                        errors.push(SpecError::ConverterPortsAlias {
                            converter: converter.name.clone(),
                        });
                    }
                }
            }
        }
    }

    fn collect_switching_errors(&self, errors: &mut Vec<SpecError>) {
        for contactor in &self.contactors {
            let undriven = match self.gates.get(contactor.gate.0 as usize) {
                Some(gate) => gate.producers.is_empty(),
                None => true,
            };
            if undriven {
                errors.push(SpecError::ContactorWithoutDriver {
                    contactor: contactor.name.clone(),
                });
            }
        }
        for breaker in &self.breakers {
            if breaker.rating.is_none() {
                errors.push(SpecError::BreakerMissingRating {
                    breaker: breaker.name.clone(),
                });
            }
        }
    }

    fn collect_control_errors(&self, errors: &mut Vec<SpecError>) {
        for relay in &self.relays {
            if relay.writes.is_empty() {
                errors.push(SpecError::RelayWithoutContacts {
                    relay: relay.name.clone(),
                });
            }
            if relay.coil.is_none() {
                errors.push(SpecError::RelayWithoutCoil {
                    relay: relay.name.clone(),
                });
            }
            for gate in &relay.writes {
                if self.gates.get(gate.0 as usize).is_none() {
                    errors.push(SpecError::UnknownGateWritten {
                        element: format!("relay '{}'", relay.name),
                        gate: *gate,
                    });
                }
            }
        }
        for controller in &self.controllers {
            for gate in &controller.writes {
                if self.gates.get(gate.0 as usize).is_none() {
                    errors.push(SpecError::UnknownGateWritten {
                        element: format!("controller '{}'", controller.name),
                        gate: *gate,
                    });
                }
            }
        }
    }

    fn collect_consumer_errors(&self, errors: &mut Vec<SpecError>) {
        for consumer in &self.consumers {
            if consumer.node.is_none() {
                errors.push(SpecError::ConsumerNotAttached {
                    consumer: consumer.name.clone(),
                });
            }
        }
    }

    // ---------------------------------------------------------------------
    // Compiler/runtime read accessors (plan §3.2 — M2 is the API consumer)
    // ---------------------------------------------------------------------

    pub fn nodes(&self) -> &[NodeDecl] {
        &self.nodes
    }
    pub fn node(&self, id: NodeId) -> Option<&NodeDecl> {
        self.nodes.get(id.0 as usize)
    }
    pub fn edges(&self) -> &[EdgeDecl] {
        &self.edges
    }
    pub fn sources(&self) -> &[SourceDecl] {
        &self.sources
    }
    pub fn converters(&self) -> &[ConverterDecl] {
        &self.converters
    }
    pub fn contactors(&self) -> &[ContactorDecl] {
        &self.contactors
    }
    pub fn breakers(&self) -> &[BreakerDecl] {
        &self.breakers
    }
    pub fn consumers(&self) -> &[ConsumerDecl] {
        &self.consumers
    }
    pub fn relays(&self) -> &[RelayDecl] {
        &self.relays
    }
    pub fn controllers(&self) -> &[ControllerDecl] {
        &self.controllers
    }
    /// The gate inventory: every contactor/breaker closed bit and the
    /// producers declared to write it.
    pub fn gates(&self) -> &[GateDecl] {
        &self.gates
    }
    pub fn gate(&self, slot: GateSlot) -> Option<&GateDecl> {
        self.gates.get(slot.0 as usize)
    }
    pub fn pins(&self) -> &[SequencePin] {
        &self.pins
    }
    /// Declared mutual-exclusion invariants, in declaration order
    /// (plan §3.2.6).
    pub fn invariants(&self) -> &[InvariantDecl] {
        &self.invariants
    }
    /// The forward-region actions in registration order — the candidate
    /// program order the compiler must preserve unless pins permit
    /// otherwise (plan §3.2.3/4).
    pub fn program(&self) -> &[ScheduledAction] {
        &self.program
    }

    /// Resolves a pin endpoint to its registration sequence number, or
    /// `None` when the referenced action was never registered (e.g. a
    /// converter whose builder was dropped before `.build()`).
    pub fn action_sequence(&self, action: ActionRef) -> Option<u32> {
        match action {
            ActionRef::Inject(source) => self
                .sources
                .iter()
                .find(|s| s.slot == source)
                .map(|s| s.sequence),
            ActionRef::Union(edge) => self.edges.iter().find(|e| e.id == edge).map(|e| e.sequence),
            ActionRef::Transform(converter) => self
                .converters
                .iter()
                .find(|c| c.slot == converter)
                .and_then(|c| c.sequence),
            ActionRef::Coil(relay) => self
                .relays
                .iter()
                .find(|r| r.slot == relay)
                .map(|r| r.sequence),
            ActionRef::Controller(controller) => self
                .controllers
                .iter()
                .find(|c| c.slot == controller)
                .map(|c| c.sequence),
        }
    }

    /// The bijective name ↔ element mapping (plan W2): every registered
    /// element in registration order.
    pub fn name_table(&self) -> &[(String, SpecElement)] {
        &self.name_table
    }

    /// Looks up an element by spec name.
    pub fn lookup(&self, name: &str) -> Option<SpecElement> {
        self.names.get(name).copied()
    }

    /// The spec name of an element (inverse of [`CircuitSpec::lookup`]).
    pub fn element_name(&self, element: SpecElement) -> Option<&str> {
        match element {
            SpecElement::Bus(id) => self.nodes.get(id.0 as usize).map(|n| n.name.as_str()),
            SpecElement::Source(slot) => self
                .sources
                .iter()
                .find(|s| s.slot == slot)
                .map(|s| s.name.as_str()),
            SpecElement::Converter(slot) => self
                .converters
                .iter()
                .find(|c| c.slot == slot)
                .map(|c| c.name.as_str()),
            SpecElement::Contactor(edge) => self
                .contactors
                .iter()
                .find(|c| c.edge == edge)
                .map(|c| c.name.as_str()),
            SpecElement::Breaker(slot) => self
                .breakers
                .iter()
                .find(|b| b.slot == slot)
                .map(|b| b.name.as_str()),
            SpecElement::Consumer(slot) => self
                .consumers
                .iter()
                .find(|c| c.slot == slot)
                .map(|c| c.name.as_str()),
            SpecElement::Relay(slot) => self
                .relays
                .iter()
                .find(|r| r.slot == slot)
                .map(|r| r.name.as_str()),
            SpecElement::Controller(slot) => self
                .controllers
                .iter()
                .find(|c| c.slot == slot)
                .map(|c| c.name.as_str()),
        }
    }

    /// The node registered for a bus type, if any.
    pub fn bus_node(&self, bus_type: ElectricalBusType) -> Option<NodeId> {
        self.bus_types.get(&bus_type).copied()
    }

    /// Node count (parent-array width for the runtime state, plan §3.3.1).
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Gate count (closed-bit table width).
    pub fn gate_count(&self) -> usize {
        self.gates.len()
    }

    /// Hands the [`Controller`] instances to the runtime (M3): controllers
    /// live outside the inert plan (plan §3.5); the compiled plan keeps only
    /// the slots.
    pub fn take_controllers(&mut self) -> Vec<(ControllerSlot, Box<dyn Controller>)> {
        std::mem::take(&mut self.controller_impls)
    }

    // ---------------------------------------------------------------------
    // Internals
    // ---------------------------------------------------------------------

    fn alloc_node(&mut self, kind: NodeKind, name: String) -> NodeId {
        let id = NodeId(self.nodes.len() as u32);
        self.nodes.push(NodeDecl { id, kind, name });
        id
    }

    /// Allocates the next gate slot (closed-bit table stays dense:
    /// `GateSlot.0 == index`).
    fn alloc_gate(&mut self, kind: GateKind) -> GateSlot {
        let slot = GateSlot(self.gates.len() as u32);
        self.gates.push(GateDecl {
            slot,
            kind,
            producers: Vec::new(),
        });
        slot
    }

    fn push_gate_producer(&mut self, gate: GateSlot, producer: GateProducer) {
        if let Some(decl) = self.gates.get_mut(gate.0 as usize) {
            decl.producers.push(producer);
        }
        // Writes to unknown gate slots are recorded as-is and reported by
        // validate(); producers for them are dropped.
    }

    fn push_edge(&mut self, left: NodeId, right: NodeId, gate: GateRef) -> WireId {
        let id = WireId(self.edges.len() as u32);
        let sequence = self.next_sequence();
        self.edges.push(EdgeDecl {
            id,
            left,
            right,
            gate,
            sequence,
        });
        self.program.push(ScheduledAction {
            sequence,
            action: ProgramAction::Union { edge: id },
        });
        id
    }

    fn next_sequence(&mut self) -> u32 {
        let sequence = self.next_sequence;
        self.next_sequence += 1;
        sequence
    }

    /// Records the bijective name ↔ element mapping; a second registration of
    /// the same name is kept as a first duplicate for `validate()` (W2).
    fn register_name(&mut self, name: &str, element: SpecElement) {
        if self.names.contains_key(name) {
            if !self.duplicate_names.iter().any(|existing| existing == name) {
                self.duplicate_names.push(name.to_string());
            }
        } else {
            self.name_table.push((name.to_string(), element));
            self.names.insert(name.to_string(), element);
        }
    }

    fn node_in_any_edge(&self, node: NodeId) -> bool {
        self.edges.iter().any(|e| e.left == node || e.right == node)
    }

    fn consumer_count_at(&self, node: NodeId) -> usize {
        self.consumers
            .iter()
            .filter(|c| c.node == Some(node))
            .count()
    }

    fn node_label(&self, id: NodeId) -> String {
        match self.nodes.get(id.0 as usize) {
            Some(node) => node.name.clone(),
            None => format!("node {}", id.0),
        }
    }

    fn converter_mut(&mut self, slot: ConverterSlot) -> &mut ConverterDecl {
        &mut self.converters[slot.0 as usize]
    }
}

// ---------------------------------------------------------------------------
// Builders (plan §3.1 fluent sketch). Builders borrow the spec; `.build()`
// consumes the builder and performs the registration exactly once. Dropping a
// builder without building it registers nothing (except the converter, whose
// port nodes exist at declaration time — validate() reports such converters).
// ---------------------------------------------------------------------------

/// Builder from [`CircuitSpec::converter`]; see that method.
#[must_use = "a converter is only registered as a transform once .build() is called; a dropped builder leaves a converter without endpoints (validation error)"]
pub struct ConverterBuilder<'a> {
    spec: &'a mut CircuitSpec,
    slot: ConverterSlot,
}

impl<'a> ConverterBuilder<'a> {
    /// Declares the node whose class the transform reads at its program
    /// position (plan §3.1 "directed transform").
    pub fn from(self, input: impl Into<Endpoint>) -> Self {
        let decl = self.spec.converter_mut(self.slot);
        if decl.from.is_some() {
            decl.input_redeclared = true;
        }
        decl.from = Some(input.into());
        self
    }

    /// Declares the node whose class the transform writes at its program
    /// position. Must not be a source output point (validation error —
    /// potential is created by sources, not written into them).
    pub fn to(self, output: impl Into<Endpoint>) -> Self {
        let decl = self.spec.converter_mut(self.slot);
        if decl.to.is_some() {
            decl.output_redeclared = true;
        }
        decl.to = Some(output.into());
        self
    }

    /// Registers the `Transform` action (at this point in declaration order)
    /// and returns the handles.
    pub fn build(self) -> ConverterHandles {
        let sequence = self.spec.next_sequence();
        let (input, output) = {
            let decl = self.spec.converter_mut(self.slot);
            decl.sequence = Some(sequence);
            decl.built = true;
            (decl.input, decl.output)
        };
        self.spec.program.push(ScheduledAction {
            sequence,
            action: ProgramAction::Transform {
                converter: self.slot,
            },
        });
        ConverterHandles {
            slot: self.slot,
            input: ConverterInputNode {
                converter: self.slot,
                node: input,
            },
            output: ConverterOutputNode {
                converter: self.slot,
                node: output,
            },
        }
    }
}

/// Builder from [`CircuitSpec::contactor`]; see that method.
#[must_use = "a contactor is only registered once .between(..).build() is called"]
pub struct ContactorBuilder<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
}

impl<'a> ContactorBuilder<'a> {
    /// Connects the contactor between two endpoints (plan §3.1
    /// `.between(SOURCE(EngGen1), BUS(AC_1))`).
    pub fn between(self, a: impl Into<Endpoint>, b: impl Into<Endpoint>) -> ContactorConnected<'a> {
        ContactorConnected {
            spec: self.spec,
            name: self.name,
            left: a.into(),
            right: b.into(),
            drivers: Vec::new(),
        }
    }
}

/// A contactor between two endpoints, awaiting optional drivers and `.build()`
/// (see [`CircuitSpec::contactor`]).
#[must_use = "a contactor is only registered once .build() is called"]
pub struct ContactorConnected<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
    left: Endpoint,
    right: Endpoint,
    drivers: Vec<ContactorDriver>,
}

impl<'a> ContactorConnected<'a> {
    /// Links a driver to the contactor's closed-bit gate (plan §3.1
    /// `.driven_by(relay("GLC_1"))`). May be called once per driver; multiple
    /// drivers model composite contactors. A contactor with no driver at all
    /// fails validation — a driver may also arrive later via
    /// [`RelayBuilder::writes`] or the `writes` list of
    /// [`CircuitSpec::controller`].
    pub fn driven_by(mut self, driver: impl Into<ContactorDriver>) -> Self {
        self.drivers.push(driver.into());
        self
    }

    /// Allocates the contactor [`GateSlot`], registers the gated `Union`
    /// action in declaration order, and returns the handle.
    pub fn build(self) -> ContactorNode {
        let gate = self.spec.alloc_gate(GateKind::Contactor);
        let edge = self.spec.push_edge(
            self.left.node_id(),
            self.right.node_id(),
            GateRef::Gate(gate),
        );
        for driver in self.drivers {
            let producer = match driver {
                ContactorDriver::Relay(relay) => GateProducer::Relay(relay.slot()),
                ContactorDriver::Gate(other) => GateProducer::ExternalGate(other),
            };
            self.spec.push_gate_producer(gate, producer);
        }
        let sequence = self.spec.edges[edge.0 as usize].sequence;
        self.spec
            .register_name(&self.name, SpecElement::Contactor(edge));
        self.spec.contactors.push(ContactorDecl {
            name: self.name,
            edge,
            gate,
            sequence,
        });
        ContactorNode { edge, gate }
    }
}

/// Builder from [`CircuitSpec::breaker`]; see that method.
#[must_use = "a breaker is only registered once .between(..).build() is called"]
pub struct BreakerBuilder<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
    rating: Option<ElectricCurrent>,
    mode: BreakerMode,
}

impl<'a> BreakerBuilder<'a> {
    /// Sets the trip rating in amperes (plan §3.1 `.rated(5.0)`).
    pub fn rated(mut self, amperes: f64) -> Self {
        self.rating = Some(ElectricCurrent::new::<ampere>(amperes));
        self
    }

    /// Sets the trip rating as a typed [`ElectricCurrent`].
    pub fn rated_current(mut self, rating: ElectricCurrent) -> Self {
        self.rating = Some(rating);
        self
    }

    /// Self-closing after trip (default).
    pub fn automatic(mut self) -> Self {
        self.mode = BreakerMode::Automatic;
        self
    }

    /// Requires manual reset after trip (input-event routing per §3.4.3).
    pub fn manual(mut self) -> Self {
        self.mode = BreakerMode::Manual;
        self
    }

    /// Connects the breaker between the bus side (upstream) and the branch
    /// side (downstream, consumer-side). The branch is modeled as the
    /// consumer-side node (plan §3.1 `.between(BUS(DC_ESS), CONSUMER(..))`).
    pub fn between(
        self,
        bus_side: impl Into<Endpoint>,
        branch_side: impl Into<Endpoint>,
    ) -> BreakerConnected<'a> {
        BreakerConnected {
            spec: self.spec,
            name: self.name,
            rating: self.rating,
            mode: self.mode,
            bus_side: bus_side.into(),
            branch_side: branch_side.into(),
        }
    }
}

/// A breaker between two endpoints, awaiting `.build()` (see
/// [`CircuitSpec::breaker`]).
#[must_use = "a breaker is only registered once .build() is called"]
pub struct BreakerConnected<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
    rating: Option<ElectricCurrent>,
    mode: BreakerMode,
    bus_side: Endpoint,
    branch_side: Endpoint,
}

impl<'a> BreakerConnected<'a> {
    /// Allocates the [`BreakerSlot`] + [`GateSlot`], registers the gated
    /// `Union` action (trip opens the edge on the next program pass, plan
    /// §3.4.1) and records the measured branch node.
    pub fn build(self) -> BreakerNode {
        let slot = BreakerSlot(self.spec.breakers.len() as u32);
        let gate = self.spec.alloc_gate(GateKind::Breaker(slot));
        self.spec
            .push_gate_producer(gate, GateProducer::Breaker(slot));
        let branch_node = self.branch_side.node_id();
        let edge = self
            .spec
            .push_edge(self.bus_side.node_id(), branch_node, GateRef::Gate(gate));
        let sequence = self.spec.edges[edge.0 as usize].sequence;
        self.spec
            .register_name(&self.name, SpecElement::Breaker(slot));
        self.spec.breakers.push(BreakerDecl {
            slot,
            name: self.name,
            rating: self.rating,
            mode: self.mode,
            gate,
            edge,
            bus_node: self.bus_side.node_id(),
            branch_node,
            sequence,
        });
        BreakerNode {
            slot,
            gate,
            edge,
            branch_node,
        }
    }
}

/// Builder from [`CircuitSpec::consumer`]; see that method.
#[must_use = "a consumer is only registered once .build() is called"]
pub struct ConsumerBuilder<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
    node: Option<Endpoint>,
}

impl<'a> ConsumerBuilder<'a> {
    /// Attaches the consumer slot to a node — a bus node or a breaker branch
    /// node (plan §3.1 `.on(BUS(AC_1))`).
    pub fn on(mut self, endpoint: impl Into<Endpoint>) -> Self {
        self.node = Some(endpoint.into());
        self
    }

    /// Registers the consumer. An unattached consumer is reported by
    /// `validate()`.
    pub fn build(self) -> ConsumerNode {
        let slot = ConsumerSlot(self.spec.consumers.len() as u32);
        let node = self.node.map(|endpoint| endpoint.node_id());
        self.spec
            .register_name(&self.name, SpecElement::Consumer(slot));
        self.spec.consumers.push(ConsumerDecl {
            slot,
            name: self.name,
            node,
        });
        ConsumerNode { slot, node }
    }
}

/// Builder from [`CircuitSpec::relay`]; see that method.
#[must_use = "a relay is only registered once .build() is called"]
pub struct RelayBuilder<'a> {
    spec: &'a mut CircuitSpec,
    name: String,
    timing: RelayTiming,
    coil: Option<Box<CoilPredicate>>,
    reads: Vec<NodeId>,
    writes: Vec<GateSlot>,
}

impl<'a> RelayBuilder<'a> {
    /// No delay: contacts follow the coil predicate immediately.
    pub fn instant(mut self) -> Self {
        self.timing = RelayTiming::Instant;
        self
    }

    /// Contacts close only after the predicate held for `delay` continuously
    /// (plan §3.3.4; e.g. 3XC1's 3 s on-delay).
    pub fn on_delay(mut self, delay: Duration) -> Self {
        self.timing = RelayTiming::OnDelay(delay);
        self
    }

    /// Contacts open only after the predicate failed for `delay` continuously.
    pub fn off_delay(mut self, delay: Duration) -> Self {
        self.timing = RelayTiming::OffDelay(delay);
        self
    }

    /// The coil predicate: pure reads of graph state at the coil's program
    /// position (invariant 1) plus per-tick inputs downcast from `dyn Any`
    /// (plan §3.1 `.coil(|g, d| ..)`).
    pub fn coil<F>(mut self, predicate: F) -> Self
    where
        F: Fn(&CircuitView<'_>, &dyn Any) -> bool + 'static,
    {
        self.coil = Some(Box::new(predicate));
        self
    }

    /// Declares the nodes the coil predicate reads. The compiler builds
    /// control edges from these (plan §3.2.2); the declaration is validated
    /// against the predicate's actual reads at runtime (M3).
    pub fn reads(mut self, nodes: &[NodeId]) -> Self {
        self.reads.extend_from_slice(nodes);
        self
    }

    /// Declares one contact gate this relay writes. Repeat per contact; a
    /// relay that writes no gate fails validation ("relay without
    /// contacts").
    pub fn writes(mut self, gate: GateSlot) -> Self {
        self.writes.push(gate);
        self
    }

    /// Allocates the [`RelaySlot`], registers the `Coil` action in
    /// declaration order, and links this relay as a producer of every written
    /// gate.
    pub fn build(self) -> RelayNode {
        let slot = RelaySlot(self.spec.relays.len() as u32);
        let sequence = self.spec.next_sequence();
        for gate in &self.writes {
            self.spec
                .push_gate_producer(*gate, GateProducer::Relay(slot));
        }
        let registered_name = self.name.clone();
        self.spec.relays.push(RelayDecl {
            slot,
            name: self.name,
            timing: self.timing,
            reads: self.reads,
            writes: self.writes,
            sequence,
            coil: self.coil,
        });
        self.spec.program.push(ScheduledAction {
            sequence,
            action: ProgramAction::Coil { relay: slot },
        });
        self.spec
            .register_name(&registered_name, SpecElement::Relay(slot));
        RelayNode { slot }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AC_1: ElectricalBusType = ElectricalBusType::AlternatingCurrent(1);
    const DC_1: ElectricalBusType = ElectricalBusType::DirectCurrent(1);
    const DC_ESS: ElectricalBusType = ElectricalBusType::DirectCurrentEssential;
    const FO_FEED: ElectricalBusType = ElectricalBusType::Sub("49-18-00");

    fn validate_err(spec: &CircuitSpec) -> Vec<SpecError> {
        spec.validate().expect_err("spec should not validate")
    }

    fn has_error(errors: &[SpecError], expected: &SpecError) -> bool {
        errors.contains(expected)
    }

    #[test]
    fn registration_assigns_dense_ids_and_slots_per_category_in_order() {
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        assert_eq!(ac_1.id(), NodeId(0));
        assert_eq!(dc_1.id(), NodeId(1));

        let gen = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1));
        assert_eq!(gen.slot(), SourceSlot(0));
        assert_eq!(gen.id(), NodeId(2));

        // A converter creates TWO ordinary nodes: input port and output port.
        let tr = spec.converter("TR_1").from(ac_1).to(dc_1).build();
        assert_eq!(tr.slot(), ConverterSlot(0));
        assert_eq!(tr.input().id(), NodeId(3));
        assert_eq!(tr.output().id(), NodeId(4));
        assert_eq!(
            spec.node(NodeId(3)).unwrap().kind,
            NodeKind::ConverterInput {
                converter: ConverterSlot(0)
            }
        );
        assert_eq!(
            spec.node(NodeId(4)).unwrap().kind,
            NodeKind::ConverterOutput {
                converter: ConverterSlot(0)
            }
        );

        let wire = spec.wire(dc_1.into(), ac_1.into());
        assert_eq!(wire, WireId(0));
        assert_eq!(spec.node_count(), 5);
    }

    #[test]
    fn duplicate_element_names_are_detected() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(AC_1);
        let _first = spec
            .relay("3XC1")
            .instant()
            .coil(|_g, _d| false)
            .writes(GateSlot(0))
            .build();
        let _second = spec
            .relay("3XC1")
            .instant()
            .coil(|_g, _d| true)
            .writes(GateSlot(0))
            .build();
        // A bus and a relay colliding on the same string also collide (single
        // namespace keeps the name ↔ id mapping bijective).
        let clash_name = AC_1.to_string();
        let _name_clash = spec.consumer(&clash_name).on(bus).build();

        let mut other = CircuitSpec::new();
        let _a = other.relay("3XC1").instant().build();
        let _b = other.relay("3XC1").instant().build();
        let errors = validate_err(&other);
        assert!(
            has_error(
                &errors,
                &SpecError::DuplicateName {
                    name: "3XC1".to_string()
                }
            ),
            "{errors:?}"
        );

        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::DuplicateName {
                    name: AC_1.to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn duplicate_bus_types_are_detected() {
        let mut spec = CircuitSpec::new();
        let _bus = spec.bus(AC_1);
        let _again = spec.bus(AC_1);
        let errors = validate_err(&spec);
        assert!(
            has_error(&errors, &SpecError::DuplicateBusType { bus_type: AC_1 }),
            "{errors:?}"
        );
    }

    #[test]
    fn relay_without_contacts_is_an_error() {
        let mut spec = CircuitSpec::new();
        let _relay = spec.relay("GLC_1").instant().coil(|_g, _d| false).build();
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::RelayWithoutContacts {
                    relay: "GLC_1".to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn relay_without_coil_is_an_error() {
        let mut spec = CircuitSpec::new();
        let bus_a = spec.bus(AC_1);
        let bus_b = spec.bus(DC_1);
        let contactor = spec.contactor("9XU1").between(bus_a, bus_b).build();
        let _relay = spec
            .relay("GLC_1")
            .instant()
            .writes(contactor.gate())
            .build();
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::RelayWithoutCoil {
                    relay: "GLC_1".to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn contactor_without_driver_is_an_error() {
        let mut spec = CircuitSpec::new();
        let bus_a = spec.bus(AC_1);
        let bus_b = spec.bus(DC_1);
        let contactor = spec.contactor("9XU1").between(bus_a, bus_b).build();
        assert_eq!(contactor.gate(), GateSlot(0));
        assert_eq!(contactor.edge(), WireId(0));
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ContactorWithoutDriver {
                    contactor: "9XU1".to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn driven_by_relay_and_external_gate_link_the_driver() {
        let mut spec = CircuitSpec::new();
        let bus_a = spec.bus(AC_1);
        let bus_b = spec.bus(DC_1);
        let bus_c = spec.bus(DC_ESS);
        let first = spec.contactor("11XU1").between(bus_a, bus_b).build();
        let relay = spec
            .relay("BTB_1")
            .instant()
            .coil(|_g, _d| true)
            .reads(&[bus_a.id()])
            .writes(first.gate())
            .build();
        // Relay-handle driver …
        let second = spec
            .contactor("12XU1")
            .between(bus_b, bus_c)
            .driven_by(relay)
            .build();
        // … and an externally (controller) written gate driver.
        let _third = spec
            .contactor("13XU1")
            .between(bus_c, bus_a)
            .driven_by(first.gate())
            .build();
        spec.validate().unwrap();
        assert_eq!(
            spec.gate(second.gate()).unwrap().producers,
            vec![GateProducer::Relay(relay.slot())]
        );
    }

    #[test]
    fn converter_missing_from_or_to_is_an_error() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(AC_1);
        let _dc = spec.bus(DC_1);
        let _tr = spec.converter("TR_1").from(bus).build();
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ConverterMissingEndpoint {
                    converter: "TR_1".to_string(),
                    port: ConverterPort::Output
                }
            ),
            "{errors:?}"
        );

        // A dropped builder reports both endpoints as missing and the
        // transform as never registered.
        let mut spec = CircuitSpec::new();
        let _abandoned = spec.converter("TR_X");
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ConverterMissingEndpoint {
                    converter: "TR_X".to_string(),
                    port: ConverterPort::Input
                }
            ) && has_error(
                &errors,
                &SpecError::ConverterMissingEndpoint {
                    converter: "TR_X".to_string(),
                    port: ConverterPort::Output
                }
            ) && has_error(
                &errors,
                &SpecError::ConverterNotBuilt {
                    converter: "TR_X".to_string()
                }
            ),
            "{errors:?}"
        );

        let mut spec = CircuitSpec::new();
        let _bus = spec.bus(AC_1);
        let dc = spec.bus(DC_1);
        let _tr = spec.converter("TR_2").to(dc).build();
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ConverterMissingEndpoint {
                    converter: "TR_2".to_string(),
                    port: ConverterPort::Input
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn converter_endpoint_misuse_is_an_error() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(AC_1);
        let gen = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1));
        // Transforming into a source output point is a port misuse.
        let _tr = spec.converter("TR_BAD").from(bus).to(gen).build();
        // Transforming a node onto itself aliases the ports.
        let _alias = spec.converter("TR_ALIAS").from(bus).to(bus).build();
        // Redeclared endpoints.
        let other = spec.bus(DC_1);
        let _dup = spec
            .converter("TR_DUP")
            .from(bus)
            .to(gen)
            .from(other)
            .to(other)
            .build();

        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ConverterTargetIsSourceOutput {
                    converter: "TR_BAD".to_string(),
                    target: "EngGen1".to_string()
                }
            ),
            "{errors:?}"
        );
        assert!(
            has_error(
                &errors,
                &SpecError::ConverterPortsAlias {
                    converter: "TR_ALIAS".to_string()
                }
            ),
            "{errors:?}"
        );
        assert!(
            has_error(
                &errors,
                &SpecError::DuplicateConverterEndpoint {
                    converter: "TR_DUP".to_string(),
                    port: ConverterPort::Input
                }
            ),
            "{errors:?}"
        );
        assert!(
            has_error(
                &errors,
                &SpecError::DuplicateConverterEndpoint {
                    converter: "TR_DUP".to_string(),
                    port: ConverterPort::Output
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn source_not_connected_to_any_edge_is_an_error() {
        let mut spec = CircuitSpec::new();
        let _gen = spec.source("Bat1", PotentialOrigin::Battery(1));
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::SourceNotConnected {
                    source: "Bat1".to_string()
                }
            ),
            "{errors:?}"
        );

        // Connected via an edge (even a gated one), it validates.
        let mut spec = CircuitSpec::new();
        let gen = spec.source("Bat1", PotentialOrigin::Battery(1));
        let bus = spec.bus(DC_ESS);
        let _contactor = spec.contactor("1PS").between(gen, bus).build();
        // The contactor is still undriven — but the source is connected.
        let errors = validate_err(&spec);
        assert!(
            !errors
                .iter()
                .any(|e| matches!(e, SpecError::SourceNotConnected { .. })),
            "{errors:?}"
        );
    }

    #[test]
    fn consumer_not_attached_is_an_error() {
        let mut spec = CircuitSpec::new();
        let consumer = spec.consumer("FO_PUMP_1").build();
        assert_eq!(consumer.node(), None);
        assert_eq!(consumer.endpoint(), None);
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::ConsumerNotAttached {
                    consumer: "FO_PUMP_1".to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn breaker_without_rating_is_an_error() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(DC_ESS);
        let branch = spec.bus(FO_FEED);
        let _cb = spec.breaker("49VU-23").between(bus, branch).build();
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::BreakerMissingRating {
                    breaker: "49VU-23".to_string()
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn unknown_gate_writes_are_errors() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(DC_ESS);
        let relay = spec
            .relay("BAD_RELAY")
            .instant()
            .coil(|_g, _d| false)
            .reads(&[bus.id()])
            .writes(GateSlot(42))
            .build();
        assert_eq!(relay.slot(), RelaySlot(0));
        let errors = validate_err(&spec);
        assert!(
            has_error(
                &errors,
                &SpecError::UnknownGateWritten {
                    element: "relay 'BAD_RELAY'".to_string(),
                    gate: GateSlot(42)
                }
            ),
            "{errors:?}"
        );
    }

    #[test]
    fn breaker_branch_without_consumer_warns_without_failing() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(DC_ESS);
        let branch = spec.bus(FO_FEED);
        let cb = spec
            .breaker("49VU-23")
            .rated(5.0)
            .manual()
            .between(bus, branch)
            .build();
        assert_eq!(cb.branch_node(), branch.id());
        // Warning level: validate keeps going (plan §3.2.1).
        assert_eq!(cb.slot(), BreakerSlot(0));
        assert!(spec.validate().is_ok(), "{:?}", spec.validate().err());
        assert_eq!(
            spec.warnings(),
            vec![SpecWarning::BreakerBranchWithoutConsumer {
                breaker: "49VU-23".to_string()
            }]
        );

        // Attaching a consumer on the branch clears the warning.
        spec.consumer("FO_PUMP_1").on(branch).build();
        assert!(spec.warnings().is_empty(), "{:?}", spec.warnings());
    }

    #[test]
    fn full_small_circuit_mirrors_the_plan_sketch() {
        // Mirrors plan §3.1: EngGen1→9XU1→AC_1, TR_1 from AC_1 to DC_1,
        // breaker 49VU-23 rated 5 A between DC_ESS and consumer FO_PUMP_1,
        // relay 3XC1 with a 3 s on-delay reading AC_1. 3XC1's contact drives
        // the composite contactor 10KA_AND_5KA (the A380 composite pattern).
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let dc_ess = spec.bus(DC_ESS);
        let fo_feed = spec.bus(FO_FEED);

        let eng_gen_1 = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1));
        let xu_1 = spec.contactor("9XU1").between(eng_gen_1, ac_1).build();
        let glc_ac1 = ac_1.id();
        let _glc_1 = spec
            .relay("GLC_1")
            .instant()
            .coil(move |g: &CircuitView, _d: &dyn Any| g.potential_of(glc_ac1).is_powered())
            .reads(&[ac_1.id()])
            .writes(xu_1.gate())
            .build();

        let tr_1 = spec.converter("TR_1").from(ac_1).to(dc_1).build();

        let cb_23 = spec
            .breaker("49VU-23")
            .rated(5.0)
            .manual()
            .between(dc_ess, fo_feed)
            .build();
        let fo_pump = spec.consumer("FO_PUMP_1").on(fo_feed).build();
        assert_eq!(
            fo_pump.endpoint(),
            Some(Endpoint::ConsumerBranch(fo_feed.id()))
        );

        let tie = spec.contactor("10KA_AND_5KA").between(dc_1, dc_ess).build();
        let xc1_sense = ac_1.id();
        let _xc_1 = spec
            .relay("3XC1")
            .on_delay(Duration::from_secs(3))
            .coil(move |g: &CircuitView, _d: &dyn Any| g.potential_of(xc1_sense).is_powered())
            .reads(&[ac_1.id()])
            .writes(tie.gate())
            .build();

        // A merge-ladder pin citing today's behavior (plan §3.1 sketch).
        spec.eval_after(
            ActionRef::Union(cb_23.edge()),
            ActionRef::Transform(tr_1.slot()),
            "DC-side CB edge merges only after the TR transform: mirrors the 15XE2-after-DC-pass order, alternating_current.rs:188-208",
        );

        spec.validate().unwrap();
        assert!(spec.warnings().is_empty(), "{:?}", spec.warnings());

        // Structure checks.
        assert_eq!(spec.node_count(), 7); // 4 buses + source node + 2 converter ports
        assert_eq!(spec.edges().len(), 3);
        assert_eq!(spec.gate_count(), 3);
        assert!(matches!(spec.edges()[0].gate, GateRef::Gate(GateSlot(0))));
        assert_eq!(spec.edges()[0].left, eng_gen_1.id());
        assert_eq!(spec.edges()[0].right, ac_1.id());
        assert_eq!(spec.converters()[0].from, Some(Endpoint::Bus(ac_1.id())));
        assert_eq!(spec.converters()[0].to, Some(Endpoint::Bus(dc_1.id())));
        assert_eq!(spec.breakers()[0].branch_node, fo_feed.id());
        assert_eq!(spec.breakers()[0].mode, BreakerMode::Manual);
        assert_eq!(
            spec.breakers()[0].rating.map(|r| r.get::<ampere>()),
            Some(5.0)
        );
        assert_eq!(
            spec.gate(GateSlot(0)).unwrap().producers,
            vec![GateProducer::Relay(RelaySlot(0))]
        );
        assert!(matches!(
            spec.gate(GateSlot(1)).unwrap().kind,
            GateKind::Breaker(BreakerSlot(0))
        ));
        assert_eq!(
            spec.relays()[1].timing,
            RelayTiming::OnDelay(Duration::from_secs(3))
        );
        assert!(spec.relays()[1].has_coil());
        assert_eq!(spec.relays()[1].reads, vec![ac_1.id()]);
        assert_eq!(spec.pins().len(), 1);
        assert_eq!(spec.pins()[0].subject, ActionRef::Union(cb_23.edge()));
        assert_eq!(spec.pins()[0].anchor, ActionRef::Transform(tr_1.slot()));
        assert!(spec.pins()[0].cite.contains("alternating_current.rs"));
    }

    #[test]
    fn action_order_follows_declaration_and_pins_resolve() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(AC_1);
        let dc = spec.bus(DC_1);
        let gen = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1)); // seq 0
        let wire = spec.wire(gen.into(), bus.into()); // seq 1
        let contactor = spec.contactor("9XU1").between(bus, dc).build(); // seq 2
        let relay = spec
            .relay("GLC_1")
            .instant()
            .coil(|_g: &CircuitView, _d: &dyn Any| false)
            .writes(contactor.gate())
            .build(); // seq 3
        let converter = spec.converter("TR_1").from(bus).to(dc).build(); // seq 4
        let consumer = spec.consumer("PUMP").on(dc).build(); // no forward action
        assert_eq!(consumer.slot(), ConsumerSlot(0));

        let expected = [
            ScheduledAction {
                sequence: 0,
                action: ProgramAction::Inject {
                    source: gen.slot(),
                    node: gen.id(),
                },
            },
            ScheduledAction {
                sequence: 1,
                action: ProgramAction::Union { edge: wire },
            },
            ScheduledAction {
                sequence: 2,
                action: ProgramAction::Union {
                    edge: contactor.edge(),
                },
            },
            ScheduledAction {
                sequence: 3,
                action: ProgramAction::Coil {
                    relay: relay.slot(),
                },
            },
            ScheduledAction {
                sequence: 4,
                action: ProgramAction::Transform {
                    converter: converter.slot(),
                },
            },
        ];
        assert_eq!(spec.program(), &expected[..]);

        assert_eq!(spec.action_sequence(ActionRef::Inject(gen.slot())), Some(0));
        assert_eq!(spec.action_sequence(ActionRef::Union(wire)), Some(1));
        assert_eq!(
            spec.action_sequence(ActionRef::Union(contactor.edge())),
            Some(2)
        );
        assert_eq!(spec.action_sequence(ActionRef::Coil(relay.slot())), Some(3));
        assert_eq!(
            spec.action_sequence(ActionRef::Transform(converter.slot())),
            Some(4)
        );
        // An action that was never registered has no sequence.
        assert_eq!(spec.action_sequence(ActionRef::Coil(RelaySlot(99))), None);
    }

    #[test]
    fn name_table_is_the_bijective_mapping() {
        let mut spec = CircuitSpec::new();
        let bus = spec.bus(AC_1);
        let gen = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1));
        let contactor = spec.contactor("9XU1").between(gen, bus).build();
        let cb = spec.breaker("49VU-23").rated(5.0).between(bus, gen).build();
        let consumer = spec.consumer("PUMP").on(bus).build();
        let relay = spec
            .relay("3XC1")
            .instant()
            .coil(|_g: &CircuitView, _d: &dyn Any| true)
            .writes(cb.gate())
            .build();

        assert_eq!(spec.lookup("AC_1"), Some(SpecElement::Bus(NodeId(0))));
        assert_eq!(
            spec.lookup("9XU1"),
            Some(SpecElement::Contactor(contactor.edge()))
        );
        assert_eq!(
            spec.lookup("49VU-23"),
            Some(SpecElement::Breaker(cb.slot()))
        );
        assert_eq!(
            spec.lookup("PUMP"),
            Some(SpecElement::Consumer(consumer.slot()))
        );
        assert_eq!(spec.lookup("3XC1"), Some(SpecElement::Relay(relay.slot())));
        assert_eq!(spec.lookup("does-not-exist"), None);

        assert_eq!(spec.element_name(SpecElement::Bus(bus.id())), Some("AC_1"));
        assert_eq!(
            spec.element_name(SpecElement::Source(gen.slot())),
            Some("EngGen1")
        );
        // Names flow back in registration order (export table input).
        let names: Vec<&str> = spec.name_table().iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(
            names,
            vec!["AC_1", "EngGen1", "9XU1", "49VU-23", "PUMP", "3XC1"]
        );
        // Bus lookups by bus type map to the dense node id.
        assert_eq!(spec.bus_node(AC_1), Some(bus.id()));
    }

    #[test]
    fn controller_registration_records_reads_writes_and_producers() {
        struct NoopController;
        impl Controller for NoopController {
            fn update(
                &mut self,
                _view: &CircuitView,
                _inputs: &dyn Any,
                _gates: &mut super::super::runtime::GateWriter,
                _context: &crate::simulation::UpdateContext,
            ) {
            }
        }

        let mut spec = CircuitSpec::new();
        let bus = spec.bus(ElectricalBusType::DirectCurrentBattery);
        let contactor = spec.contactor("1PS").between(bus, bus).build();
        let node = spec.controller(
            "BCL_1",
            Box::new(NoopController),
            &[bus.id()],
            &[contactor.gate()],
        );

        assert_eq!(spec.controllers().len(), 1);
        assert_eq!(spec.controllers()[0].slot, node.slot());
        assert_eq!(spec.controllers()[0].reads, vec![bus.id()]);
        assert_eq!(spec.controllers()[0].writes, vec![contactor.gate()]);
        assert_eq!(
            spec.gate(contactor.gate()).unwrap().producers,
            vec![GateProducer::Controller(node.slot())]
        );
        assert!(matches!(
            spec.program().last().unwrap().action,
            ProgramAction::Controller { .. }
        ));
        // Controllers leave the spec for the runtime; only slots remain in
        // the plan-facing data (plan §3.5).
        assert_eq!(spec.take_controllers().len(), 1);
        assert!(spec.take_controllers().is_empty());
        spec.validate().unwrap();
    }
}
