//! Layer 3 — the zero-allocation per-tick runtime.
//!
//! Executes a [`crate::power::plan::CompiledPlan`] against a [`GraphState`]
//! owned by the engine (union-find parent array, per-class
//! [`crate::power::potential::Potential`], gate bits, relay timers), borrowing
//! aircraft-owned components through a per-tick [`PowerTick`] bundle.
//!
//! # One tick (plan §3.3, §3.5)
//!
//! [`evaluate`] runs the phases in this order:
//!
//! 1. **Setup**: [`GraphState::reset`] (parent array back to identity, class
//!    potentials to `none()`, cut/consumption tables cleared — no
//!    reallocation), per-tick node cuts from [`PowerTick::node_cuts`], breaker
//!    commands (pull opens now, rising-edge reset via
//!    [`CircuitBreaker::note_reset_command`]), and a refresh of every modeled
//!    breaker's gate bit from its closed state.
//! 2. **Forward program** — strictly in emission order, the emitted order *is*
//!    the semantics (plan §3.2.4):
//!    * `Inject { source, node }` polls the source table (deliberate one-tick
//!      lag: the component returns the potential computed at the end of the
//!      *last* tick, plan §3.3.2) and merges it into the class at `node` as
//!      `existing.merge(supplied)` — the legacy `supplied_by` direction.
//!    * `Union { left, right, gate }` skips when either endpoint node is cut
//!      (bus failure, invariant 6) or the gate is open; otherwise it unions
//!      the classes merging `class(left).merge(class(right))` — the legacy
//!      `PotentialCollection::flow` direction (right merges into left).
//!    * `Transform { converter }` asks the converter table for its failure
//!      bit first (a failed converter skips the transform only; both port
//!      nodes stay ordinary union-find members so backfeed keeps them alive —
//!      invariant 6), reads the input class **at this program position** —
//!      even unpowered; the device decides, e.g. the STATINV ≥ 16 V rule
//!      (invariant 3) — and merges the result into the output class.
//!    * `Coil { relay }` evaluates the declared coil predicate against the
//!      [`CircuitView`] *at this program position* (partial same-tick state,
//!      invariant 1), advances the [`RelayState`] timer by `context.delta()`
//!      and writes the relay's declared gates.
//!    * `Controller { slot }` runs the state machine with the same positioned
//!      view and a [`GateWriter`]; controllers own timers/latches.
//! 3. **Debug invariants** (debug builds only): the plan's [`InvariantCheck`]s
//!    (`NeverBothClosed`) run via `debug_assert!` after the forward program,
//!    porting the legacy `debug_assert_invariants`.
//! 4. **Consumption sub-phase (a)**: each `Consumer` step asks the demand
//!    table (battery charging is an ordinary consumer here — invariant 7) and
//!    records the demand against the class: equally split over the class
//!    origin set into the per-origin accumulators, silently ignored when the
//!    class has no origins (legacy `consume_from`), plus a per-class total for
//!    breaker branch sampling. Each `SampleBreaker` step then divides its
//!    branch class total by the branch class raw voltage (raw ≤ 0 → zero
//!    current) and drives [`CircuitBreaker::update`]; the breaker's gate bit
//!    is refreshed from its state, so a trip opens the edge on the *next*
//!    program pass (plan §3.4.1).
//! 5. **Converter mirrors, sub-phase (b)**: in `plan.converter_mirrors` order
//!    (today's registration order TR1, TR2, TR-ESS, STATINV — mirror-vs-mirror
//!    order over shared origin pools is load-bearing, invariant 4). Each
//!    mirror reads *its current* served power from the per-origin
//!    accumulators, asks the device for the input-side draw (the legacy
//!    `TransformerRectifier::consume_power_in_converters` mechanism) and
//!    consumes it from the input class origins with the same equal-split
//!    rule. Mirrors run sequentially against the live accumulators: later
//!    mirrors see earlier mirrors' increments, earlier ones do not.
//!
//! Distribution/materialization (legacy `receive_power`) and the report phase
//! are facade concerns (plan §3.6): the facade reads class state through the
//! accessors on [`GraphState`] (`potential_of`, `origin_set`, `gate_is_closed`,
//! `breaker_is_tripped`) and feeds devices from
//! [`GraphState::total_consumption_of`].
//!
//! # Borrowing model (plan §3.5, W1)
//!
//! The plan is inert index-space data. Components (generators, batteries,
//! TRs, pumps, …) are aircraft-owned and handed to [`evaluate`] per call in
//! [`PowerTick`]; [`GraphState`] keeps no references. The static per-slot
//! linkage that the plan deliberately omits (converter nodes, coil predicates,
//! breaker branch nodes) lives in [`RuntimeTables`].
//!
//! # Zero allocation at steady state
//!
//! No `HashMap`/`Rc`/`RefCell` anywhere: all per-tick structures are reused
//! ([`GraphState::reset`] only `fill`s). Gate bits are `Vec<Cell<bool>>`
//! (interior mutability without `RefCell`) so the read-only [`CircuitView`]
//! and the [`GateWriter`] can coexist during a controller step.

use std::any::Any;
use std::cell::Cell;
use std::fmt;

use uom::si::{electric_current::ampere, electric_potential::volt, f64::*, power::watt};

use crate::shared::PotentialOrigin;
use crate::simulation::UpdateContext;

use super::breaker::{self, CircuitBreaker};
use super::ids::{
    BreakerSlot, ConsumerSlot, ConverterSlot, GateSlot, NodeId, RelaySlot, SourceSlot,
};
use super::plan::{CompiledPlan, ConsumptionStep, GateRef, InvariantKind, Step};
use super::potential::{OriginBitSet, Potential};
use super::relay::{self, RelayState};
use super::spec::{self, CircuitSpec, CoilPredicate};

/// Number of origin accumulator slots: one per bit of the
/// [`OriginBitSet`] encoding in `power/potential.rs` (highest used bit is 30,
/// `StaticInverter`).
const ORIGIN_ACCUMULATOR_SLOTS: usize = 31;

/// Solver scratch state owned by the engine across ticks: versioned
/// union-find parent array over node ids, one [`Potential`] per class (stored
/// at the class root), per-node cut bits (bus failures, invariant 6), gate
/// bits, relay timers, modeled breakers, and the per-tick consumption tables.
///
/// Reused without allocation every tick: [`GraphState::reset`] only refills
/// the per-tick fields. Contact-position state (gate bits, relay timers,
/// breaker latches) is **not** cleared by `reset` — it persists across ticks
/// exactly like the legacy `Contactor`/device positions, whose producers
/// rewrite them each tick (breaker gates are refreshed from breaker state at
/// the start of every [`evaluate`]).
#[derive(Debug)]
pub struct GraphState {
    /// Union-find parent array; `parent[i] == i` marks a class root. Reset to
    /// identity every tick, path-compressed during the forward pass.
    parent: Vec<u32>,
    /// Class potential, valid at class roots (stale elsewhere by design; all
    /// reads go through the root). Cleared to `none()` every tick.
    class: Vec<Potential>,
    /// Per-node bus-failure cut (invariant 6): blocks every `Union` incident
    /// to the node while the node itself keeps existing and stays readable.
    cut: Vec<bool>,
    /// Per-node conductivity hook for future element-level cuts; like `cut`,
    /// blocks incident unions. Full conductivity is restored by every
    /// [`GraphState::reset`], so element cuts are per-tick inputs like
    /// [`GraphState::set_node_cut`].
    conductive: Vec<bool>,
    /// Gate bits (contactor/breaker closed bits), width `plan.gate_count`.
    /// `Cell` so a [`CircuitView`] (shared reads) and a [`GateWriter`] can
    /// coexist during a controller step; initialized to `false` when the
    /// state is built, persistent afterwards.
    gates: Vec<Cell<bool>>,
    /// Relay timers, indexed by [`RelaySlot`]. Initial position open; use
    /// [`GraphState::relay_mut`] + [`RelayState::set_closed`] for the cold &
    /// dark pre-bias (plan §3.3.9).
    relays: Vec<RelayState>,
    /// Modeled circuit breakers, indexed by [`BreakerSlot`]. Modelled
    /// breakers start closed (installed, not tripped).
    breakers: Vec<CircuitBreaker>,
    /// Consumption attributed to each origin bit (legacy
    /// `PotentialCollection::consumption_per_origin`), equal-split across the
    /// class origin set by [`GraphState::record_consumption`]. Reset every
    /// tick; read by the report phase and by converter mirrors.
    origin_consumption: [Power; ORIGIN_ACCUMULATOR_SLOTS],
    /// Total power consumed from each class this tick, recorded at the class
    /// root (like [`Self::class`]); the `SampleBreaker` step divides the
    /// branch class total by the branch class raw for breaker currents.
    /// Reset every tick.
    class_consumption: Vec<Power>,
}

impl GraphState {
    /// Builds the scratch state for `plan` plus the static relay/breaker
    /// tables (timers open, breakers closed with their rated currents and
    /// reset modes, gates open). `tables` must match the plan's slot spaces
    /// (relays by [`RelaySlot`], breakers by [`BreakerSlot`]).
    pub fn new(plan: &CompiledPlan, tables: &RuntimeTables) -> Self {
        let mut state = Self {
            parent: vec![0; plan.node_count],
            class: vec![Potential::none(); plan.node_count],
            cut: vec![false; plan.node_count],
            conductive: vec![true; plan.node_count],
            gates: (0..plan.gate_count).map(|_| Cell::new(false)).collect(),
            relays: tables
                .relays
                .iter()
                .map(|init| RelayState::new(init.timing))
                .collect(),
            breakers: tables
                .breakers
                .iter()
                .map(|init| CircuitBreaker::new(init.rating, init.mode))
                .collect(),
            origin_consumption: [Power::new::<watt>(0.); ORIGIN_ACCUMULATOR_SLOTS],
            class_consumption: vec![Power::new::<watt>(0.); plan.node_count],
        };
        state.reset();
        state
    }

    /// Returns the per-tick solve scratch to its empty state **without
    /// reallocating**: parent array to identity, class potentials to
    /// `none()`, cut bits cleared (the per-tick node cuts are re-applied by
    /// [`evaluate`]), conductivity back to `true`, both consumption tables
    /// zeroed. Gate bits, relay timers and breaker latches persist.
    pub fn reset(&mut self) {
        for (index, parent) in self.parent.iter_mut().enumerate() {
            *parent = index as u32;
        }
        self.class.fill(Potential::none());
        self.cut.fill(false);
        self.conductive.fill(true);
        self.origin_consumption.fill(Power::new::<watt>(0.));
        self.class_consumption.fill(Power::new::<watt>(0.));
    }

    /// Class root of `node` without path compression (shared reads — used by
    /// [`CircuitView`]).
    fn find(&self, node: usize) -> usize {
        let mut root = node;
        while self.parent[root] != root as u32 {
            root = self.parent[root] as usize;
        }
        root
    }

    /// Class root of `node` with path compression (executor writes).
    fn find_mut(&mut self, node: usize) -> usize {
        let mut root = node;
        while self.parent[root] != root as u32 {
            root = self.parent[root] as usize;
        }
        let mut current = node;
        while self.parent[current] != root as u32 {
            let next = self.parent[current] as usize;
            self.parent[current] = root as u32;
            current = next;
        }
        root
    }

    /// The class potential of `node` (copy), resolving to the class root.
    /// Unpowered classes read as [`Potential::none()`].
    #[inline]
    pub fn potential_of(&self, node: NodeId) -> Potential {
        let root = self.find(node.0 as usize);
        self.class[root]
    }

    /// Merges `supplied` into the class at `node` with the legacy
    /// `PotentialCollection::supplied_by` direction: `existing.merge(other)`.
    fn merge_into_class(&mut self, node: NodeId, supplied: Potential) {
        let root = self.find_mut(node.0 as usize);
        self.class[root] = self.class[root].merge(supplied);
    }

    /// Unions the classes of `left` and `right`, merging
    /// `class(left).merge(class(right))` — the legacy
    /// `PotentialCollection::flow` direction (right merges into left, left is
    /// the callee).
    ///
    /// Root choice is deterministic: the **root of `left`** becomes the new
    /// class root (mirroring legacy `flow`, where the left potential object
    /// absorbs the right one), storing the merged value there. No balancing —
    /// graphs are small and `find_mut` compresses, keeping later finds flat.
    fn union_classes(&mut self, left: NodeId, right: NodeId) {
        let left_root = self.find_mut(left.0 as usize);
        let right_root = self.find_mut(right.0 as usize);
        if left_root == right_root {
            // Already one class; merging a class with itself is a no-op
            // (origins union, min raw — both unchanged).
            return;
        }
        let merged = self.class[left_root].merge(self.class[right_root]);
        self.parent[right_root] = left_root as u32;
        self.class[left_root] = merged;
    }

    /// Whether an edge may conduct right now: both endpoint nodes uncut and
    /// conductive (invariant 6). Gate state is checked by the caller.
    fn nodes_conduct(&self, left: NodeId, right: NodeId) -> bool {
        let left = left.0 as usize;
        let right = right.0 as usize;
        !self.cut[left] && !self.cut[right] && self.conductive[left] && self.conductive[right]
    }

    /// The bus-failure cut bit of `node` (invariant 6).
    #[inline]
    pub fn node_is_cut(&self, node: NodeId) -> bool {
        self.cut[node.0 as usize]
    }

    /// Sets a node's bus-failure cut. [`evaluate`] applies the per-tick cuts
    /// from [`PowerTick::node_cuts`]; exposed for tests and engine setup.
    #[inline]
    pub fn set_node_cut(&mut self, node: NodeId, cut: bool) {
        self.cut[node.0 as usize] = cut;
    }

    /// Future element-level cut hook: a non-conductive node blocks every
    /// incident union just like a bus-failure cut, while remaining a normal
    /// union-find member. [`GraphState::reset`] restores full conductivity,
    /// so element cuts (once used) are per-tick inputs like node cuts.
    #[inline]
    pub fn set_node_conductive(&mut self, node: NodeId, conductive: bool) {
        self.conductive[node.0 as usize] = conductive;
    }

    /// Reads a gate (contactor/breaker closed) bit.
    #[inline]
    pub fn gate_is_closed(&self, gate: GateSlot) -> bool {
        self.gates[gate.0 as usize].get()
    }

    /// Writes a gate bit directly (external-gate producers before the next
    /// [`evaluate`]; coils/controllers write through [`GateWriter`] during it).
    #[inline]
    pub fn set_gate(&mut self, gate: GateSlot, closed: bool) {
        self.gates[gate.0 as usize].set(closed);
    }

    /// The relay timer at `slot` (contact position, delay state).
    #[inline]
    pub fn relay(&self, slot: RelaySlot) -> &RelayState {
        &self.relays[slot.0 as usize]
    }

    /// Mutable access to a relay timer — for the cold & dark pre-bias
    /// (`set_closed`, plan §3.3.9) and tests.
    #[inline]
    pub fn relay_mut(&mut self, slot: RelaySlot) -> &mut RelayState {
        &mut self.relays[slot.0 as usize]
    }

    /// The modeled breaker at `slot`.
    #[inline]
    pub fn breaker(&self, slot: BreakerSlot) -> &CircuitBreaker {
        &self.breakers[slot.0 as usize]
    }

    /// Whether the breaker latch is open (thermal, magnetic or manual pull).
    #[inline]
    pub fn breaker_is_tripped(&self, slot: BreakerSlot) -> bool {
        self.breakers[slot.0 as usize].is_tripped()
    }

    /// Total power consumed from the class of `node` during the current tick
    /// (branch-current sampling basis for `SampleBreaker` steps).
    #[inline]
    pub fn consumption_of_class(&self, node: NodeId) -> Power {
        let root = self.find(node.0 as usize);
        self.class_consumption[root]
    }

    /// Consumption attributed to `origin` this tick (legacy
    /// `PowerConsumptionReport::total_consumption_of`); `0` when none. The
    /// report phase (facade) reads this after [`evaluate`].
    #[inline]
    pub fn total_consumption_of(&self, origin: PotentialOrigin) -> Power {
        self.origin_consumption[origin_index(origin)]
    }

    /// Consumption attributed to `origin` this tick — the per-origin
    /// accumulator read, same value as [`GraphState::total_consumption_of`].
    #[inline]
    pub fn origin_consumption(&self, origin: PotentialOrigin) -> Power {
        self.total_consumption_of(origin)
    }

    /// Records `power` consumed at `node`: adds the class total (at the class
    /// root, for breaker branch sampling) and splits it equally over the
    /// class origin set into the per-origin accumulators — the legacy
    /// `PotentialCollection::consume_from`. The per-origin split is silently
    /// ignored when the class has no origins (unpowered; legacy: no entry in
    /// the potential collection).
    fn record_consumption(&mut self, node: NodeId, power: Power) {
        let root = self.find_mut(node.0 as usize);
        self.class_consumption[root] += power;
        let origins = self.class[root].origin_set();
        if origins.is_empty() {
            return;
        }
        let share = power / origins.len() as f64;
        for origin in origins.iter() {
            self.origin_consumption[origin_index(origin)] += share;
        }
    }

    /// A read-only [`CircuitView`] over the current state. The executor
    /// creates one at every step position (coils, controllers); the facade can
    /// use it for end-of-tick queries.
    #[inline]
    pub fn view(&self) -> CircuitView<'_> {
        CircuitView { graph: self }
    }
}

/// Maps an origin to its accumulator slot — the bit index of the
/// [`OriginBitSet`] encoding (see `power/potential.rs`).
fn origin_index(origin: PotentialOrigin) -> usize {
    let index = OriginBitSet::single(origin).bits().trailing_zeros() as usize;
    debug_assert!(
        index < ORIGIN_ACCUMULATOR_SLOTS,
        "origin {origin} outside the accumulator width"
    );
    index
}

/// Read-only view of the graph at a **program position**, handed to relay coil
/// predicates and controller updates. Queries reflect the state produced by
/// the steps before the current one — never a snapshot of the finished solve
/// (invariant 1).
#[derive(Debug)]
pub struct CircuitView<'a> {
    graph: &'a GraphState,
}

impl<'a> CircuitView<'a> {
    /// The class potential of `node` at this program position (copy).
    #[inline]
    pub fn potential_of(&self, node: NodeId) -> Potential {
        self.graph.potential_of(node)
    }

    /// Whether `node`'s class has any origin at this position (predicate
    /// semantics — origin-set non-empty, *not* the exported `raw > 0`
    /// `BUS_IS_POWERED`, invariant 5).
    #[inline]
    pub fn is_powered(&self, node: NodeId) -> bool {
        self.graph.potential_of(node).is_powered()
    }

    /// The class raw voltage of `node` (BCL reads the DC BAT bus raw mid-tick;
    /// raw may lag one tick for STATINV/EMG-fed classes, invariant 5).
    #[inline]
    pub fn raw_of(&self, node: NodeId) -> ElectricPotential {
        self.graph.potential_of(node).raw()
    }

    /// The class origin set of `node` (galley/shed rules read origin sets of
    /// this tick's classes, invariant 1).
    #[inline]
    pub fn origin_set(&self, node: NodeId) -> OriginBitSet {
        self.graph.potential_of(node).origin_set()
    }

    /// A gate (contactor/breaker closed) bit as of this position.
    #[inline]
    pub fn gate_is_closed(&self, gate: GateSlot) -> bool {
        self.graph.gate_is_closed(gate)
    }

    /// A modeled breaker's trip latch (plan §3.4).
    #[inline]
    pub fn breaker_is_tripped(&self, breaker: BreakerSlot) -> bool {
        self.graph.breaker_is_tripped(breaker)
    }

    /// The bus-failure cut bit of `node` (invariant 6).
    #[inline]
    pub fn node_is_cut(&self, node: NodeId) -> bool {
        self.graph.node_is_cut(node)
    }
}

/// Command sink controllers use to write contact/gate bits at their program
/// position. Writes are visible to every later step of the same tick (union
/// steps read the gate table live).
#[derive(Debug)]
pub struct GateWriter<'a> {
    gates: &'a [Cell<bool>],
}

impl<'a> GateWriter<'a> {
    fn new(gates: &'a [Cell<bool>]) -> Self {
        Self { gates }
    }

    /// Commands the gate `slot` closed/open.
    pub fn set(&mut self, slot: GateSlot, closed: bool) {
        self.gates[slot.0 as usize].set(closed);
    }

    /// Reads the current value of a gate bit (as of this program position).
    pub fn is_closed(&self, slot: GateSlot) -> bool {
        self.gates[slot.0 as usize].get()
    }
}

/// A state machine declared with its contact outputs in the circuit description
/// (BCL, source priority, emergency config, shed, galley; A380: BCRU, RAT/TEFO,
/// 4× EXT selection).
///
/// Controllers own their timers and latches, are positioned by the scheduler,
/// read graph state through the [`CircuitView`] at their program position, and
/// write contacts through the [`GateWriter`]. `inputs` is the aircraft's
/// per-tick input bundle (downcast from `dyn Any`); controllers declare the
/// nodes/gates they read and write so the compiler can build control edges.
pub trait Controller {
    /// Called at the controller's program position each tick.
    fn update(
        &mut self,
        view: &CircuitView,
        inputs: &dyn Any,
        gates: &mut GateWriter,
        context: &UpdateContext,
    );
}

/// Maps the spec timing to the runtime timer type (contract: "M2/M3 maps
/// spec → runtime timing at compile time").
impl From<spec::RelayTiming> for relay::RelayTiming {
    fn from(timing: spec::RelayTiming) -> Self {
        match timing {
            spec::RelayTiming::Instant => relay::RelayTiming::Instant,
            spec::RelayTiming::OnDelay(delay) => relay::RelayTiming::OnDelay { delay },
            spec::RelayTiming::OffDelay(delay) => relay::RelayTiming::OffDelay { delay },
        }
    }
}

/// Maps the spec reset semantics to the breaker model's mode.
impl From<spec::BreakerMode> for breaker::BreakerResetMode {
    fn from(mode: spec::BreakerMode) -> Self {
        match mode {
            spec::BreakerMode::Automatic => breaker::BreakerResetMode::Automatic,
            spec::BreakerMode::Manual => breaker::BreakerResetMode::Manual,
        }
    }
}

// ---------------------------------------------------------------------------
// Per-tick borrow bundle (plan §3.5, W1)
// ---------------------------------------------------------------------------

/// Polls a power source component. The components are aircraft-owned; the
/// table is handed over per [`evaluate`] call.
pub trait SourceTable {
    /// Polls the source; returns its output potential computed at the end of
    /// the **last** tick (deliberate one-tick lag — legacy sources are
    /// `supplied_by` with their end-of-previous-tick `output_potential()`,
    /// plan §3.3.2). [`Potential::none()`] when the source is off.
    fn poll(&mut self, slot: SourceSlot) -> Potential;
}

/// Directed transforms and their input-side mirrors. The devices are
/// aircraft-owned; the table is handed over per [`evaluate`] call.
pub trait ConverterTable {
    /// Directed transform at the step's program position; reads whatever
    /// input potential it is handed — the executor passes the class potential
    /// **at that position** (invariant 3), even when unpowered; the device
    /// decides (e.g. the STATINV ≥ 16 V rule lives in the device, not the
    /// executor). The returned potential carries the converter's own origin
    /// (e.g. `TransformerRectifier(n)`, `StaticInverter`); return
    /// [`Potential::none()`] for "no output".
    fn transform(&mut self, slot: ConverterSlot, input: Potential) -> Potential;

    /// Device failure: suppresses **only** the transform step; the
    /// converter's input/output nodes stay ordinary union-find members so
    /// backfeed keeps them alive (invariant 6).
    fn has_failed(&self, slot: ConverterSlot) -> bool;

    /// Sub-phase (b) input-side draw for the load this converter served:
    /// `served` is the power attributed to the converter's own origin this
    /// tick (what its output supplied, including earlier mirrors'
    /// increments); the returned power is consumed from the converter input
    /// class origins. Mirrors the legacy
    /// `TransformerRectifier::consume_power_in_converters` mechanism (served
    /// DC power → input AC power including internal losses); `served` is
    /// never negative and may be zero (return zero then).
    fn mirror_draw(&mut self, slot: ConverterSlot, served: Power) -> Power;
}

/// The supply seen by a consumer during consumption sub-phase (a): the class
/// potential at the consumer's node after the forward pass (origin set
/// frozen). Lets battery-like devices read the input raw volts
/// mid-consumption, which legacy does via `consumption.input_of(self).raw()`
/// in `battery.rs` (invariant 7).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConsumerSupply {
    /// Class potential at the consumer node (origins frozen since the
    /// forward pass completed).
    pub potential: Potential,
}

impl ConsumerSupply {
    /// Wraps a class potential.
    #[inline]
    pub fn new(potential: Potential) -> Self {
        Self { potential }
    }

    /// The class raw voltage at the consumer (battery charge calculations
    /// integrate against this).
    #[inline]
    pub fn raw(&self) -> ElectricPotential {
        self.potential.raw()
    }

    /// Whether the class has any origin (predicate semantics).
    #[inline]
    pub fn is_powered(&self) -> bool {
        self.potential.is_powered()
    }

    /// The class origin set.
    #[inline]
    pub fn origin_set(&self) -> OriginBitSet {
        self.potential.origin_set()
    }
}

/// Asks consumer components for their demand. Handed over per [`evaluate`]
/// call during consumption sub-phase (a).
pub trait DemandTable {
    /// Consumer demand in watts for this tick (0 when unpowered/off).
    /// Battery charging is an ordinary consumer here (invariant 7).
    /// `supply` carries the class potential at the consumer node so devices
    /// can integrate against the input raw volts mid-consumption
    /// ([`ConsumerSupply`]).
    fn demand(
        &mut self,
        slot: ConsumerSlot,
        supply: ConsumerSupply,
        context: &UpdateContext,
    ) -> Power;
}

/// Per-slot pull/reset input levels for the modeled circuit breakers
/// (plan §3.4.3: CB clicks arrive as WASM input events; the aircraft edge
/// layer turns them into one-tick levels here).
///
/// Index space is [`BreakerSlot`]. Shorter slices (including empty, see
/// [`BreakerCommands::none`]) read as "no command".
#[derive(Debug, Clone, Copy, Default)]
pub struct BreakerCommands<'a> {
    pulls: &'a [bool],
    resets: &'a [bool],
}

impl<'a> BreakerCommands<'a> {
    /// Borrows per-slot pull and reset levels (both indexed by
    /// [`BreakerSlot`]).
    pub const fn new(pulls: &'a [bool], resets: &'a [bool]) -> Self {
        Self { pulls, resets }
    }

    /// No commands at all — for aircraft without modeled breakers.
    pub const fn none() -> Self {
        Self {
            pulls: &[],
            resets: &[],
        }
    }

    /// Pull level for breaker `index`: held-high keeps opening (idempotent);
    /// applied after [`CircuitBreaker::note_reset_command`] so a pull
    /// coinciding with a reset edge stays open.
    fn pull_at(&self, index: usize) -> bool {
        self.pulls.get(index).copied().unwrap_or(false)
    }

    /// Reset level for breaker `index`; the breaker model acts on the rising
    /// edge only ([`CircuitBreaker::note_reset_command`]).
    fn reset_at(&self, index: usize) -> bool {
        self.resets.get(index).copied().unwrap_or(false)
    }
}

/// Per-node bus-failure bits for one tick (invariant 6): a cut node blocks
/// every incident union step while remaining an ordinary, readable
/// union-find member.
///
/// Index space is [`NodeId`]; a shorter slice (including empty, see
/// [`NodeCutBits::none`]) means "no node cut".
#[derive(Debug, Clone, Copy, Default)]
pub struct NodeCutBits<'a> {
    bits: &'a [bool],
}

impl<'a> NodeCutBits<'a> {
    /// Borrows the per-node failure bits (indexed by [`NodeId`], e.g. a
    /// `BusFailureTable` the failure visitor fills).
    pub const fn new(bits: &'a [bool]) -> Self {
        Self { bits }
    }

    /// No node cuts this tick.
    pub const fn none() -> Self {
        Self { bits: &[] }
    }

    /// Whether `node` is cut this tick.
    #[inline]
    pub fn is_cut(&self, node: NodeId) -> bool {
        self.bits.get(node.0 as usize).copied().unwrap_or(false)
    }
}

/// The per-tick borrow bundle (plan §3.5, W1), built fresh per [`evaluate`]
/// call from disjoint aircraft fields; the [`GraphState`] keeps no references.
pub struct PowerTick<'a> {
    /// Power sources (gens/batteries/etc., aircraft-owned), polled with their
    /// deliberate one-tick lag (plan §3.3.2).
    pub sources: &'a mut dyn SourceTable,
    /// Directed converters (TRs, static inverters, BCRU, …).
    pub converters: &'a mut dyn ConverterTable,
    /// Consumers, including battery charging as an ordinary consumer
    /// (invariant 7).
    pub consumers: &'a mut dyn DemandTable,
    /// Aircraft input bundle for coil predicates and controllers (downcast
    /// from `dyn Any`, spec `CoilPredicate` contract).
    pub inputs: &'a dyn Any,
    /// Per-slot pull/reset edges for the modeled circuit breakers.
    pub commands: BreakerCommands<'a>,
    /// Bus-failure node cuts (invariant 6), applied at the start of every
    /// tick after [`GraphState::reset`].
    pub node_cuts: NodeCutBits<'a>,
}

// ---------------------------------------------------------------------------
// Static slot linkage (the plan is inert; this resolves slots to nodes,
// coil predicates, branch nodes and mirror origins)
// ---------------------------------------------------------------------------

/// Static runtime data for one relay: timer mode, the gates its coil step
/// writes, and the coil predicate borrowed from the spec (relay predicates
/// are `Box<dyn Fn>` owned by the [`CircuitSpec`] — no take API exists yet,
/// so the tables borrow them and the spec must outlive the
/// [`RuntimeTables`]).
pub struct RelayInit<'a> {
    /// Timer mode advanced at the coil step (mapped from the spec's timing).
    pub timing: relay::RelayTiming,
    /// Gates written whenever the coil step runs.
    pub writes: Vec<GateSlot>,
    /// Coil predicate, evaluated at the coil's program position. `None` is a
    /// validation error upstream; the executor treats it as de-energized.
    pub coil: Option<&'a CoilPredicate>,
}

impl fmt::Debug for RelayInit<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RelayInit")
            .field("timing", &self.timing)
            .field("writes", &self.writes)
            .field("coil", &self.coil.as_ref().map(|_| "<coil predicate>"))
            .finish()
    }
}

/// Static runtime data for one converter: the nodes its transform step reads
/// and writes and the origin whose accumulator its mirror reads.
#[derive(Debug, Clone, Copy)]
pub struct ConverterInit {
    /// Node whose class the transform reads at its program position (the
    /// spec `from` endpoint; the mirror draw consumes from this class too).
    pub input: NodeId,
    /// Node whose class the transform writes (the spec `to` endpoint).
    pub output: NodeId,
    /// The origin the converter contributes downstream
    /// (`TransformerRectifier(n)`, `StaticInverter`, …). Its
    /// [`GraphState::origin_consumption`] is the `served` power the mirror
    /// step reads. Not stored in the spec (converters have no origin field
    /// there), so it is passed to [`RuntimeTables::from_spec`] separately.
    pub origin: PotentialOrigin,
}

/// Static runtime data for one modeled circuit breaker: construction
/// parameters plus the branch/gate wiring the `SampleBreaker` step needs.
#[derive(Debug, Clone, Copy)]
pub struct BreakerRuntimeInit {
    /// Trip rating; a missing spec rating resolves to 0 A (any positive
    /// current then trips — spec validation should have rejected the spec).
    pub rating: ElectricCurrent,
    /// Reclose semantics.
    pub mode: breaker::BreakerResetMode,
    /// The gate bit refreshed from this breaker's closed state every tick
    /// (trip opens the edge on the next program pass).
    pub gate: GateSlot,
    /// The branch node whose class consumption this breaker measures.
    pub branch_node: NodeId,
}

/// Static per-slot linkage the inert plan deliberately omits: relay coils,
/// converter port nodes and origins, breaker branch nodes. Indexed by
/// [`RelaySlot`], [`ConverterSlot`] and [`BreakerSlot`] respectively, so it
/// must be built from the same [`CircuitSpec`] the plan was compiled from.
#[derive(Debug)]
pub struct RuntimeTables<'a> {
    /// Relay timers/writes/coils, indexed by [`RelaySlot`].
    pub relays: Vec<RelayInit<'a>>,
    /// Converter node/origin linkage, indexed by [`ConverterSlot`].
    pub converters: Vec<ConverterInit>,
    /// Breaker parameters/wiring, indexed by [`BreakerSlot`].
    pub breakers: Vec<BreakerRuntimeInit>,
}

impl<'a> RuntimeTables<'a> {
    /// Wraps pre-built tables (all indexed by their dense slot).
    pub fn new(
        relays: Vec<RelayInit<'a>>,
        converters: Vec<ConverterInit>,
        breakers: Vec<BreakerRuntimeInit>,
    ) -> Self {
        Self {
            relays,
            converters,
            breakers,
        }
    }

    /// Builds the linkage from a [`CircuitSpec`]:
    ///
    /// * relays map their declared timing (spec → runtime) and borrow their
    ///   coil predicates — **the spec must outlive the returned tables**
    ///   (relay predicates have no take API),
    /// * converters resolve their transform steps to the `from`/`to` endpoint
    ///   nodes (falling back to the converter's own port nodes when not
    ///   declared — a spec validation error upstream),
    /// * `converter_origins` supplies each converter's [`PotentialOrigin`]
    ///   (indexed by [`ConverterSlot`]); the spec does not store origins for
    ///   converters, only for sources.
    pub fn from_spec(spec: &'a CircuitSpec, converter_origins: &[PotentialOrigin]) -> Self {
        let relays = spec
            .relays()
            .iter()
            .map(|decl| RelayInit {
                timing: relay::RelayTiming::from(decl.timing),
                writes: decl.writes.clone(),
                coil: decl.coil(),
            })
            .collect();
        let converters = spec
            .converters()
            .iter()
            .map(|decl| {
                debug_assert!(
                    decl.from.is_some() && decl.to.is_some(),
                    "converter {} must declare from/to (spec validation should have caught it)",
                    decl.name
                );
                let origin = converter_origins[decl.slot.0 as usize];
                ConverterInit {
                    input: decl.from.map_or(decl.input, |from| from.node_id()),
                    output: decl.to.map_or(decl.output, |to| to.node_id()),
                    origin,
                }
            })
            .collect();
        let breakers = spec
            .breakers()
            .iter()
            .map(|decl| {
                debug_assert!(
                    decl.rating.is_some(),
                    "breaker {} must have a rating (spec validation should have caught it)",
                    decl.name
                );
                BreakerRuntimeInit {
                    rating: decl.rating.unwrap_or(ElectricCurrent::new::<ampere>(0.)),
                    mode: breaker::BreakerResetMode::from(decl.mode),
                    gate: decl.gate,
                    branch_node: decl.branch_node,
                }
            })
            .collect();
        Self {
            relays,
            converters,
            breakers,
        }
    }
}

// ---------------------------------------------------------------------------
// The executor
// ---------------------------------------------------------------------------

/// Executes one tick of `plan`: resets `state`, applies the per-tick inputs,
/// replays the forward program, samples breakers, runs the converter
/// mirrors, and leaves the per-origin accumulators ready for the report
/// phase (see the module docs for the full semantics and the fact citations).
///
/// `state` and `tables` must be built for this plan (matching node/gate/slot
/// widths); `controllers` is indexed by controller slot (the spec hands them
/// over via `take_controllers`). Zero allocation at steady state.
pub fn evaluate(
    plan: &CompiledPlan,
    state: &mut GraphState,
    tables: &RuntimeTables,
    controllers: &mut [Box<dyn Controller>],
    tick: &mut PowerTick<'_>,
    context: &UpdateContext,
) {
    debug_assert_eq!(
        state.parent.len(),
        plan.node_count,
        "GraphState built for a different plan"
    );

    // (a) Setup: per-tick tables, node cuts, breaker commands + gate refresh.
    state.reset();
    let node_count = plan.node_count;
    for (index, cut) in tick.node_cuts.bits.iter().copied().enumerate() {
        if cut && index < node_count {
            state.cut[index] = true;
        }
    }
    for (index, breaker) in state.breakers.iter_mut().enumerate() {
        // Pull opens now; the reset latch acts on its rising edge only.
        // A pull coinciding with a reset edge leaves the breaker open.
        breaker.note_reset_command(tick.commands.reset_at(index));
        if tick.commands.pull_at(index) {
            breaker.pull_manually();
        }
        let gate = tables.breakers[index].gate.0 as usize;
        state.gates[gate].set(breaker.is_closed());
    }

    // (b) Forward program: strictly in order; every step sees the state the
    // steps before it produced (invariant 1 — predicates read partial
    // same-tick state at their program position).
    for &step in &plan.program {
        match step {
            Step::Inject { source, node } => {
                // Legacy `supplied_by`: existing.merge(supplied). The polled
                // potential is deliberately stale by one tick (plan §3.3.2).
                let supplied = tick.sources.poll(source);
                state.merge_into_class(node, supplied);
            }
            Step::Union { left, right, gate } => {
                let gate_closed = match gate {
                    GateRef::Always => true,
                    GateRef::Gate(slot) => state.gate_is_closed(slot),
                };
                // Bus failure is a node cut blocking all incident flows
                // (invariant 6); open contacts block the edge too.
                if gate_closed && state.nodes_conduct(left, right) {
                    state.union_classes(left, right);
                }
            }
            Step::Transform { converter } => {
                // Failure suppresses only the transform; both port nodes stay
                // ordinary union-find members (invariant 6).
                if tick.converters.has_failed(converter) {
                    continue;
                }
                let init = &tables.converters[converter.0 as usize];
                // The input class is read *at this program position* — even
                // if unpowered; the device decides (invariant 3).
                let input = state.potential_of(init.input);
                let output = tick.converters.transform(converter, input);
                // Same direction rule as Inject: the existing class (receiver)
                // merges the produced potential — legacy `transform_in` fed
                // into `supplied_by`.
                state.merge_into_class(init.output, output);
            }
            Step::Coil { relay } => {
                let init = &tables.relays[relay.0 as usize];
                let energized = match init.coil {
                    Some(coil) => {
                        let view = state.view();
                        coil(&view, tick.inputs)
                    }
                    None => {
                        debug_assert!(
                            false,
                            "relay slot {relay:?} has no coil predicate (spec validation)"
                        );
                        false
                    }
                };
                let closed = state.relay_mut(relay).update(energized, context.delta());
                for &gate in &init.writes {
                    state.set_gate(gate, closed);
                }
            }
            Step::Controller { controller } => {
                let index = controller.0 as usize;
                debug_assert!(
                    index < controllers.len(),
                    "controller slot {controller:?} out of range"
                );
                if let Some(controller) = controllers.get_mut(index) {
                    // View (shared reads of graph state) and gate writer
                    // coexist: the gate table's `Cell` bits make the writes
                    // interior-mutable, so no `RefCell` is needed (and later
                    // steps of this tick see them immediately).
                    let view = state.view();
                    let mut writer = GateWriter::new(&state.gates);
                    controller.update(&view, tick.inputs, &mut writer, context);
                }
            }
        }
    }

    // (c) Debug-build end-of-program invariant pass (port of the legacy
    // `debug_assert_invariants`), on the finished forward state before breaker
    // sampling can change modeled bits.
    #[cfg(debug_assertions)]
    check_invariants(plan, state);

    // (d) Consumption sub-phase (a): consumers (incl. battery charging,
    // invariant 7) in compiled order, then breaker branch samples (emitted
    // after all consumers wired behind them).
    for &step in &plan.consumption {
        match step {
            ConsumptionStep::Consumer { consumer, node } => {
                let supply = ConsumerSupply::new(state.potential_of(node));
                let demand = tick.consumers.demand(consumer, supply, context);
                state.record_consumption(node, demand);
            }
            ConsumptionStep::SampleBreaker { breaker } => {
                let init = &tables.breakers[breaker.0 as usize];
                // Branch current = this tick's power consumed from the branch
                // class / branch class raw volts; raw ≤ 0 carries no current.
                let consumed = state.consumption_of_class(init.branch_node);
                let raw = state.potential_of(init.branch_node).raw();
                let current = if raw.get::<volt>() > 0.0 {
                    consumed / raw
                } else {
                    ElectricCurrent::new::<ampere>(0.)
                };
                let index = breaker.0 as usize;
                state.breakers[index].update(current, context.delta());
                // A trip (or automatic reclose) takes effect on the *next*
                // program pass (plan §3.4.1).
                state.set_gate(init.gate, state.breakers[index].is_closed());
            }
        }
    }

    // (e) Converter mirrors, sub-phase (b), in compiled order (TR1, TR2,
    // TR-ESS, STATINV — load-bearing, invariant 4). Sequential against the
    // live accumulators: each mirror reads its origin's served power
    // including earlier mirrors' increments, then adds its input-side draw
    // to the input class origins (equal split, legacy
    // `consume_power_in_converters`).
    for &converter in &plan.converter_mirrors {
        let init = &tables.converters[converter.0 as usize];
        let served = state.origin_consumption(init.origin);
        let draw = tick.converters.mirror_draw(converter, served);
        state.record_consumption(init.input, draw);
    }
}

/// Debug-build pass over the plan's end-of-program invariants (plan §3.2.6,
/// port of the legacy `debug_assert_invariants`: 15XE2 ⊻ 15XE1, 2XB
/// consistency, ESS-feed exclusivity).
#[cfg(debug_assertions)]
fn check_invariants(plan: &CompiledPlan, state: &GraphState) {
    for check in &plan.invariants {
        match check.kind {
            InvariantKind::NeverBothClosed => {
                debug_assert!(
                    !(state.gate_is_closed(check.first) && state.gate_is_closed(check.second)),
                    "invariant {:?} violated: gates {:?} and {:?} are both closed",
                    check.name,
                    check.first,
                    check.second
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use uom::si::{
        acceleration::meter_per_second_squared, angle::radian, length::meter, pressure::pascal,
        thermodynamic_temperature::kelvin, velocity::knot,
    };

    use crate::electrical::ElectricalIdentifierProvider;
    use crate::power::ControllerSlot;
    use crate::shared::MachNumber;
    use crate::simulation::test::TestVariableRegistry;
    use crate::simulation::InitContext;

    use crate::power::plan::{ExportTable, InvariantCheck};

    use super::*;

    const TICK: Duration = Duration::from_millis(100);

    const BAT_1: PotentialOrigin = PotentialOrigin::Battery(1);
    const BAT_2: PotentialOrigin = PotentialOrigin::Battery(2);
    const GEN_1: PotentialOrigin = PotentialOrigin::EngineGenerator(1);
    const GEN_2: PotentialOrigin = PotentialOrigin::EngineGenerator(2);
    const TR_1: PotentialOrigin = PotentialOrigin::TransformerRectifier(1);
    const TR_2: PotentialOrigin = PotentialOrigin::TransformerRectifier(2);
    const STAT_INV: PotentialOrigin = PotentialOrigin::StaticInverter;

    fn volts(value: f64) -> ElectricPotential {
        ElectricPotential::new::<volt>(value)
    }

    fn potential_at(origin: PotentialOrigin, value: f64) -> Potential {
        Potential::new(origin, volts(value))
    }

    fn watts(value: f64) -> Power {
        Power::new::<watt>(value)
    }

    fn amps(value: f64) -> ElectricCurrent {
        ElectricCurrent::new::<ampere>(value)
    }

    fn node(id: u32) -> NodeId {
        NodeId(id)
    }

    // Narrow allow: UpdateContext::new is deprecated in favour of building
    // contexts through a SimulationTestBed, but spinning up a test bed per
    // executor unit test (with a stub aircraft) is unnecessary weight here —
    // the executor only reads `delta()`.
    #[allow(deprecated)]
    fn update_context(delta: Duration) -> UpdateContext {
        let mut provider = ElectricalIdentifierProvider::new();
        let mut registry: TestVariableRegistry = Default::default();
        let mut init_context = InitContext::new(Default::default(), &mut provider, &mut registry);

        UpdateContext::new(
            &mut init_context,
            delta,
            0.,
            Velocity::new::<knot>(0.),
            Velocity::new::<knot>(0.),
            Velocity::new::<knot>(0.),
            Length::new::<meter>(0.),
            Pressure::new::<pascal>(101_325.),
            ThermodynamicTemperature::new::<kelvin>(288.15),
            true,
            Acceleration::new::<meter_per_second_squared>(0.),
            Acceleration::new::<meter_per_second_squared>(0.),
            Acceleration::new::<meter_per_second_squared>(0.),
            Angle::new::<radian>(0.),
            Angle::new::<radian>(0.),
            MachNumber(0.),
            Angle::new::<radian>(0.),
        )
    }

    // -----------------------------------------------------------------------
    // Fixtures
    // -----------------------------------------------------------------------

    struct NoInputs;
    static NO_INPUTS: NoInputs = NoInputs;

    /// Source table returning fixed potentials per slot.
    struct FixedSources {
        outputs: Vec<Potential>,
    }

    impl FixedSources {
        fn new(outputs: Vec<Potential>) -> Self {
            Self { outputs }
        }
    }

    impl SourceTable for FixedSources {
        fn poll(&mut self, slot: SourceSlot) -> Potential {
            self.outputs[slot.0 as usize]
        }
    }

    /// Deterministic converter: outputs its own origin at a fixed voltage (or
    /// echoes the input raw when `echo`), and mirrors `served * mirror_gain`.
    #[derive(Clone, Copy)]
    struct FakeConverter {
        origin: PotentialOrigin,
        failed: bool,
        echo: bool,
        output_volts: f64,
        mirror_gain: f64,
    }

    struct FakeConverters {
        devices: Vec<FakeConverter>,
    }

    impl ConverterTable for FakeConverters {
        fn transform(&mut self, slot: ConverterSlot, input: Potential) -> Potential {
            let device = &self.devices[slot.0 as usize];
            if device.failed || input.is_unpowered() {
                return Potential::none();
            }
            if device.echo {
                Potential::new(device.origin, input.raw())
            } else {
                Potential::new(device.origin, volts(device.output_volts))
            }
        }

        fn has_failed(&self, slot: ConverterSlot) -> bool {
            self.devices[slot.0 as usize].failed
        }

        fn mirror_draw(&mut self, slot: ConverterSlot, served: Power) -> Power {
            served * self.devices[slot.0 as usize].mirror_gain
        }
    }

    /// Demand table returning fixed demands, recording the supply it saw.
    struct FixedDemand {
        demands: Vec<Power>,
        seen_supplies: Vec<Option<Potential>>,
    }

    impl FixedDemand {
        fn new(demands: Vec<Power>) -> Self {
            let count = demands.len();
            Self {
                demands,
                seen_supplies: vec![None; count],
            }
        }
    }

    impl DemandTable for FixedDemand {
        fn demand(
            &mut self,
            slot: ConsumerSlot,
            supply: ConsumerSupply,
            _context: &UpdateContext,
        ) -> Power {
            self.seen_supplies[slot.0 as usize] = Some(supply.potential);
            self.demands[slot.0 as usize]
        }
    }

    /// Controller closing one gate while a node is powered.
    struct CloseGateWhenPowered {
        gate: GateSlot,
        node: NodeId,
    }

    impl Controller for CloseGateWhenPowered {
        fn update(
            &mut self,
            view: &CircuitView,
            _inputs: &dyn Any,
            gates: &mut GateWriter,
            _context: &UpdateContext,
        ) {
            let powered = view.is_powered(self.node);
            gates.set(self.gate, powered);
        }
    }

    fn empty_tables() -> RuntimeTables<'static> {
        RuntimeTables::new(vec![], vec![], vec![])
    }

    fn build_plan(
        nodes: usize,
        program: Vec<Step>,
        consumption: Vec<ConsumptionStep>,
        mirrors: Vec<ConverterSlot>,
        gate_count: usize,
    ) -> CompiledPlan {
        CompiledPlan {
            node_count: nodes,
            program,
            consumption,
            converter_mirrors: mirrors,
            gate_count,
            exports: ExportTable {
                buses: vec![],
                contactors: vec![],
                breakers: vec![],
            },
            invariants: vec![],
        }
    }

    /// Runs one tick with no inputs, commands or node cuts.
    fn run_tick<S: SourceTable, C: ConverterTable, D: DemandTable>(
        plan: &CompiledPlan,
        state: &mut GraphState,
        tables: &RuntimeTables,
        controllers: &mut [Box<dyn Controller>],
        sources: &mut S,
        converters: &mut C,
        consumers: &mut D,
        context: &UpdateContext,
    ) {
        run_tick_with(
            plan,
            state,
            tables,
            controllers,
            sources,
            converters,
            consumers,
            &[],
            &[],
            &[],
            context,
        );
    }

    fn run_tick_with<S: SourceTable, C: ConverterTable, D: DemandTable>(
        plan: &CompiledPlan,
        state: &mut GraphState,
        tables: &RuntimeTables,
        controllers: &mut [Box<dyn Controller>],
        sources: &mut S,
        converters: &mut C,
        consumers: &mut D,
        node_cuts: &[bool],
        pulls: &[bool],
        resets: &[bool],
        context: &UpdateContext,
    ) {
        let mut tick = PowerTick {
            sources,
            converters,
            consumers,
            inputs: &NO_INPUTS,
            commands: BreakerCommands::new(pulls, resets),
            node_cuts: NodeCutBits::new(node_cuts),
        };
        evaluate(plan, state, tables, controllers, &mut tick, context);
    }

    fn empty_demand() -> FixedDemand {
        FixedDemand::new(vec![])
    }

    fn no_converters() -> FakeConverters {
        FakeConverters { devices: vec![] }
    }

    // -----------------------------------------------------------------------
    // Inject + union chains, gating
    // -----------------------------------------------------------------------

    #[test]
    fn power_reaches_a_bus_through_closed_gates_and_stops_at_open_ones() {
        // gen → node0 → node1 (wire) → node2 (gate 0, never written → open).
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(1),
                    right: node(2),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![],
            vec![],
            1,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        assert!(state.potential_of(node(0)).is_powered());
        assert!(state.potential_of(node(1)).is_powered());
        assert!(
            state.potential_of(node(2)).is_unpowered(),
            "an open gate must block the union"
        );

        // Closing the gate (as a coil/controller would) conducts on the next
        // pass.
        state.set_gate(GateSlot(0), true);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.potential_of(node(2)).is_powered());
    }

    #[test]
    fn union_gates_move_only_when_a_coil_step_writes_them() {
        // gen → node0 → node1 through gate 0, driven by an instant relay
        // closing on node0 being powered. Without a `Coil` step in the
        // program the gate never moves, even though the relay slot exists.
        let coil = |view: &CircuitView, _inputs: &dyn Any| view.is_powered(node(0));
        let program = |coil_step: bool| {
            let mut program = vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ];
            if coil_step {
                program.insert(
                    1,
                    Step::Coil {
                        relay: RelaySlot(0),
                    },
                );
            }
            program
        };
        let relay_init = || RelayInit {
            timing: relay::RelayTiming::Instant,
            writes: vec![GateSlot(0)],
            coil: Some(&coil as &CoilPredicate),
        };
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        // Without the coil step: relay state exists but its gate never moves.
        let plan = build_plan(2, program(false), vec![], vec![], 1);
        let tables = RuntimeTables::new(vec![relay_init()], vec![], vec![]);
        let mut state = GraphState::new(&plan, &tables);
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(!state.gate_is_closed(GateSlot(0)));
        assert!(state.potential_of(node(1)).is_unpowered());
        assert!(!state.relay(RelaySlot(0)).is_closed());

        // With the coil step before the union: closes and conducts the same
        // tick.
        let plan = build_plan(2, program(true), vec![], vec![], 1);
        let tables = RuntimeTables::new(vec![relay_init()], vec![], vec![]);
        let mut state = GraphState::new(&plan, &tables);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.gate_is_closed(GateSlot(0)));
        assert!(state.potential_of(node(1)).is_powered());
    }

    // -----------------------------------------------------------------------
    // Merge-ladder exactness (fact 2)
    // -----------------------------------------------------------------------

    #[test]
    fn merge_ladder_reproduces_the_legacy_non_associative_algebra_in_both_orders() {
        // The counterexample ladder from direct_current.rs / potential.rs:
        // 28.0000 (BAT1), 28.0006 (BAT2), 28.0012 (TR1).
        let low = potential_at(BAT_1, 28.0000);
        let mid = potential_at(BAT_2, 28.0006);
        let high = potential_at(TR_1, 28.0012);

        // (low, mid) merged first, then high:
        // low.merge(mid) = {BAT1,BAT2} @ 28.0000 (within ±1 mV → min raw);
        // 28.0000 vs 28.0012 is 1.2 mV apart → higher raw wins → {TR1}.
        let expected_left_first = low.merge(mid).merge(high);
        // (mid, high) merged first, then low:
        // mid.merge(high) = {BAT2,TR1} @ 28.0006; that vs low is 0.6 mV →
        // union {BAT1,BAT2,TR1} @ 28.0000.
        let expected_right_first = low.merge(mid.merge(high));
        assert_ne!(
            expected_left_first.origin_set(),
            expected_right_first.origin_set()
        );

        let inject = |slot: u32, node_id: u32| Step::Inject {
            source: SourceSlot(slot),
            node: node(node_id),
        };
        let union = |left: u32, right: u32| Step::Union {
            left: node(left),
            right: node(right),
            gate: GateRef::Always,
        };

        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);
        let mut sources = FixedSources::new(vec![low, mid, high]);
        let tables = empty_tables();

        // Order 1: ((low ∪ mid) ∪ high).
        let plan = build_plan(
            3,
            vec![
                inject(0, 0),
                inject(1, 1),
                union(0, 1),
                inject(2, 2),
                union(0, 2),
            ],
            vec![],
            vec![],
            0,
        );
        let mut state = GraphState::new(&plan, &tables);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert_eq!(state.potential_of(node(2)), expected_left_first);

        // Order 2: low ∪ (mid ∪ high).
        let plan = build_plan(
            3,
            vec![
                inject(0, 0),
                inject(1, 1),
                inject(2, 2),
                union(1, 2),
                union(0, 1),
            ],
            vec![],
            vec![],
            0,
        );
        let mut state = GraphState::new(&plan, &tables);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert_eq!(state.potential_of(node(1)), expected_right_first);
    }

    // -----------------------------------------------------------------------
    // Transform ordering (fact 3) and failure (fact 6)
    // -----------------------------------------------------------------------

    #[test]
    fn transform_reads_its_input_class_at_its_program_position() {
        // Echoing converter: output raw = input raw at the step position. The
        // input class is raised *after* the transform step; the output must
        // keep the pre-update value (backfeed excluded — fact 3).
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Transform {
                    converter: ConverterSlot(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(2),
                },
                Step::Union {
                    left: node(2),
                    right: node(0),
                    gate: GateRef::Always,
                },
            ],
            vec![],
            vec![],
            0,
        );
        let tables = RuntimeTables::new(
            vec![],
            vec![ConverterInit {
                input: node(0),
                output: node(1),
                origin: TR_1,
            }],
            vec![],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources =
            FixedSources::new(vec![potential_at(GEN_1, 10.), potential_at(GEN_2, 26.)]);
        let mut converters = no_converters();
        converters.devices.push(FakeConverter {
            origin: TR_1,
            failed: false,
            echo: true,
            output_volts: 0.,
            mirror_gain: 0.,
        });
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        // Input class ends at 26 V (higher raw wins), but the converter output
        // was produced from the 10 V class as it stood at the transform step.
        assert_eq!(state.potential_of(node(0)).raw(), volts(26.));
        assert_eq!(state.potential_of(node(1)).raw(), volts(10.));
        assert!(state.potential_of(node(1)).is_single(TR_1));
    }

    #[test]
    fn failed_converter_skips_only_the_transform_and_its_nodes_stay_members() {
        // The TR output node is unioned (backfeed) to a hot bus while the TR
        // has failed: the output class stays alive through the union; the
        // suppressed transform injects nothing.
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(2),
                },
                Step::Transform {
                    converter: ConverterSlot(0),
                },
                Step::Union {
                    left: node(2),
                    right: node(1),
                    gate: GateRef::Always,
                },
            ],
            vec![],
            vec![],
            0,
        );
        let tables = RuntimeTables::new(
            vec![],
            vec![ConverterInit {
                input: node(0),
                output: node(1),
                origin: TR_1,
            }],
            vec![],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(BAT_1, 28.)]);
        let mut converters = no_converters();
        converters.devices.push(FakeConverter {
            origin: TR_1,
            failed: true,
            echo: false,
            output_volts: 28.,
            mirror_gain: 1.,
        });
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        // Backfeed energizes the (unpowered) TR output through the union…
        assert!(state.potential_of(node(1)).is_single(BAT_1));
        // …and the failed transform injected nothing (no TR origin anywhere).
        assert!(!state.potential_of(node(1)).origin_set().contains(TR_1));
        assert!(!state.potential_of(node(0)).origin_set().contains(TR_1));
    }

    // -----------------------------------------------------------------------
    // Node cuts (facts 5/6)
    // -----------------------------------------------------------------------

    #[test]
    fn node_cut_blocks_incident_unions_but_the_node_keeps_existing() {
        // gen → n0 — n1 — n2(cut, own battery) — n3.
        let plan = build_plan(
            4,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(2),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(1),
                    right: node(2),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(2),
                    right: node(3),
                    gate: GateRef::Always,
                },
            ],
            vec![],
            vec![],
            0,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources =
            FixedSources::new(vec![potential_at(GEN_1, 115.), potential_at(BAT_1, 28.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick_with(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &[false, false, true, false],
            &[],
            &[],
            &context,
        );

        assert!(state.potential_of(node(1)).is_single(GEN_1));
        // Both unions incident to the cut node are blocked…
        assert!(state.potential_of(node(3)).is_unpowered());
        // …but the cut bus itself survives with its own source, readable.
        assert!(state.node_is_cut(node(2)));
        assert_eq!(state.potential_of(node(2)).raw(), volts(28.));
        assert!(state.potential_of(node(2)).is_single(BAT_1));
    }

    // -----------------------------------------------------------------------
    // Coil timing
    // -----------------------------------------------------------------------

    #[test]
    fn instant_relay_conducts_the_same_tick() {
        let coil = |view: &CircuitView, _inputs: &dyn Any| view.is_powered(node(0));
        let plan = build_plan(
            2,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Coil {
                    relay: RelaySlot(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![],
            vec![],
            1,
        );
        let tables = RuntimeTables::new(
            vec![RelayInit {
                timing: relay::RelayTiming::Instant,
                writes: vec![GateSlot(0)],
                coil: Some(&coil as &CoilPredicate),
            }],
            vec![],
            vec![],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.potential_of(node(1)).is_powered());
    }

    #[test]
    fn on_delay_relay_closes_exactly_after_the_delay_and_the_union_follows() {
        let coil = |view: &CircuitView, _inputs: &dyn Any| view.is_powered(node(0));
        let plan = build_plan(
            2,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Coil {
                    relay: RelaySlot(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![],
            vec![],
            1,
        );
        let tables = RuntimeTables::new(
            vec![RelayInit {
                timing: relay::RelayTiming::OnDelay {
                    delay: Duration::from_millis(300),
                },
                writes: vec![GateSlot(0)],
                coil: Some(&coil as &CoilPredicate),
            }],
            vec![],
            vec![],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        for tick in 1..=3 {
            run_tick(
                &plan,
                &mut state,
                &tables,
                &mut controllers,
                &mut sources,
                &mut converters,
                &mut consumers,
                &context,
            );
            let closed = tick >= 3;
            assert_eq!(
                state.gate_is_closed(GateSlot(0)),
                closed,
                "300 ms on-delay at 100 ms ticks must move on tick 3, saw tick {tick}"
            );
            assert_eq!(
                state.potential_of(node(1)).is_powered(),
                closed,
                "the gated union conducts only once the relay closed (tick {tick})"
            );
        }
    }

    // -----------------------------------------------------------------------
    // Controllers
    // -----------------------------------------------------------------------

    #[test]
    fn controller_gate_writes_are_visible_to_later_unions_the_same_tick() {
        let plan = build_plan(
            2,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Controller {
                    controller: ControllerSlot(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![],
            vec![],
            1,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![Box::new(CloseGateWhenPowered {
            gate: GateSlot(0),
            node: node(0),
        })];
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.gate_is_closed(GateSlot(0)));
        assert!(state.potential_of(node(1)).is_powered());
    }

    // -----------------------------------------------------------------------
    // Consumption (facts 4/7), breaker sampling
    // -----------------------------------------------------------------------

    #[test]
    fn consumption_splits_equally_over_class_origins_including_battery_origins() {
        // BAT1 @ 28.0004 ∪ BAT2 @ 28.0000 (within ±1 mV → pair), then a TR @
        // 28.0012 merges → higher raw wins, origins {TR1}. A consumer of
        // 100 W on the class credits the *final* origin set only.
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(1),
                },
                Step::Inject {
                    source: SourceSlot(2),
                    node: node(2),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(0),
                    right: node(2),
                    gate: GateRef::Always,
                },
            ],
            vec![ConsumptionStep::Consumer {
                consumer: ConsumerSlot(0),
                node: node(1),
            }],
            vec![],
            0,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![
            potential_at(BAT_1, 28.0004),
            potential_at(BAT_2, 28.0000),
            potential_at(TR_1, 28.0012),
        ]);
        let mut converters = no_converters();
        let mut consumers = FixedDemand::new(vec![watts(100.)]);
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        // TR1 (28.0012) vs the {BAT1,BAT2} class at 28.0000 is 1.2 mV apart:
        // higher raw wins, batteries dropped → sole origin TR1.
        assert!(state.potential_of(node(0)).is_single(TR_1));
        assert_eq!(state.total_consumption_of(TR_1), watts(100.));
        assert_eq!(state.total_consumption_of(BAT_1), watts(0.));
        assert_eq!(state.consumption_of_class(node(0)), watts(100.));

        // Battery-only class: equal split between the two battery origins,
        // and the demand table saw the class potential (battery raw-volts
        // reads mid-consumption, invariant 7).
        let plan = build_plan(
            2,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(1),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
            ],
            vec![ConsumptionStep::Consumer {
                consumer: ConsumerSlot(0),
                node: node(1),
            }],
            vec![],
            0,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut sources = FixedSources::new(vec![
            potential_at(BAT_1, 28.0004),
            potential_at(BAT_2, 28.0000),
        ]);
        let mut consumers = FixedDemand::new(vec![watts(100.)]);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert_eq!(state.origin_consumption(BAT_1), watts(50.));
        assert_eq!(state.origin_consumption(BAT_2), watts(50.));
        assert_eq!(
            consumers.seen_supplies[0].map(|supply| supply.raw()),
            Some(volts(28.0))
        );
    }

    #[test]
    fn consumption_on_an_unpowered_class_is_ignored() {
        let plan = build_plan(
            1,
            vec![],
            vec![ConsumptionStep::Consumer {
                consumer: ConsumerSlot(0),
                node: node(0),
            }],
            vec![],
            0,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![]);
        let mut converters = no_converters();
        let mut consumers = FixedDemand::new(vec![watts(77.)]);
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        // Legacy `consume_from` on an identifier without a potential entry:
        // the demand is dropped; no origin exists to charge.
        assert_eq!(state.total_consumption_of(BAT_1), watts(0.));
        assert_eq!(state.origin_consumption(GEN_1), watts(0.));
    }

    #[test]
    fn breaker_samples_its_branch_and_a_trip_opens_the_gate_for_the_next_tick() {
        // bat1(28 V) — bus — [CB 0.1 A] — branch; consumer 28 W behind the
        // CB: branch current = 28 W / 28 V = 1 A = 10× rating → magnetic
        // trip.
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(1),
                    right: node(2),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![
                ConsumptionStep::Consumer {
                    consumer: ConsumerSlot(0),
                    node: node(2),
                },
                ConsumptionStep::SampleBreaker {
                    breaker: BreakerSlot(0),
                },
            ],
            vec![],
            1,
        );
        let tables = RuntimeTables::new(
            vec![],
            vec![],
            vec![BreakerRuntimeInit {
                rating: amps(0.1),
                mode: breaker::BreakerResetMode::Manual,
                gate: GateSlot(0),
                branch_node: node(2),
            }],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(BAT_1, 28.)]);
        let mut converters = no_converters();
        let mut consumers = FixedDemand::new(vec![watts(28.)]);
        let context = update_context(TICK);

        // Tick 1: the breaker starts closed (its gate refreshed at setup),
        // the branch is fed, and the overload trips it at sample time; the
        // gate opens only for the next program pass.
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.breaker_is_tripped(BreakerSlot(0)));
        assert!(!state.gate_is_closed(GateSlot(0)));
        assert_eq!(state.total_consumption_of(BAT_1), watts(28.));

        // Tick 2: gate open → branch class unpowered → the (still demanded)
        // load is ignored; nothing is credited to the battery.
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        assert!(state.potential_of(node(2)).is_unpowered());
        assert_eq!(state.total_consumption_of(BAT_1), watts(0.));

        // Tick 3: rising-edge reset (manual mode) closes it; the forward
        // pass conducts again (the branch is fed — consumption proves the
        // gate was closed for this pass). The 10× overload then magnetically
        // re-trips at sample time, as it physically would.
        run_tick_with(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &[],
            &[],
            &[true],
            &context,
        );
        assert_eq!(state.total_consumption_of(BAT_1), watts(28.));
        assert!(state.breaker_is_tripped(BreakerSlot(0)));
    }

    #[test]
    fn held_pull_keeps_a_breaker_open_and_only_modeled_cbs_are_touched() {
        let plan = build_plan(
            2,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Gate(GateSlot(0)),
                },
            ],
            vec![ConsumptionStep::SampleBreaker {
                breaker: BreakerSlot(0),
            }],
            vec![],
            1,
        );
        let tables = RuntimeTables::new(
            vec![],
            vec![],
            vec![BreakerRuntimeInit {
                rating: amps(5.),
                mode: breaker::BreakerResetMode::Manual,
                gate: GateSlot(0),
                branch_node: node(1),
            }],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![potential_at(BAT_1, 28.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick_with(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &[],
            &[true],
            &[],
            &context,
        );
        assert!(state.breaker_is_tripped(BreakerSlot(0)));
        assert!(!state.gate_is_closed(GateSlot(0)));
        assert!(state.potential_of(node(1)).is_unpowered());

        // A reset level of zero does not re-close (manual latch); only a new
        // rising edge would.
        run_tick_with(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &[],
            &[],
            &[false],
            &context,
        );
        assert!(state.breaker_is_tripped(BreakerSlot(0)));
    }

    // -----------------------------------------------------------------------
    // Converter mirrors (fact 4)
    // -----------------------------------------------------------------------

    #[test]
    fn mirror_order_changes_which_shared_origin_pool_pays() {
        // gen1 → AC in → [TR1] → DC bus (shared with BAT1); DC bus →
        // [STATINV] → AC ESS with a 100 W load. The DC class ends at TR1's
        // 28.0012 (BAT1's 28.0000 is 1.2 mV below → dropped), so the
        // STATINV mirror charges its input draw to the *TR1* accumulator:
        // running the TR mirror afterwards pulls it through to gen1, running
        // it first (legacy order) does not — exactly the load-bearing
        // TR-before-STATINV effect of fact 4.
        let program = vec![
            Step::Inject {
                source: SourceSlot(0),
                node: node(0),
            },
            Step::Inject {
                source: SourceSlot(1),
                node: node(1),
            },
            Step::Transform {
                converter: ConverterSlot(0), // TR1: 0 → 1
            },
            Step::Transform {
                converter: ConverterSlot(1), // STATINV: 1 → 2
            },
        ];
        let consumption = vec![ConsumptionStep::Consumer {
            consumer: ConsumerSlot(0),
            node: node(2),
        }];

        let tables = RuntimeTables::new(
            vec![],
            vec![
                ConverterInit {
                    input: node(0),
                    output: node(1),
                    origin: TR_1,
                },
                ConverterInit {
                    input: node(1),
                    output: node(2),
                    origin: STAT_INV,
                },
            ],
            vec![],
        );
        let context = update_context(TICK);

        let run = |mirrors: Vec<ConverterSlot>| {
            let plan = build_plan(3, program.clone(), consumption.clone(), mirrors, 0);
            let mut state = GraphState::new(&plan, &tables);
            let mut controllers: Vec<Box<dyn Controller>> = vec![];
            let mut sources = FixedSources::new(vec![
                potential_at(GEN_1, 115.),
                potential_at(BAT_1, 28.0000),
            ]);
            let mut converters = FakeConverters {
                devices: vec![
                    FakeConverter {
                        origin: TR_1,
                        failed: false,
                        echo: false,
                        output_volts: 28.0012,
                        mirror_gain: 1.,
                    },
                    FakeConverter {
                        origin: STAT_INV,
                        failed: false,
                        echo: false,
                        output_volts: 115.,
                        mirror_gain: 1.,
                    },
                ],
            };
            let mut consumers = FixedDemand::new(vec![watts(100.)]);
            run_tick(
                &plan,
                &mut state,
                &tables,
                &mut controllers,
                &mut sources,
                &mut converters,
                &mut consumers,
                &context,
            );
            state
        };

        // Legacy order: TR mirrors first (served = 0), STATINV second.
        let legacy = run(vec![ConverterSlot(0), ConverterSlot(1)]);
        assert_eq!(legacy.origin_consumption(STAT_INV), watts(100.));
        assert_eq!(legacy.origin_consumption(TR_1), watts(100.));
        assert_eq!(
            legacy.origin_consumption(GEN_1),
            watts(0.),
            "TR-before-STATINV excludes the STATINV increment from the TR upstream draw"
        );

        // Swapped order: STATINV mirrors first, charging TR1's pool; the TR
        // mirror then pulls that through to its own input (gen1).
        let swapped = run(vec![ConverterSlot(1), ConverterSlot(0)]);
        assert_eq!(swapped.origin_consumption(TR_1), watts(100.));
        assert_eq!(
            swapped.origin_consumption(GEN_1),
            watts(100.),
            "later mirrors see earlier mirrors' increments (fact 4)"
        );
    }

    #[test]
    fn mirror_consumes_equal_split_from_a_shared_input_class() {
        // Two batteries share the STATINV input; the mirror draw splits
        // evenly across them.
        let plan = build_plan(
            3,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(1),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Transform {
                    converter: ConverterSlot(0),
                },
            ],
            vec![ConsumptionStep::Consumer {
                consumer: ConsumerSlot(0),
                node: node(2),
            }],
            vec![ConverterSlot(0)],
            0,
        );
        let tables = RuntimeTables::new(
            vec![],
            vec![ConverterInit {
                input: node(0),
                output: node(2),
                origin: STAT_INV,
            }],
            vec![],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources =
            FixedSources::new(vec![potential_at(BAT_1, 28.), potential_at(BAT_2, 28.)]);
        let mut converters = FakeConverters {
            devices: vec![FakeConverter {
                origin: STAT_INV,
                failed: false,
                echo: false,
                output_volts: 115.,
                // Legacy TR mechanism shape: input draw exceeds served power.
                mirror_gain: 1.5,
            }],
        };
        let mut consumers = FixedDemand::new(vec![watts(100.)]);
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );

        // Served = 100 W → draw = 150 W split over the two battery origins;
        // the STATINV origin itself keeps the load (not the mirror).
        assert_eq!(state.origin_consumption(BAT_1), watts(75.));
        assert_eq!(state.origin_consumption(BAT_2), watts(75.));
        assert_eq!(state.origin_consumption(STAT_INV), watts(100.));
    }

    // -----------------------------------------------------------------------
    // Determinism, invariants, empty plan, reset discipline
    // -----------------------------------------------------------------------

    fn state_dump(state: &GraphState, nodes: usize, gates: usize) -> Vec<String> {
        let mut dump: Vec<String> = Vec::new();
        for index in 0..nodes {
            let potential = state.potential_of(node(index as u32));
            dump.push(format!(
                "node {index}: raw={:?} origins={:?} cut={} consumed={:?}",
                potential.raw().get::<volt>(),
                potential.origin_set().bits(),
                state.node_is_cut(node(index as u32)),
                state.consumption_of_class(node(index as u32)).get::<watt>(),
            ));
        }
        for index in 0..gates {
            dump.push(format!(
                "gate {index}: {}",
                state.gate_is_closed(GateSlot(index as u32))
            ));
        }
        for origin in [BAT_1, BAT_2, GEN_1, GEN_2, TR_1, TR_2, STAT_INV] {
            dump.push(format!(
                "consumption {origin:?}: {:?}",
                state.total_consumption_of(origin).get::<watt>()
            ));
        }
        for index in 0..state.breakers.len() {
            dump.push(format!(
                "breaker {index}: tripped={}",
                state.breaker(BreakerSlot(index as u32)).is_tripped()
            ));
        }
        dump
    }

    #[test]
    fn identical_inputs_produce_identical_steady_state_dumps() {
        // gen ∪ BAT, an instant relay gating a load, a TR transform feeding a
        // consumer behind a breaker, plus a mirror — two ticks of the same
        // inputs must land on the same dump (accumulators reset, timers and
        // breaker damage reach steady behavior).
        let coil = |view: &CircuitView, _inputs: &dyn Any| view.is_powered(node(0));
        let plan = build_plan(
            4,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: node(0),
                },
                Step::Inject {
                    source: SourceSlot(1),
                    node: node(1),
                },
                Step::Coil {
                    relay: RelaySlot(0),
                },
                Step::Union {
                    left: node(0),
                    right: node(1),
                    gate: GateRef::Always,
                },
                Step::Union {
                    left: node(0),
                    right: node(2),
                    gate: GateRef::Gate(GateSlot(0)),
                },
                Step::Transform {
                    converter: ConverterSlot(0),
                },
            ],
            vec![
                ConsumptionStep::Consumer {
                    consumer: ConsumerSlot(0),
                    node: node(3),
                },
                ConsumptionStep::SampleBreaker {
                    breaker: BreakerSlot(0),
                },
            ],
            vec![ConverterSlot(0)],
            1,
        );
        let tables = RuntimeTables::new(
            vec![RelayInit {
                timing: relay::RelayTiming::Instant,
                writes: vec![GateSlot(0)],
                coil: Some(&coil as &CoilPredicate),
            }],
            vec![ConverterInit {
                input: node(1),
                output: node(3),
                origin: TR_2,
            }],
            vec![BreakerRuntimeInit {
                rating: amps(10.),
                mode: breaker::BreakerResetMode::Automatic,
                gate: GateSlot(0),
                branch_node: node(2),
            }],
        );
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources =
            FixedSources::new(vec![potential_at(GEN_1, 28.), potential_at(BAT_1, 28.)]);
        let mut converters = FakeConverters {
            devices: vec![FakeConverter {
                origin: TR_2,
                failed: false,
                echo: false,
                output_volts: 28.,
                mirror_gain: 1.,
            }],
        };
        let mut consumers = FixedDemand::new(vec![watts(50.)]);
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        let first = state_dump(&state, 4, 1);
        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        let second = state_dump(&state, 4, 1);
        assert_eq!(first, second);
    }

    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "invariant \"never_both_closed\" violated")]
    fn debug_invariants_flag_two_gates_closed_at_once() {
        let plan = CompiledPlan {
            invariants: vec![InvariantCheck {
                name: "never_both_closed",
                first: GateSlot(0),
                second: GateSlot(1),
                kind: InvariantKind::NeverBothClosed,
            }],
            ..build_plan(
                1,
                vec![
                    Step::Inject {
                        source: SourceSlot(0),
                        node: node(0),
                    },
                    Step::Controller {
                        controller: ControllerSlot(0),
                    },
                    Step::Controller {
                        controller: ControllerSlot(1),
                    },
                ],
                vec![],
                vec![],
                2,
            )
        };
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![
            Box::new(CloseGateWhenPowered {
                gate: GateSlot(0),
                node: node(0),
            }),
            Box::new(CloseGateWhenPowered {
                gate: GateSlot(1),
                node: node(0),
            }),
        ];
        let mut sources = FixedSources::new(vec![potential_at(GEN_1, 115.)]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
    }

    #[test]
    fn an_empty_plan_is_a_no_op() {
        let plan = CompiledPlan::empty();
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        let mut controllers: Vec<Box<dyn Controller>> = vec![];
        let mut sources = FixedSources::new(vec![]);
        let mut converters = no_converters();
        let mut consumers = empty_demand();
        let context = update_context(TICK);

        run_tick(
            &plan,
            &mut state,
            &tables,
            &mut controllers,
            &mut sources,
            &mut converters,
            &mut consumers,
            &context,
        );
        // Only the fixed origin-consumption lines are dumped: nothing else
        // exists in an empty plan.
        assert_eq!(state_dump(&state, 0, 0).len(), 7);
    }

    #[test]
    fn reset_reuses_allocations_and_clears_only_per_tick_fields() {
        let plan = build_plan(
            2,
            vec![Step::Inject {
                source: SourceSlot(0),
                node: node(0),
            }],
            vec![],
            vec![],
            1,
        );
        let tables = empty_tables();
        let mut state = GraphState::new(&plan, &tables);
        state.set_gate(GateSlot(0), true);
        state.set_node_cut(node(1), true);
        state.record_consumption(node(0), watts(10.));

        let capacity = state.parent.capacity();
        state.reset();

        assert_eq!(
            state.parent.capacity(),
            capacity,
            "reset must not reallocate"
        );
        assert!(state.potential_of(node(0)).is_unpowered());
        assert!(!state.node_is_cut(node(1)));
        assert_eq!(state.consumption_of_class(node(0)), watts(0.));
        assert_eq!(state.total_consumption_of(GEN_1), watts(0.));
        // Persistent contact state survives the per-tick reset.
        assert!(state.gate_is_closed(GateSlot(0)));
    }
}
