//! The compiled plan: inert, index-space data produced once by [`crate::power::compile`]
//! and executed per tick by [`crate::power::runtime`].
//!
//! The emitted order, after validation, **is** the semantics (plan §3.2.4): every
//! predicate reads class state at its program position, every union merges in
//! declared order, and every converter reads its input class where it stands.

use crate::shared::ElectricalBusType;

use super::ids::{
    BreakerSlot, ConsumerSlot, ControllerSlot, ConverterSlot, GateSlot, NodeId, RelaySlot,
    SourceSlot,
};

/// A single forward-region step of the per-tick program.
///
/// Steps execute strictly in program order. State consulted by a step is the
/// state produced by the steps before it — never a snapshot of the finished solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Polls the source component (via the per-tick source table) and injects
    /// its output potential at its node, merging into whatever class is already
    /// present at this program position (legacy `supplied_by` semantics).
    Inject { source: SourceSlot, node: NodeId },
    /// Unions the classes of two nodes when the edge conducts: both endpoint
    /// nodes uncut (bus failure is a node cut) and the gate closed. Merges the
    /// two class potentials in legacy `flow` order (left is the from-side).
    Union {
        left: NodeId,
        right: NodeId,
        gate: GateRef,
    },
    /// Directed transform: reads the input class **at this program position**,
    /// asks the bound converter to transform it, and injects the result at the
    /// output node. A failed converter skips the transform while its input and
    /// output ids stay ordinary union-find members (backfeed keeps them alive).
    Transform { converter: ConverterSlot },
    /// Evaluates a relay coil predicate at this program position and advances
    /// its delay timer, updating the relay's gate bit(s).
    Coil { relay: RelaySlot },
    /// Runs a controller state machine (BCL, source priority, emergency config,
    /// shed, galley, …) at this program position. Controllers write contact
    /// commands through the gate table and own their timers/latches.
    Controller { controller: ControllerSlot },
}

/// How a union step's edge is gated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateRef {
    /// Plain wire: conducts whenever neither endpoint node is cut.
    Always,
    /// Conducts when the gate bit (contactor/breaker closed) is closed.
    Gate(GateSlot),
}

/// A step of the reverse (consumption) region.
///
/// Sub-phase (a) — [`ConsumptionStep::Consumer`] and
/// [`ConsumptionStep::SampleBreaker`] — runs in compiled order; equal-split
/// writes are against the origin set frozen during distribution and are
/// order-independent up to float associativity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConsumptionStep {
    /// Asks the bound consumer component for its demand and records it against
    /// the origin set of its node's class (equal split). Battery charging is an
    /// ordinary consumer here (semantic invariant 7).
    Consumer {
        consumer: ConsumerSlot,
        node: NodeId,
    },
    /// Samples this branch's accumulated current into the breaker's thermal
    /// model. Emitted after all consumers wired behind the breaker.
    SampleBreaker { breaker: BreakerSlot },
}

/// Named export bindings derived from spec element names.
#[derive(Debug, Clone)]
pub struct ExportTable {
    /// Bus nodes and the bus type whose `ELEC_{bus}_BUS_IS_POWERED` / potential
    /// LVars they drive (raw > 0 semantics, invariant 5).
    pub buses: Vec<(NodeId, ElectricalBusType)>,
    /// Contactor gates and their spec names; the exported discrete is
    /// `ELEC_CONTACTOR_{name}_IS_CLOSED` (composite names included).
    pub contactors: Vec<(GateSlot, String)>,
    /// Breaker gates and their spec names; trip state exported alongside.
    pub breakers: Vec<(BreakerSlot, String)>,
}

impl ExportTable {
    fn empty() -> Self {
        Self {
            buses: Vec::new(),
            contactors: Vec::new(),
            breakers: Vec::new(),
        }
    }
}

/// Debug-build invariants evaluated at the end of each program run (port of the
/// legacy `debug_assert_invariants`, e.g. 15XE2 ⊻ 15XE1, 2XB consistency,
/// ESS-feed exclusivity).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvariantCheck {
    pub name: &'static str,
    pub first: GateSlot,
    pub second: GateSlot,
    pub kind: InvariantKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InvariantKind {
    /// The two gates must never be closed at the same time.
    NeverBothClosed,
}

/// A fully compiled, inert per-tick program over flat dense arrays.
#[derive(Debug)]
pub struct CompiledPlan {
    /// Number of nodes (parent-array width).
    pub node_count: usize,
    /// Forward region: injects, unions, transforms, coils and controllers in
    /// emission order.
    pub program: Vec<Step>,
    /// Reverse region sub-phase (a): consumers and breaker samples.
    pub consumption: Vec<ConsumptionStep>,
    /// Reverse region sub-phase (b): converter mirrors in explicitly compiled
    /// order (load-bearing; today's registration order TR1, TR2, TR-ESS,
    /// STATINV — semantic invariant 4).
    pub converter_mirrors: Vec<ConverterSlot>,
    /// Number of gate bits (closed-bit table width).
    pub gate_count: usize,
    /// LVar/discrete export bindings.
    pub exports: ExportTable,
    /// Debug-only end-of-run invariants.
    pub invariants: Vec<InvariantCheck>,
}

impl CompiledPlan {
    /// An empty plan that does nothing — used before an aircraft hands over its
    /// [`crate::power::spec::CircuitSpec`].
    pub fn empty() -> Self {
        Self {
            node_count: 0,
            program: Vec::new(),
            consumption: Vec::new(),
            converter_mirrors: Vec::new(),
            gate_count: 0,
            exports: ExportTable::empty(),
            invariants: Vec::new(),
        }
    }
}
