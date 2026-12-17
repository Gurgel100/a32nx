//! Differential oracle (plan §5 M3, §7): randomized differential testing of
//! the new `power` engine against the legacy [`Electricity`] engine on small
//! randomly generated circuits, comparing **bit-for-bit**.
//!
//! # Protocol equivalence
//!
//! Legacy tick: `pre_tick` → `supplied_by`/`flow`/`transform_in` in declared
//! order → queries → consumption. New tick: gate bits set →
//! [`PowerGrid::evaluate`] (forward program + consumption + mirrors) →
//! queries. Both engines replay the *same operation sequence* built by the
//! generator, and the mapping is 1:1 on merge-tree level:
//!
//! * `supplied_by(source)` ↔ `Inject` at the source declaration position:
//!   both compute `existing.merge(supplied)` (or insert when absent — equal
//!   to merging with `none()` for every raw the generator can produce).
//! * `flow(a, b)` ↔ `Union { left: a, right: b }`: both compute
//!   `class(a).merge(class(b))` and skip when either endpoint is
//!   non-conductive / cut.
//! * `transform_in(tr)` ↔ `Transform`: **the converter's declared `from`/
//!   `to` endpoints are its own input/output port nodes**, so the transform
//!   reads/writes exactly the class the legacy engine reads/writes at
//!   `tr.input_identifier()` / `tr.output_identifier()`, at the same
//!   position. Port edges mirror the legacy `flow(bus, tr)` / `flow(tr, bus)`
//!   calls. This is what makes bus node cuts equal: a cut bus blocks the
//!   port edge in both engines, while the transform (writing the port node,
//!   an ordinary union-find member) stays unaffected by cuts — exactly like
//!   legacy (invariant 6 below).
//!
//! Generator invariants (all required for exact equivalence):
//!
//! 1. **No propagation cycle through a converter.** An edge is accepted
//!    only if the resulting wire set admits no directed cycle that traverses
//!    a converter `input → output` arc (exact criterion: contract the
//!    wire-connected components, then check the converter-arc component
//!    graph for cycles, self-loops included — see [`has_converter_cycle`]).
//!    This keeps [`crate::power::compile`] passing by construction (plan
//!    §3.2.3). Wire-only cycles remain allowed and are counted for coverage.
//! 2. **A converter's transform is declared strictly after its from-side
//!    edge**; the to-side edge may sit anywhere (the transform writes the
//!    port node's *class* in both engines — shared with the to-side bus
//!    exactly when the union already happened, in both).
//! 3. **A source's `supplied_by` precedes every edge touching it** (spec
//!    handle order; legacy does not require it, we keep the sequences
//!    identical anyway).
//! 4. **No raw ever lands in (0 V, 1 mV].** Raws come from {28.0000,
//!    28.0006, 28.0012, 115.0} + jitter ≤ 100 µV, plus exact 0.0. This keeps
//!    empty-class merges value-preserving: legacy `flow` leaves an existing
//!    potential untouched when the other side has no entry, while the new
//!    engine always merges with `none()` — equal except for a positive
//!    sub-millivolt raw, which the generator cannot produce (the ±1 mV
//!    branch would take the min and zero it out).
//! 5. **Contactor gates** are external bits set on both engines per tick
//!    (legacy: both `flow`s through the contactor element are skipped while
//!    it is non-conductive — the observable equivalent of an open gated
//!    union; the contactor's own class exists only in the legacy engine and
//!    is never compared).
//! 6. **Bus failure** = legacy bus element non-conductive for the tick
//!    (`flow` refuses incident calls — the documented model of "do not emit
//!    the flows incident to the cut bus") ↔ new-engine per-tick
//!    [`NodeCutBits`]. **Converter failure** = legacy `transform_in` call
//!    skipped ↔ new-engine `has_failed` (transform skipped, port nodes stay
//!    members).
//!
//!    6a. **Converter from-buses are never cut** (a corpus limitation,
//!    found by this oracle): if the from-edge were skipped, the converter
//!    input id would have no entry in the legacy `PotentialCollection` at
//!    `transform_in` time, and legacy's `None` branch stores
//!    `Potential::none()` **without** `.include(output_identifier)`. Such
//!    an entry is not a member of its own potential, so the first `flow`
//!    with the output id on the left removes it from the collection and it
//!    never sees later merges of that class (it reads as `none_potential`
//!    forever after). The new engine's union-find never drops members, so
//!    the engines diverge in exactly this corner. Reproducing it would
//!    need either a legacy fix (`None => Potential::none().include(output_
//!    identifier)`) or an `elements`-set replica in the runtime — an
//!    integrator decision, reported as a finding.
//! 7. **Consumption**: one consumer per bus. After each tick the legacy
//!    engine is fed `consume_from_bus` for every
//!    [`ConsumptionStep::Consumer`] **in compiled-plan order** with the same
//!    wattages the new engine's `DemandTable` returned, so the per-origin
//!    accumulators receive identical summands in identical order (bit-for-bit
//!    by construction; both split `power / origin_count` over the bus's
//!    final class).
//!
//! # Comparison (after every tick)
//!
//! For every bus (via `potential_of`), every source node (via `output_of`)
//! and both converter port nodes (via `input_of`/`output_of`):
//! `is_powered()` equality, `raw_volts()` bit equality and sorted
//! `origins_vec()` equality between the legacy engine and the facade's
//! materialized potential (and the new Copy class potential directly) — plus
//! `total_consumption_of` bit equality for every origin in use.
//!
//! The legacy test doubles build their potentials from the fixed/toggled
//! raws, echo input origins through `transform` (identity, ×1), and allocate
//! all element identifiers from the [`Electricity`] identifier provider so
//! bus registrations and element ids share one counter like real setups.
//! The test transformer cannot mint its own origin (the legacy TR device
//! does; the oracle deliberately does not exercise device physics — the
//! runtime unit tests cover that), which also keeps converter mirror draws
//! at zero on both engines.

use std::any::Any;
use std::cell::Ref;
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::time::Duration;

use uom::si::{
    acceleration::meter_per_second_squared, angle::radian, electric_potential::volt, f64::*,
    length::meter, power::watt, pressure::pascal, thermodynamic_temperature::kelvin,
    velocity::knot,
};

use crate::electrical::{
    ElectricalElement, ElectricalElementIdentifier, ElectricalElementIdentifierProvider,
    ElectricalIdentifierProvider, Electricity, ElectricitySource, ElectricityTransformer,
    Potential as LegacyPotential,
};
use crate::power::compile::compile;
use crate::power::facade::PowerGrid;
use crate::power::plan::ConsumptionStep;
use crate::power::runtime::{
    BreakerCommands, CircuitView, ConsumerSupply, Controller, ConverterTable, DemandTable,
    GateWriter, NodeCutBits, PowerTick, SourceTable,
};
use crate::power::spec::{CircuitSpec, Endpoint, NodeKind};
use crate::power::{ConsumerSlot, ConverterSlot, GateSlot, NodeId, SourceSlot};
use crate::shared::{
    ConsumePower, ElectricalBusType, ElectricalBuses, PotentialOrigin, PowerConsumptionReport,
};
use crate::simulation::test::TestVariableRegistry;
use crate::simulation::{InitContext, UpdateContext};

// ---------------------------------------------------------------------------
// Deterministic PRNG (no external dependencies)
// ---------------------------------------------------------------------------

/// xorshift64* — tiny, deterministic, dependency-free.
struct XorShift64 {
    state: u64,
}

impl XorShift64 {
    fn new(seed: u64) -> Self {
        Self { state: seed | 1 }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }

    /// Inclusive range.
    fn range(&mut self, lo: usize, hi: usize) -> usize {
        lo + self.below(hi - lo + 1)
    }

    fn chance(&mut self, percent: usize) -> bool {
        self.below(100) < percent
    }

    fn shuffle<T>(&mut self, items: &mut [T]) {
        for i in (1..items.len()).rev() {
            let j = self.below(i + 1);
            items.swap(i, j);
        }
    }

    /// Symmetric jitter in ±[0, 100] µV — keeps raws out of (0, 1 mV]
    /// whenever the base rung is 0.0 or ≥ 28 V (invariant 4).
    fn jitter(&mut self) -> f64 {
        (self.below(201) as f64 - 100.0) * 1e-6
    }
}

// ---------------------------------------------------------------------------
// Circuit model + generator
// ---------------------------------------------------------------------------

/// An endpoint of a generated circuit: a bus, a source output point, or a
/// converter port node. Ordered so edge keys are canonical.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
enum Ep {
    Bus(usize),
    Src(usize),
    ConvIn(usize),
    ConvOut(usize),
}

/// One operation of the shared sequence: what both engines replay per tick
/// (plus, once, what builds the spec).
#[derive(Clone, Copy, Debug)]
enum Op {
    Supply(usize),
    Wire { a: Ep, b: Ep },
    Contactor { a: Ep, b: Ep, index: usize },
    Transform(usize),
}

impl Op {
    fn touches_src(&self, src: usize) -> bool {
        let (a, b) = match *self {
            Op::Supply(_) | Op::Transform(_) => return false,
            Op::Wire { a, b } | Op::Contactor { a, b, .. } => (a, b),
        };
        a == Ep::Src(src) || b == Ep::Src(src)
    }

    fn is_from_edge_of(&self, conv: usize) -> bool {
        match *self {
            Op::Wire { a, b } | Op::Contactor { a, b, .. } => {
                a == Ep::ConvIn(conv) || b == Ep::ConvIn(conv)
            }
            _ => false,
        }
    }
}

/// A generated circuit: structure + shared operation order.
struct Circuit {
    buses: Vec<ElectricalBusType>,
    origins: Vec<PotentialOrigin>,
    converters: usize,
    contactors: usize,
    ops: Vec<Op>,
    /// Buses that are a converter from-endpoint (indexed by bus). These are
    /// never cut (see [`generate_ticks`]): cutting the from-bus skips the
    /// from-edge, leaving the converter input id without a collection entry,
    /// which trips the legacy `transform_in` self-include quirk (module
    /// docs, invariant 6a).
    from_buses: Vec<bool>,
    /// Whether an accepted edge closed a wire-only cycle (coverage).
    wire_only_cycle: bool,
    desc: String,
}

/// Per-tick input bits, identical for both engines.
#[derive(Clone, Debug)]
struct TickInputs {
    on: Vec<bool>,
    volts: Vec<f64>,
    gates: Vec<bool>,
    cut: Vec<bool>,
    failed: Vec<bool>,
    watts: Vec<f64>,
}

const ON_RUNGS: [f64; 4] = [28.0000, 28.0006, 28.0012, 115.0];
const DEMANDS: [f64; 4] = [0.0, 60.0, 120.0, 240.0];
const TICKS: usize = 5;

/// Reflexive reachability over the directed graph (adjacency maps each node
/// to its successors; undirected edges appear in both directions).
fn reachable(adj: &HashMap<Ep, Vec<Ep>>, from: Ep, to: Ep) -> bool {
    let mut stack = vec![from];
    let mut seen: HashSet<Ep> = HashSet::new();
    seen.insert(from);
    while let Some(node) = stack.pop() {
        if node == to {
            return true;
        }
        if let Some(successors) = adj.get(&node) {
            for &next in successors {
                if seen.insert(next) {
                    stack.push(next);
                }
            }
        }
    }
    false
}

/// Do the wires admit a propagation cycle **through converters** (generator
/// invariant 1)? Wires conduct both ways, so contracting each wire-connected
/// component leaves only the directed converter arcs
/// `comp(input) → comp(output)` between components: a directed cycle in
/// that component graph — self-loops included (both ports of one converter
/// in the same wire component, e.g. `from == to`) — is exactly a propagation
/// cycle through at least one converter. Wire-only cycles live inside a
/// single component and stay allowed.
///
/// (This is the exact criterion [`crate::power::compile`] enforces; a
/// pairwise per-edge reachability test misses cycles through *several*
/// converters, which the corpus does produce — seed 42 originally did.)
fn has_converter_cycle(wires: &[(Ep, Ep)], converters: usize) -> bool {
    fn find(parent: &mut HashMap<Ep, Ep>, node: Ep) -> Ep {
        let root = *parent.entry(node).or_insert(node);
        if root == node {
            node
        } else {
            let root = find(parent, root);
            parent.insert(node, root);
            root
        }
    }

    let mut parent: HashMap<Ep, Ep> = HashMap::new();
    for &(a, b) in wires {
        let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
        parent.insert(ra, rb);
    }
    let mut comp_adj: HashMap<Ep, Vec<Ep>> = HashMap::new();
    for c in 0..converters {
        let from = find(&mut parent, Ep::ConvIn(c));
        let to = find(&mut parent, Ep::ConvOut(c));
        comp_adj.entry(from).or_default().push(to);
    }

    // DFS cycle detection (white/grey/black) over the component arcs.
    fn visit(comp_adj: &HashMap<Ep, Vec<Ep>>, color: &mut HashMap<Ep, u8>, node: Ep) -> bool {
        color.insert(node, 1);
        for &next in comp_adj.get(&node).map_or(&[][..], Vec::as_slice) {
            match color.get(&next).copied().unwrap_or(0) {
                1 => return true,
                0 if visit(comp_adj, color, next) => return true,
                _ => {}
            }
        }
        color.insert(node, 2);
        false
    }
    let mut color: HashMap<Ep, u8> = HashMap::new();
    let roots: Vec<Ep> = comp_adj.keys().copied().collect();
    roots.into_iter().any(|node| {
        color.get(&node).copied().unwrap_or(0) == 0 && visit(&comp_adj, &mut color, node)
    })
}

fn add_undirected(adj: &mut HashMap<Ep, Vec<Ep>>, a: Ep, b: Ep) {
    adj.entry(a).or_default().push(b);
    adj.entry(b).or_default().push(a);
}

/// Edge key for duplicate suppression (order insensitive).
fn edge_key(a: Ep, b: Ep) -> (Ep, Ep) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Generate the circuit for one seed. Retries with fresh draws if a
/// constraint (source connectivity, converter from/to placement) cannot be
/// satisfied — bounded, and in practice the first attempt almost always
/// succeeds.
fn generate_circuit(seed: u64) -> Circuit {
    let mut rng = XorShift64::new(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..64 {
        if let Some(circuit) = try_generate(&mut rng) {
            return with_description(circuit);
        }
    }
    panic!("oracle seed {seed}: no valid circuit found in 64 attempts");
}

fn try_generate(rng: &mut XorShift64) -> Option<Circuit> {
    let n_buses = rng.range(2, 6);
    let buses: Vec<ElectricalBusType> = (1..=n_buses)
        .map(|i| ElectricalBusType::DirectCurrent(i as u8))
        .collect();

    let n_sources = rng.range(1, 4);
    let mut pool = vec![
        PotentialOrigin::EngineGenerator(1),
        PotentialOrigin::EngineGenerator(2),
        PotentialOrigin::EngineGenerator(3),
        PotentialOrigin::ApuGenerator(1),
        PotentialOrigin::External,
        PotentialOrigin::Battery(1),
        PotentialOrigin::Battery(2),
    ];
    rng.shuffle(&mut pool);
    let origins = pool[..n_sources].to_vec();

    let n_converters = rng.range(0, 2);
    let n_contactors = rng.range(0, 5);
    let n_wires = rng.range(0, 3);

    // Accepted undirected edges (the wire set the cycle check runs over).
    let mut wires: Vec<(Ep, Ep)> = Vec::new();
    // Directed graph for wire-only-cycle coverage: converter in→out plus
    // accepted undirected edges (see the plain-edge loop).
    let mut adj: HashMap<Ep, Vec<Ep>> = HashMap::new();
    for c in 0..n_converters {
        adj.entry(Ep::ConvIn(c)).or_default().push(Ep::ConvOut(c));
    }

    let mut ops: Vec<Op> = Vec::new();
    let mut used_edges: HashSet<(Ep, Ep)> = HashSet::new();
    let mut wire_only_cycle = false;

    // Converter dedicated edges: exactly one from-edge into ConvIn(c) and
    // one to-edge out of ConvOut(c) (generator design; the transform is
    // emitted strictly after the from-edge, invariant 2). Both edges go in
    // before the cycle check — a converter whose two dedicated edges
    // together close a loop (e.g. `from == to`, or from and to in one
    // wire component) must reject the whole attempt.
    let mut conv_from_to: Vec<(Ep, Ep)> = Vec::new();
    for c in 0..n_converters {
        let from = pick_bus_or_src(rng, n_buses, n_sources);
        let to = Ep::Bus(rng.below(n_buses));
        wires.push((from, Ep::ConvIn(c)));
        wires.push((Ep::ConvOut(c), to));
        if from == to || has_converter_cycle(&wires, n_converters) {
            return None;
        }
        add_undirected(&mut adj, from, Ep::ConvIn(c));
        add_undirected(&mut adj, Ep::ConvOut(c), to);
        used_edges.insert(edge_key(from, Ep::ConvIn(c)));
        used_edges.insert(edge_key(Ep::ConvOut(c), to));
        conv_from_to.push((from, to));
    }

    // Random plain edges over buses and source outputs.
    let plain_eps: Vec<Ep> = (0..n_buses)
        .map(Ep::Bus)
        .chain((0..n_sources).map(Ep::Src))
        .collect();
    for k in 0..(n_contactors + n_wires) {
        for _ in 0..24 {
            let a = plain_eps[rng.below(plain_eps.len())];
            let b = plain_eps[rng.below(plain_eps.len())];
            if a == b || used_edges.contains(&edge_key(a, b)) {
                continue;
            }
            wires.push((a, b));
            if has_converter_cycle(&wires, n_converters) {
                wires.pop();
                continue;
            }
            // An edge between already-connected endpoints closes a cycle;
            // any cycle through a converter was just rejected, so it is
            // wire-only.
            wire_only_cycle |= reachable(&adj, a, b);
            add_undirected(&mut adj, a, b);
            used_edges.insert(edge_key(a, b));
            ops.push(if k < n_contactors {
                Op::Contactor { a, b, index: k }
            } else {
                Op::Wire { a, b }
            });
            break;
        }
        // Nothing valid to add for this slot: continue with fewer edges.
    }

    // Every source must be connected somewhere (spec validation rejects
    // dangling sources).
    for s in 0..n_sources {
        let connected = ops.iter().any(|op| op.touches_src(s))
            || conv_from_to.iter().any(|(f, _)| *f == Ep::Src(s));
        if connected {
            continue;
        }
        let mut candidates: Vec<Ep> = (0..n_buses).map(Ep::Bus).collect();
        rng.shuffle(&mut candidates);
        let mut attached = false;
        for bus in candidates {
            wires.push((Ep::Src(s), bus));
            if has_converter_cycle(&wires, n_converters) {
                wires.pop();
                continue;
            }
            add_undirected(&mut adj, Ep::Src(s), bus);
            ops.push(Op::Wire {
                a: Ep::Src(s),
                b: bus,
            });
            attached = true;
            break;
        }
        if !attached {
            return None;
        }
    }

    // Assemble the operation order. Supplies form a canonical prefix in
    // index order (invariant 3 holds structurally, and spec source
    // registration then matches source indices); injects commute with each
    // other — their classes only merge later, through the edges below.
    // Everything else is shuffled with only the transform-after-from-edge
    // constraint (invariant 2) repaired afterwards.
    let mut rest: Vec<Op> = Vec::new();
    for (c, &(from, to)) in conv_from_to.iter().enumerate() {
        rest.push(Op::Wire {
            a: from,
            b: Ep::ConvIn(c),
        });
        rest.push(Op::Wire {
            a: Ep::ConvOut(c),
            b: to,
        });
        rest.push(Op::Transform(c));
    }
    rest.extend(ops);
    rng.shuffle(&mut rest);
    repair_transform_positions(&mut rest, n_converters);

    let mut sequence: Vec<Op> = (0..n_sources).map(Op::Supply).collect();
    sequence.extend(rest);

    // Sanity: the transform constraint holds.
    for c in 0..n_converters {
        let from_pos = sequence.iter().position(|op| op.is_from_edge_of(c))?;
        let transform_pos = sequence
            .iter()
            .position(|op| matches!(op, Op::Transform(t) if *t == c))?;
        if transform_pos <= from_pos {
            return None;
        }
    }

    let mut from_buses = vec![false; n_buses];
    for (from, _) in &conv_from_to {
        if let Ep::Bus(i) = from {
            from_buses[*i] = true;
        }
    }

    Some(Circuit {
        buses,
        origins,
        converters: n_converters,
        contactors: n_contactors,
        ops: sequence,
        from_buses,
        wire_only_cycle,
        desc: String::new(),
    })
}

/// Candidate pool for converter from-endpoints and forced source attaches:
/// buses and source outputs.
fn pick_bus_or_src(rng: &mut XorShift64, n_buses: usize, n_sources: usize) -> Ep {
    let pool: Vec<Ep> = (0..n_buses)
        .map(Ep::Bus)
        .chain((0..n_sources).map(Ep::Src))
        .collect();
    pool[rng.below(pool.len())]
}

/// Move every `Transform(c)` to just after its from-edge if it precedes it.
fn repair_transform_positions(sequence: &mut Vec<Op>, converters: usize) {
    for c in 0..converters {
        let from_pos = match sequence.iter().position(|op| op.is_from_edge_of(c)) {
            Some(pos) => pos,
            None => continue,
        };
        let transform_pos = match sequence
            .iter()
            .position(|op| matches!(op, Op::Transform(t) if *t == c))
        {
            Some(pos) => pos,
            None => continue,
        };
        if transform_pos < from_pos {
            sequence.remove(transform_pos);
            let insert_at = sequence
                .iter()
                .position(|op| op.is_from_edge_of(c))
                .map_or(0, |pos| pos + 1);
            sequence.insert(insert_at, Op::Transform(c));
        }
    }
}

fn with_description(mut circuit: Circuit) -> Circuit {
    let mut desc = String::new();
    let _ = writeln!(
        desc,
        "buses={} sources={} converters={} contactors={}",
        circuit.buses.len(),
        circuit.origins.len(),
        circuit.converters,
        circuit.contactors,
    );
    let _ = writeln!(
        desc,
        "origins={:?}",
        circuit
            .origins
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
    );
    for op in &circuit.ops {
        let _ = writeln!(desc, "  {op:?}");
    }
    circuit.desc = desc;
    circuit
}

/// Draw the per-tick input streams from a **separate** PRNG stream (seed
/// salted differently from the topology) so topology retries never desync
/// the tick scenario. Converter from-buses are never cut (invariant 6a).
fn generate_ticks(rng: &mut XorShift64, circuit: &Circuit) -> Vec<TickInputs> {
    (0..TICKS)
        .map(|_| TickInputs {
            on: circuit.origins.iter().map(|_| rng.chance(75)).collect(),
            volts: circuit
                .origins
                .iter()
                .map(|_| {
                    if rng.chance(12) {
                        0.0
                    } else {
                        ON_RUNGS[rng.below(ON_RUNGS.len())] + rng.jitter()
                    }
                })
                .collect(),
            gates: (0..circuit.contactors).map(|_| rng.chance(60)).collect(),
            cut: circuit
                .buses
                .iter()
                .enumerate()
                .map(|(i, _)| !circuit.from_buses[i] && rng.chance(10))
                .collect(),
            failed: (0..circuit.converters).map(|_| rng.chance(20)).collect(),
            watts: circuit
                .buses
                .iter()
                .map(|_| DEMANDS[rng.below(DEMANDS.len())])
                .collect(),
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Legacy test doubles (fresh values per call — no shared mutability)
// ---------------------------------------------------------------------------

/// Plain conductive element with explicit ids and a per-tick conductive bit.
struct RawElement {
    input: ElectricalElementIdentifier,
    output: ElectricalElementIdentifier,
    conductive: bool,
}

impl ElectricalElement for RawElement {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        self.input
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        self.output
    }

    fn is_conductive(&self) -> bool {
        self.conductive
    }
}

/// Source double: outputs the fixed/toggled potential, `none()` when off —
/// identical rule to the new engine's source table.
struct RawSource {
    id: ElectricalElementIdentifier,
    origin: PotentialOrigin,
    on: bool,
    volts: f64,
}

impl ElectricalElement for RawSource {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        self.id
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        self.id
    }

    fn is_conductive(&self) -> bool {
        true
    }
}

impl ElectricitySource for RawSource {
    fn output_potential(&self) -> LegacyPotential {
        if self.on {
            LegacyPotential::new(self.origin, ElectricPotential::new::<volt>(self.volts))
        } else {
            LegacyPotential::none()
        }
    }
}

/// Transformer double: echoes the input origins with identity (×1) raw math
/// (module docs explain why no origin of its own is minted).
struct RawTransformer {
    input: ElectricalElementIdentifier,
    output: ElectricalElementIdentifier,
}

impl ElectricalElement for RawTransformer {
    fn input_identifier(&self) -> ElectricalElementIdentifier {
        self.input
    }

    fn output_identifier(&self) -> ElectricalElementIdentifier {
        self.output
    }

    fn is_conductive(&self) -> bool {
        true
    }
}

impl ElectricityTransformer for RawTransformer {
    fn transform(&self, input: Ref<LegacyPotential>) -> LegacyPotential {
        if input.is_unpowered() {
            return LegacyPotential::none();
        }
        // Echo: same origin set + same raw. All singletons carry the same
        // raw so the merge order is irrelevant (±1 mV union branch).
        let raw = ElectricPotential::new::<volt>(input.raw_volts());
        let mut origins = input.origins_vec();
        let first = origins.remove(0);
        let mut echoed = LegacyPotential::new(first, raw);
        for origin in origins {
            echoed = echoed.merge(LegacyPotential::new(origin, raw));
        }
        echoed
    }
}

/// The legacy element standing in for `ep` at `flow`-call time: bus
/// elements go non-conductive on their cut bit (invariant 6 — skipping the
/// incident flow *is* the cut model), everything else always conducts.
fn raw_element(
    ep: Ep,
    bus_ids: &[ElectricalElementIdentifier],
    src_ids: &[ElectricalElementIdentifier],
    conv_ids: &[(ElectricalElementIdentifier, ElectricalElementIdentifier)],
    inputs: &TickInputs,
) -> RawElement {
    let (id, conductive) = match ep {
        Ep::Bus(i) => (bus_ids[i], !inputs.cut[i]),
        Ep::Src(i) => (src_ids[i], true),
        Ep::ConvIn(c) => (conv_ids[c].0, true),
        Ep::ConvOut(c) => (conv_ids[c].1, true),
    };
    RawElement {
        input: id,
        output: id,
        conductive,
    }
}

// ---------------------------------------------------------------------------
// New-engine per-tick tables (mirror the legacy doubles exactly)
// ---------------------------------------------------------------------------

struct ScenarioSources<'a> {
    origins: &'a [PotentialOrigin],
    inputs: &'a TickInputs,
}

impl SourceTable for ScenarioSources<'_> {
    fn poll(&mut self, slot: SourceSlot) -> super::Potential {
        let index = slot.0 as usize;
        if self.inputs.on[index] {
            super::Potential::new(
                self.origins[index],
                ElectricPotential::new::<volt>(self.inputs.volts[index]),
            )
        } else {
            super::Potential::none()
        }
    }
}

struct ScenarioConverters<'a> {
    failed: &'a [bool],
    /// Declared runtime slot → logical converter index (slots are assigned
    /// in spec declaration order; the shuffled transform order need not be
    /// index order).
    logical: &'a [usize],
}

impl ConverterTable for ScenarioConverters<'_> {
    fn transform(&mut self, _slot: ConverterSlot, input: super::Potential) -> super::Potential {
        // Echo with identity raw — the exact twin of RawTransformer.
        if input.is_unpowered() {
            return super::Potential::none();
        }
        let mut origins = input.origin_set().iter();
        let first = origins.next().expect("powered class has an origin");
        let mut echoed = super::Potential::new(first, input.raw());
        for origin in origins {
            echoed = echoed.merge(super::Potential::new(origin, input.raw()));
        }
        echoed
    }

    fn has_failed(&self, slot: ConverterSlot) -> bool {
        self.failed[self.logical[slot.0 as usize]]
    }

    fn mirror_draw(&mut self, _slot: ConverterSlot, _served: Power) -> Power {
        // The echo transform never mints a converter origin, so no class can
        // attribute consumption to one and `served` is always zero. Legacy
        // runs no converter mirror for the double either.
        Power::new::<watt>(0.)
    }
}

struct ScenarioDemand<'a> {
    watts: &'a [f64],
}

impl DemandTable for ScenarioDemand<'_> {
    fn demand(
        &mut self,
        slot: ConsumerSlot,
        _supply: ConsumerSupply,
        _context: &UpdateContext,
    ) -> Power {
        // One consumer per bus, indexed by bus slot order == consumer slot
        // order (consumers are declared in bus order; asserted in
        // build_spec).
        Power::new::<watt>(self.watts[slot.0 as usize])
    }
}

/// Bookkeeping-only controller: declares the contactor gates as produced so
/// spec validation accepts externally gated contactors; the oracle writes
/// those gate bits through `PowerGrid::set_gate` before each evaluate.
struct NoopController;

impl Controller for NoopController {
    fn update(
        &mut self,
        _view: &CircuitView,
        _inputs: &dyn Any,
        _gates: &mut GateWriter,
        _context: &UpdateContext,
    ) {
    }
}

struct NoInputs;
static NO_INPUTS: NoInputs = NoInputs;

// Narrow allow: UpdateContext::new is deprecated in favour of a test bed;
// the oracle only reads `delta()` and spinning up a SimulationTestBed per
// seed for a stub aircraft is unnecessary weight (same pattern as the
// `power::facade` tests).
#[allow(deprecated)]
fn update_context() -> UpdateContext {
    let mut provider = ElectricalIdentifierProvider::new();
    let mut registry: TestVariableRegistry = Default::default();
    let mut init_context = InitContext::new(Default::default(), &mut provider, &mut registry);

    UpdateContext::new(
        &mut init_context,
        Duration::from_millis(100),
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
        crate::shared::MachNumber(0.),
        Angle::new::<radian>(0.),
    )
}

// ---------------------------------------------------------------------------
// Spec construction (mirror-counted converter port ids, forward-referenced
// by from-edges declared before the converter's build)
// ---------------------------------------------------------------------------

struct SpecBuild {
    spec: CircuitSpec,
    bus_nodes: Vec<NodeId>,
    src_nodes: Vec<NodeId>,
    /// Converter port ids (indexed by converter slot): edges may reference
    /// ports **before** the converter's transform is declared, so these are
    /// predicted up-front from the operation order and asserted against the
    /// real allocations at each `Transform` registration.
    port_in: Vec<NodeId>,
    port_out: Vec<NodeId>,
    /// Declared [`ConverterSlot`] of each logical converter (slots are
    /// assigned in declaration order, which the shuffled transform order
    /// need not match; indexed by logical converter index).
    conv_slot: Vec<usize>,
    /// (contactor index, gate slot) in declaration order.
    gates: Vec<(usize, GateSlot)>,
    next_node: u32,
}

impl SpecBuild {
    fn endpoint(&self, ep: Ep) -> Endpoint {
        match ep {
            Ep::Bus(i) => Endpoint::Bus(self.bus_nodes[i]),
            Ep::Src(i) => Endpoint::SourceOutput(self.src_nodes[i]),
            Ep::ConvIn(c) => Endpoint::ConverterInput(self.port_in[c]),
            Ep::ConvOut(c) => Endpoint::ConverterOutput(self.port_out[c]),
        }
    }
}

/// Predict converter port node ids from the operation order: nodes are
/// allocated by `bus` (one), `source` (one) and `converter` (two, input
/// then output) registrations in declaration order; the mirror count must
/// match the spec exactly (asserted in [`build_spec`]).
fn predict_conv_ports(circuit: &Circuit) -> (Vec<u32>, Vec<u32>) {
    let mut sources = 0usize;
    let mut transforms = 0usize;
    let mut port_in = vec![0u32; circuit.converters];
    let mut port_out = vec![0u32; circuit.converters];
    let base = circuit.buses.len() as u32;
    for op in &circuit.ops {
        match *op {
            Op::Supply(_) => sources += 1,
            Op::Transform(c) => {
                port_in[c] = base + sources as u32 + 2 * transforms as u32;
                port_out[c] = port_in[c] + 1;
                transforms += 1;
            }
            _ => {}
        }
    }
    (port_in, port_out)
}

fn build_spec(circuit: &Circuit) -> SpecBuild {
    let (port_in, port_out) = predict_conv_ports(circuit);
    let mut build = SpecBuild {
        spec: CircuitSpec::new(),
        bus_nodes: Vec::new(),
        src_nodes: Vec::new(),
        port_in: port_in.iter().map(|&id| NodeId(id)).collect(),
        port_out: port_out.iter().map(|&id| NodeId(id)).collect(),
        conv_slot: vec![0; circuit.converters],
        gates: Vec::new(),
        next_node: 0,
    };

    for &bus_type in &circuit.buses {
        let node = build.spec.bus(bus_type);
        assert_eq!(node.id(), NodeId(build.next_node));
        build.next_node += 1;
        build.bus_nodes.push(node.id());
    }

    for op in &circuit.ops {
        match *op {
            Op::Supply(s) => {
                let name = format!("SRC{s}");
                let node = build.spec.source(&name, circuit.origins[s]);
                assert_eq!(node.id(), NodeId(build.next_node));
                build.next_node += 1;
                build.src_nodes.push(node.id());
            }
            Op::Wire { a, b } => {
                let (ea, eb) = (build.endpoint(a), build.endpoint(b));
                build.spec.wire(ea, eb);
            }
            Op::Contactor { a, b, index } => {
                let (ea, eb) = (build.endpoint(a), build.endpoint(b));
                let contactor = build
                    .spec
                    .contactor(&format!("CT{index}"))
                    .between(ea, eb)
                    .build();
                build.gates.push((index, contactor.gate()));
            }
            Op::Transform(c) => {
                // The converter reads/writes its own port nodes — the port
                // ids were predicted above; the dedicated port edges
                // (declared with the from/to endpoints) mirror the legacy
                // `flow(bus, tr)` / `flow(tr, bus)` calls.
                let in_id = build.port_in[c];
                let out_id = build.port_out[c];
                let handles = build
                    .spec
                    .converter(&format!("CNV{c}"))
                    .from(Endpoint::ConverterInput(in_id))
                    .to(Endpoint::ConverterOutput(out_id))
                    .build();
                assert_eq!(handles.input().id(), in_id);
                assert_eq!(handles.output().id(), out_id);
                build.conv_slot[c] = handles.slot().0 as usize;
                build.next_node += 2;
            }
        }
    }

    // Consumers: one per bus, in bus order (consumer slot == bus index —
    // relied on by the demand table and the legacy consumption feed).
    for (i, &bus_node) in build.bus_nodes.clone().iter().enumerate() {
        let consumer = build
            .spec
            .consumer(&format!("LDG{i}"))
            .on(Endpoint::Bus(bus_node))
            .build();
        assert_eq!(consumer.slot().0 as usize, i);
    }

    // One bookkeeping controller declaring every contactor gate as produced
    // (external gates; module docs).
    if !build.gates.is_empty() {
        let gate_slots: Vec<GateSlot> = build.gates.iter().map(|&(_, gate)| gate).collect();
        build
            .spec
            .controller("EXTERNAL_GATES", Box::new(NoopController), &[], &gate_slots);
    }

    // Mirror count and port kinds must line up exactly.
    assert_eq!(build.next_node as usize, build.spec.node_count());
    for (c, &in_id) in build.port_in.iter().enumerate() {
        let declared = ConverterSlot(build.conv_slot[c] as u32);
        assert!(matches!(
            build.spec.nodes()[in_id.0 as usize].kind,
            NodeKind::ConverterInput { converter } if converter == declared
        ));
        let out_id = build.port_out[c];
        assert!(matches!(
            build.spec.nodes()[out_id.0 as usize].kind,
            NodeKind::ConverterOutput { converter } if converter == declared
        ));
    }
    build
}

// ---------------------------------------------------------------------------
// The run
// ---------------------------------------------------------------------------

/// Coverage accumulated across the seed corpus.
#[derive(Default, Debug)]
struct Coverage {
    wire_only_cycles: usize,
    multi_source_merges: usize,
    converters: usize,
    failed_converters: usize,
    cut_ticks: usize,
}

/// The origin set the consumption comparison covers for every seed: all
/// source origins plus one per converter slot (they stay at zero in this
/// corpus — the echo never mints them — which is itself a checked property).
fn comparison_origins(circuit: &Circuit) -> Vec<PotentialOrigin> {
    let mut origins: Vec<PotentialOrigin> = circuit.origins.clone();
    for c in 0..circuit.converters {
        origins.push(PotentialOrigin::TransformerRectifier(c + 1));
    }
    origins
}

/// Compare the legacy potential against the facade's materialization and
/// the new Copy class potential; `Some(descriptive diff)` on any mismatch.
fn potential_diff(
    label: &str,
    legacy: &LegacyPotential,
    materialized: &LegacyPotential,
    class: super::Potential,
) -> Option<String> {
    let mut diffs = Vec::new();
    if legacy.is_powered() != materialized.is_powered() {
        diffs.push(format!(
            "{label}: is_powered legacy={} materialized={}",
            legacy.is_powered(),
            materialized.is_powered()
        ));
    }
    if legacy.is_powered() != class.is_powered() {
        diffs.push(format!(
            "{label}: is_powered legacy={} class={}",
            legacy.is_powered(),
            class.is_powered()
        ));
    }
    let legacy_raw = legacy.raw_volts();
    if legacy_raw.to_bits() != materialized.raw_volts().to_bits() {
        diffs.push(format!(
            "{label}: raw legacy={legacy_raw:?} materialized={:?}",
            materialized.raw_volts()
        ));
    }
    if legacy_raw.to_bits() != class.raw().get::<volt>().to_bits() {
        diffs.push(format!(
            "{label}: raw legacy={legacy_raw:?} class={:?}",
            class.raw().get::<volt>()
        ));
    }
    let legacy_origins = legacy.origins_vec();
    if legacy_origins != materialized.origins_vec() {
        diffs.push(format!(
            "{label}: origins legacy={legacy_origins:?} materialized={:?}",
            materialized.origins_vec()
        ));
    }
    let mut class_origins: Vec<PotentialOrigin> = class.origins().collect();
    class_origins.sort_by_key(|origin| origin.to_string());
    if legacy_origins != class_origins {
        diffs.push(format!(
            "{label}: origins legacy={legacy_origins:?} class={class_origins:?}"
        ));
    }
    if diffs.is_empty() {
        None
    } else {
        Some(diffs.join("; "))
    }
}

/// Full bus-state dump of both engines, appended to mismatch panics.
fn dump_buses(circuit: &Circuit, electricity: &Electricity, grid: &PowerGrid) -> String {
    let mut out = String::new();
    for &bus_type in &circuit.buses {
        let legacy = ElectricalBuses::potential_of(electricity, bus_type);
        let node = grid
            .bus_node(bus_type)
            .expect("generated bus is bound in the spec");
        let new = grid.materialized(node);
        let _ = writeln!(
            out,
            "  {bus_type}: legacy(powered={}, raw={:?}, origins={:?}) | new(powered={}, raw={:?}, origins={:?})",
            legacy.is_powered(),
            legacy.raw_volts(),
            legacy.origins_vec(),
            new.is_powered(),
            new.raw_volts(),
            new.origins_vec(),
        );
    }
    out
}

/// Compare one node (already identified by its legacy potential reference)
/// between the engines; panics with the full corpus context on mismatch.
fn compare_one(
    seed: u64,
    tick: usize,
    circuit: &Circuit,
    inputs: &TickInputs,
    electricity: &Electricity,
    grid: &PowerGrid,
    label: &str,
    legacy: &LegacyPotential,
    node: NodeId,
    coverage: &mut Coverage,
) {
    let materialized = grid.materialized(node);
    let class = grid.potential_of(node);
    coverage.multi_source_merges += (legacy.origins_vec().len() >= 3) as usize;
    if let Some(diff) = potential_diff(label, legacy, &materialized, class) {
        panic!(
            "oracle mismatch seed {seed} tick {tick}: {diff}\ncircuit:\n{}\ntick inputs: \
             {inputs:?}\nall buses:\n{}",
            circuit.desc,
            dump_buses(circuit, electricity, grid),
        );
    }
}

fn run_seed(seed: u64, coverage: &mut Coverage) {
    let circuit = generate_circuit(seed);
    let mut rng = XorShift64::new(seed ^ 0xDAA0_CEFE_24A2_4991);
    let ticks = generate_ticks(&mut rng, &circuit);

    coverage.converters += circuit.converters;
    coverage.wire_only_cycles += circuit.wire_only_cycle as usize;

    // ---- Legacy side: one Electricity for the whole run, pre_tick per tick.
    let mut electricity = Electricity::new();
    let bus_ids: Vec<ElectricalElementIdentifier> = circuit
        .buses
        .iter()
        .map(|&bt| electricity.next_electrical_identifier_for_bus(bt))
        .collect();
    let src_ids: Vec<ElectricalElementIdentifier> = circuit
        .origins
        .iter()
        .map(|_| electricity.next_electrical_identifier())
        .collect();
    let contactor_ids: Vec<ElectricalElementIdentifier> = (0..circuit.contactors)
        .map(|_| electricity.next_electrical_identifier())
        .collect();
    let conv_ids: Vec<(ElectricalElementIdentifier, ElectricalElementIdentifier)> = (0..circuit
        .converters)
        .map(|_| {
            (
                electricity.next_electrical_identifier(),
                electricity.next_electrical_identifier(),
            )
        })
        .collect();

    // ---- New side.
    let build = build_spec(&circuit);
    if let Err(errors) = compile(&build.spec) {
        panic!(
            "oracle seed {seed}: compile rejected generator output — generator invariant \
             violated or compiler bug:\n{errors:?}\ncircuit:\n{}",
            circuit.desc
        );
    }

    let mut bindings: Vec<(ElectricalElementIdentifier, NodeId)> = Vec::new();
    for (&bus_id, &node) in bus_ids.iter().zip(&build.bus_nodes) {
        bindings.push((bus_id, node));
    }
    for (&src_id, &node) in src_ids.iter().zip(&build.src_nodes) {
        bindings.push((src_id, node));
    }
    for (c, &(in_id, out_id)) in conv_ids.iter().enumerate() {
        bindings.push((in_id, build.port_in[c]));
        bindings.push((out_id, build.port_out[c]));
    }
    // Runtime slots are declaration-ordered; map them back to the logical
    // converter indices the tick scenario is drawn for.
    let mut logical_by_slot = vec![0usize; circuit.converters];
    for (c, &slot) in build.conv_slot.iter().enumerate() {
        logical_by_slot[slot] = c;
    }
    let converter_origins: Vec<PotentialOrigin> = logical_by_slot
        .iter()
        .map(|&c| PotentialOrigin::TransformerRectifier(c + 1))
        .collect();
    let controllers: Vec<Box<dyn Controller>> = if build.gates.is_empty() {
        vec![]
    } else {
        vec![Box::new(NoopController)]
    };
    let mut grid = PowerGrid::new(&build.spec, &converter_origins, controllers, &bindings);
    let context = update_context();
    let node_count = build.spec.node_count();

    // ---- Ticks.
    for (t, inputs) in ticks.iter().enumerate() {
        // Legacy: pre_tick → forward ops, in the shared declaration order.
        electricity.pre_tick();
        for op in &circuit.ops {
            match *op {
                Op::Supply(s) => electricity.supplied_by(&RawSource {
                    id: src_ids[s],
                    origin: circuit.origins[s],
                    on: inputs.on[s],
                    volts: inputs.volts[s],
                }),
                Op::Wire { a, b } => {
                    electricity.flow(
                        &raw_element(a, &bus_ids, &src_ids, &conv_ids, inputs),
                        &raw_element(b, &bus_ids, &src_ids, &conv_ids, inputs),
                    );
                }
                Op::Contactor { a, b, index } => {
                    // Contactor element between the endpoints: two flows
                    // through it, both skipped while it is non-conductive —
                    // the legacy shape of a gated edge (invariant 5).
                    let contactor = RawElement {
                        input: contactor_ids[index],
                        output: contactor_ids[index],
                        conductive: inputs.gates[index],
                    };
                    electricity.flow(
                        &raw_element(a, &bus_ids, &src_ids, &conv_ids, inputs),
                        &contactor,
                    );
                    electricity.flow(
                        &contactor,
                        &raw_element(b, &bus_ids, &src_ids, &conv_ids, inputs),
                    );
                }
                Op::Transform(c) => {
                    // Failure = the transform_in call is skipped this tick
                    // (invariant 6).
                    if inputs.failed[c] {
                        coverage.failed_converters += 1;
                        continue;
                    }
                    electricity.transform_in(&RawTransformer {
                        input: conv_ids[c].0,
                        output: conv_ids[c].1,
                    });
                }
            }
        }

        // New engine: external gate bits, node cuts, evaluate.
        for &(index, gate) in &build.gates {
            grid.set_gate(gate, inputs.gates[index]);
        }
        let mut cuts = vec![false; node_count];
        for (i, &node) in build.bus_nodes.iter().enumerate() {
            if inputs.cut[i] {
                cuts[node.0 as usize] = true;
                coverage.cut_ticks += 1;
            }
        }
        {
            let mut sources = ScenarioSources {
                origins: &circuit.origins,
                inputs,
            };
            let mut converters = ScenarioConverters {
                failed: &inputs.failed,
                logical: &logical_by_slot,
            };
            let mut demand = ScenarioDemand {
                watts: &inputs.watts,
            };
            let tick = PowerTick {
                sources: &mut sources,
                converters: &mut converters,
                consumers: &mut demand,
                inputs: &NO_INPUTS,
                commands: BreakerCommands::none(),
                node_cuts: NodeCutBits::new(&cuts),
            };
            grid.evaluate(tick, &context);
        }

        // Legacy consumption, in compiled-plan consumer order, with the same
        // wattages (invariant 7).
        for step in &grid.plan().consumption {
            if let ConsumptionStep::Consumer { consumer, .. } = *step {
                let bus = consumer.0 as usize;
                ConsumePower::consume_from_bus(
                    &mut electricity,
                    circuit.buses[bus],
                    Power::new::<watt>(inputs.watts[bus]),
                );
            }
        }

        // ---- Comparison: every bus, every source node, every port node.
        for (i, &bus_type) in circuit.buses.iter().enumerate() {
            let legacy = ElectricalBuses::potential_of(&electricity, bus_type);
            compare_one(
                seed,
                t,
                &circuit,
                inputs,
                &electricity,
                &grid,
                &format!("bus {bus_type}"),
                &legacy,
                build.bus_nodes[i],
                coverage,
            );
        }
        for (s, &src_id) in src_ids.iter().enumerate() {
            let legacy = electricity.output_of(&RawSource {
                id: src_id,
                origin: circuit.origins[s],
                on: inputs.on[s],
                volts: inputs.volts[s],
            });
            compare_one(
                seed,
                t,
                &circuit,
                inputs,
                &electricity,
                &grid,
                &format!("source {}", circuit.origins[s]),
                &legacy,
                build.src_nodes[s],
                coverage,
            );
        }
        for (c, &(in_id, out_id)) in conv_ids.iter().enumerate() {
            let transformer = RawTransformer {
                input: in_id,
                output: out_id,
            };
            let legacy_input = electricity.input_of(&transformer);
            compare_one(
                seed,
                t,
                &circuit,
                inputs,
                &electricity,
                &grid,
                &format!("converter {c} input port"),
                &legacy_input,
                build.port_in[c],
                coverage,
            );
            let legacy_output = electricity.output_of(&transformer);
            compare_one(
                seed,
                t,
                &circuit,
                inputs,
                &electricity,
                &grid,
                &format!("converter {c} output port"),
                &legacy_output,
                build.port_out[c],
                coverage,
            );
        }

        // ---- Per-origin consumption, bit-for-bit (f64 to_bits).
        for origin in comparison_origins(&circuit) {
            let legacy = PowerConsumptionReport::total_consumption_of(&electricity, origin);
            let new = PowerConsumptionReport::total_consumption_of(&grid, origin);
            if legacy.get::<watt>().to_bits() != new.get::<watt>().to_bits() {
                panic!(
                    "oracle mismatch seed {seed} tick {t}: consumption of {origin}\n\
                     legacy={:?}W new={:?}W\ncircuit:\n{}\ntick inputs: {inputs:?}",
                    legacy.get::<watt>(),
                    new.get::<watt>(),
                    circuit.desc,
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[test]
fn differential_oracle_200_seeds() {
    let mut coverage = Coverage::default();
    for seed in 1..=200u64 {
        run_seed(seed, &mut coverage);
    }
    // The corpus must actually have exercised the interesting shapes.
    assert!(
        coverage.wire_only_cycles >= 1,
        "corpus produced no wire-only cycle: {coverage:?}"
    );
    assert!(
        coverage.multi_source_merges >= 1,
        "corpus produced no node with ≥3 merged origins: {coverage:?}"
    );
    assert!(
        coverage.converters >= 1,
        "corpus produced no converter: {coverage:?}"
    );
    assert!(
        coverage.cut_ticks >= 1,
        "corpus produced no bus cut: {coverage:?}"
    );
    assert!(
        coverage.failed_converters >= 1,
        "corpus produced no converter failure tick: {coverage:?}"
    );
    println!("oracle coverage: {coverage:?}");
}

#[test]
fn differential_oracle_single_seed_debug() {
    // Small deterministic entry point for debugging a single scenario.
    let mut coverage = Coverage::default();
    run_seed(1, &mut coverage);
    run_seed(2, &mut coverage);
    run_seed(3, &mut coverage);
}
