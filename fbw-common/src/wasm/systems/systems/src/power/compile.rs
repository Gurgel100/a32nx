//! Layer 2 — the graph compiler.
//!
//! Runs once after aircraft construction. Validates the description, builds the
//! combined graph (propagation edges + control edges from declared predicate
//! reads), verifies with Kahn topological sort where well-defined and Tarjan
//! SCC that every cycle through directed converter edges carries an explicit
//! pin, and emits the [`crate::power::plan::CompiledPlan`]: one linear per-tick
//! program, the reverse-consumption schedule, and the export table.
//!
//! This module is implemented in milestone M2; see the rewrite plan §3.2.
//!
//! # Pipeline (plan §3.2)
//!
//! 1. **Validate** ([`CircuitSpec::validate`], §3.2.1). Every [`SpecError`] is
//!    propagated as [`CompileError::SpecValidation`]; the remaining phases are
//!    skipped while the description is invalid (their findings would be noise).
//! 2. **Emit the forward program** (§3.2.4): the *declared* action order of
//!    [`CircuitSpec::program`] is translated 1:1 into [`Step`]s — `Inject`,
//!    `Union{left,right,gate}`, `Transform`, `Coil`, `Controller`. The declared
//!    order is the replay ladder that preserves today's interleaved
//!    `flow`/`supplied_by`/`transform_in` semantics (semantic invariant 1); the
//!    compiler **never reorders** — "SCC/topo demoted to derivation+validation;
//!    pins carry order semantics" (plan §8 decision log).
//! 3. **Combined graph + validation** (§3.2.2/3): the propagation graph carries
//!    bidirectional union edges (wires, contactors, breakers) and directed
//!    converter edges (`from` node → `to` node). Control edges run from a
//!    node's class-producing actions into every coil/controller whose declared
//!    `reads` name that node; the compiler derives them for **diagnostics**
//!    (they are reported alongside [`CompileError::UnpinnedConverterCycle`]),
//!    never as ordering input — the pin declares ordering, not the graph.
//!    - **Tarjan SCC**: SCCs containing no directed converter edge are
//!      wire-level and fine. Every SCC containing at least one converter edge
//!      is a *converter cycle* (the AC1→TR1→…→STATINV→AC ESS class, plan §2
//!      fact 3) and must be broken by at least one
//!      [`eval_after`](CircuitSpec::eval_after) pin whose subject and anchor
//!      actions both act on nodes of that SCC — pins are how the description
//!      honestly encodes today's selective one-tick lags; an unpinned one is
//!      [`CompileError::UnpinnedConverterCycle`].
//!    - **Kahn topological sort**: where the propagation graph is a DAG (the
//!      nodes outside cyclic SCCs; nodes inside SCCs are skipped), the
//!      declared order must be a topological order of it: a converter reading
//!      a node is declared after every converter writing it, or the lag is
//!      sanctioned by an explicit pin between the two actions
//!      ([`CompileError::DeclarationOrderNotTopological`], informational
//!      grade). Kahn is derivation + validation only — never reorder.
//! 4. **Pin consistency**: every [`SequencePin`] (subject after anchor) must
//!    hold in the emitted order, or [`CompileError::PinOrderViolation`] is
//!    reported — the aircraft author moves the declaration; the compiler never
//!    reorders (§3.2.3).
//! 5. **Reverse-consumption schedule** (§3.2.5): sub-phase (a) lists every
//!    consumer in **reverse declared order**, followed by `SampleBreaker` for
//!    each breaker in declaration order once all consumer steps have run and
//!    branch totals are complete; sub-phase (b) `converter_mirrors` lists
//!    converter slots in **declaration order**, mirroring the legacy visitor
//!    registration order TR1, TR2, TR-ESS, STATINV — load-bearing, semantic
//!    invariant 4.
//! 6. **Export table** (§3.2.6): buses (`node → ElectricalBusType`), contactor
//!    gates (composite names such as `10KA_AND_5KA` included) and breaker
//!    slots; plus **invariant lowering**: every
//!    [`CircuitSpec::never_both_closed`] declaration becomes an
//!    [`InvariantCheck`] the runtime evaluates at the end of each program run.
//!
//! # Flat data (§3.2.7)
//!
//! The emitted plan stores only `Vec`s indexed by dense ids — no
//! `HashMap`/`HashSet` in the output. Analysis temporaries use vec-indexed
//! bitsets.
//!
//! # Notes for the M3 runtime integrator
//!
//! * The plan carries no gate *initial states*: contactors start open and
//!   breakers start closed by runtime convention; the plan only fixes table
//!   widths ([`CompiledPlan::gate_count`]).
//! * `Step::Union` preserves the legacy `flow` from-side in `left` (merge
//!   order is semantics, semantic invariant 2); gate reads happen at the step,
//!   bus-failure node cuts block the union (invariant 6).
//! * `Step::Transform` reads its converter's input class at the step position
//!   (invariant 3); backfeed through the output node stays possible because
//!   converter ports are ordinary union-find members.
//! * The forward program index space equals the spec's action `sequence`
//!   space (0-based, dense); relays/converters/breakers keep their spec slots.

use std::fmt;

use super::ids::{ConverterSlot, GateSlot, NodeId};
use super::plan::{
    CompiledPlan, ConsumptionStep, ExportTable, InvariantCheck, InvariantKind, Step,
};
use super::spec::{
    ActionRef, CircuitSpec, ConverterDecl, NodeKind, ProgramAction, SequencePin, SpecElement,
    SpecError,
};

/// A compilation failure of the circuit description (plan §3.2).
///
/// [`compile`] collects **all** findings rather than stopping at the first,
/// mirroring [`CircuitSpec::validate`]'s behaviour.
#[derive(Debug, Clone, PartialEq)]
pub enum CompileError {
    /// A description-validation failure reported by [`CircuitSpec::validate`]
    /// (plan §3.2.1), passed through unchanged.
    SpecValidation(SpecError),
    /// A sequence pin requires `subject` after `anchor`, but the declared
    /// order does not place it there (plan §3.2.3). The author must move the
    /// declaration; the compiler never reorders.
    PinOrderViolation {
        /// Label of the pinned subject action.
        subject: String,
        /// Label of the pinned anchor action.
        anchor: String,
        /// The pin's citation of the today-code behavior it preserves.
        cite: &'static str,
    },
    /// A pin names an action that was never registered (e.g. a transform of a
    /// converter that was never built, or an unknown slot) — the ordering it
    /// asserts cannot be checked against the emitted program.
    PinReferencesUnregisteredAction {
        /// Human-readable description of the offending pin.
        pin: String,
    },
    /// A directed cycle through at least one converter transform with no pin
    /// breaking it (plan §3.2.3, semantic invariant 3).
    UnpinnedConverterCycle {
        /// Names of the nodes in the cycle (deterministic order).
        nodes: Vec<String>,
        /// Spec names of the converters whose directed edges lie in the cycle.
        converters: Vec<String>,
        /// Control-edge diagnostics: relays/controllers whose declared reads
        /// touch the cycle (they observe its state at their program position).
        control_reads: Vec<String>,
    },
    /// Informational-grade finding: the declared order is not a topological
    /// order of the acyclic part of the propagation graph, so the earlier
    /// declared action reads a class one tick late (plan §3.2.3). Move the
    /// declaration or sanction the lag with an explicit pin.
    DeclarationOrderNotTopological {
        /// Label of the action declared too early (the reader).
        action: String,
        /// Label of the action it must follow (the writer feeding its node).
        required_after: String,
        /// Spec name of the converter that writes the read node.
        converter: String,
    },
    /// An invariant (plan §3.2.6) references a gate slot outside the gate
    /// table.
    InvariantGateOutOfRange {
        /// Name of the offending invariant declaration.
        invariant: &'static str,
        /// The out-of-range gate slot.
        gate: GateSlot,
        /// Number of gates in the compiled gate table.
        gate_count: usize,
    },
}

impl fmt::Display for CompileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CompileError::SpecValidation(err) => write!(f, "spec validation: {err}"),
            CompileError::PinOrderViolation { subject, anchor, cite } => write!(
                f,
                "sequence pin violated: '{subject}' is not declared after its anchor '{anchor}' (pin cite: \"{cite}\"). The compiler never reorders (plan §3.2.3) — move the declaration so the subject follows the anchor"
            ),
            CompileError::PinReferencesUnregisteredAction { pin } => write!(
                f,
                "sequence pin {pin} references an action that was never registered: pins may only name built elements whose actions occupy a program position"
            ),
            CompileError::UnpinnedConverterCycle {
                nodes,
                converters,
                control_reads,
            } => {
                write!(
                    f,
                    "unpinned converter cycle over nodes [{}] through converter(s) [{}]: ",
                    nodes.join(", "),
                    converters.join(", ")
                )?;
                f.write_str(
                    "a directed cycle through a converter transform must carry at least one eval_after pin whose subject and anchor act on nodes of the cycle. Pins are how the description honestly encodes today's selective one-tick lags (plan §2 fact 3: TR never transforms static-inverter backfeed, alternating_current.rs:139 vs 195-207); collapsing such a cycle to a fixpoint would change results (plan §3.2.3)",
                )?;
                if !control_reads.is_empty() {
                    write!(
                        f,
                        "; control edges into the cycle: {}",
                        control_reads.join("; ")
                    )?;
                }
                Ok(())
            }
            CompileError::DeclarationOrderNotTopological {
                action,
                required_after,
                converter,
            } => write!(
                f,
                "declaration order is not a topological order of the propagation graph: '{action}' is declared before '{required_after}', but '{required_after}' (converter '{converter}') writes the class '{action}' reads, so '{action}' reads it one tick late. Move the declaration or sanction the lag with an explicit eval_after pin — Kahn is derivation + validation only, the compiler never reorders (plan §3.2.3)"
            ),
            CompileError::InvariantGateOutOfRange {
                invariant,
                gate,
                gate_count,
            } => write!(
                f,
                "invariant '{invariant}' references gate slot {} outside the gate table ({gate_count} gate(s) compiled)",
                gate.0
            ),
        }
    }
}

impl std::error::Error for CompileError {}

/// Compiles a circuit description into the inert per-tick program (plan §3.2).
///
/// The emitted forward program is the spec's **declared** action order
/// ([`CircuitSpec::program`]) translated 1:1 into [`Step`]s; the declaration,
/// not the graph, carries the semantics (semantic invariant 1). The graph
/// analysis (Tarjan SCC + Kahn over the propagation graph, control edges from
/// declared reads) *validates* the description — it never reorders (plan §8
/// decision log). Deterministic: the same spec always compiles to a
/// structurally identical plan.
///
/// Errors are collected, not short-circuited: [`SpecError`]s from
/// [`CircuitSpec::validate`] abort further analysis (§3.2.1), while pin,
/// cycle, topological and invariant findings are all reported in one [`Vec`].
pub fn compile(spec: &CircuitSpec) -> Result<CompiledPlan, Vec<CompileError>> {
    // §3.2.1 — validate first; findings on an invalid description are noise.
    if let Err(spec_errors) = spec.validate() {
        return Err(spec_errors
            .into_iter()
            .map(CompileError::SpecValidation)
            .collect());
    }

    // §3.2.4 — the declared order is the emitted ladder (fact 1); built before
    // the checks so their labels refer to the emitted program.
    let program = emit_program(spec);

    // §3.2.2 — combined graph; §3.2.3 — pins, Tarjan SCC + Kahn validation.
    let graph = propagation_graph(spec);
    let components = tarjan_sccs(&graph);
    let orderable = orderable_nodes(&components, &graph);

    let mut errors = check_sequence_pins(spec);
    errors.extend(check_converter_cycles(spec, &components));
    errors.extend(check_topological_order(spec, &graph, &orderable));
    let invariants = lower_invariants(spec, &mut errors);

    if !errors.is_empty() {
        return Err(errors);
    }

    debug_assert_eq!(program.len(), spec.program().len());

    Ok(CompiledPlan {
        node_count: spec.node_count(),
        program,
        consumption: build_consumption_schedule(spec),
        converter_mirrors: build_converter_mirrors(spec),
        gate_count: spec.gate_count(),
        exports: build_export_table(spec),
        invariants,
    })
}

// ---------------------------------------------------------------------------
// Program emission (plan §3.2.4/5/6)
// ---------------------------------------------------------------------------

/// Translates the spec's declared program 1:1 into [`Step`]s (plan §3.2.4).
///
/// The declared order is the replay ladder preserving today's interleaved
/// control (semantic invariant 1); no sorting, no re-anchoring. A `Union`
/// action whose edge is missing cannot happen — the spec pushes the edge and
/// its action together with `WireId` equal to the edge-table index — so a
/// dangling action would be skipped rather than panicking.
fn emit_program(spec: &CircuitSpec) -> Vec<Step> {
    spec.program()
        .iter()
        .filter_map(|scheduled| match scheduled.action {
            ProgramAction::Inject { source, node } => Some(Step::Inject { source, node }),
            ProgramAction::Union { edge } => spec
                .edges()
                .iter()
                .find(|candidate| candidate.id == edge)
                .map(|decl| Step::Union {
                    left: decl.left,
                    right: decl.right,
                    gate: decl.gate,
                }),
            ProgramAction::Transform { converter } => Some(Step::Transform { converter }),
            ProgramAction::Coil { relay } => Some(Step::Coil { relay }),
            ProgramAction::Controller { controller } => Some(Step::Controller { controller }),
        })
        .collect()
}

/// Reverse region, sub-phase (a) (plan §3.2.5): every consumer in **reverse
/// declared order**, then each breaker's sample once all consumer steps have
/// run and branch totals are complete (declaration order).
fn build_consumption_schedule(spec: &CircuitSpec) -> Vec<ConsumptionStep> {
    let mut steps = Vec::with_capacity(spec.consumers().len() + spec.breakers().len());
    for consumer in spec.consumers().iter().rev() {
        // Unattached consumers fail `validate()` (§3.2.1), which ran first;
        // the guard only keeps this function total.
        if let Some(node) = consumer.node {
            steps.push(ConsumptionStep::Consumer {
                consumer: consumer.slot,
                node,
            });
        }
    }
    for breaker in spec.breakers() {
        steps.push(ConsumptionStep::SampleBreaker {
            breaker: breaker.slot,
        });
    }
    steps
}

/// Reverse region, sub-phase (b) (plan §3.2.5): converter mirrors in spec
/// **declaration order**.
///
/// Load-bearing (semantic invariant 4): the order mirrors the legacy
/// `consume_power_in_converters` visitor registration TR1, TR2, TR-ESS,
/// STATINV, whose mirror-vs-mirror interleaving over shared origin pools
/// today excludes the STATINV increment from TR upstream draw. Aircraft specs
/// declare converters in that order (contract note, "M1 landed").
fn build_converter_mirrors(spec: &CircuitSpec) -> Vec<ConverterSlot> {
    spec.converters()
        .iter()
        .filter(|converter| converter.built)
        .map(|converter| converter.slot)
        .collect()
}

/// Export table (plan §3.2.6): the LVar/discrete name bindings. Sub/Virtual
/// bus suppression is a facade concern (§3.6.4), so **all** bus nodes are
/// listed, in node-id order; contactor names (composite included) and breaker
/// names flow verbatim.
fn build_export_table(spec: &CircuitSpec) -> ExportTable {
    ExportTable {
        buses: spec
            .nodes()
            .iter()
            .filter_map(|node| match node.kind {
                NodeKind::Bus { bus_type } => Some((node.id, bus_type)),
                _ => None,
            })
            .collect(),
        contactors: spec
            .contactors()
            .iter()
            .map(|contactor| (contactor.gate, contactor.name.clone()))
            .collect(),
        breakers: spec
            .breakers()
            .iter()
            .map(|breaker| (breaker.slot, breaker.name.clone()))
            .collect(),
    }
}

/// Lowers declared [`never_both_closed`](CircuitSpec::never_both_closed)
/// invariants into [`InvariantCheck`]s (plan §3.2.6); out-of-range gate slots
/// are reported, never silently dropped.
fn lower_invariants(spec: &CircuitSpec, errors: &mut Vec<CompileError>) -> Vec<InvariantCheck> {
    let gate_count = spec.gate_count();
    spec.invariants()
        .iter()
        .map(|decl| {
            for gate in [decl.first, decl.second] {
                if gate.0 as usize >= gate_count {
                    errors.push(CompileError::InvariantGateOutOfRange {
                        invariant: decl.name,
                        gate,
                        gate_count,
                    });
                }
            }
            InvariantCheck {
                name: decl.name,
                first: decl.first,
                second: decl.second,
                kind: InvariantKind::NeverBothClosed,
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Combined graph (plan §3.2.2)
// ---------------------------------------------------------------------------

/// Directed adjacency of the propagation graph over nodes: union edges are
/// bidirectional (wires, contactors, breakers), converter transform edges go
/// `from` node → `to` node (potential is *created* at the output; the port
/// nodes themselves stay ordinary union-find members — invariant 6).
///
/// Adjacency lists are sorted and deduplicated so every downstream analysis
/// (Tarjan, Kahn) is deterministic.
fn propagation_graph(spec: &CircuitSpec) -> Vec<Vec<usize>> {
    let mut adjacency = vec![Vec::new(); spec.node_count()];
    let mut add_edge = |from: NodeId, to: NodeId| {
        if let Some(list) = adjacency.get_mut(from.0 as usize) {
            let to = to.0 as usize;
            if !list.contains(&to) {
                list.push(to);
            }
        }
    };
    for edge in spec.edges() {
        add_edge(edge.left, edge.right);
        add_edge(edge.right, edge.left);
    }
    for converter in spec.converters() {
        if let (Some(from), Some(to)) = (converter.from, converter.to) {
            add_edge(from.node_id(), to.node_id());
        }
    }
    for list in &mut adjacency {
        list.sort_unstable();
    }
    adjacency
}

/// Iterative Tarjan strongly-connected-components algorithm (iterating keeps
/// deep wiring ladders off the native stack). Deterministic: roots and
/// neighbours are visited in ascending node order; components are returned in
/// discovery order with members sorted.
fn tarjan_sccs(adjacency: &[Vec<usize>]) -> Vec<Vec<usize>> {
    let node_count = adjacency.len();
    let mut index = vec![usize::MAX; node_count];
    let mut lowlink = vec![0usize; node_count];
    let mut on_stack = vec![false; node_count];
    let mut stack: Vec<usize> = Vec::new();
    // Each frame is `[node, next neighbour index]`.
    let mut frames: Vec<[usize; 2]> = Vec::new();
    let mut next_index = 0usize;
    let mut components: Vec<Vec<usize>> = Vec::new();

    for root in 0..node_count {
        if index[root] != usize::MAX {
            continue;
        }
        index[root] = next_index;
        lowlink[root] = next_index;
        next_index += 1;
        stack.push(root);
        on_stack[root] = true;
        frames.push([root, 0]);

        while let Some([v, next]) = frames.last().copied() {
            if next < adjacency[v].len() {
                let w = adjacency[v][next];
                frames.last_mut().expect("frame present")[1] = next + 1;
                if index[w] == usize::MAX {
                    index[w] = next_index;
                    lowlink[w] = next_index;
                    next_index += 1;
                    stack.push(w);
                    on_stack[w] = true;
                    frames.push([w, 0]);
                } else if on_stack[w] {
                    lowlink[v] = lowlink[v].min(index[w]);
                }
            } else {
                frames.pop();
                if let Some(parent) = frames.last() {
                    let p = parent[0];
                    lowlink[p] = lowlink[p].min(lowlink[v]);
                }
                if lowlink[v] == index[v] {
                    let mut component = Vec::new();
                    loop {
                        let w = stack.pop().expect("Tarjan stack contains v");
                        on_stack[w] = false;
                        component.push(w);
                        if w == v {
                            break;
                        }
                    }
                    component.sort_unstable();
                    components.push(component);
                }
            }
        }
    }
    components
}

/// Nodes with a well-defined topological position: nodes inside a multi-node
/// SCC, or with a self-edge, are cyclic and skipped by the declared-order
/// check (plan §3.2.3 — "when the graph has cycles, skip this check for nodes
/// in SCCs").
fn orderable_nodes(components: &[Vec<usize>], adjacency: &[Vec<usize>]) -> Vec<bool> {
    let mut orderable = vec![true; adjacency.len()];
    for component in components {
        if component.len() > 1 {
            for &member in component {
                orderable[member] = false;
            }
        } else if let Some(&single) = component.first() {
            if adjacency[single].contains(&single) {
                orderable[single] = false;
            }
        }
    }
    orderable
}

/// Kahn topological sort of the nodes marked `orderable`, using only edges
/// between orderable nodes (deterministic: smallest node id first). Returns
/// `None` if the induced subgraph is not a DAG — impossible by construction
/// (any cycle there would form an SCC), the caller falls back defensively.
fn kahn_order(orderable: &[bool], adjacency: &[Vec<usize>]) -> Option<Vec<usize>> {
    let mut indegree = vec![0usize; adjacency.len()];
    for (u, list) in adjacency.iter().enumerate() {
        if !orderable[u] {
            continue;
        }
        for &w in list {
            if orderable[w] {
                indegree[w] += 1;
            }
        }
    }
    let mut ready: std::collections::BinaryHeap<std::cmp::Reverse<usize>> = (0..adjacency.len())
        .filter(|&u| orderable[u] && indegree[u] == 0)
        .map(std::cmp::Reverse)
        .collect();
    let mut order = Vec::new();
    while let Some(std::cmp::Reverse(u)) = ready.pop() {
        order.push(u);
        for &w in &adjacency[u] {
            if !orderable[w] {
                continue;
            }
            indegree[w] -= 1;
            if indegree[w] == 0 {
                ready.push(std::cmp::Reverse(w));
            }
        }
    }
    (order.len() == orderable.iter().filter(|&&ordered| ordered).count()).then_some(order)
}

// ---------------------------------------------------------------------------
// Validation phases (plan §3.2.3)
// ---------------------------------------------------------------------------

/// Pin consistency: every [`SequencePin`] asserts subject-after-anchor; the
/// emitted order is the declared order, so the pin must hold there
/// (plan §3.2.3). Violations are the author's to fix — the compiler never
/// reorders.
fn check_sequence_pins(spec: &CircuitSpec) -> Vec<CompileError> {
    let mut errors = Vec::new();
    for pin in spec.pins() {
        let subject = spec.action_sequence(pin.subject);
        let anchor = spec.action_sequence(pin.anchor);
        match (subject, anchor) {
            (Some(subject), Some(anchor)) if subject > anchor => {}
            (Some(_), Some(_)) => errors.push(CompileError::PinOrderViolation {
                subject: action_label(spec, pin.subject),
                anchor: action_label(spec, pin.anchor),
                cite: pin.cite,
            }),
            _ => errors.push(CompileError::PinReferencesUnregisteredAction {
                pin: format!(
                    "'{}' after '{}'",
                    action_label(spec, pin.subject),
                    action_label(spec, pin.anchor)
                ),
            }),
        }
    }
    errors
}

/// Tarjan-based converter-cycle validation (plan §3.2.3).
///
/// SCCs without a converter edge are wire-level and fine — a wire loop is
/// solved by the union ladder. An SCC containing a directed converter edge is
/// a *converter cycle* and must be broken by a pin whose subject and anchor
/// actions both act on nodes of the cycle (see [`action_nodes`] for what an
/// action acts on). Control edges (relays/controllers reading cycle nodes)
/// accompany the error as diagnostics.
fn check_converter_cycles(spec: &CircuitSpec, components: &[Vec<usize>]) -> Vec<CompileError> {
    let mut errors = Vec::new();
    for component in components {
        let bits = membership_bits(component, spec.node_count());
        let converters_in_cycle: Vec<String> = spec
            .converters()
            .iter()
            .filter(|converter| {
                let reads_cycle = converter
                    .from
                    .is_some_and(|from| touches(&bits, from.node_id()));
                let writes_cycle = converter.to.is_some_and(|to| touches(&bits, to.node_id()));
                reads_cycle && writes_cycle
            })
            .map(|converter| converter.name.clone())
            .collect();
        if converters_in_cycle.is_empty() {
            // Wire-level SCC: fine without pins (plan §3.2.3).
            continue;
        }
        let broken = spec
            .pins()
            .iter()
            .any(|pin| pin_breaks_cycle(spec, pin, &bits));
        if broken {
            continue;
        }
        errors.push(CompileError::UnpinnedConverterCycle {
            nodes: component
                .iter()
                .map(|&member| node_name(spec, NodeId(member as u32)))
                .collect(),
            converters: converters_in_cycle,
            control_reads: control_reads_touching(spec, &bits),
        });
    }
    errors
}

/// Kahn/declared-order validation (plan §3.2.3).
///
/// The induced graph over `orderable` nodes is a DAG (cycles are exactly the
/// skipped nodes), so Kahn yields a node order; the declared action order must
/// *extend* it. Only directed transform edges can connect orderable nodes
/// (a union's endpoint pair forms a bidirectional 2-cycle and is inside an
/// SCC), so this reduces to: for every orderable node, each converter writing
/// it is declared before each converter reading it — otherwise the reader
/// sees the writer's increment one tick late, which is legal only when an
/// explicit pin between the two actions sanctions it (pins carry order
/// semantics). Informational grade: reported, never auto-fixed.
fn check_topological_order(
    spec: &CircuitSpec,
    adjacency: &[Vec<usize>],
    orderable: &[bool],
) -> Vec<CompileError> {
    let positions = program_positions(spec);
    let sanctioned = sanctioned_action_pairs(spec, &positions);
    // Deterministic visit order: the Kahn order of the acyclic part, ascending
    // as a (never-taken-while-valid) fallback.
    let visit_order =
        kahn_order(orderable, adjacency).unwrap_or_else(|| (0..orderable.len()).collect());

    let mut errors = Vec::new();
    let mut reported: Vec<(usize, usize)> = Vec::new();
    for &node_index in &visit_order {
        if !orderable[node_index] {
            continue;
        }
        let node = NodeId(node_index as u32);
        let writers: Vec<&ConverterDecl> = spec
            .converters()
            .iter()
            .filter(|converter| converter.to.is_some_and(|to| to.node_id() == node))
            .collect();
        let readers: Vec<&ConverterDecl> = spec
            .converters()
            .iter()
            .filter(|converter| converter.from.is_some_and(|from| from.node_id() == node))
            .collect();
        for writer in &writers {
            for reader in &readers {
                if writer.slot == reader.slot {
                    continue;
                }
                let (Some(writer_pos), Some(reader_pos)) = (
                    converter_position(writer, &positions),
                    converter_position(reader, &positions),
                ) else {
                    continue;
                };
                if writer_pos <= reader_pos || is_sanctioned(&sanctioned, writer_pos, reader_pos) {
                    continue;
                }
                let key = (writer_pos, reader_pos);
                if reported.contains(&key) {
                    continue;
                }
                reported.push(key);
                errors.push(CompileError::DeclarationOrderNotTopological {
                    action: format!("transform({})", reader.name),
                    required_after: format!("transform({})", writer.name),
                    converter: writer.name.clone(),
                });
            }
        }
    }
    errors
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Vec-indexed bitset for SCC membership (no hash sets; plan §3.2.7).
fn membership_bits(component: &[usize], node_count: usize) -> Vec<bool> {
    let mut bits = vec![false; node_count];
    for &member in component {
        if member < node_count {
            bits[member] = true;
        }
    }
    bits
}

#[inline]
fn touches(bits: &[bool], node: NodeId) -> bool {
    bits.get(node.0 as usize).copied().unwrap_or(false)
}

/// The nodes an action acts on — the pin-breaking membership rule of
/// [`check_converter_cycles`] (plan §3.2.3): an `Inject` acts on its
/// injection node, a `Union` on both edge endpoints, a `Transform` on both
/// transform endpoints (the directed edge itself), and a `Coil`/`Controller`
/// on the nodes its declared reads name (control edges). `None` when the
/// referenced action was never registered.
fn action_nodes(spec: &CircuitSpec, action: ActionRef) -> Option<Vec<NodeId>> {
    match action {
        ActionRef::Inject(slot) => spec
            .sources()
            .iter()
            .find(|source| source.slot == slot)
            .map(|source| vec![source.node]),
        ActionRef::Union(edge) => spec
            .edges()
            .iter()
            .find(|candidate| candidate.id == edge)
            .map(|edge| vec![edge.left, edge.right]),
        ActionRef::Transform(slot) => spec
            .converters()
            .iter()
            .find(|converter| converter.slot == slot)
            .map(|converter| {
                let mut nodes = Vec::new();
                if let Some(from) = converter.from {
                    nodes.push(from.node_id());
                }
                if let Some(to) = converter.to {
                    nodes.push(to.node_id());
                }
                nodes
            }),
        ActionRef::Coil(slot) => spec
            .relays()
            .iter()
            .find(|relay| relay.slot == slot)
            .map(|relay| relay.reads.clone()),
        ActionRef::Controller(slot) => spec
            .controllers()
            .iter()
            .find(|controller| controller.slot == slot)
            .map(|controller| controller.reads.clone()),
    }
}

/// Whether a pin breaks a cycle: both endpoints act on nodes of it (the pin
/// documents the lag around exactly those classes).
fn pin_breaks_cycle(spec: &CircuitSpec, pin: &SequencePin, bits: &[bool]) -> bool {
    let acts_on_cycle = |action: ActionRef| {
        action_nodes(spec, action)
            .is_some_and(|nodes| nodes.iter().any(|node| touches(bits, *node)))
    };
    acts_on_cycle(pin.subject) && acts_on_cycle(pin.anchor)
}

/// Control-edge diagnostics: relays and controllers whose declared `reads`
/// touch the given node set, naming the cycle nodes they observe mid-ladder.
fn control_reads_touching(spec: &CircuitSpec, bits: &[bool]) -> Vec<String> {
    let mut diagnostics = Vec::new();
    for relay in spec.relays() {
        if let Some(reads) = reads_touching(spec, &relay.reads, bits) {
            diagnostics.push(format!("relay '{}' reads [{reads}]", relay.name));
        }
    }
    for controller in spec.controllers() {
        if let Some(reads) = reads_touching(spec, &controller.reads, bits) {
            diagnostics.push(format!("controller '{}' reads [{reads}]", controller.name));
        }
    }
    diagnostics
}

fn reads_touching(spec: &CircuitSpec, reads: &[NodeId], bits: &[bool]) -> Option<String> {
    let hit: Vec<String> = reads
        .iter()
        .filter(|node| touches(bits, **node))
        .map(|node| node_name(spec, *node))
        .collect();
    (!hit.is_empty()).then(|| hit.join(", "))
}

/// The display name of a node: the owning element's spec name through
/// [`CircuitSpec::element_name`] (buses, sources), falling back to the node's
/// declaration label (converter ports, where the precise `name[input]` /
/// `name[output]` label is more informative than the bare converter name).
fn node_name(spec: &CircuitSpec, id: NodeId) -> String {
    let Some(decl) = spec.node(id) else {
        return format!("node {}", id.0);
    };
    let element = match decl.kind {
        NodeKind::Bus { .. } => Some(SpecElement::Bus(id)),
        NodeKind::SourceOutput { source } => Some(SpecElement::Source(source)),
        NodeKind::ConverterInput { .. } | NodeKind::ConverterOutput { .. } => None,
    };
    element
        .and_then(|element| spec.element_name(element))
        .unwrap_or(&decl.name)
        .to_string()
}

/// Human-readable label for a (possibly unregistered) action reference.
fn action_label(spec: &CircuitSpec, action: ActionRef) -> String {
    match action {
        ActionRef::Inject(slot) => match spec.sources().iter().find(|s| s.slot == slot) {
            Some(source) => format!("inject({})", source.name),
            None => format!("inject(source {})", slot.0),
        },
        ActionRef::Union(edge) => {
            if let Some(contactor) = spec.contactors().iter().find(|c| c.edge == edge) {
                format!("contactor({})", contactor.name)
            } else if let Some(breaker) = spec.breakers().iter().find(|b| b.edge == edge) {
                format!("breaker({})", breaker.name)
            } else {
                format!("wire #{}", edge.0)
            }
        }
        ActionRef::Transform(slot) => match spec.converters().iter().find(|c| c.slot == slot) {
            Some(converter) => format!("transform({})", converter.name),
            None => format!("transform(converter {})", slot.0),
        },
        ActionRef::Coil(slot) => match spec.relays().iter().find(|r| r.slot == slot) {
            Some(relay) => format!("coil({})", relay.name),
            None => format!("coil(relay {})", slot.0),
        },
        ActionRef::Controller(slot) => match spec.controllers().iter().find(|c| c.slot == slot) {
            Some(controller) => format!("controller({})", controller.name),
            None => format!("controller(controller {})", slot.0),
        },
    }
}

/// Map from spec `sequence` to emitted program position. Sequences are dense
/// and 0-based, so this is a plain vec lookup (plan §3.2.7).
fn program_positions(spec: &CircuitSpec) -> Vec<usize> {
    let program = spec.program();
    let capacity = program
        .iter()
        .map(|scheduled| scheduled.sequence as usize + 1)
        .max()
        .unwrap_or(0);
    let mut positions = vec![usize::MAX; capacity];
    for (position, scheduled) in program.iter().enumerate() {
        if let Some(slot) = positions.get_mut(scheduled.sequence as usize) {
            *slot = position;
        }
    }
    positions
}

/// Action pairs whose relative order an explicit pin sanctions (unordered).
/// A pin between the two actions documents a deliberate order (the pin
/// consistency check already guarantees it holds as declared), so the
/// topological check stays quiet about that pair (plan decision log: pins
/// carry order semantics).
fn sanctioned_action_pairs(spec: &CircuitSpec, positions: &[usize]) -> Vec<(usize, usize)> {
    let position_of = |action: ActionRef| {
        spec.action_sequence(action)
            .and_then(|sequence| positions.get(sequence as usize).copied())
            .filter(|&position| position != usize::MAX)
    };
    spec.pins()
        .iter()
        .filter_map(|pin| {
            let subject = position_of(pin.subject)?;
            let anchor = position_of(pin.anchor)?;
            Some(if subject <= anchor {
                (subject, anchor)
            } else {
                (anchor, subject)
            })
        })
        .collect()
}

fn is_sanctioned(pairs: &[(usize, usize)], first: usize, second: usize) -> bool {
    let (low, high) = if first <= second {
        (first, second)
    } else {
        (second, first)
    };
    pairs.contains(&(low, high))
}

/// Program position of a converter's `Transform` action, if registered.
fn converter_position(converter: &ConverterDecl, positions: &[usize]) -> Option<usize> {
    let sequence = converter.sequence?;
    positions
        .get(sequence as usize)
        .copied()
        .filter(|&position| position != usize::MAX)
}

#[cfg(test)]
mod tests {
    use std::any::Any;
    use std::time::Duration;

    use crate::power::runtime::CircuitView;
    use crate::power::spec::CircuitSpec;
    use crate::power::{BreakerSlot, ConsumerSlot, GateRef, RelaySlot, SourceSlot};
    use crate::shared::{ElectricalBusType, PotentialOrigin};

    use super::*;

    const AC_1: ElectricalBusType = ElectricalBusType::AlternatingCurrent(1);
    const AC_2: ElectricalBusType = ElectricalBusType::AlternatingCurrent(2);
    const DC_1: ElectricalBusType = ElectricalBusType::DirectCurrent(1);
    const DC_2: ElectricalBusType = ElectricalBusType::DirectCurrent(2);
    const DC_ESS: ElectricalBusType = ElectricalBusType::DirectCurrentEssential;
    const FO_FEED: ElectricalBusType = ElectricalBusType::Sub("FO_FEED");

    /// Mirrors M1's `full_small_circuit_mirrors_the_plan_sketch` (plus a
    /// second consumer, `PUMP_2`, so the reverse-declared-order consumption
    /// assertion is meaningful): EngGen1→9XU1→AC_1, TR_1 from AC_1 to DC_1,
    /// breaker 49VU-23 between DC_ESS and FO_FEED, consumer FO_PUMP_1 behind
    /// the breaker, relay GLC_1 driving 9XU1, contactor 10KA_AND_5KA between
    /// DC_1 and DC_ESS driven by the 3 s on-delay relay 3XC1, and a
    /// merge-ladder pin (CB edge after TR transform).
    fn plan_sketch_spec() -> CircuitSpec {
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let dc_ess = spec.bus(DC_ESS);
        let fo_feed = spec.bus(FO_FEED);

        let eng_gen_1 = spec.source("EngGen1", PotentialOrigin::EngineGenerator(1));
        let xu_1 = spec.contactor("9XU1").between(eng_gen_1, ac_1).build();
        let xu_gate = xu_1.gate();
        spec.relay("GLC_1")
            .instant()
            .coil(|_g: &CircuitView, _d: &dyn Any| false)
            .reads(&[ac_1.id()])
            .writes(xu_gate)
            .build();

        let tr_1 = spec.converter("TR_1").from(ac_1).to(dc_1).build();

        let cb_23 = spec
            .breaker("49VU-23")
            .rated(5.0)
            .manual()
            .between(dc_ess, fo_feed)
            .build();
        spec.consumer("FO_PUMP_1").on(fo_feed).build();
        spec.consumer("PUMP_2").on(dc_1).build();

        let tie = spec.contactor("10KA_AND_5KA").between(dc_1, dc_ess).build();
        let tie_gate = tie.gate();
        spec.relay("3XC1")
            .on_delay(Duration::from_secs(3))
            .coil(|_g: &CircuitView, _d: &dyn Any| false)
            .reads(&[ac_1.id()])
            .writes(tie_gate)
            .build();

        spec.eval_after(
            ActionRef::Union(cb_23.edge()),
            ActionRef::Transform(tr_1.slot()),
            "DC-side CB edge merges only after the TR transform: mirrors the 15XE2-after-DC-pass order, alternating_current.rs:188-208",
        );
        spec
    }

    #[test]
    fn empty_spec_compiles_to_empty_plan() {
        let plan = compile(&CircuitSpec::new()).expect("empty spec compiles");
        assert_eq!(plan.node_count, 0);
        assert_eq!(plan.gate_count, 0);
        assert!(plan.program.is_empty());
        assert!(plan.consumption.is_empty());
        assert!(plan.converter_mirrors.is_empty());
        assert!(plan.invariants.is_empty());
        assert!(plan.exports.buses.is_empty());
        assert!(plan.exports.contactors.is_empty());
        assert!(plan.exports.breakers.is_empty());
    }

    #[test]
    fn plan_sketch_emits_the_declared_order_program() {
        let spec = plan_sketch_spec();
        spec.validate().unwrap();

        // Node/gate ids assigned by the spec builder (mirrors M1's test).
        let (ac_1, dc_1, dc_ess, fo_feed) = (NodeId(0), NodeId(1), NodeId(2), NodeId(3));
        let gen_node = NodeId(4);
        let (xu_1, cb_23, tie) = (GateSlot(0), GateSlot(1), GateSlot(2));

        let plan = compile(&spec).expect("sketch compiles");
        assert_eq!(
            plan.program,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: gen_node
                },
                // 9XU1 gated union, legacy from-side = source node (left).
                Step::Union {
                    left: gen_node,
                    right: ac_1,
                    gate: GateRef::Gate(xu_1)
                },
                Step::Coil {
                    relay: RelaySlot(0)
                },
                Step::Transform {
                    converter: ConverterSlot(0)
                },
                // Breaker edge DC_ESS → branch (the branch is the measured node).
                Step::Union {
                    left: dc_ess,
                    right: fo_feed,
                    gate: GateRef::Gate(cb_23)
                },
                Step::Union {
                    left: dc_1,
                    right: dc_ess,
                    gate: GateRef::Gate(tie)
                },
                Step::Coil {
                    relay: RelaySlot(1)
                },
            ],
            "the emitted program is the declared order, never reordered"
        );

        // Consumption: consumers reversed, breaker sample last (branch totals).
        assert_eq!(
            plan.consumption,
            vec![
                ConsumptionStep::Consumer {
                    consumer: ConsumerSlot(1),
                    node: dc_1
                },
                ConsumptionStep::Consumer {
                    consumer: ConsumerSlot(0),
                    node: fo_feed
                },
                ConsumptionStep::SampleBreaker {
                    breaker: BreakerSlot(0)
                },
            ]
        );

        // Single converter; the full declaration-order contract is asserted by
        // `converter_mirrors_follow_declaration_order`.
        assert_eq!(plan.converter_mirrors, vec![ConverterSlot(0)]);

        // Export table + widths.
        assert_eq!(
            plan.exports.buses,
            vec![
                (ac_1, AC_1),
                (dc_1, DC_1),
                (dc_ess, DC_ESS),
                (fo_feed, FO_FEED)
            ]
        );
        assert_eq!(
            plan.exports.contactors,
            vec![
                (xu_1, "9XU1".to_string()),
                (tie, "10KA_AND_5KA".to_string())
            ]
        );
        assert_eq!(
            plan.exports.breakers,
            vec![(BreakerSlot(0), "49VU-23".to_string())]
        );
        assert_eq!(plan.node_count, 7);
        assert_eq!(plan.gate_count, 3);
        assert!(plan.invariants.is_empty());
    }

    #[test]
    fn converter_mirrors_follow_declaration_order() {
        // Declaring TR_2 before TR_1 proves the mirror order follows the spec
        // declaration order (legacy visitor registration, semantic invariant 4).
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let ac_2 = spec.bus(AC_2);
        let dc_ess = spec.bus(DC_ESS);
        spec.converter("TR_2").from(ac_2).to(dc_ess).build();
        spec.converter("TR_1").from(ac_1).to(dc_ess).build();

        let plan = compile(&spec).expect("two-converter spec compiles");
        assert_eq!(
            plan.converter_mirrors,
            vec![ConverterSlot(0), ConverterSlot(1)],
            "mirrors replay declaration order (TR_2 was declared first here)"
        );
        assert_eq!(
            plan.converter_mirrors
                .iter()
                .map(|slot| spec.element_name(SpecElement::Converter(*slot)).unwrap())
                .collect::<Vec<_>>(),
            vec!["TR_2", "TR_1"]
        );
    }

    #[test]
    fn unpinned_converter_cycle_is_reported_with_members_and_control_reads() {
        // AC_1 →(TR_1)→ DC_1, wire back DC_1 → AC_1: the AC1→TR1→…→STATINV
        // class of cycles (plan §2 fact 3). A relay reading the cycle is
        // listed as a control-edge diagnostic.
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let dc_2 = spec.bus(DC_2);
        let gen = spec.source("ENG1", PotentialOrigin::EngineGenerator(1));
        spec.wire(gen.into(), ac_1.into());
        spec.converter("TR_1").from(ac_1).to(dc_1).build();
        spec.wire(dc_1.into(), ac_1.into());
        let tie = spec.contactor("TIE").between(dc_1, dc_2).build();
        spec.relay("R")
            .instant()
            .coil(|_g: &CircuitView, _d: &dyn Any| false)
            .reads(&[dc_1.id()])
            .writes(tie.gate())
            .build();

        let errors = compile(&spec).expect_err("converter cycle needs a pin");
        assert_eq!(errors.len(), 1, "{errors:?}");
        let CompileError::UnpinnedConverterCycle {
            nodes,
            converters,
            control_reads,
        } = &errors[0]
        else {
            panic!("expected UnpinnedConverterCycle, got {:?}", errors[0]);
        };
        // Members named via spec names, deterministic (ascending node id).
        assert_eq!(nodes.join(","), "AC_1,DC_1,DC_2,ENG1");
        assert_eq!(converters.join(","), "TR_1");
        assert_eq!(control_reads.join(","), "relay 'R' reads [DC_1]");
        let message = errors[0].to_string();
        assert!(message.contains("pin"), "{message}");
        assert!(
            message.contains("selective one-tick lags"),
            "message must cite fact 3: {message}"
        );
    }

    #[test]
    fn pinned_converter_cycle_compiles_without_reordering() {
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let gen = spec.source("ENG1", PotentialOrigin::EngineGenerator(1));
        spec.wire(gen.into(), ac_1.into());
        let tr = spec.converter("TR_1").from(ac_1).to(dc_1).build();
        let back = spec.wire(dc_1.into(), ac_1.into());
        // The pin honestly encodes the selective one-tick lag (fact 3).
        spec.eval_after(
            ActionRef::Union(back),
            ActionRef::Transform(tr.slot()),
            "DC backfeed wire runs after the transform: reproduces the TR-never-transforms-STATINV lag, alternating_current.rs:139 vs 195-207",
        );

        let plan = compile(&spec).expect("pinned cycle compiles");
        assert_eq!(
            plan.program,
            vec![
                Step::Inject {
                    source: SourceSlot(0),
                    node: NodeId(2)
                },
                Step::Union {
                    left: NodeId(2),
                    right: NodeId(0),
                    gate: GateRef::Always
                },
                Step::Transform {
                    converter: ConverterSlot(0)
                },
                Step::Union {
                    left: NodeId(1),
                    right: NodeId(0),
                    gate: GateRef::Always
                },
            ],
            "pinning must not reorder the emitted ladder"
        );
    }

    #[test]
    fn pin_order_violation_is_reported() {
        // Declared: wire (sequence 1) before transform (sequence 2); the pin
        // demands the wire *after* the transform — the compiler reports,
        // never reorders.
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let gen = spec.source("ENG1", PotentialOrigin::EngineGenerator(1));
        let wire = spec.wire(gen.into(), ac_1.into());
        let tr = spec.converter("TR_1").from(ac_1).to(dc_1).build();
        spec.eval_after(
            ActionRef::Union(wire),
            ActionRef::Transform(tr.slot()),
            "hypothetical pin contradicted by declaration order",
        );

        let errors = compile(&spec).expect_err("contradicted pin fails");
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert_eq!(
            errors[0],
            CompileError::PinOrderViolation {
                subject: "wire #0".to_string(),
                anchor: "transform(TR_1)".to_string(),
                cite: "hypothetical pin contradicted by declaration order",
            }
        );
    }

    #[test]
    fn pin_on_unregistered_action_is_reported() {
        let mut spec = CircuitSpec::new();
        let ac_1 = spec.bus(AC_1);
        let dc_1 = spec.bus(DC_1);
        let gen = spec.source("ENG1", PotentialOrigin::EngineGenerator(1));
        spec.wire(gen.into(), ac_1.into());
        spec.converter("TR_1").from(ac_1).to(dc_1).build();
        spec.eval_after(
            ActionRef::Coil(RelaySlot(7)),
            ActionRef::Inject(gen.slot()),
            "coil that was never declared",
        );

        let errors = compile(&spec).expect_err("unregistered pin fails");
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert_eq!(
            errors[0],
            CompileError::PinReferencesUnregisteredAction {
                pin: "'coil(relay 7)' after 'inject(ENG1)'".to_string(),
            }
        );
    }

    /// Two converters chained AC_1 →(TR_1)→ DC_1 →(TR_2)→ DC_ESS with no
    /// wires: every node is outside any SCC, so the topological check applies.
    fn chained_converters_spec(declare_tr1_first: bool) -> CircuitSpec {
        let mut spec = CircuitSpec::new();
        let a = spec.bus(AC_1);
        let b = spec.bus(DC_1);
        let c = spec.bus(DC_ESS);
        if declare_tr1_first {
            spec.converter("TR_1").from(a).to(b).build();
            spec.converter("TR_2").from(b).to(c).build();
        } else {
            spec.converter("TR_2").from(b).to(c).build();
            spec.converter("TR_1").from(a).to(b).build();
        }
        spec
    }

    #[test]
    fn acyclic_graph_rejects_non_topological_declaration() {
        let spec = chained_converters_spec(false);
        spec.validate().unwrap();
        let errors = compile(&spec).expect_err("TR_2 reads DC_1 before TR_1 writes it");
        assert_eq!(errors.len(), 1, "{errors:?}");
        assert_eq!(
            errors[0],
            CompileError::DeclarationOrderNotTopological {
                action: "transform(TR_2)".to_string(),
                required_after: "transform(TR_1)".to_string(),
                converter: "TR_1".to_string(),
            }
        );
    }

    #[test]
    fn topological_declaration_compiles_and_pin_sanctions_a_lag() {
        // Re-declared in topological order: compiles, program mirrors it.
        let spec = chained_converters_spec(true);
        let plan = compile(&spec).expect("topological declaration compiles");
        assert_eq!(
            plan.program,
            vec![
                Step::Transform {
                    converter: ConverterSlot(0)
                },
                Step::Transform {
                    converter: ConverterSlot(1)
                },
            ]
        );

        // The same lag with a *sanctioned* order (explicit pin
        // TR_1-after-TR_2, matching the declaration) compiles: pins carry
        // order semantics.
        let mut spec = chained_converters_spec(false);
        let (Some(SpecElement::Converter(tr_1)), Some(SpecElement::Converter(tr_2))) =
            (spec.lookup("TR_1"), spec.lookup("TR_2"))
        else {
            panic!("converters registered");
        };
        spec.eval_after(
            ActionRef::Transform(tr_1),
            ActionRef::Transform(tr_2),
            "TR_1 deliberately runs after TR_2 for this fixture",
        );
        compile(&spec).expect("pinned pair is exempt from the topological check");
    }

    #[test]
    fn wire_level_cycle_compiles_without_pins() {
        // A pure wire loop (no converter edge in the SCC) is solved by the
        // union ladder — legal, no pins (plan §3.2.3).
        let mut spec = CircuitSpec::new();
        let a = spec.bus(AC_1);
        let b = spec.bus(DC_1);
        let c = spec.bus(DC_ESS);
        let gen = spec.source("ENG1", PotentialOrigin::EngineGenerator(1));
        spec.wire(gen.into(), a.into());
        spec.wire(a.into(), b.into());
        spec.wire(b.into(), c.into());
        spec.wire(c.into(), a.into());

        let plan = compile(&spec).expect("wire-level cycle compiles");
        assert_eq!(plan.program.len(), 5);
        assert_eq!(
            plan.program[4],
            Step::Union {
                left: NodeId(2),
                right: NodeId(0),
                gate: GateRef::Always
            },
            "plain wires emit GateRef::Always"
        );
    }

    #[test]
    fn spec_validation_errors_propagate_first() {
        // A breaker without rating fails §3.2.1 validation; compile maps it
        // into CompileError::SpecValidation and runs no further phases.
        let mut spec = CircuitSpec::new();
        let a = spec.bus(AC_1);
        let b = spec.bus(DC_1);
        spec.breaker("49VU-23").between(a, b).build();

        let errors = compile(&spec).expect_err("breaker without rating fails");
        assert_eq!(
            errors,
            vec![CompileError::SpecValidation(
                SpecError::BreakerMissingRating {
                    breaker: "49VU-23".to_string()
                }
            )]
        );
    }

    #[test]
    fn compile_is_deterministic() {
        let spec = plan_sketch_spec();
        let left = compile(&spec).expect("first compile");
        let right = compile(&spec).expect("second compile");
        assert_eq!(left.node_count, right.node_count);
        assert_eq!(left.gate_count, right.gate_count);
        assert_eq!(left.program, right.program);
        assert_eq!(left.consumption, right.consumption);
        assert_eq!(left.converter_mirrors, right.converter_mirrors);
        assert_eq!(left.exports.buses, right.exports.buses);
        assert_eq!(left.exports.contactors, right.exports.contactors);
        assert_eq!(left.exports.breakers, right.exports.breakers);
        assert_eq!(left.invariants, right.invariants);
    }

    #[test]
    fn invariants_are_lowered_to_plan_checks() {
        let mut spec = plan_sketch_spec();
        // The 15XE2 ⊻ 15XE1 mutual exclusion of the legacy debug_assert_invariants.
        spec.never_both_closed("15XE2_XOR_15XE1", GateSlot(1), GateSlot(2));
        let plan = compile(&spec).expect("invariant lowers");
        assert_eq!(
            plan.invariants,
            vec![InvariantCheck {
                name: "15XE2_XOR_15XE1",
                first: GateSlot(1),
                second: GateSlot(2),
                kind: InvariantKind::NeverBothClosed,
            }]
        );
    }

    #[test]
    fn invariant_with_unknown_gate_fails() {
        let mut spec = plan_sketch_spec();
        spec.never_both_closed("BOGUS", GateSlot(0), GateSlot(99));
        let errors = compile(&spec).expect_err("unknown gate in invariant fails");
        assert_eq!(
            errors,
            vec![CompileError::InvariantGateOutOfRange {
                invariant: "BOGUS",
                gate: GateSlot(99),
                gate_count: 3,
            }]
        );
    }

    #[test]
    fn tarjan_finds_expected_sccs() {
        // 0 ⇄ 1, 2 ⇄ 3, plus 4 feeding in.
        let adjacency = vec![
            vec![1],    // 0 → 1
            vec![0, 2], // 1 → 0, 2
            vec![3],    // 2 → 3
            vec![2],    // 3 → 2
            vec![0],    // 4 → 0
        ];
        let mut components = tarjan_sccs(&adjacency);
        components.sort();
        assert_eq!(components, vec![vec![0, 1], vec![2, 3], vec![4]]);
    }

    #[test]
    fn self_edge_node_is_not_orderable() {
        let adjacency = vec![vec![1, 0], vec![]];
        let components = tarjan_sccs(&adjacency);
        let orderable = orderable_nodes(&components, &adjacency);
        assert!(!orderable[0], "self-loop node must be skipped by the check");
        assert!(orderable[1]);
    }

    #[test]
    fn kahn_orders_acyclic_nodes_and_skips_cyclic_ones() {
        // 0 → 1 (both orderable); 2 ⇄ 3 skipped.
        let adjacency = vec![vec![1], vec![], vec![3], vec![2]];
        let orderable = [true, true, false, false];
        assert_eq!(kahn_order(&orderable, &adjacency), Some(vec![0, 1]));
    }
}
