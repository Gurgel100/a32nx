//! Declarative graph-based electrical power system.
//!
//! This module replaces the imperative per-tick electrical orchestration of
//! [`crate::electrical::Electricity`] with three layers:
//!
//! 1. [`spec`] — an embedded typed DSL describing power sources, buses, circuit
//!    breakers, contactors, converters, consumers, relays and controllers as
//!    static data, plus explicit sequence pins where today's behavior depends
//!    on non-confluent ordering (see [`crate::power::compile`]).
//! 2. [`compile`] — a graph compiler that runs once at system construction:
//!    validates the description, analyses the combined propagation/control
//!    graph, and emits a single linear per-tick program over flat dense arrays.
//! 3. [`runtime`] — a zero-allocation executor for the compiled program.
//!
//! The compiled plan is inert index-space data; it never stores references.
//! Interacting components (generators, batteries, pumps, …) are borrowed by the
//! evaluation call through a per-tick bundle.
//!
//! # Semantic invariants (established by review of the legacy engine; the new
//!   engine must reproduce these exactly)
//!
//! 1. *Interleaved control*: coil/controller predicates read **partial same-tick**
//!    graph state at their program position — never a snapshot of the finished solve.
//! 2. *Non-confluent merge algebra*: [`Potential::merge`] (±1 mV → union origins +
//!    min raw; else higher raw wins and lower origins are dropped) is not
//!    associative; the emitted program order carries the semantics.
//! 3. *Order-sensitive transform*: a converter reads its input class **at its
//!    program position**; selective one-tick lags (e.g. TR never transforms
//!    static-inverter backfeed) are load-bearing and encoded via pins.
//! 4. *Two-sub-phase consumption*: all consumers (incl. battery charging) consume
//!    first; then converter mirrors run in explicitly compiled order (TR1, TR2,
//!    TR-ESS, STATINV). Mirror-vs-mirror order over shared origin pools is
//!    load-bearing.
//! 5. *LVar vs predicate semantics*: exported `ELEC_*_BUS_IS_POWERED` = class
//!    raw > 0 V, while internal `is_powered` = origin set non-empty. Both exist.
//! 6. *Node failures*: a failed bus is a **node cut** blocking all incident flows;
//!    converter failure suppresses the transform only — input and output ids stay
//!    ordinary union-find members so backfeed keeps unpowered outputs alive.
//! 7. *Battery duality*: batteries supply via previous-tick output potential,
//!    integrate charge during consumption against the input class, integrate
//!    discharge during report, and indicate `max(input, output)`.

pub mod breaker;
pub mod compile;
pub mod relay;
pub mod runtime;
pub mod spec;

mod ids;
mod plan;
mod potential;

pub mod facade;
#[cfg(test)]
pub mod oracle;

pub use ids::*;
pub use plan::*;
pub use potential::*;
