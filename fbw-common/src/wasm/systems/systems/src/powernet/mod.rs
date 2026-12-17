//! A declarative language for aircraft power distribution networks.
//!
//! Where the [electrical](crate::electrical) module provides the graph engine
//! (`Electricity`) and physical device implementations (generators,
//! transformer rectifiers, batteries, …), `powernet` lets you *describe* how
//! those devices are connected: buses, generators, transformers, contactors,
//! circuit breakers and consumers, together with the relay logic controlling
//! the switching devices. The description compiles to the `Electricity`
//! primitives, so a [`PowerNet`] integrates with the existing simulation as a
//! regular [`SimulationElement`] and exports the same simulator variables the
//! instruments already read.
//!
//! See [DESIGN.md](./DESIGN.md) for the language rationale and the migration
//! roadmap, and [`PowerNetSpec`] for the description API.
//!
//! # Anatomy
//!
//! * [`spec`] — the network description data ([`PowerNetSpec`]).
//! * [`builder`] — fluent description API ([`PowerNetSpec::builder()`]).
//! * [`expr`] — the guard expression language over network signals.
//! * [`relay`] — relay types: instant, delayed and latching.
//! * [`net`] — the runtime ([`PowerNet`], [`PowerNetBinding`]).

mod builder;
pub mod expr;
mod net;
pub mod relay;
mod spec;

pub use builder::PowerNetSpecBuilder;
pub use net::{PowerNet, PowerNetBinding};
pub use spec::{ConsumerSpec, ElementKind, ElementSpec, PowerNetSpec, WireSpec};

#[cfg(test)]
mod tests;
