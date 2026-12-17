//! Dense index-space identifiers shared by the compiled plan and the runtime.
//!
//! Three id spaces exist (see plan §3.1, W2):
//!
//! * [`crate::electrical::ElectricalElementIdentifier`] — framework ids handed to
//!   `ElectricalElement` implementations (frozen external surface).
//! * Spec string names — the identity used by the circuit description; also the
//!   source of LVar export names (e.g. contactor `"10KA_AND_5KA"` →
//!   `ELEC_CONTACTOR_10KA_AND_5KA_IS_CLOSED`).
//! * The dense ids below — assigned once by the spec builder, reused unchanged
//!   by the compiler, and the only thing stored in the compiled program.
//!
//! All dense ids are plain `u32` newtypes: the plan is inert index-space data
//! with no references.

macro_rules! dense_id {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub u32);
    };
}

dense_id!(
    /// Dense node id in the compiled plan's union-find state. Nodes are the
    /// electrically meaningful connection points: buses, source output points,
    /// converter input and output points, and breaker branch points.
    NodeId
);

dense_id!(
    /// Slot of a power source in the per-tick source table (gens/batteries/etc.
    /// are aircraft-owned components bound per evaluation call).
    SourceSlot
);

dense_id!(
    /// Slot of a directed converter (TR, static inverter, BCRU, …) in the
    /// per-tick converter table.
    ConverterSlot
);

dense_id!(
    /// Slot of a relay (coil predicate + contacts) in the plan's relay table.
    RelaySlot
);

dense_id!(
    /// Slot of a controller (state machine such as BCL, source priority,
    /// emergency config, shed logic) in the controller table.
    ControllerSlot
);

dense_id!(
    /// Slot of a modelled circuit breaker in the plan's breaker table.
    BreakerSlot
);

dense_id!(
    /// Slot of a consumer binding in the per-tick demand table.
    ConsumerSlot
);

dense_id!(
    /// Slot of a boolean gate (contactor closed bit, breaker closed bit) written
    /// by coil/controller/breaker steps and consulted by union steps at their
    /// program position.
    GateSlot
);
