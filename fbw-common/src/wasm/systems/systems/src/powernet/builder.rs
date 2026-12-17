//! The builder API for describing a [`PowerNetSpec`].
//!
//! ```
//! use std::ops::Not;
//! use systems::{
//!     powernet::{
//!         expr::{bus, input},
//!         relay::RelayLogic,
//!         PowerNetSpec,
//!     },
//!     shared::ElectricalBusType,
//! };
//!
//! let spec = PowerNetSpec::builder()
//!     .bus("AC_1", ElectricalBusType::AlternatingCurrent(1))
//!     .bus("AC_ESS", ElectricalBusType::AlternatingCurrentEssential)
//!     .generator("ENG_GEN_1")
//!     .contactor("3XC1", RelayLogic::Instant, bus("AC_1").powered().not())
//!     .wire("ENG_GEN_1", "AC_1")
//!     .wire("AC_1", "AC_ESS")
//!     .build();
//! ```
//!
//! Note that the example guard above is deliberately trivial; real guards are
//! written like `bus("AC_1").powered()` combined with `and`/`or`/`not` and
//! [`super::expr::input`] signals.

use super::spec::{ConsumerSpec, ElementKind, ElementSpec, PowerNetSpec, WireSpec};
use crate::shared::ElectricalBusType;

use super::{expr::Expr, relay::RelayLogic};

/// Builds a [`PowerNetSpec`] element by element.
#[derive(Debug)]
pub struct PowerNetSpecBuilder {
    spec: PowerNetSpec,
}

impl Default for PowerNetSpecBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl PowerNetSpecBuilder {
    pub fn new() -> Self {
        Self {
            spec: PowerNetSpec {
                elements: Vec::new(),
                wires: Vec::new(),
                consumers: Vec::new(),
            },
        }
    }

    /// Declares a bus with the given simulator-facing bus type.
    pub fn bus(mut self, name: &'static str, bus_type: ElectricalBusType) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::Bus,
            bus_type: Some(bus_type),
            guard: None,
            logic: None,
            starting_closed: false,
        });
        self
    }

    /// Declares a generator port. The physical source implementing
    /// [`ElectricitySource`](crate::electrical::ElectricitySource) is bound to
    /// this name every wiring pass.
    pub fn generator(mut self, name: &'static str) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::Generator,
            bus_type: None,
            guard: None,
            logic: None,
            starting_closed: false,
        });
        self
    }

    /// Declares a one-way converter port (transformer rectifier, static
    /// inverter, …). The physical
    /// [`ElectricityTransformer`](crate::electrical::ElectricityTransformer)
    /// is bound to this name every wiring pass.
    pub fn transformer(mut self, name: &'static str) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::Transformer,
            bus_type: None,
            guard: None,
            logic: None,
            starting_closed: false,
        });
        self
    }

    /// Declares a contactor whose relay closes according to `logic` while
    /// `guard` holds.
    pub fn contactor(mut self, name: &'static str, logic: RelayLogic, guard: Expr) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::Contactor,
            bus_type: None,
            guard: Some(guard),
            logic: Some(logic),
            starting_closed: false,
        });
        self
    }

    /// Declares a contactor which starts out closed (see
    /// [`PowerNetSpecBuilder::contactor`]).
    pub fn contactor_starting_closed(
        mut self,
        name: &'static str,
        logic: RelayLogic,
        guard: Expr,
    ) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::Contactor,
            bus_type: None,
            guard: Some(guard),
            logic: Some(logic),
            starting_closed: true,
        });
        self
    }

    /// Declares a circuit breaker which opens (trips) while `tripped_when`
    /// holds, in addition to manual trips via [`PowerNet::trip`].
    ///
    /// [`PowerNet::trip`]: crate::powernet::PowerNet::trip
    pub fn circuit_breaker(mut self, name: &'static str, tripped_when: Expr) -> Self {
        self.push_element(ElementSpec {
            name,
            kind: ElementKind::CircuitBreaker,
            bus_type: None,
            guard: Some(tripped_when),
            logic: None,
            starting_closed: true,
        });
        self
    }

    /// Declares a wire between two elements.
    pub fn wire(mut self, from: &'static str, to: &'static str) -> Self {
        self.spec.wires.push(WireSpec { from, to });
        self
    }

    /// Declares a load with a constant demand, in watts, drawn from a bus.
    pub fn consumer(mut self, name: &'static str, bus: &'static str, demand_watts: f64) -> Self {
        self.spec.consumers.push(ConsumerSpec {
            name,
            bus,
            demand_watts,
        });
        self
    }

    /// Finishes the description, validating names, wires and bus types.
    pub fn build(self) -> PowerNetSpec {
        self.spec.validate();
        self.spec
    }

    fn push_element(&mut self, element: ElementSpec) {
        self.spec.elements.push(element);
    }
}
