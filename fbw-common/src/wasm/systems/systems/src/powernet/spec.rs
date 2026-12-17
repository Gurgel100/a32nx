//! The data describing a power distribution network.
//!
//! A [`PowerNetSpec`] is pure data: the elements of the network (buses,
//! generators, transformers, contactors, circuit breakers and consumers), the
//! wires between them, and the control logic of the switching devices. Specs
//! are built once — typically with [`PowerNetSpec::builder`] — and turned into
//! a running [`PowerNet`] with [`PowerNet::new`].
//!
//! **Declaration order matters**: it defines the order in which switching
//! devices are evaluated while the electricity graph is being wired, mirroring
//! the order of the hand-written flow calls it replaces. In particular, wires
//! flowing into a transformer must be declared before the transformer.
//!
//! [`PowerNet`]: super::net::PowerNet
//! [`PowerNet::new`]: super::net::PowerNet::new
//! [`PowerNetSpec::builder`]: super::builder::PowerNetSpecBuilder

use crate::shared::ElectricalBusType;

use super::{expr::Expr, relay::RelayLogic};

/// The role an element fulfils in the power network.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementKind {
    /// A bus node. Owns a failure slot and exports its powered state.
    Bus,
    /// A power source port. The physical device is bound each tick.
    Generator,
    /// A one-way converter port (transformer rectifier, static inverter, …).
    /// The physical device is bound each tick.
    Transformer,
    /// A controllable switching device.
    Contactor,
    /// A protective switching device.
    CircuitBreaker,
}

/// One element (node) of a power network description.
#[derive(Debug, Clone)]
pub struct ElementSpec {
    pub name: &'static str,
    pub kind: ElementKind,
    /// Set for [`ElementKind::Bus`] elements.
    pub bus_type: Option<ElectricalBusType>,
    /// For contactors: the guard expression holding the contactor closed.
    /// For circuit breakers: the guard expression tripping (opening) it.
    /// Unset for all other kinds.
    pub guard: Option<Expr>,
    /// The relay logic for contactors.
    pub logic: Option<RelayLogic>,
    /// Whether a switching device starts closed.
    pub starting_closed: bool,
}

/// A wire (edge) between two elements, in the direction electricity is meant
/// to be able to flow. Direction only matters at transformers, which conduct
/// from their input side towards their output side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WireSpec {
    pub from: &'static str,
    pub to: &'static str,
}

/// A load drawn from a bus. Demand is booked against the origins energising
/// the bus; unpowered buses consume nothing, matching
/// [`PowerConsumer`](crate::electrical::consumption::PowerConsumer) semantics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConsumerSpec {
    pub name: &'static str,
    pub bus: &'static str,
    pub demand_watts: f64,
}

/// A complete power distribution network description.
#[derive(Debug, Clone)]
pub struct PowerNetSpec {
    pub(crate) elements: Vec<ElementSpec>,
    pub(crate) wires: Vec<WireSpec>,
    pub(crate) consumers: Vec<ConsumerSpec>,
}

impl PowerNetSpec {
    /// Starts describing a new network.
    pub fn builder() -> super::builder::PowerNetSpecBuilder {
        super::builder::PowerNetSpecBuilder::new()
    }

    /// Looks up an element by name.
    pub fn element(&self, name: &str) -> Option<&ElementSpec> {
        self.elements.iter().find(|element| element.name == name)
    }

    pub(crate) fn validate(&self) {
        let mut names = std::collections::HashSet::new();
        for element in &self.elements {
            assert!(
                names.insert(element.name),
                "powernet: duplicate element name '{}'",
                element.name
            );
        }

        let has_element = |name: &str| names.contains(&name);
        for wire in &self.wires {
            assert!(
                has_element(wire.from) && has_element(wire.to),
                "powernet: wire {} -> {} references an unknown element",
                wire.from,
                wire.to
            );
        }

        let mut bus_types = std::collections::HashSet::new();
        for element in &self.elements {
            if let Some(bus_type) = element.bus_type {
                assert!(
                    matches!(element.kind, ElementKind::Bus),
                    "powernet: only buses can declare a bus type, '{}'",
                    element.name
                );
                assert!(
                    bus_types.insert(format!("{bus_type:?}")),
                    "powernet: duplicate bus type {bus_type:?} (element '{}')",
                    element.name
                );
            }
        }

        for consumer in &self.consumers {
            assert!(
                has_element(consumer.bus),
                "powernet: consumer '{}' references unknown bus '{}'",
                consumer.name,
                consumer.bus
            );
            let bus_element = self.element(consumer.bus).unwrap();
            assert!(
                matches!(bus_element.kind, ElementKind::Bus),
                "powernet: consumer '{}' attached to non-bus '{}'",
                consumer.name,
                consumer.bus
            );
        }
    }
}
