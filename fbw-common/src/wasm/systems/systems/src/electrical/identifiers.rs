//! Identifier allocation for electrical elements, independent of any electrical
//! solver engine.
//!
//! Identifier allocation used to live inside [`super::Electricity`], which forced every
//! consumer (device constructors via [`crate::simulation::InitContext`, FADEC code, test
//! doubles) to depend on the engine instance purely to hand out unique ids. The
//! declarative power engine allocates identifiers through this provider as well, so that
//! both engines — and any future one — share a single allocation source.

use rustc_hash::FxHashMap;

use super::{ElectricalElementIdentifier, ElectricalElementIdentifierProvider};
use crate::shared::ElectricalBusType;

/// Allocates unique [`ElectricalElementIdentifier`]s and records which identifier was
/// handed out for each [`ElectricalBusType`].
///
/// This is a plain counter plus bus registry: it carries no solver state and can be
/// created before, and independently of, any electrical engine.
#[derive(Debug)]
pub struct ElectricalIdentifierProvider {
    next_identifier: ElectricalElementIdentifier,
    buses: FxHashMap<ElectricalBusType, ElectricalElementIdentifier>,
}

impl ElectricalIdentifierProvider {
    pub fn new() -> Self {
        Self {
            next_identifier: ElectricalElementIdentifier::first(),
            buses: Default::default(),
        }
    }

    /// Returns the identifier that was previously allocated for the given bus type, if
    /// any was registered through [`ElectricalElementIdentifierProvider::next_electrical_identifier_for_bus`].
    pub fn identifier_for_bus(
        &self,
        bus_type: ElectricalBusType,
    ) -> Option<ElectricalElementIdentifier> {
        self.buses.get(&bus_type).copied()
    }
}

impl ElectricalElementIdentifierProvider for ElectricalIdentifierProvider {
    fn next_electrical_identifier(&mut self) -> ElectricalElementIdentifier {
        let identifier = self.next_identifier;
        self.next_identifier = identifier.next();

        identifier
    }

    fn next_electrical_identifier_for_bus(
        &mut self,
        bus_type: ElectricalBusType,
    ) -> ElectricalElementIdentifier {
        let identifier = self.next_electrical_identifier();
        self.buses.insert(bus_type, identifier);

        identifier
    }
}

impl Default for ElectricalIdentifierProvider {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn allocates_increasing_identifiers() {
        let mut provider = ElectricalIdentifierProvider::new();

        let first = provider.next_electrical_identifier();
        let second = provider.next_electrical_identifier();

        assert_ne!(first, second);
    }

    #[test]
    fn registers_and_looks_up_bus_identifiers() {
        let mut provider = ElectricalIdentifierProvider::new();

        assert_eq!(
            provider.identifier_for_bus(ElectricalBusType::DirectCurrentBattery),
            None
        );

        let identifier =
            provider.next_electrical_identifier_for_bus(ElectricalBusType::DirectCurrentBattery);

        assert_eq!(
            provider.identifier_for_bus(ElectricalBusType::DirectCurrentBattery),
            Some(identifier)
        );
    }

    #[test]
    fn bus_and_plain_allocation_share_one_counter() {
        let mut provider = ElectricalIdentifierProvider::new();

        let first = provider.next_electrical_identifier();
        let bus = provider.next_electrical_identifier_for_bus(ElectricalBusType::DirectCurrent(1));
        let third = provider.next_electrical_identifier();

        assert_ne!(first, bus);
        assert_ne!(bus, third);
        assert_ne!(first, third);
    }
}
