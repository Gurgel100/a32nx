//! Internal copyable potential with bitset origins.
//!
//! [`Potential`] reproduces the merge algebra of the legacy
//! [`crate::electrical::Potential`] bit-for-bit:
//!
//! * potentials within ±1 mV are considered equal → origins union, raw becomes
//!   the **minimum** (prevents a battery charging itself through the other);
//! * otherwise the **higher raw wins** and the lower side's origins are dropped.
//!
//! The operation is symmetric but **not associative**, which is why the compiled
//! program order (and its pins) carries the semantics — see the module docs.
//!
//! Origins are stored as a fixed-width bitset over [`PotentialOrigin`] using the
//! deterministic encoding in [`OriginBitSet`], which keeps `Potential` `Copy`
//! and lets origin queries (`is_single`, `is_pair`, …) work without any
//! spec/table reference.

use std::fmt;

use uom::si::{electric_potential::volt, f64::*};

use crate::shared::PotentialOrigin;

/// Number of distinct origin bits supported by the encoding.
const ORIGIN_BITS: usize = 31;

/// Fixed deterministic bit encoding of [`PotentialOrigin`].
///
/// | variant                      | bits    |
/// |------------------------------|---------|
/// | `EngineGenerator(1..=8)`     | 0..=7   |
/// | `ApuGenerator(1..=4)`        | 8..=11  |
/// | `External`                   | 12      |
/// | `EmergencyGenerator`         | 13      |
/// | `Battery(1..=8)`             | 14..=21 |
/// | `TransformerRectifier(1..=8)`| 22..=29 |
/// | `StaticInverter`             | 30      |
///
/// The encoding is total over every origin an A320 or A380 circuit can contain;
/// out-of-range generator/battery/TR numbers are a modeling error and panic.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct OriginBitSet(u64);

impl OriginBitSet {
    pub const EMPTY: Self = Self(0);

    const fn bit(origin: PotentialOrigin) -> Self {
        let index: u32 = match origin {
            PotentialOrigin::EngineGenerator(n) => {
                assert!(n >= 1 && n <= 8, "engine generator number out of range");
                (n - 1) as u32
            }
            PotentialOrigin::ApuGenerator(n) => {
                assert!(n >= 1 && n <= 4, "APU generator number out of range");
                8 + (n - 1) as u32
            }
            PotentialOrigin::External => 12,
            PotentialOrigin::EmergencyGenerator => 13,
            PotentialOrigin::Battery(n) => {
                assert!(n >= 1 && n <= 8, "battery number out of range");
                14 + (n - 1) as u32
            }
            PotentialOrigin::TransformerRectifier(n) => {
                assert!(
                    n >= 1 && n <= 8,
                    "transformer rectifier number out of range"
                );
                22 + (n - 1) as u32
            }
            PotentialOrigin::StaticInverter => 30,
        };
        Self(1u64 << index)
    }

    /// Decodes a single bit index back to its origin, if this set contains
    /// exactly that bit.
    fn from_bit(index: u32) -> PotentialOrigin {
        match index {
            0..=7 => PotentialOrigin::EngineGenerator(index as usize + 1),
            8..=11 => PotentialOrigin::ApuGenerator((index - 8) as usize + 1),
            12 => PotentialOrigin::External,
            13 => PotentialOrigin::EmergencyGenerator,
            14..=21 => PotentialOrigin::Battery((index - 14) as usize + 1),
            22..=29 => PotentialOrigin::TransformerRectifier((index - 22) as usize + 1),
            30 => PotentialOrigin::StaticInverter,
            _ => unreachable!("bit index {index} outside the origin encoding"),
        }
    }

    pub fn single(origin: PotentialOrigin) -> Self {
        Self::bit(origin)
    }

    pub fn empty() -> Self {
        Self::EMPTY
    }

    #[inline]
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    #[inline]
    pub fn contains(self, origin: PotentialOrigin) -> bool {
        self.0 & Self::bit(origin).0 != 0
    }

    #[inline]
    pub fn insert(&mut self, origin: PotentialOrigin) {
        self.0 |= Self::bit(origin).0;
    }

    #[inline]
    pub fn union_with(&mut self, other: Self) {
        self.0 |= other.0;
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    #[inline]
    pub fn len(self) -> usize {
        self.0.count_ones() as usize
    }

    /// Raw bit representation. Exposed for tests/diagnostics only.
    #[inline]
    pub fn bits(self) -> u64 {
        self.0
    }

    /// Returns the sole origin, if this set contains exactly one bit.
    pub fn singleton(self) -> Option<PotentialOrigin> {
        if self.0.count_ones() == 1 {
            Some(Self::from_bit(self.0.trailing_zeros()))
        } else {
            None
        }
    }

    pub fn iter(self) -> OriginBitSetIter {
        OriginBitSetIter { remaining: self.0 }
    }

    /// True when this set contains exactly the two given (distinct) origins.
    pub fn is_pair(self, x: PotentialOrigin, y: PotentialOrigin) -> bool {
        self.0 == Self::bit(x).union(Self::bit(y)).0
    }

    /// True when this set contains exactly the given origin.
    pub fn is_single(self, origin: PotentialOrigin) -> bool {
        self.0 == Self::bit(origin).0
    }
}

impl std::ops::BitOr for OriginBitSet {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self {
        self.union(rhs)
    }
}

impl fmt::Debug for OriginBitSet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_set()
            .entries(self.iter().map(|o| format!("{o}")))
            .finish()
    }
}

/// Iterator over the origins of an [`OriginBitSet`], in ascending bit order.
pub struct OriginBitSetIter {
    remaining: u64,
}

impl Iterator for OriginBitSetIter {
    type Item = PotentialOrigin;

    fn next(&mut self) -> Option<Self::Item> {
        if self.remaining == 0 {
            return None;
        }
        let index = self.remaining.trailing_zeros();
        self.remaining &= self.remaining - 1;
        Some(OriginBitSet::from_bit(index))
    }
}

/// Electric potential of an equivalence class in the power graph: the set of
/// origins currently energizing it, and the raw voltage.
///
/// `is_powered` is determined by the origin set only; the raw voltage lags one
/// tick for sources whose voltage depends on consumption (static inverter,
/// emergency generator) — see semantic invariant 5 in the module docs.
#[derive(Clone, Copy, PartialEq)]
pub struct Potential {
    origins: OriginBitSet,
    raw: ElectricPotential,
}

impl Potential {
    pub fn new(origin: PotentialOrigin, raw: ElectricPotential) -> Self {
        Self {
            origins: OriginBitSet::single(origin),
            raw,
        }
    }

    pub fn none() -> Self {
        Self {
            origins: OriginBitSet::empty(),
            raw: ElectricPotential::new::<volt>(0.),
        }
    }

    #[inline]
    pub fn raw(&self) -> ElectricPotential {
        self.raw
    }

    #[inline]
    pub fn origin_set(&self) -> OriginBitSet {
        self.origins
    }

    pub fn origins(&self) -> impl Iterator<Item = PotentialOrigin> + '_ {
        self.origins.iter()
    }

    #[inline]
    pub fn origin_count(&self) -> usize {
        self.origins.len()
    }

    /// Merges two potentials with the legacy algebra. `self` and `other` play
    /// symmetric roles; non-associativity means the accumulation order across
    /// three or more potentials is significant.
    pub fn merge(self, other: Self) -> Self {
        // As a given simulation tick is not of infinitely small delta time, we
        // need to give "equality" some slack. This prevents continuously
        // switching between potential sources, such as the battery.
        if (self.raw - other.raw).abs() <= ElectricPotential::new::<volt>(0.001) {
            // Two batteries at 27.05 V and 27.1 V must not make the lower one
            // charge itself: take the minimum raw, union the origins.
            Self {
                origins: self.origins.union(other.origins),
                raw: self.raw.min(other.raw),
            }
        } else if self.raw > other.raw {
            Self {
                origins: self.origins,
                raw: self.raw,
            }
        } else {
            Self {
                origins: other.origins,
                raw: other.raw,
            }
        }
    }

    #[inline]
    pub fn is_powered(&self) -> bool {
        !self.origins.is_empty()
    }

    #[inline]
    pub fn is_unpowered(&self) -> bool {
        self.origins.is_empty()
    }

    pub fn is_only_powered_by_single_engine_generator(&self) -> bool {
        matches!(
            self.origins.singleton(),
            Some(PotentialOrigin::EngineGenerator(_))
        )
    }

    /// True when both potentials are powered by exactly the same single origin.
    pub fn is_powered_by_same_single_source(&self, other: &Self) -> bool {
        match (self.origins.singleton(), other.origins.singleton()) {
            (Some(a), Some(b)) => a == b,
            _ => false,
        }
    }

    pub fn is_only_powered_by_apu(&self) -> bool {
        matches!(
            self.origins.singleton(),
            Some(PotentialOrigin::ApuGenerator(_))
        )
    }

    pub fn is_single(&self, origin: PotentialOrigin) -> bool {
        self.origins.is_single(origin)
    }

    pub fn is_pair(&self, x: PotentialOrigin, y: PotentialOrigin) -> bool {
        self.origins.is_pair(x, y)
    }
}

impl Default for Potential {
    fn default() -> Self {
        Self::none()
    }
}

impl fmt::Debug for Potential {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Potential")
            .field("origins", &self.origins)
            .field("raw", &self.raw.get::<volt>())
            .finish()
    }
}

// Compile-time guard: the encoding must fit in the bitset width.
const _: () = assert!(ORIGIN_BITS <= 64);

#[cfg(test)]
mod tests {
    use super::*;

    fn potential_at(origin: PotentialOrigin, volts: f64) -> Potential {
        Potential::new(origin, ElectricPotential::new::<volt>(volts))
    }

    #[test]
    fn encodes_and_decodes_every_origin_variant() {
        let origins = [
            PotentialOrigin::EngineGenerator(1),
            PotentialOrigin::EngineGenerator(8),
            PotentialOrigin::ApuGenerator(1),
            PotentialOrigin::ApuGenerator(4),
            PotentialOrigin::External,
            PotentialOrigin::EmergencyGenerator,
            PotentialOrigin::Battery(1),
            PotentialOrigin::Battery(8),
            PotentialOrigin::TransformerRectifier(1),
            PotentialOrigin::TransformerRectifier(8),
            PotentialOrigin::StaticInverter,
        ];

        let mut set = OriginBitSet::empty();
        for origin in origins {
            set.insert(origin);
            assert!(set.contains(origin));
        }
        assert_eq!(set.len(), origins.len());

        let decoded: Vec<_> = set.iter().collect();
        assert_eq!(decoded.len(), origins.len());
        for origin in origins {
            assert!(decoded.contains(&origin));
        }
    }

    #[test]
    fn merge_ignores_miniscule_differences_and_unions_origins_with_min_raw() {
        let a = potential_at(PotentialOrigin::Battery(1), 28.0000);
        let b = potential_at(PotentialOrigin::Battery(2), 28.0006);

        let merged = a.merge(b);

        assert!(merged.is_pair(PotentialOrigin::Battery(1), PotentialOrigin::Battery(2)));
        assert_eq!(merged.raw(), ElectricPotential::new::<volt>(28.0000));
        assert_eq!(b.merge(a).raw(), merged.raw());
    }

    #[test]
    fn merge_takes_higher_raw_and_drops_lower_origins() {
        let a = potential_at(PotentialOrigin::Battery(1), 28.0012);
        let b = potential_at(PotentialOrigin::TransformerRectifier(1), 28.0000);

        let merged = a.merge(b);

        assert!(merged.is_single(PotentialOrigin::Battery(1)));
        assert_eq!(merged.raw(), ElectricPotential::new::<volt>(28.0012));
    }

    #[test]
    fn merge_is_not_associative() {
        // The counterexample ladder from direct_current.rs: 28.0000, 28.0006, 28.0012.
        let low = potential_at(PotentialOrigin::Battery(1), 28.0000);
        let mid = potential_at(PotentialOrigin::Battery(2), 28.0006);
        let high = potential_at(PotentialOrigin::TransformerRectifier(1), 28.0012);

        let left_first = low.merge(mid).merge(high);
        let right_first = low.merge(mid.merge(high));

        assert_ne!(left_first.origin_set(), right_first.origin_set());
    }

    #[test]
    fn none_is_unpowered() {
        assert!(Potential::none().is_unpowered());
        assert!(!Potential::none().is_powered());
    }

    #[test]
    fn same_single_source_queries() {
        let a = potential_at(PotentialOrigin::EngineGenerator(1), 115.);
        let b = potential_at(PotentialOrigin::EngineGenerator(1), 114.);
        let c = potential_at(PotentialOrigin::EngineGenerator(2), 115.);

        assert!(a.is_powered_by_same_single_source(&b));
        assert!(!a.is_powered_by_same_single_source(&c));
        assert!(a.is_only_powered_by_single_engine_generator());
        assert!(!a.merge(c).is_only_powered_by_single_engine_generator());
    }

    #[test]
    fn debug_shows_origins() {
        let mut set = OriginBitSet::empty();
        set.insert(PotentialOrigin::External);
        let text = format!("{set:?}");
        assert!(text.contains("External"), "{text}");
    }
}
