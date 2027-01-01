//! Ground that is wet and cold through is one block: the ice in it holds its grains together nearly as hard as stone. What
//! lies loose on it runs no more, no water gets into it, it stands as steep as it was, and it takes that much more to get
//! anything out of it. Once it thaws it is what it was. How wet and how warm the skin of a column is tells; nothing else
//! is kept.
use crate::ground::Ground;
use crate::place::Place;
use crate::stuff::{Stuff, Table};
use crate::terrain::{own, OWN};

/// Kilonewtons a square metre grains hold together with that are frozen to one block.
const STONY: f32 = 600.;
/// Degrees under nought at which all of the water in them is ice; and how wet they have to be for that to hold them at all,
/// and with all it can.
const THROUGH: f32 = 3.;
const BINDS: f32 = 0.1;
const BLOCK: f32 = 0.4;
/// Frozen so far nothing of it runs, and it lets no water in.
const HARD: f32 = 0.3;
/// The part of a bite that does not come out of it, frozen through.
const TOUGH: f32 = 0.85;

/// How far what is of grains, so warm and so wet, is frozen to one block, 0..1.
pub(crate) fn frozen(s: &Stuff, temp: f32, wet: f32) -> f32 {
    if temp >= 0. || s.wears <= 0. { return 0.; }
    (-temp / THROUGH).min(1.) * ((wet - BINDS) / (BLOCK - BINDS)).clamp(0., 1.)
}

/// Pascals a place of it holds to itself with (`own`), frozen as it may be.
pub(crate) fn binds(t: &Table, s: &Stuff, p: &Place) -> f32 {
    let wet = p.wet(t);
    own(s, wet).max(OWN * 1000. * STONY * frozen(s, p.temp, wet))
}

impl Ground {
    /// How far the ground of a column is frozen to one block, 0..1.
    pub fn frozen(&self, t: &Table, i: usize) -> f32 {
        let s = &self.soil[i];
        if s.temp >= 0. { return 0.; }
        frozen(t.get(s.stuff), s.temp, s.wet(t))
    }

    /// Whether so much of it is that nothing of it runs and no water gets into it.
    pub(crate) fn hard(&self, t: &Table, i: usize) -> bool { self.frozen(t, i) > HARD }

    /// Pascals more than its own that the ice in a column holds it with.
    pub(crate) fn iced(&self, t: &Table, i: usize) -> f32 { OWN * 1000. * STONY * self.frozen(t, i) }

    /// Kilonewtons a square metre the ground of a column holds what is set in it with, if it does so much unfrozen.
    pub(crate) fn sets_in(&self, t: &Table, i: usize, strong: f32) -> f32 { strong.max(STONY * self.frozen(t, i)) }

    /// How much of a bite a hand gets out of it, 0..1.
    pub(crate) fn yielding(&self, t: &Table, i: usize) -> f32 { 1. - TOUGH * self.frozen(t, i) }
}
