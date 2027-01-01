//! What a liquid leaves on a thing it ran over, or that lay in it. Of what burns that is enough to matter: it catches before
//! the thing does, all over it at once, and the thing by it. Nothing here knows oil: it is any liquid that burns.

use crate::place::{bathe, burns, turn, Left, Place};
use crate::stuff::{Phase, StuffId, Table};
use crate::things::Thing;

/// Kilograms that cling to a square metre, and the part of them that is gone again in a second. What is thinner than that
/// part of it is nothing any more.
const CLINGS: f32 = 0.35;
const GOES: f32 = 0.004;
const TRACE: f32 = 0.05;

pub(crate) fn clings(t: &Table, stuff: StuffId) -> bool { burns(t, stuff) && t.get(stuff).phase == Phase::Liquid }

impl Thing {
    /// So many kilograms of a liquid come over it. How much of that stays on it.
    pub(crate) fn coats(&mut self, t: &Table, stuff: StuffId, kg: f32, temp: f32) -> f32 {
        if !clings(t, stuff) { return 0.; }
        let area = self.place.area;
        let c = self.coat.get_or_insert_with(|| Box::new(Place::of(stuff, 0., area, temp)));
        if c.stuff != stuff { return 0.; }
        let takes = (CLINGS * area - c.mass).clamp(0., kg);
        if takes > 0. {
            c.temp = (c.temp * c.mass + temp * takes) / (c.mass + takes);
            c.mass += takes;
            c.full = c.full.max(c.mass);
        }
        takes
    }

    /// That over one step: as warm as what it lies on, until it burns. Then it is a fire on all of it.
    pub(crate) fn coat_turns(&mut self, t: &Table, airy: bool, dt: f32) -> Option<Left> {
        let c = self.coat.as_mut()?;
        c.area = self.place.area;
        c.temp = if c.burn > 0. { c.temp.max(self.place.temp) } else { self.place.temp.max(c.temp + (self.place.temp - c.temp) * dt.min(1.)) };
        let left = turn(t, c, airy, dt);
        if c.burn > 0. { bathe(t, &mut self.place, left.flame, c.burn, c.burn * c.area, dt); }
        c.mass -= c.mass * (GOES * dt).min(1.);
        if c.mass < TRACE * CLINGS * c.area || c.is_empty() { self.coat = None; }
        Some(left)
    }

    /// A piece of something takes along what clung to that, as far as its own outside goes.
    pub(crate) fn coat_from(&mut self, whole: &Option<Box<Place>>) {
        self.coat = whole.as_ref().map(|c| Box::new(c.part((self.place.area / c.area.max(1e-6)).min(1.))));
    }

    /// How hard it burns, or what is on it, 0..1.
    pub fn blazes(&self) -> f32 { self.place.burn.max(self.coat.as_ref().map_or(0., |c| c.burn)) }

    /// How much of it that covers, 0..1.
    pub(crate) fn coated(&self) -> f32 { self.coat.as_ref().map_or(0., |c| (c.mass / (CLINGS * c.area)).min(1.)) }

    /// How wet it looks, 0..1: with water, or with what clings to it.
    pub fn shines(&self, t: &Table) -> f32 {
        self.place.wet(t).min(1.).max(self.coated())
    }
}
