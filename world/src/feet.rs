//! What the foot of something stands on: the layer that bears it, and not the little that is strewn over that. In mud it has
//! no hold; and where some of what bears a building goes soft and the rest does not, it lets go of the ground, goes down on
//! that side and leans.
use crate::ground::Ground;
use crate::holds::MUD;
use crate::slick::MUDDY;
use crate::stuff::{StuffId, Table};

/// Metres a layer has to be thick to bear a foot. What lies thinner is strewn on what is under it.
const BEARS: f32 = 0.05;
/// The part of its hold on a foot that earth keeps as mud.
const LOOSENED: f32 = 0.1;

/// What a foot stands on.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct Under {
    pub stuff: StuffId,
    pub mud: bool,
}

impl Under {
    /// How much of its hold on what is pulled out of it or pushed along it it keeps, as wet as it is.
    pub(crate) fn grip(&self, t: &Table, g: &Ground, i: usize) -> f32 {
        let wet = if self.mud { LOOSENED } else { 1. - MUD * g.soil[i].wet(t).min(1.) };
        wet.max(g.frozen(t, i))
    }

    /// Its friction under what stands on it.
    pub(crate) fn rubs(&self, t: &Table) -> f32 { t.get(self.stuff).friction * if self.mud { MUDDY } else { 1. } }
}

impl Ground {
    /// What bears a foot in a column that is at this height.
    pub(crate) fn under_foot(&self, t: &Table, i: usize, y: f32) -> Under {
        let mut on = Under { stuff: self.soil[i].stuff, mud: false };
        let mut top = self.height[i];
        for b in self.land.beds.get(&i).into_iter().flatten().rev() {
            if b.gap.high > 0. { break; }
            let low = top - b.depth(t, self.area());
            on = Under { stuff: b.stuff, mud: b.mud() };
            if top.min(y) - low >= BEARS { break; }
            top = low;
        }
        on
    }
}
