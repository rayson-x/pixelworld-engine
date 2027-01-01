//! How well one thing holds on another by rubbing. A stuff has its friction dry (`friction`), and so much of that is left
//! when it is wet through or when a film of it lies between the two (`greased`): wet loam is slippery and wet sand is not,
//! and on oil everything slides. Mud is the worst of it, and ground that is soaked and frozen is glazed, as good as ice.
use crate::bodies::Body;
use crate::ground::{Ground, FILM};
use crate::stuff::{Phase, StuffId, Table};
use crate::things::{Thing, ThingId};
use crate::World;

/// The friction from which on ground holds what is on it as well as it ever does.
const SURE: f32 = 0.6;
/// The part of its friction mud has.
pub(crate) const MUDDY: f32 = 0.15;
/// How wet a stuff is from which on that tells, wet through at 1.
const DAMP: f32 = 0.5;
/// The part of it that plants make good with their roots, standing thick.
const TUFTS: f32 = 0.9;
/// Metres over the ground a thing may be and still lie on it.
const ON: f32 = 0.025;
/// Steps from one look at what lies still to the next.
const LOOKS: u64 = 30;

/// So much of its friction a stuff has, so wet.
fn left(t: &Table, stuff: StuffId, wet: f32) -> f32 {
    1. - (1. - t.get(stuff).greased) * ((wet - DAMP) / (1. - DAMP)).clamp(0., 1.)
}

impl Ground {
    /// The friction of what lies on top of a column, where that is less than it takes to stand sure on it.
    pub(crate) fn slick(&self, t: &Table, i: usize) -> Option<f32> {
        let (p, soil) = (&self.pool[i], &self.soil[i]);
        if self.ice(i) > 0. { return Some(t.get(if p.ash > 0. { p.ash_of } else { p.stuff }).friction); }
        let wet = soil.wet(t).min(1.);
        let bare = 1. - TUFTS * self.thick(t, i);
        let mut f = t.get(soil.stuff).friction * (1. - (1. - left(t, soil.stuff, wet)) * bare);
        if self.runny(t, i) > FILM { f = f.min(MUDDY * t.get(soil.stuff).friction); }
        let glaze = self.frozen(t, i) * ((wet - DAMP) / (1. - DAMP)).clamp(0., 1.) * bare;
        if glaze > 0. {
            let ice = t.get(t.water).lines.iter().find(|l| !l.over && l.drinks <= 0.).map_or(f, |l| t.get(l.into).friction);
            f += (ice - f) * glaze;
        }
        let film = t.get(p.stuff);
        if film.phase == Phase::Liquid && self.depth(t, i) > 0.5 * FILM { f *= film.greased; }
        (f < SURE).then_some(f)
    }
}

impl Thing {
    /// Its own friction, as wet as it is, and with what clings to it.
    pub(crate) fn slides(&self, t: &Table) -> f32 {
        let oiled = self.coat.as_ref().map_or(1., |c| 1. - (1. - t.get(c.stuff).greased) * self.coated());
        t.get(self.place.stuff).friction * left(t, self.place.stuff, self.place.wet(t)) * oiled
    }
}

impl World {
    /// What moves slides on the ground under it as that is now, and what lies still goes when it holds no more.
    pub(crate) fn footing(&mut self) {
        let (g, t) = (&self.ground, &self.table);
        let under = |th: &Thing| g.at(th.pos[0], th.pos[2]).filter(|&i| th.base() <= g.height[i] + ON).and_then(|i| g.slick(t, i));
        for th in self.things.moving() {
            let (true, Some(body)) = (th.free, th.body) else { continue };
            self.bodies.friction(body, th.slides(t), under(th));
        }
        if self.steps % LOOKS != 0 { return; }
        let lies: Vec<(ThingId, Body, f32)> = self.things.iter()
            .filter(|th| th.free && !th.spent)
            .filter_map(|th| Some((th.id, th.body?, under(th)?)))
            .collect();
        for (id, body, floor) in lies {
            let own = self.things.get(id).map_or(floor, |th| th.slides(t));
            if self.bodies.friction(body, own, Some(floor)) { self.bodies.wake(body); }
        }
    }
}
