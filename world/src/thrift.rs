//! The smaller the cheaper (WORLD.md §10). There is room for so many loose bodies on their way at a time; past that what
//! breaks goes to fewer and larger pieces, and the least of what has broken goes a grade down: to rubble where it lies, and
//! to crumbs, which come down and are rubble, where it flies. Nothing is lost on the way: its kilograms, its water, its heat.
use crate::breaks::Knock;
use crate::place::Place;
use crate::things::ThingId;
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;

/// So many loose bodies may be awake.
const ROOM: usize = 600;
/// Cubic metres: with just as many awake as there is room for nothing larger than this goes a grade down. It grows with
/// the square of the crowd, up to what is a house wall.
const LEAST: f32 = 0.06;
const MOST: f32 = 6.;
/// So many go a grade down in one step, and one in so many of those that are too many besides.
const DOWN: usize = 24;
const SHARE: usize = 12;
/// Metres: no heap that comes of it is higher than this where it comes to lie.
const ROLLED: f32 = 0.6;

#[derive(Default)]
pub(crate) struct Thrift {
    /// How many bodies were awake when this step began.
    awake: usize,
}

impl World {
    /// How many times as many are on their way as there is room for; 1 as long as there is.
    pub(crate) fn crowd(&self) -> f32 {
        (self.thrift.awake as f32 / ROOM as f32).max(1.)
    }

    /// Cubic metres under which what breaks is not worth a body of its own.
    fn cheap(&self) -> f32 {
        let c = self.crowd();
        if c > 1. { (LEAST * c * c).min(MOST) } else { 0. }
    }

    /// Each step: who is the least of too many.
    pub(crate) fn thrift(&mut self) {
        self.thrift.awake = self.bodies.awake();
        let over = self.thrift.awake.saturating_sub(ROOM);
        if over == 0 { return; }
        let _work = crate::trace::work(crate::trace::Breaking, "thrift", over);
        let least = self.cheap();
        let mut all: Vec<(f32, ThingId)> = self.things.moving()
            .filter(|th| th.free && th.limb == 0 && !th.earth() && th.vessel == 0. && th.turns == 0. && self.limit(th) > 0.)
            .map(|th| (self.solid(th), th)).filter(|a| a.0 < least && a.1.body.is_some_and(|b| {
                // What is whole yet goes only if it is small, and comes down as rubble does already (`beds`).
                (a.1.piece || a.1.spent || a.0 < LEAST && !self.bodies.solid(b)) && self.bodies.pose(b).is_some_and(|p| !p.3)
            })).map(|a| (a.0, a.1.id)).collect();
        let n = (DOWN + over / SHARE).min(all.len());
        if n == 0 { return; }
        if n < all.len() { all.select_nth_unstable_by(n - 1, |a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1))); all.truncate(n); }
        all.sort_unstable_by_key(|a| a.1);
        self.nearby.refresh(&self.ground, &self.things);
        for (_, id) in all { self.grade_down(id); }
    }

    /// In a crowd a thing that breaks is not worth its pieces: it is rubble, or crumbs on their way down. False if there is
    /// room enough, or it is too large for that. `k`: what broke it.
    pub(crate) fn not_worth_it(&mut self, k: &Knock) -> bool {
        let Some(th) = self.thing(k.id).filter(|th| th.limb == 0 && !th.earth() && th.vessel == 0.) else { return false };
        if self.solid(th) >= self.cheap() { return false; }
        if !th.free {
            let vel = self.carry_on(k, self.thing(k.id).unwrap().mass(), 0.);
            self.let_go(k.id, vel);
        }
        self.grade_down(k.id);
        true
    }

    /// Of one that is loose: what lies on the ground is a heap there, what flies is crumbs as fast as it went.
    fn grade_down(&mut self, id: ThingId) {
        let Some(th) = self.thing(id) else { return };
        if !self.low_down(th) && self.airy() { return self.mill(id); }
        let (place, pos, mass) = (th.place, V::from(th.pos), th.mass());
        let soaked = place.water.min(self.table.get(place.stuff).soak * (place.mass + place.ash));
        if place.water > soaked { self.spill(pos.into(), [0.; 3], place.water - soaked, place.mixed(&self.table).temp); }
        self.events.push(Event { what: What::Shatter, at: pos.into(), size: mass / BUCKET, stuff: place.stuff });
        let foot = self.thing(id).unwrap().foot().max(self.solid(self.thing(id).unwrap()) / ROLLED);
        self.end(id);
        self.ground.strew(&self.table, pos.into(), foot, &Place { water: soaked, vessel: 0., ..place });
    }

    /// More are on their way than there is room for. What holds is weighed with the rules then, every third step, and not
    /// each time something of it changed; and what comes to lie on the ground is painted in turns.
    pub fn crowded(&self) -> bool {
        self.thrift.awake > ROOM
    }

    /// Into how many pieces it goes at the most, where there is a crowd.
    pub(crate) fn fewer(&self, n: usize) -> usize {
        ((n as f32 / self.crowd()) as usize).max(2).min(n)
    }
}
