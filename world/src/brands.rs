//! A gale takes burning bits off a fire and lets them down where it goes, and what is dry there catches from them: so a fire
//! gets across a gap that its flames do not reach over. A blast or a push that stirs the air does the same. Rain puts them
//! out on their way, and they go out by themselves before long; what is wet does not catch.
use crate::math::square;
use crate::place::{burns, Place};
use crate::spray::{number, Spray};
use crate::stuff::Table;
use crate::World;
use rapier3d::math::Vector as V;

/// Metres a second of wind that begin to take any along, and how many go off a square metre in full flame in a second in
/// twice as much.
const TAKES: f32 = 8.;
const MANY: f32 = 0.15;
/// Kilograms of one, °C it has as it goes, and those it loses in a second; and no more of them in the air than so many.
const BIT: f32 = 0.02;
const GLOWS: f32 = 800.;
const COOLS: f32 = 110.;
const ALOFT: usize = 300;
/// °C below which it lights nothing any more. It burns on where it lies and gives so many times the heat that it came
/// with, all of it to so many square metres.
const LIGHTS: f32 = 350.;
const GIVES: f32 = 4.;
const SPOT: f32 = 0.02;

impl Spray {
    /// Whether it can light something.
    pub(crate) fn glows(&self, t: &Table) -> bool {
        self.temp > LIGHTS && burns(t, self.stuff)
    }

    /// What one goes through on its way: `rain` as hard as the sky does at its worst is 1.
    pub(crate) fn fades(&mut self, rain: f32, dt: f32) {
        self.temp = (self.temp - COOLS * (1. + 20. * rain) * dt).max(20.);
    }

    /// It comes to rest on that, which catches from it if it can.
    pub(crate) fn lights(&mut self, t: &Table, on: &mut Place) {
        let kj = GIVES * self.kg * t.get(self.stuff).heat * (self.temp - on.temp).max(0.);
        let most = self.temp.max(on.temp);
        on.heat_patch(t, kj, SPOT);
        // Nothing gets hotter from it than it is itself.
        let over = on.temp - most;
        if over > 0. { on.temp -= over; on.owed = (on.owed - over * on.cap(t)).max(0.); }
        self.temp = 60.;
    }
}

impl World {
    pub(crate) fn brands(&mut self, dt: f32) {
        if self.air.shoves.is_empty() && !self.fields.active() && self.air.max_wind2() < square(TAKES) { return; }
        let (g, air) = (&self.ground, &self.air);
        let from: Vec<_> = self.things.iter().filter(|th| th.place.burn > 0.2 && th.sky > 0.).filter_map(|th| {
            let [x, y, z] = air.plume_at(g.at(th.pos[0], th.pos[2])?);
            let wind = crate::math::hypot(x, z);
            (wind > TAKES).then(|| (th.id, V::new(0.7 * x, 0.5 * y, 0.7 * z), MANY * th.place.burn * th.place.area * (wind / TAKES - 1.) * dt))
        }).collect();
        for (id, vel, chance) in from {
            if self.spray.len() >= ALOFT || self.rand() > chance { continue; }
            let [a, b]: [f32; 2] = std::array::from_fn(|_| self.rand());
            let Some(th) = self.things.get_mut(id) else { continue };
            let (spots, n) = th.spots(0.8);
            let mut at = V::from(spots[((a * n as f32) as usize).min(n - 1)]);
            at.y = th.crest() + 0.1;
            let p = &mut th.place;
            // What it turns into, if that glows on; or a wisp of itself.
            let stuff = if p.ash > 2. * BIT && burns(&self.table, p.ash_of) {
                p.ash -= BIT;
                p.ash_of
            } else if p.mass > 2. * BIT && burns(&self.table, p.stuff) {
                p.loses(BIT);
                p.stuff
            } else { continue };
            let seed = number((b * 65536.) as usize, id as usize & 7);
            self.spray.push(Spray { at: at.into(), vel: (vel + V::Y * (1. + 2. * b)).into(), kg: BIT, stuff, temp: GLOWS, wet: 0., seed });
        }
    }
}
