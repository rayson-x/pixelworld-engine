//! A place is anything that holds stuff and quantities: the soil of a ground cell, the grass on it, the water
//! lying on it, a plank, a rock, an animal. Every rule of the world is written here once, for places, and
//! never for a particular thing:
//!
//!   rule 2  what is higher flows to what is lower   `share_heat`, `share_water`, `meet_air`
//!   rule 3  past a line, stuff turns                `turn`
//!   rule 4  properties follow the quantities        wet stuff must boil dry inside `turn`; `left`, `soft`
//!   rule 1  nothing from nothing                    whatever leaves a place is handed back in `Left`

use crate::stuff::{Phase, StuffId, Table, NONE};

/// Kilojoules to warm a kilogram of water by one degree.
const WATER_HEAT: f32 = 4.2;
/// Solids warm from the outside in: only this depth (metres) under the surface takes part.
const SKIN: f32 = 0.02;
/// How fast heat crosses a touch, kJ per second per m² per degree, for perfect conductors.
const HEAT_SPEED: f32 = 6.0;
/// How fast water crosses a touch, kg per second per m² per unit of level difference.
const WATER_SPEED: f32 = 3.0;
/// Share of a fire's heat that stays in the burning stuff itself; the rest rises into the air over it.
const OWN_SHARE: f32 = 0.5;
/// Rule 4 for a fire that leaves behind something that burns in its turn (wood leaves char): the char
/// covers what is left. It burns as hard as it can until this share of what it feeds on is left, then dies
/// down with what is left, to no less than `EMBERS` of its strength. Grass, leaves and straw leave only
/// ash and burn through as they began. The last `SPENT` of what any fire feeds on chars through with the
/// rest: a fire leaves no sliver.
const FADE: f32 = 0.4;
const EMBERS: f32 = 0.35;
const SPENT: f32 = 0.01;
/// Flames are burning gas. A fire flames in full when this share of what it burns leaves as smoke, and
/// less the less it smokes: char gives off next to none and only glows.
const FLAMES: f32 = 0.5;
/// How strongly a flame heats the surface it bathes, kJ per second per degree, per m² of that surface.
const FLAME: f32 = 0.12;
/// In the few seconds a flame takes to light something, only this depth of its skin gets hot (metres):
/// much less than `SKIN`, which is how deep slow warming goes. That is for what is no denser than wood. The denser
/// something is, the faster its face passes heat inward: stone gets hot four times as deep, and so four times as slowly.
const SCORCH: f32 = 0.0012;
const LIGHT: f32 = 600.;
/// The part of that of a liquid that burns: no more of it than what goes off as vapour.
const VAPOUR: f32 = 0.15;
/// Seconds in which the scorched outside shares what it has with the rest of the skin, and the part of what rises off a
/// fire that goes into that instead.
const EVENS: f32 = 60.;
/// Degrees past a line that pays for itself (melting, boiling, freezing) at which it goes twice as fast.
const RUSH: f32 = 40.;
const PAYS: f32 = 0.5;
const SPOT: f32 = 1200.;
const MILD: f32 = 20.;
/// How wet a plant still is when it has withered.
const DRY: f32 = 0.1;
/// °C: nothing given to a place from outside makes it colder than liquid air.
const COLDEST: f32 = -190.;
/// And nothing makes it hotter than this: what little there is of it is gone before.
const GLARING: f32 = 3000.;
/// What melts has all its strength below such a part of its melting point, both over absolute zero, and next to none from such a
/// part of it on: what bends, and what breaks. Below `WARM` °C nothing in the table is soft.
const SOFT: [f32; 2] = [0.45, 0.72];
const HARD: [f32; 2] = [0.8, 0.97];
const LIMP: f32 = 0.06;
const OUTER: f32 = 0.8;
const WARM: f32 = 120.;
const KELVIN: f32 = 273.;
/// °C at which what is dry begins to be brittle, so many degrees sooner what is soaked; so many more and it is as brittle as it
/// gets.
const CRISP: f32 = -30.;
const SOAKED: f32 = 25.;
const CRISPER: f32 = 40.;
/// A thing is bigger than a flame. Its hottest part cannot have more flame on it than this, however many
/// burn along it.
pub const BATHED: f32 = 2.0;
/// With only this share of it left, a thing has no strength at all: fire eats it from the outside in.
const GONE: f32 = 0.4;
/// What may go by in a place between two looks at it: degrees, parts of all the water it can hold and of all that was
/// there, and kilograms that stand on a square metre.
const WARMS: f32 = 1.0;
const SHARE: f32 = 0.075;
const RISES: f32 = 0.3;

#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Place {
    pub stuff: StuffId,
    /// Kilograms of `stuff` still here.
    pub mass: f32,
    /// Kilograms there were when it became this stuff.
    pub full: f32,
    /// Kilograms of what it has turned into and that stay here (char in a burning plank, ice in a pond).
    pub ash: f32,
    pub ash_of: StuffId,
    /// °C at the surface.
    pub temp: f32,
    /// Kilograms of water in it or on it.
    pub water: f32,
    /// Kilograms of water it can hold on top of what its stuff soaks up (a trough, a bucket).
    pub vessel: f32,
    pub charge: f32,
    /// A continuous boil makes one sound, not one every turn.
    pub boiling: bool,
    /// How hard it flames right now, 0..1: 1 a fire in full flame, down to `EMBERS` as what it feeds on runs
    /// out, about 0.2 for char that only glows.
    pub burn: f32,
    /// Square metres of surface open to what is around it.
    pub area: f32,
    /// Kilojoules its temperature stands for that it never got: a flame makes only the outside of it hot, and the whole
    /// place follows. As the outside shares with the rest that goes again; a fire pays for it out of its own heat.
    pub owed: f32,
}

/// What left a place in one turn. The caller hands each amount to where it goes: gas to the air, liquid to
/// the ground under it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Left {
    /// Kilograms of water that went up as vapour.
    pub vapor: f32,
    /// Kilograms of smoke.
    pub smoke: f32,
    /// Kilograms of liquid that ran off, and which stuff.
    pub liquid: f32,
    pub liquid_of: StuffId,
    /// Solids that came off it and fell (the ash of its char), and how many kilograms of each.
    pub fell: [(StuffId, f32); 4],
    /// Kilojoules that rose into the air over it, arriving no hotter than `flame`.
    pub heat: f32,
    pub flame: f32,
    /// It caught fire in this turn.
    pub lit: bool,
    /// It stopped burning in this turn.
    pub out: bool,
    /// It stopped because water or the lack of air put it out, not because it burnt itself out.
    pub doused: bool,
    /// Its stuff was used up and it became what it was turning into.
    pub became: bool,
    /// Degrees that water boiling off it took from its outside.
    pub chill: f32,
    /// Kilograms of sap that went back to its roots as it withered.
    pub sap: f32,
}

impl Left {
    pub(crate) fn falls(&mut self, stuff: StuffId, kg: f32) {
        let k = self.fell.iter().position(|f| f.1 <= 0. || f.0 == stuff).unwrap_or(3);
        self.fell[k] = (stuff, self.fell[k].1.max(0.) + kg);
    }

    /// What fell, each as a place of its own on so many square metres.
    pub(crate) fn fallen(&self, area: f32, temp: f32) -> impl Iterator<Item = Place> {
        self.fell.into_iter().filter(|f| f.1 > 0.).map(move |(stuff, kg)| Place::of(stuff, kg, area, temp))
    }
}

/// The flame over something burning. It is hot gas with a size, and it heats whatever it reaches: this is
/// how fire gets from one thing to the next without the two touching. Wind leans it over.
#[derive(Clone, Copy, Debug)]
pub struct Flame {
    pub at: [f32; 3],
    /// °C.
    pub temp: f32,
    /// How hard what is under it burns, 0..1.
    pub burn: f32,
    /// Square metres of burning surface under it.
    pub area: f32,
    /// Metres it reaches sideways. It reaches three times as far along the plume.
    pub reach: f32,
    /// Direction carried by a local current. In still, weightless air there is no axis.
    axis: [f32; 3],
    /// Something is over it that keeps the wind off.
    pub(crate) still: bool,
}

impl Flame {
    const UP: [f32; 3] = [0.0, 1.0, 0.0];

    /// The flame over a place that is burning now, if it is.
    pub fn over(p: &Place, at: [f32; 3], temp: f32) -> Option<Flame> {
        if p.burn <= 0.0 {
            return None;
        }
        Some(Flame { at, temp, burn: p.burn, area: p.area, reach: 0.55 + 0.55 * p.area.sqrt(), axis: Self::UP, still: false })
    }

    pub(crate) fn bend(&mut self, [x, y, z]: [f32; 3], wind: (f32, f32)) {
        if x == 0.0 && z == 0.0 && y > 0.0 {
            return;
        }
        let v = [x + wind.0, y, z + wind.1];
        let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        self.axis = if speed > 0.01 { v.map(|a| a / speed) } else { [0.0; 3] };
    }

    pub(crate) fn bent(&self) -> bool {
        self.axis != Self::UP
    }

    fn lean(up: f32) -> f32 {
        (0.12 * (1.0 + up.max(0.0))).min(0.4)
    }

    pub(crate) fn tip(&self, wind: (f32, f32)) -> [f32; 3] {
        let wind = if self.still { (0., 0.) } else { wind };
        let h = 3.0 * self.reach;
        let lean = if self.bent() { 0.0 } else { Self::lean(h) };
        [self.at[0] + h * self.axis[0] + wind.0 * lean, self.at[1] + h * self.axis[1], self.at[2] + h * self.axis[2] + wind.1 * lean]
    }

    /// Include the whole sideways projection when looking for places a flame could reach.
    pub(crate) fn width(&self) -> f32 {
        self.reach * (1.0 + 3.0 * self.axis[0].abs().max(self.axis[2].abs()))
    }

    /// Nothing in the upright box round `mid`, `half` to each side, is in reach of it.
    pub(crate) fn misses(&self, mid: [f32; 3], half: [f32; 3], wind: (f32, f32)) -> bool {
        let wind = if self.still { (0., 0.) } else { wind };
        if self.bent() {
            // The box that just holds the tilted plume, foot to tip, and a hair more for rounding.
            return (0..3).any(|i| {
                let (tip, foot) = (3.0 * self.reach * self.axis[i], -0.6 * self.reach * self.axis[i]);
                let (d, r) = (mid[i] - self.at[i], half[i] + self.reach + 1e-3);
                d - r > tip.max(foot) || d + r < tip.min(foot)
            });
        }
        mid[1] - half[1] > self.at[1] + 3. * self.reach || mid[1] + half[1] < self.at[1] - 0.6 * self.reach
            || (mid[0] - self.at[0]).abs() > half[0] + self.reach + 0.4 * wind.0.abs()
            || (mid[2] - self.at[2]).abs() > half[2] + self.reach + 0.4 * wind.1.abs()
    }

    /// Nearest point on the flame axis to a thing's middle.
    pub(crate) fn along(&self, p: [f32; 3]) -> [f32; 3] {
        let d = [0, 1, 2].map(|i| p[i] - self.at[i]);
        let up = (d[0] * self.axis[0] + d[1] * self.axis[1] + d[2] * self.axis[2]).clamp(0.0, 3.0 * self.reach);
        [0, 1, 2].map(|i| self.at[i] + up * self.axis[i])
    }

    /// How much of the flame reaches a point, 0..1. `wind` leans the flame downwind.
    pub fn reaches(&self, to: [f32; 3], wind: (f32, f32)) -> f32 {
        let wind = if self.still { (0., 0.) } else { wind };
        if self.bent() {
            // Rotate the same long, tapering flame into the direction the gas goes.
            let d = [0, 1, 2].map(|i| to[i] - self.at[i]);
            let up = d[0] * self.axis[0] + d[1] * self.axis[1] + d[2] * self.axis[2];
            let rise = if up >= 0.0 { 1.0 - up / (3.0 * self.reach) } else { 1.0 + up / (0.6 * self.reach) };
            let across = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - up * up).max(0.0).sqrt();
            return crate::math::square((1.0 - across / self.reach).max(0.0)) * rise.max(0.0);
        }
        let up = to[1] - self.at[1];
        let rise = if up >= 0.0 { 1.0 - up / (3.0 * self.reach) } else { 1.0 + up / (0.6 * self.reach) };
        if rise <= 0.0 {
            return 0.0;
        }
        let lean = Self::lean(up);
        let dx = to[0] - (self.at[0] + wind.0 * lean);
        let dz = to[2] - (self.at[2] + wind.1 * lean);
        let side = 1.0 - (dx * dx + dz * dz).sqrt() / self.reach;
        if side <= 0.0 {
            return 0.0;
        }
        side * side * rise
    }

}

/// Rule 2 between flame and a place it bathes: heat from the flame into the place.
/// `most`: how much flame is on its hottest part, the burn of each flame there times the share of it that
/// reaches (see `Flame::reaches`), summed. `flames`: square metres of flame on it in all, each flame's
/// burn × share × area.
///
/// Flame heats what it touches, square metre by square metre. The part of a haystack or a wall that stands
/// in the flame gets hot as fast as a small thing of the same stuff would, and the place follows its
/// hottest part: for its skin the size of the fire does not matter, and only the scorched outside of the
/// skin has to get hot. Water standing in it is one body that the whole of the heat has to warm, so there
/// the size of the fire is what counts: a full trough beside a burning wall stays full, and a full bucket
/// does not catch.
pub fn bathe(t: &Table, p: &mut Place, temp: f32, most: f32, flames: f32, dt: f32) {
    if most <= 0.0 || p.is_empty() || p.temp >= temp {
        return;
    }
    let (skin, body) = p.caps(t);
    let bathed = (flames / most).min(p.area).max(1e-4);
    let scorched = skin * p.scorches(t) * bathed / p.area;
    let f = 1.0 - crate::math::exp(-FLAME * most * bathed / (scorched + body).max(1e-4) * dt);
    let more = (temp - p.temp) * f;
    p.temp += more;
    p.owed += more * (skin - scorched).max(0.);
}

/// Rule 2 across a gap: so many kJ a second shine on each of `lit` square metres of it, from something as hot as `temp`.
/// They land on the same thin skin that a flame scorches. Returns the kJ that came.
pub(crate) fn shone(t: &Table, p: &mut Place, temp: f32, gets: f32, lit: f32, dt: f32) -> f32 {
    if gets <= 0. || p.is_empty() || p.temp >= temp - 1. {
        return 0.;
    }
    let (most, lit) = (gets / (FLAME * (temp - p.temp)), lit.min(p.area));
    bathe(t, p, temp, most, most * lit, dt);
    gets * lit * dt
}

impl Place {
    pub fn of(stuff: StuffId, mass: f32, area: f32, temp: f32) -> Place {
        Place {
            stuff,
            mass,
            full: mass,
            temp,
            area,
            ..Place::default()
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.stuff == NONE || self.mass + self.ash <= 0.0
    }

    /// Newtons with which it bears itself up (`lift`). What pushes at it still meets all of its mass.
    pub(crate) fn borne(&self, t: &Table) -> f32 {
        let s = t.get(self.stuff);
        if s.lift == 0. { 0. } else { self.mass * (9.81 - s.falls(self.wet(t))) }
    }

    /// Kilograms of a plant that are withered and stand among the rest of it.
    pub(crate) fn dead(&self, t: &Table) -> f32 {
        if self.ash > 0. && self.ash_of == t.get(self.stuff).withers { self.ash } else { 0. }
    }

    /// How much of a plant is withered, 0..1.
    pub fn withered(&self, t: &Table) -> f32 {
        if t.get(self.stuff).withered { 1. } else { self.dead(t) / (self.mass + self.ash).max(1e-6) }
    }

    /// Kilojoules to warm it one degree.
    pub fn cap(&self, t: &Table) -> f32 {
        let (skin, body) = self.caps(t);
        (skin + body).max(0.02)
    }

    /// The same in two parts: its skin with the water soaked into it, which heats patch by patch; and what
    /// is one mixed body, the water standing in a vessel or the whole of a liquid, which heats as one.
    pub fn caps(&self, t: &Table) -> (f32, f32) {
        let s = t.get(self.stuff);
        let solid = self.mass + self.ash;
        if s.phase == Phase::Liquid {
            let all = s.heat * self.mass + t.get(self.ash_of).heat * self.ash + WATER_HEAT * self.water;
            // What burns lies hot on itself where it does: that has a skin, as what is solid.
            return if burns(t, self.stuff) { (all * (self.area * SKIN * s.density / solid.max(1e-6)).min(1.), 0.) } else { (0., all) };
        }
        let soaked = self.water.min(s.soak * solid);
        (s.heat * solid.min(self.area * SKIN * s.density) + WATER_HEAT * soaked, WATER_HEAT * (self.water - soaked))
    }

    /// How much of its skin gets hot in the few seconds that a flame is on it, 0..1.
    fn scorches(&self, t: &Table) -> f32 {
        let s = t.get(self.stuff);
        (SCORCH / SKIN * (s.density / LIGHT).max(1.) * if s.phase == Phase::Liquid { VAPOUR } else { 1. }).min(1.)
    }

    /// Kilograms of water it can hold.
    pub fn water_room(&self, t: &Table) -> f32 {
        t.get(self.stuff).soak * (self.mass + self.ash) + self.vessel
    }

    /// Kilograms of water that stand in it: what it carries over what its stuff soaks up.
    pub fn stands(&self, t: &Table) -> f32 {
        (self.water - t.get(self.stuff).soak * (self.mass + self.ash)).max(0.0)
    }

    /// How wet, 0..1 (and past 1 while water it cannot hold is still on it).
    pub fn wet(&self, t: &Table) -> f32 {
        let room = self.water_room(t);
        if room > 1e-6 {
            self.water / room
        } else if self.water > 0.0 {
            1.0
        } else {
            0.0
        }
    }

    /// Damp fibres make a conducting path as the gaps between them fill.
    pub fn spark(&self, t: &Table) -> f32 {
        let dry = t.get(self.stuff).spark;
        (dry + 0.7 * t.get(t.water).spark * crate::math::square(self.wet(t).min(1.0))).min(1.0)
    }

    /// How much of it is left, 1 → 0 as it burns or melts away.
    pub fn left(&self) -> f32 {
        if self.full > 0.0 {
            (self.mass / self.full).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Rule 4: how much of its strength it still has. Wood burnt more than half through holds nothing.
    pub fn sound(&self) -> f32 {
        let l = ((self.left() - GONE) / (1.0 - GONE)).clamp(0.0, 1.0);
        l * l
    }

    /// What it turns into stays in it, unless something else than that is mixed in with it already.
    fn leaves(&mut self, stuff: StuffId, kg: f32, left: &mut Left) {
        if self.ash > 0. && self.ash_of != stuff {
            left.falls(stuff, kg);
        } else {
            self.ash += kg;
            self.ash_of = stuff;
        }
    }

    /// More of the same comes to it.
    pub(crate) fn joins(&mut self, t: &Table, more: &Place) {
        let (old, new) = (self.cap(t), more.cap(t));
        self.temp = (self.temp * old + more.temp * new) / (old + new);
        self.mass += more.mass;
        self.full = self.full.max(self.mass);
        if self.ash <= 0. { self.ash_of = more.ash_of; }
        self.ash += more.ash;
        self.water += more.water;
        self.charge += more.charge;
        self.owed += more.owed;
        self.burn = self.burn.max(more.burn);
    }

    /// Pour water in, at its own temperature.
    pub fn add_water(&mut self, t: &Table, kg: f32, temp: f32) {
        if kg <= 0.0 {
            return;
        }
        let cap = self.cap(t);
        let add = WATER_HEAT * kg;
        self.temp = (self.temp * cap + temp * add) / (cap + add);
        self.water += kg;
    }

    /// Drops land on the same thin skin that a flame scorches. What flashes into
    /// steam there never soaks in. Standing liquid still has to cool as a whole.
    pub fn drops(&mut self, t: &Table, kg: f32, temp: f32, area: f32) -> f32 {
        if kg <= 0.0 {
            return 0.0;
        }
        let mut vapor = 0.0;
        for line in &t.get(t.water).lines {
            if line.over && line.heat < 0.0 && self.temp > line.at {
                let (skin, body) = self.caps(t);
                let hit = (area / self.area.max(1e-4)).clamp(0.0, 1.0);
                let cap = (skin * self.scorches(t) * hit + body).max(1e-4);
                let cost = -line.heat + WATER_HEAT * (line.at - temp).max(0.0);
                vapor = ((self.temp - line.at) * cap / cost).min(kg);
                let less = vapor * cost / cap;
                self.temp -= less;
                self.owed = (self.owed - less * (skin + body - cap)).max(0.);
                break;
            }
        }
        self.add_water(t, kg - vapor, temp);
        vapor
    }

    /// Something loose and cooler comes on so many square metres of it: that takes of the heat of its skin there, and melts by
    /// it as far as it goes. How warm the rest of it is then, the kilograms that melted, what they are, and how warm.
    pub(crate) fn strewn(&mut self, t: &Table, of: StuffId, kg: f32, temp: f32, area: f32) -> (f32, f32, StuffId, f32) {
        let s = t.get(of);
        let (skin, body) = self.caps(t);
        let cap = (skin * self.scorches(t) + body).max(1e-4);
        let hit = (area / self.area.max(1e-4)).clamp(0., 1.);
        let (own, mut warm, mut less, mut runs) = (s.heat * kg, temp, 0., (0., NONE, temp));
        if let Some(line) = s.lines.iter().find(|l| l.over && l.heat < 0. && l.at < self.temp && t.get(l.into).phase == Phase::Liquid) {
            let cost = -line.heat + s.heat * (line.at - temp).max(0.);
            runs = (((self.temp - line.at) * cap * hit / cost).min(kg), line.into, line.at);
            less = runs.0 * cost / cap;
        } else if own > 0. {
            warm = (self.temp * cap * hit + temp * own) / (cap * hit + own);
            less = hit * (self.temp - warm);
        }
        self.temp -= less;
        self.owed = (self.owed - less * (skin + body - cap)).max(0.);
        (warm, runs.0, runs.1, runs.2)
    }

    /// Add kilojoules of heat.
    pub fn add_heat(&mut self, t: &Table, kj: f32) {
        self.temp += kj / self.cap(t);
    }

    /// The same on so many square metres of it. What is larger than that gets hot there, and follows as under a flame.
    /// What conducts well takes it along itself at once, and past `SPOT` a place does not keep it to itself.
    pub fn heat_patch(&mut self, t: &Table, kj: f32, lit: f32) {
        let kj = kj.max(self.takes(t, f32::NEG_INFINITY)).min((GLARING - self.temp).max(0.) * self.cap(t));
        let (skin, body) = self.caps(t);
        // What burns catches on its very outside, as under a flame.
        let outer = if burns(t, self.stuff) { self.scorches(t) } else { crate::melts::outside(t, self.stuff) };
        let part = skin * outer * (lit / self.area.max(1e-6) + crate::math::square(t.get(self.stuff).conduct)).min(1.);
        let cap = (skin + body).max(0.02);
        let all = kj / cap;
        let more = if kj > 0. { (kj / (part + body).max(0.02)).min(all.max(SPOT - self.temp)) } else { all };
        self.temp += more;
        self.owed += more * cap - kj;
    }

    /// Kilojoules it holds on each square metre of it, over nothing.
    pub(crate) fn warmth(&self, t: &Table) -> f32 { (self.temp * self.cap(t) - self.owed) / self.area.max(1e-3) }

    /// Maximum heat a flame or a hot patch could have given the outside.
    /// Heating a whole face gives the largest ratio of heat received to
    /// heat still owed. Allow for a little of the debt spreading inward
    /// (evens) between readings. Warming the whole body adds no debt.
    pub(crate) fn surface_heat(&self, t: &Table, before: f32) -> f32 {
        let growth = self.owed - before;
        if growth <= 0. { return 0.; }
        let part = self.scorches(t);
        if part >= 1. { return f32::INFINITY; }
        growth * (part / (1. - part)) * 1.05
    }

    /// Something thin on it is ablaze: its outside is as hot as that.
    pub(crate) fn kindle(&mut self, t: &Table, temp: f32) {
        let more = (temp - self.temp).max(0.);
        self.temp += more;
        self.owed += more * self.cap(t);
    }

    /// How much of so many kilojoules it takes: from outside nothing gets hotter than `SPOT`, nor colder than `COLDEST`.
    pub(crate) fn takes(&self, t: &Table, kj: f32) -> f32 {
        let cap = self.cap(t);
        kj.clamp((COLDEST - self.temp).min(0.) * cap, (SPOT - self.temp).max(0.) * cap)
    }

    /// As it is once its outside and the rest of it are equally warm: how a heap of it is, or what runs out of it.
    pub(crate) fn mixed(&self, t: &Table) -> Place {
        Place { temp: self.through(t), owed: 0., ..*self }
    }

    /// °C all through, once its outside and the rest of it are equally warm.
    pub(crate) fn through(&self, t: &Table) -> f32 {
        if self.owed == 0. { self.temp } else { self.shares(self.owed / self.cap(t)) }
    }

    /// °C where its strength is: between what one sees of it and the rest. What bends is held by its outside.
    fn deep(&self, t: &Table) -> f32 {
        let outer = if t.get(self.stuff).bend > 1. { OUTER } else { 0.5 };
        outer * self.temp + (1. - outer) * self.through(t)
    }

    /// Rule 4 for heat: what its warmth leaves of its strength, 1 → `LIMP`. What melts gives long before it runs, and how
    /// long before follows from where it melts: nobody writes that for iron or for glass.
    pub(crate) fn firm(&self, t: &Table) -> f32 {
        if self.temp < WARM || self.stuff == NONE { return 1.; }
        let Some((at, _)) = crate::melts::melts(t, self.stuff) else { return 1. };
        // What bends goes soft long before, what breaks only shortly before.
        let [from, to] = if t.get(self.stuff).tough > 0. { HARD } else { SOFT };
        let x = (((self.deep(t) + KELVIN) / (at + KELVIN) - from) / (to - from)).clamp(0., 1.);
        1. - (1. - LIMP) * x * x * (3. - 2. * x)
    }

    /// Rule 4 for cold: how brittle it makes it, 0..1. What is soaked has ice in all its pores and needs far less of it.
    pub(crate) fn crisp(&self, t: &Table) -> f32 {
        if self.temp > 0. { return 0.; }
        ((CRISP + SOAKED * self.wet(t).min(1.) - self.deep(t)) / CRISPER).clamp(0., 1.)
    }

    /// Such a part of it, by weight, as a place of its own. How much surface it has is for its shape to say.
    pub(crate) fn part(&self, f: f32) -> Place {
        Place {
            mass: self.mass * f, full: self.full * f, ash: self.ash * f, water: self.water * f, vessel: self.vessel * f,
            charge: self.charge * f, owed: self.owed * f, area: self.area * f, ..*self
        }
    }

    /// Rule 2 within it: what only its outside has goes on into the rest.
    pub(crate) fn evens(&mut self, t: &Table, dt: f32) {
        if self.owed == 0. { return; }
        // What melts or boils off outside stays as warm as it does that at, however much heat comes: the rest of it owes no more
        // than it takes to get that warm from a mild day.
        self.owed = self.owed.min((self.temp - MILD).max(0.) * self.cap(t));
        let q = if self.owed < 0.01 { self.owed } else { self.owed * (1. - crate::math::exp(-dt / EVENS)) };
        let whole = self.temp - q / self.cap(t);
        self.temp = self.shares(q / self.cap(t));
        self.owed = if self.temp > whole { 0. } else { self.owed - q };
    }

    /// How warm its outside is once it has given so many degrees to the rest. Water that boiled off it took heat that
    /// it had not got yet, but nothing gets colder of a fire than it is on a mild day.
    fn shares(&self, degrees: f32) -> f32 {
        (self.temp - degrees).max(self.temp.min(MILD))
    }
}

/// Rule 2 for heat: through a touch of `area` m², from the hotter to the cooler.
pub fn share_heat(t: &Table, a: &mut Place, b: &mut Place, area: f32, dt: f32) {
    if a.is_empty() || b.is_empty() || (a.temp - b.temp).abs() < 0.01 {
        return;
    }
    let pass = t.get(a.stuff).conduct.min(t.get(b.stuff).conduct);
    let g = HEAT_SPEED * area * pass;
    let (ca, cb) = (a.cap(t), b.cap(t));
    // Two bodies closing on a common temperature: the gap shrinks by this share, whatever the step.
    let f = 1.0 - crate::math::exp(-g * (1.0 / ca + 1.0 / cb) * dt);
    let q = (a.temp - b.temp) * f * (ca * cb / (ca + cb));
    a.temp -= q / ca;
    b.temp += q / cb;
}

/// Rule 2 for water: through a touch, from the wetter to the drier. Moving water carries its heat.
pub fn share_water(t: &Table, a: &mut Place, b: &mut Place, area: f32, dt: f32) {
    if a.is_empty() || b.is_empty() {
        return;
    }
    let (ra, rb) = (a.water_room(t), b.water_room(t));
    if ra <= 1e-6 && rb <= 1e-6 {
        return;
    }
    let d = a.wet(t) - b.wet(t);
    if d.abs() < 1e-4 {
        return;
    }
    let pass = t.get(a.stuff).seep.min(t.get(b.stuff).seep);
    // Never past the point where both are equally wet.
    let even = d.abs() * (ra * rb / (ra + rb).max(1e-6));
    let kg = (WATER_SPEED * area * pass * d.abs() * dt).min(even);
    if d > 0.0 {
        let kg = kg.min(a.water);
        a.water -= kg;
        b.add_water(t, kg, a.temp);
    } else {
        let kg = kg.min(b.water);
        b.water -= kg;
        a.add_water(t, kg, b.temp);
    }
}

/// How much another a place is than it was: 1 is what may go by between two looks at it.
pub(crate) fn differs(t: &Table, was: &Place, now: &Place, area: f32) -> f32 {
    // A few drops may be there at the end of one look and drunk by the next: a wet edge that thin drives nothing.
    let film = |p: &Place| p.stuff == t.water && p.ash == 0. && !p.boiling && p.mass < RISES * area
        && !t.get(p.stuff).lines.iter().any(|l| (p.temp - l.at).abs() < 2.);
    if was.stuff == NONE && film(now) || now.stuff == NONE && film(was) {
        return (now.mass - was.mass).abs() / (RISES * area);
    }
    if now.burn > 0. || now.boiling || now.stuff != was.stuff {
        return f32::INFINITY;
    }
    if now.stuff == NONE {
        return 0.;
    }
    let turns = |stuff: StuffId| t.get(stuff).lines.iter().any(|line| (now.temp - line.at).abs() < 2.);
    if turns(now.stuff) || now.ash > 0. && turns(now.ash_of) {
        return f32::INFINITY;
    }
    let liquid = t.get(now.stuff).phase == Phase::Liquid;
    let warmer = (now.temp - was.temp).abs() / WARMS;
    // A sprout is soaked by part of a drop: what is less than 0.02 mm over the whole does not count.
    let wetter = (now.water - was.water).abs() / (SHARE * now.water_room(t)).max(0.02 * area);
    let less = ((now.mass - was.mass).abs() + (now.ash - was.ash).abs()) / if liquid { RISES * area } else { SHARE * now.full.max(1e-3) };
    warmer.max(wetter).max(less)
}

/// Rules 3 and 4 for one place over one step: its stuff's lines, the lines of what it has partly turned into,
/// and the water it carries. `has_air` is false under water.
pub fn turn(t: &Table, p: &mut Place, has_air: bool, dt: f32) -> Left { fanned(t, p, f32::from(has_air), dt) }

/// How much air a wind of so many metres a second brings to a fire, over what it gets on a mild day.
pub(crate) fn breath(wind: f32) -> f32 { 1. + ((wind - BREEZE) / FANS).clamp(0., FANNED) }
/// Metres a second of wind that a fire burns in as it does; so many more bring as much air again, and there is a most.
const BREEZE: f32 = 4.5;
const FANS: f32 = 4.;
const FANNED: f32 = 2.5;
/// And the more air the hotter it burns: by such a part for as much again, but no wind brings a fire to where stone melts.
const HOTTER: f32 = 0.13;
const HOTTEST: f32 = 1140.;

/// The same with so many times the air it gets on a mild day; 0: none.
pub(crate) fn fanned(t: &Table, p: &mut Place, air: f32, dt: f32) -> Left {
    let mut left = Left::default();
    if p.is_empty() {
        p.burn = 0.0;
        return left;
    }
    p.evens(t, dt);
    if p.water > 0. { crate::melts::slakes(t, p, dt, &mut left); }
    let was_burning = p.burn > 0.0;
    p.burn = 0.0;

    // Rule 4. The water it carries meets the water's own lines first: a wet thing cannot pass the boiling
    // line until its water has gone, and the boiling takes the heat.
    if p.water > 0.0 && p.stuff != t.water {
        for line in &t.get(t.water).lines {
            if line.over && line.heat < 0.0 && p.temp > line.at {
                let kg = ((p.temp - line.at) * p.cap(t) / -line.heat).min(p.water);
                let less = kg * -line.heat / p.cap(t);
                p.temp -= less;
                p.water -= kg;
                left.vapor += kg;
                left.chill += less;
            }
        }
    }

    // Rule 3. What it has partly turned into follows its own lines too (char glows on, ice melts back).
    if p.ash > 0.0 {
        let mut ash = p.ash;
        let mut back = 0.0;
        run_lines(t, p.ash_of, &mut ash, p, Some(&mut back), air, dt, &mut left);
        p.ash = ash;
        p.mass += back;
    }
    let mut mass = p.mass;
    let stuff = p.stuff;
    run_lines(t, stuff, &mut mass, p, None, air, dt, &mut left);
    p.mass = mass;
    if p.burn > 0.0 && p.mass > 0.0 && p.mass < SPENT * p.full {
        if let Some(line) = t.get(stuff).lines.iter().find(|l| l.over && l.heat > 0.0 && p.temp > l.at) {
            let stay = p.mass * line.keep;
            if matches!(t.get(line.into).phase, Phase::Solid | Phase::Plant) {
                p.leaves(line.into, stay, &mut left);
            }
            left.smoke += (p.mass - stay) * line.smoke;
            p.mass = 0.0;
        }
    }

    // Used up: it is now what it was turning into.
    if p.mass <= 1e-6 {
        p.mass = p.ash.max(0.0);
        p.full = p.mass;
        p.stuff = if p.mass > 1e-6 { p.ash_of } else { NONE };
        p.ash = 0.0;
        p.ash_of = NONE;
        left.became = true;
        if t.get(p.stuff).withered {
            left.sap = (p.water - DRY * p.water_room(t)).max(0.);
            p.water -= left.sap;
        }
    }
    left.lit = !was_burning && p.burn > 0.0;
    left.out = was_burning && p.burn <= 0.0;
    // Water still on it after its turn means the water held it under the boiling line.
    left.doused = left.out && (p.water > 0.0 || air <= 0.);
    left
}

/// Kilojoules on a square metre that bring the outside of a stuff to where it burns from so warm, if it burns at all; and
/// how hot it flames then.
pub(crate) fn lights(t: &Table, stuff: StuffId, temp: f32) -> Option<(f32, f32)> {
    let s = (stuff != NONE).then(|| t.get(stuff))?;
    let line = s.lines.iter().find(|l| l.over && l.heat > 0.0)?;
    Some((s.heat * s.density * SCORCH * (s.density / LIGHT).max(1.) * (line.at - temp).max(0.), line.flame))
}

/// True for a stuff that can burn: one of its lines gives off heat past a temperature.
pub(crate) fn burns(t: &Table, stuff: StuffId) -> bool {
    stuff != NONE && t.get(stuff).lines.iter().any(|l| l.over && l.heat > 0.0)
}

/// The lines of one stuff acting on `mass` kilograms of it that sit in place `p`.
/// `back`: when the product is the place's own stuff (ice melting back into a pond), it is added there.
#[allow(clippy::too_many_arguments)]
fn run_lines(
    t: &Table,
    stuff: StuffId,
    mass: &mut f32,
    p: &mut Place,
    mut back: Option<&mut f32>,
    air: f32,
    dt: f32,
    left: &mut Left,
) {
    let own_stuff = p.stuff;
    for line in &t.get(stuff).lines {
        if *mass <= 0.0 {
            break;
        }
        let past = if line.over { p.temp - line.at } else { line.at - p.temp };
        if past <= 0.0 || (line.air && air <= 0.) {
            continue;
        }
        let cap = p.cap(t);
        // The further past the line, the harder it goes.
        let reach = (line.flame - line.at).abs().max(20.0);
        let mut hard = 0.35 + 0.65 * (past / reach).min(1.0);
        // A change that pulls the temperature back toward its own line (boiling, melting, freezing) can only go
        // as far as the heat past the line pays for.
        let pulls_back = (line.heat < 0.0) == line.over;
        // A fire that leaves char dies down as what it feeds on runs out.
        if !pulls_back && line.heat > 0.0 && back.is_none() && p.full > 0.0 && burns(t, line.into) {
            hard *= (*mass / p.full / FADE).sqrt().clamp(EMBERS, 1.0);
        }
        // The wind fans it: it goes faster, and it is hotter.
        let (fans, flame) = if line.air && line.heat > 0. { (air, (line.flame * (1. + HOTTER * (air - 1.))).min(HOTTEST.max(line.flame))) } else { (1., line.flame) };
        let mut kg = line.rate * p.area * hard * fans * dt;
        if pulls_back && line.heat != 0.0 {
            let all = past * cap / line.heat.abs();
            // It does not get hotter for long than where it turns: what came at once turns so much at once. And what is
            // further past the line than that goes right away: there is no glowing ice.
            kg = (kg * (1. + past / RUSH)).max(all * (1.0 - reach / past)).min(all);
        }
        kg = kg.min(*mass);
        if kg <= 0.0 {
            continue;
        }
        *mass -= kg;

        // Rule 1. Where the product goes depends on what it is: solid stays, liquid runs off, gas rises.
        let stay = kg * line.keep;
        let product = t.get(line.into);
        match product.phase {
            Phase::Solid | Phase::Plant => {
                if line.into == own_stuff {
                    if let Some(b) = back.as_deref_mut() {
                        *b += stay;
                    }
                } else if back.is_none() {
                    p.leaves(line.into, stay, left);
                    // It stands as it did, as whole as it was.
                    if product.withered { p.full = (p.full - kg).max(0.); }
                } else {
                    // What its char turns into has nowhere to stay: it falls off.
                    left.falls(line.into, stay);
                }
                left.smoke += (kg - stay) * line.smoke;
            }
            Phase::Liquid => {
                if line.into == own_stuff {
                    if let Some(b) = back.as_deref_mut() {
                        *b += stay;
                    }
                } else {
                    left.liquid += stay;
                    left.liquid_of = line.into;
                }
            }
            Phase::Gas => {
                if stuff == t.water {
                    left.vapor += kg;
                } else {
                    left.smoke += kg * line.smoke.max(0.2);
                }
            }
        }

        let q = kg * line.heat;
        if pulls_back {
            p.temp += q / cap;
        } else if q > 0.0 {
            // A fire: it keeps itself hot, up to its flame temperature; the rest rises.
            let own = (q * OWN_SHARE).min((flame - p.temp).max(0.0) * cap);
            p.temp += own / cap;
            let paid = p.owed.min(PAYS * (q - own));
            p.owed -= paid;
            left.heat += q - own - paid;
            left.flame = left.flame.max(flame);
            p.burn = p.burn.max((hard * fans).min(1.) * (line.smoke / FLAMES).min(1.0));
        } else {
            p.temp += q / cap;
        }
    }
}
