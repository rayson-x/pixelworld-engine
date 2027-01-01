//! The ground: a grid of cells. Every cell is three places, one on another: the soil, the water lying on it
//! (the pool) and what grows on it (the cover). Nothing here knows about grass, rain or fire: it only brings
//! places together so that the rules in `place` and `air` can act. How liquid runs is in `water`.

use crate::air::Air;
use crate::place::{bathe, breath, differs, fanned, share_heat, share_water, Flame, Left, Place};
use crate::shine::GLOWS;
use crate::pace::Weather;
use crate::hollows::VOXEL;
use crate::squares::{blank, Sheet, Squares};
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::terrain::{Bed, Parcel};
use crate::{Event, What};

/// Metres of soil that take part: the skin that gets wet, dries, warms.
pub(crate) const SOIL_DEPTH: f32 = 0.012;
/// Water deeper than this over the cover leaves it no air.
pub(crate) const DROWN: f32 = 0.04;
/// Water deeper than this intercepts sunshine and separates the soil from the air.
pub(crate) const SHELTER: f32 = 0.01;
/// Water thinner than this does not run.
pub(crate) const FILM: f32 = 0.002;
/// Kilograms on a square metre. More than this at once sets the water there going; less adds up till it is looked over.
const SPLASH: f32 = 0.2;
/// Kilograms of standing water a square metre of fully open soil drinks per second.
const SINK: f32 = 0.08;
/// Share of its full cover a well-watered plant puts on per second.
const GROW: f32 = 1.0 / 70.0;
/// Kilograms of what lies or grows on a square metre that carry a fire on in full. Thinner, as young grass is, it burns
/// where a flame gets at it and does not hand it on.
const CARRIES: f32 = 0.2;
/// Sunshine on open ground at noon, kJ per second per m².
pub const SUN: f32 = 1.2;
/// Rain at full strength, kg per second per m².
pub const RAIN: f32 = 0.15;
/// How wet a living plant is to begin with.
const SAP: f32 = 0.35;
/// Seconds in which a plant takes on the green of the damp soil it stands in, and in which it fades again
/// on dry soil: it drinks within the minute and wilts over several.
const DRINK: f32 = 40.0;
const WILT: f32 = 160.0;
/// How wet soil has to be for what grows in it to be as green as it gets.
const LUSH: f32 = 0.5;
/// Kilograms of what a fire left, or of what was torn, that wash into a square metre of wet soil in a second: where it is
/// just damp enough for that, and so many times as much where it is soaked.
pub(crate) const WASHES: f32 = 0.01;
const SOAKS_IN: f32 = 5.;
/// How many times as fast a plant grows on what was washed in that feeds it.
const FED: f32 = 6.;
/// Kilograms of ash on a square metre that make it look fully burnt.
const BLACK: f32 = 0.03;
/// Columns per side of an initially uniform patch sharing one weather sample.
const GROUP: usize = 4;
/// Columns of a land so wide that only what is about somebody is worked out (`vast`).
pub(crate) const WIDE: usize = 1 << 20;
/// All sixteen patches also agree with each other.
pub(crate) const UNIFORM: u32 = 1 << 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Soil,
    Pool,
    Cover,
}

pub struct Ground {
    pub w: usize,
    pub h: usize,
    /// Metres along one side of a cell.
    pub cell: f32,
    pub height: Sheet<f32>,
    pub(crate) land: crate::terrain::Terrain,
    pub(crate) frost: crate::frost::Frost,
    pub drift: crate::drift::Drifts,
    pub(crate) melts: crate::melts::Melts,
    pub soil: Sheet<Place>,
    pub pool: Sheet<Place>,
    pub cover: Sheet<Place>,
    /// What else lies on a column, by its stuff (`aside`).
    pub(crate) aside: std::collections::BTreeMap<(usize, StuffId), Place>,
    /// Springs: cells where ground water comes up, and how many kilograms a second.
    pub springs: Vec<(usize, f32)>,
    /// Kilograms the springs have brought up so far (rule 1: it came from under the ground), and what came in over
    /// the edge where a lake or a river goes on beyond it.
    pub sprung: f32,
    /// Kilograms of liquid that have run off over the edge of the ground so far.
    pub ran_off: f32,
    /// Ground is as wet all through as its skin, and only the skin is counted cell by cell: kilograms of water that
    /// went down under it with what came to lie there, less what came up with what was taken (`terrain`).
    pub(crate) below: f64,
    /// How warm it is under its skin: as it was when it was laid.
    pub(crate) mild: f32,
    /// How much of each cell the sky sees, 0..1: less where a roof, a crown or a rock stands over it.
    pub open: Sheet<f32>,
    /// How green what grows on each cell is, 0..1: the water it has drunk of late. Slow where its wetness
    /// is quick: water thrown on dry grass wets it at once and greens it within the minute.
    pub green: Sheet<f32>,
    /// How what grows on each cell lies: towards where (x, z), and as long as it is bent over, 0 upright..1 flat
    /// on the ground. And the cells where any does.
    pub lie: Sheet<[f32; 2]>,
    pub(crate) laid: Vec<usize>,
    pub(crate) water: crate::water::Water,
    /// Metres of each column that solid things take up; whether water ran there as the world began; what running water has
    /// taken off its bed and not carried away yet; the kilograms of earth it carries, and of what it has let fall (`banks`).
    pub(crate) full: Vec<f32>,
    pub(crate) washed: Vec<bool>,
    pub(crate) worn: std::collections::BTreeMap<usize, f32>,
    pub(crate) silt: std::collections::BTreeMap<(usize, StuffId), f64>,
    pub(crate) lain: std::collections::BTreeMap<(usize, StuffId), f64>,
    /// Something glowed on one of the cells looked at last (`shine`).
    pub(crate) glows: bool,
    /// Which squares are worked out, where the land is too wide for all of it (`vast`). Empty: all of them.
    pub(crate) near: Vec<bool>,
}

impl Ground {
    /// Flat ground of one soil, with nothing on it.
    pub fn new(t: &Table, w: usize, h: usize, cell: f32, soil: StuffId, temp: f32) -> Ground {
        let n = w * h;
        let wide = n > WIDE;
        let mut g = Ground {
            w,
            h,
            cell,
            land: Default::default(),
            frost: Default::default(),
            drift: Default::default(),
            melts: Default::default(),
            height: Sheet::of(blank(n)),
            soil: Sheet::of(blank(n)),
            pool: Sheet::of(blank(n)),
            cover: Sheet::of(blank(n)),
            aside: Default::default(),
            springs: Vec::new(),
            sprung: 0.0,
            ran_off: 0.0,
            below: 0.,
            mild: temp,
            open: Sheet::of(if wide { blank(n) } else { vec![1.0; n] }),
            green: Sheet::of(blank(n)),
            lie: Sheet::of(blank(n)),
            laid: Vec::new(),
            water: Default::default(),
            full: if wide { blank(n) } else { Vec::new() },
            washed: if wide { blank(n) } else { Vec::new() },
            worn: Default::default(),
            silt: Default::default(),
            lain: Default::default(),
            glows: false,
            near: if wide { vec![false; Squares { w, h }.all()] } else { Vec::new() },
        };
        for i in 0..if wide { 0 } else { n } {
            g.set_soil(t, i, soil, temp);
        }
        g
    }

    #[inline]
    pub fn area(&self) -> f32 {
        self.cell * self.cell
    }

    pub(crate) fn squares(&self) -> Squares {
        Squares { w: self.w, h: self.h }
    }

    /// A square nobody is about: it stays as it is.
    pub(crate) fn far(&self, square: usize) -> bool {
        self.near.get(square) == Some(&false)
    }

    /// The columns that are worked out, in their order; of a wide land square by square.
    pub(crate) fn in_use(&self) -> impl Iterator<Item = usize> + 'static {
        let squares = self.squares();
        let near: Vec<usize> = (0..self.near.len()).filter(|&at| self.near[at]).collect();
        (0..if self.near.is_empty() { self.height.len() } else { 0 }).chain(near.into_iter().flat_map(move |at| squares.rows(at).flatten()))
    }

    /// Charge in the three layers together, for the picture and the hand.
    pub fn charge(&self, i: usize) -> f32 {
        self.soil[i].charge + self.cover[i].charge + self.pool[i].charge
    }

    /// The cell under a point, if the point is over the ground.
    pub fn at(&self, x: f32, z: f32) -> Option<usize> {
        let (cx, cz) = ((x / self.cell).floor(), (z / self.cell).floor());
        if cx < 0.0 || cz < 0.0 || cx >= self.w as f32 || cz >= self.h as f32 {
            return None;
        }
        Some(cz as usize * self.w + cx as usize)
    }

    /// A thing that has become rubble where it lies: what it was made of comes to lie over as much ground
    /// as it covered, `foot` square metres about its middle. Nothing where there is no ground under it.
    pub fn strew(&mut self, t: &Table, at: [f32; 3], foot: f32, p: &Place) {
        let cells = self.under(at[0], at[2], (foot / std::f32::consts::PI).sqrt());
        let (p, share) = (p.mixed(t), 1.0 / cells.len().max(1) as f32);
        for i in cells {
            self.heap_at(t, i, at[1], &p.part(share));
        }
    }

    /// So much comes to lie in a column where it was at a height: on the ground, or in the hollow there.
    pub(crate) fn heap_at(&mut self, t: &Table, i: usize, y: f32, p: &Place) {
        if self.land.caves.room(i, y).is_none() { return self.heap(t, i, p); }
        self.lay_in(t, i, y, p.stuff, p.mass.into(), p.water, p.temp);
        if p.ash > 0. { self.lay_in(t, i, y, p.ash_of, p.ash.into(), 0., p.temp); }
        self.soil[i].charge += p.charge;
    }

    /// The cells whose middles lie within `r` of a point, and the one under the point at the least.
    fn under(&self, x: f32, z: f32, r: f32) -> Vec<usize> {
        let span = |at: f32, n: usize| (((at - r) / self.cell).floor().max(0.0) as usize, (((at + r) / self.cell).floor().max(0.0) as usize).min(n.saturating_sub(1)));
        let ((x0, x1), (z0, z1)) = (span(x, self.w), span(z, self.h));
        let mut cells = Vec::new();
        for cz in z0..=z1 {
            for cx in x0..=x1 {
                if crate::math::hypot((cx as f32 + 0.5) * self.cell - x, (cz as f32 + 0.5) * self.cell - z) <= r {
                    cells.push(cz * self.w + cx);
                }
            }
        }
        if cells.is_empty() {
            cells.extend(self.at(x, z));
        }
        cells
    }

    /// The middle of a cell, on the surface.
    pub fn center(&self, i: usize) -> [f32; 3] {
        let (x, z) = (i % self.w, i / self.w);
        [(x as f32 + 0.5) * self.cell, self.height[i], (z as f32 + 0.5) * self.cell]
    }

    /// Height of the ground under a point, between the cells' middles.
    pub fn height_at(&self, x: f32, z: f32) -> f32 {
        let fx = (x / self.cell - 0.5).clamp(0.0, (self.w - 1) as f32);
        let fz = (z / self.cell - 0.5).clamp(0.0, (self.h - 1) as f32);
        let (x0, z0) = (fx.floor() as usize, fz.floor() as usize);
        let (x1, z1) = ((x0 + 1).min(self.w - 1), (z0 + 1).min(self.h - 1));
        let (tx, tz) = (fx - x0 as f32, fz - z0 as f32);
        let a = self.height[z0 * self.w + x0] * (1.0 - tx) + self.height[z0 * self.w + x1] * tx;
        let b = self.height[z1 * self.w + x0] * (1.0 - tx) + self.height[z1 * self.w + x1] * tx;
        a * (1.0 - tz) + b * tz
    }

    /// How low and how high the ground goes under a box so far to each side of a point. None: that is off the ground.
    pub(crate) fn between(&self, at: [f32; 3], extent: [f32; 3]) -> Option<(f32, f32)> {
        self.at(at[0], at[2])?;
        let span = |a: usize, n: usize| {
            let side = |v: f32| (v / self.cell - 0.5).clamp(0., (n - 1) as f32);
            side(at[a] - extent[a]).floor() as usize..=side(at[a] + extent[a]).ceil() as usize
        };
        let all = span(2, self.h).flat_map(|z| span(0, self.w).map(move |x| &self.height[z * self.w + x]));
        Some(all.fold((f32::INFINITY, f32::NEG_INFINITY), |(low, top), &h| (low.min(h), top.max(h))))
    }

    /// Metres of liquid standing on a cell.
    pub fn depth(&self, t: &Table, i: usize) -> f32 {
        let p = &self.pool[i];
        if p.stuff == NONE {
            return 0.0;
        }
        let s = t.get(p.stuff);
        if s.phase == Phase::Liquid {
            p.mass / (s.density * self.area())
        } else {
            0.0
        }
    }

    /// How thick the cover stands, 0..1 of what its plant can grow to.
    pub fn thick(&self, t: &Table, i: usize) -> f32 {
        let p = &self.cover[i];
        let s = t.get(p.stuff);
        if s.phase == Phase::Plant && s.load > 0.0 {
            ((p.mass + p.dead(t)) / (s.load * self.area())).min(1.0)
        } else {
            0.0
        }
    }

    pub fn set_soil(&mut self, t: &Table, i: usize, stuff: StuffId, temp: f32) {
        let area = self.area();
        let mut p = Place::of(stuff, area * SOIL_DEPTH * t.get(stuff).density, area, temp);
        p.water = SAP * p.water_room(t);
        p.charge = self.soil[i].charge;
        self.soil[i] = p;
        self.mild = temp;
    }

    /// Cover a cell with a plant, `amount` 0..1 of what it can grow to. Zero clears the cell.
    pub fn set_cover(&mut self, t: &Table, i: usize, stuff: StuffId, amount: f32, temp: f32) {
        self.soil[i].charge += std::mem::take(&mut self.cover[i].charge);
        if stuff == NONE || amount <= 0.0 {
            self.cover[i] = Place::default();
            return;
        }
        let area = self.area();
        let full = t.get(stuff).load.max(0.05) * area;
        let mut p = Place::of(stuff, full * amount.min(1.0), leaf_area(area, amount), temp);
        p.full = full;
        p.water = SAP * p.water_room(t);
        self.cover[i] = p;
        self.green[i] = lush(self.soil[i].wet(t));
    }

    /// Stand `depth` metres of a liquid (or lay that much ice, snow) on a cell.
    pub fn set_pool(&mut self, t: &Table, i: usize, stuff: StuffId, depth: f32, temp: f32) {
        self.soil[i].charge += std::mem::take(&mut self.pool[i].charge);
        if stuff == NONE || depth <= 0.0 {
            self.pool[i] = Place::default();
        } else {
            let area = self.area();
            self.pool[i] = Place::of(stuff, depth * area * t.get(stuff).density, area, temp);
        }
        self.solid_surface(t, i, false);
        self.stir(i);
    }

    /// Rule 1: liquid that arrives on a cell joins what stands there.
    pub fn pour(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f32, temp: f32) {
        if kg <= 0.0 || stuff == NONE {
            return;
        }
        self.comes(t, i, stuff, kg, temp);
        let area = self.area();
        if kg > SPLASH * area {
            self.stir(i);
        }
        let p = &mut self.pool[i];
        if p.is_empty() {
            *p = Place { charge: p.charge, ..Place::of(stuff, kg, area, temp) };
        } else if p.stuff == stuff {
            let (old, new) = (p.cap(t), t.get(stuff).heat * kg);
            p.temp = (p.temp * old + temp * new) / (old + new);
            p.mass += kg;
            p.full = p.full.max(p.mass);
        } else if t.get(p.stuff).phase != Phase::Liquid {
            // Liquid runs on the part that is still frozen. Keep the liquid
            // first, so only its mass can flow, evaporate and soak in.
            let (old, new) = (p.cap(t), t.get(stuff).heat * kg);
            let mixed = (p.temp * old + temp * new) / (old + new);
            *p = Place { ash: p.mass, ash_of: p.stuff, charge: p.charge, ..Place::of(stuff, kg, area, mixed) };
        } else {
            // The two do not mix. What there is more of is the pool.
            let mut less = Place::of(stuff, kg, area, temp);
            if let Some(there) = self.aside.remove(&(i, stuff)) { less.joins(t, &there); }
            if less.mass > p.mass && p.ash <= 0. {
                std::mem::swap(p, &mut less);
                self.stir(i);
            }
            self.lay_aside(t, i, less);
        }
    }

    /// Kilojoules given to a column. What lies on top takes what it can, and the rest goes on into what is under that.
    pub(crate) fn warm(&mut self, t: &Table, i: usize, mut kj: f32) {
        let area = self.area();
        // A liquid that burns catches on its very outside, as what is solid does.
        let heats = |p: &mut Place, kj: f32| match t.get(p.stuff).phase == Phase::Liquid && crate::place::burns(t, p.stuff) {
            true => p.heat_patch(t, kj, area),
            false => p.add_heat(t, kj),
        };
        if self.drift.lies(i) { kj = self.drift_warm(t, i, kj); }
        if let Some(film) = self.top_film(t, i) {
            let takes = film.takes(t, kj);
            heats(film, takes);
            kj -= takes;
        }
        let pool = self.depth(t, i) > SHELTER || self.ice(i) > 0.;
        for (there, layer) in [(pool, Layer::Pool), (!self.cover[i].is_empty(), Layer::Cover), (true, Layer::Soil)] {
            if !there || kj == 0. { continue; }
            let p = &mut self.layer_mut(layer)[i];
            let takes = p.takes(t, kj);
            heats(p, takes);
            kj -= takes;
        }
    }

    /// The sky on a column: sunshine warms what lies on top, rain wets it. Only where the sky sees the
    /// ground: what stands over a column takes its share. Returns the kilograms of rain that fell.
    pub(crate) fn weather(&mut self, t: &Table, i: usize, sky: &Weather, dt: f32) -> f32 {
        let seen = self.open[i] * self.area() * dt;
        let (sun, rain) = (SUN * sky.sun * seen, RAIN * sky.rain * seen);
        if sun > 0.0 {
            let top = if self.depth(t, i) > SHELTER || self.ice(i) > 0. {
                self.pool.quiet(i)
            } else if self.thick(t, i) > 0.3 {
                self.cover.quiet(i)
            } else {
                self.soil.quiet(i)
            };
            top.add_heat(t, sun);
        }
        if rain > 0.0 {
            let mut kg = rain;
            let c = self.cover.quiet(i);
            if !c.is_empty() {
                let caught = (c.water_room(t) - c.water).max(0.0).min(kg * 0.7);
                c.add_water(t, caught, sky.temp);
                kg -= caught;
            }
            self.pour(t, i, t.water, kg, sky.temp);
        }
        rain.max(0.)
    }

    /// Rule 1: what a thing crumbles into lies on the ground where it fell, with the heat it had: what it
    /// was made of, and what it had partly turned into (the char of a burnt beam), each as itself.
    pub fn heap(&mut self, t: &Table, i: usize, p: &Place) {
        let area = self.area();
        for (stuff, kg) in [(p.stuff, p.mass), (p.ash_of, p.ash)] {
            if stuff == NONE || kg <= 0.0 {
                continue;
            }
            if t.get(stuff).packs > 1. {
                self.drift_in(t, i, crate::drift::Lies { stuff, kg, temp: p.temp }, true);
                continue;
            }
            // A third material cannot share the name of the second, nor stone be counted among what a plant burns to.
            if !self.room(t, i, stuff) {
                self.cover.mark(i);
                self.lay_aside(t, i, Place::of(stuff, kg, area, p.temp));
                continue;
            }
            // An inert deposit raises the ground.
            if crate::terrain::grain(t, stuff) {
                self.rise(i, kg / (area * t.get(stuff).density));
            }
            let c = &mut self.cover[i];
            if c.is_empty() {
                *c = Place { charge: c.charge, ..Place::of(stuff, kg, area, p.temp) };
                continue;
            }
            let (old, new) = (c.cap(t), t.get(stuff).heat * kg);
            c.temp = (c.temp * old + p.temp * new) / (old + new);
            if c.stuff == stuff {
                c.mass += kg;
                c.full = c.full.max(c.mass);
            } else {
                // Mixed in with what is already there.
                if c.ash <= 0.0 {
                    c.ash_of = stuff;
                }
                c.ash += kg;
            }
        }
        self.pour(t, i, t.water, p.water, p.temp);
    }

    /// What lies loose on a cell besides what grows there: ash, char, the rubble of what broke. The stuff
    /// there is most of, the kilograms of all of it, and the kilograms of it that fire left.
    pub fn litter(&self, t: &Table, i: usize) -> (StuffId, f32, f32) {
        let c = &self.cover[i];
        let own = if t.get(c.stuff).phase == Phase::Plant { 0.0 } else { c.mass };
        let (mut most, mut kg, mut burnt) = ((NONE, 0.), 0., 0.);
        let all = [(c.stuff, own), (c.ash_of, c.ash - c.dead(t))].into_iter().chain(self.dust(t, i).map(|p| (p.stuff, p.mass + p.ash)));
        for (stuff, much) in all.filter(|a| a.1 > 0.) {
            if much > most.1 { most = (stuff, much); }
            kg += much;
            if t.get(stuff).burnt { burnt += much; }
        }
        let (under, more) = self.buried_litter(t, i);
        if kg + more <= 1e-6 {
            return (NONE, 0.0, 0.0);
        }
        (if more > most.1 { under } else { most.0 }, kg + more, burnt)
    }

    /// How black what fire left there makes it, 0..1: where something stood and burnt, as far as it is burnt. Ash that came
    /// from elsewhere only lies there.
    pub fn charred(&self, t: &Table, i: usize) -> f32 {
        let c = &self.cover[i];
        if c.is_empty() { return 0.; }
        let plant = t.get(c.stuff).phase == Phase::Plant;
        let burnt = if !plant { self.litter(t, i).2 } else if t.get(c.ash_of).burnt { c.ash } else { 0. };
        (burnt / (BLACK * self.area())).min(if plant { 1. } else { 1.6 * (1. - c.left()) }).min(1.)
    }

    /// Only initially identical, empty-pool columns can share a weather calculation.
    /// A write to any of their layers splits them for the rest of the simulation.
    pub(crate) fn uniform(&self, at: usize, t: &Table) -> u32 {
        let [xs, zs] = self.squares().span(at);
        if xs.len() % GROUP != 0 || zs.len() % GROUP != 0 { return 0; }
        let same = |a: &Place, b: &Place| {
            a.stuff == b.stuff && a.temp == b.temp && a.mass == b.mass && a.full == b.full && a.water == b.water
                && a.area == b.area && a.owed == b.owed && a.ash == 0. && a.ash_of == NONE && a.charge == 0. && !a.boiling
                && a.burn == 0. && a.vessel == 0.
        };
        let mut mask = 0;
        for (row, z) in zs.step_by(GROUP).enumerate() {
            for (col, x) in xs.clone().step_by(GROUP).enumerate() {
                let first = z * self.w + x;
                let grows = t.get(self.soil[first].stuff).grows;
                if !self.cover[first].is_empty() && self.cover[first].stuff != grows { continue; }
                if (0..GROUP).all(|j| (0..GROUP).all(|k| {
                    let i = first + j * self.w + k;
                    self.pool[i].stuff == NONE && self.pool[i].charge == 0. && self.open[i] == 1.
                        && self.green[i] == self.green[first] && same(&self.soil[i], &self.soil[first]) && same(&self.cover[i], &self.cover[first])
                })) {
                    mask |= 1 << (row * (crate::squares::SQUARE / GROUP) + col);
                }
            }
        }
        if mask == u32::from(u16::MAX) {
            let first = self.squares().rows(at).next().unwrap().start;
            let uniform = self.squares().rows(at).step_by(GROUP).all(|r| r.step_by(GROUP).all(|i| {
                same(&self.soil[i], &self.soil[first]) && same(&self.cover[i], &self.cover[first]) && self.green[i] == self.green[first]
            }));
            if uniform { return UNIFORM; }
        }
        mask
    }

    /// One sample per 4 by 4 patch that started alike, or 8 by 8 when the
    /// entire square agreed. The ground stays fully materialised for
    /// contacts. Each column gives the same amount to its own air, leaving gradients intact.
    pub(crate) fn grouped(&mut self, at: usize, mask: u32, t: &Table, sky: &Weather, air: &mut Air, dt: f32, grow: Option<f32>, events: &mut Vec<Event>, flames: &mut Vec<Flame>) -> (f32, f32, bool) {
        if mask == UNIFORM {
            self.patch::<8>(at, mask, t, sky, air, dt, grow, events, flames)
        } else {
            self.patch::<GROUP>(at, mask, t, sky, air, dt, grow, events, flames)
        }
    }

    fn patch<const N: usize>(&mut self, at: usize, mask: u32, t: &Table, sky: &Weather, air: &mut Air, dt: f32, grow: Option<f32>, events: &mut Vec<Event>, flames: &mut Vec<Flame>) -> (f32, f32, bool) {
        let [xs, zs] = self.squares().span(at);
        let (mut fell, mut most, mut keep) = (0., 0f32, true);
        for (row, z) in zs.step_by(N).enumerate() {
            for (col, x) in xs.clone().step_by(N).enumerate() {
                let w = self.w;
                let first = z * w + x;
                if N == GROUP && mask & (1 << (row * (crate::squares::SQUARE / N) + col)) == 0 {
                    let columns = || (0..N).flat_map(|j| first + j * w..first + j * w + N);
                    let (rain, change) = self.meet(columns(), t, sky, air, dt, events, flames);
                    fell += rain;
                    most = most.max(change);
                    if let Some(d) = grow { self.grow(columns(), t, sky.sun, d); }
                    continue;
                }
                let mid = first + (N / 2) * (w + 1);
                let wet = self.pool[mid].stuff != NONE;
                let (heat, vapor, risen) = (air.temp[mid], air.vapor[mid], air.up);
                let (rain, change) = self.meet(std::iter::once(mid), t, sky, air, dt, events, flames);
                most = most.max(change);
                fell += rain * (N * N) as f32;
                let others = || (0..N).flat_map(|row| {
                    let i = first + row * w;
                    i..i + N
                }).filter(|&i| i != mid);
                // Water deep enough to flow, a material change or a line crossing.
                // Do the other columns individually so they each keep their events and charges.
                if !change.is_finite() || self.depth(t, mid) >= FILM {
                    keep = false;
                    self.meet(others(), t, sky, air, dt, events, flames);
                    if let Some(d) = grow {
                        self.grow(others().chain([mid]), t, sky.sun, d);
                    }
                    continue;
                }
                if let Some(d) = grow { self.grow(std::iter::once(mid), t, sky.sun, d); }
                let (soil, cover, green) = (self.soil[mid], self.cover[mid], self.green[mid]);
                let (heat, vapor) = (air.temp[mid] - heat, air.vapor[mid] - vapor);
                air.goes_up((air.up - risen) * (N * N - 1) as f64);
                let pool = self.pool[mid];
                for j in 0..N {
                    let start = first + j * w;
                    self.soil.row(start, N).fill(soil);
                    self.cover.row(start, N).fill(cover);
                    self.green.row(start, N).fill(green);
                    if wet || pool.stuff != NONE { self.pool.row(start, N).fill(pool); }
                }
                let sample = (air.temp[mid], air.vapor[mid]);
                for j in 0..N {
                    let start = first + j * w;
                    for v in air.temp.row(start, N) { *v += heat; }
                    for v in air.vapor.row(start, N) { *v += vapor; }
                }
                (*air.temp.quiet(mid), *air.vapor.quiet(mid)) = sample;
            }
        }
        (fell, most, keep)
    }

    /// Bring the three places of some columns, the sky and the air over them together, for so many seconds. Whatever burns
    /// is added to `flames`. What a column does here touches no other one, so they can take turns. Returns the kilograms of
    /// rain that fell, and how much another the column is that changed most: 1 is what may go by between two looks.
    pub(crate) fn meet(&mut self, cells: impl Iterator<Item = usize>, t: &Table, sky: &Weather, air: &mut Air, dt: f32, events: &mut Vec<Event>, flames: &mut Vec<Flame>) -> (f32, f32) {
        let area = self.area();
        let (mut fell, mut most) = (0f32, 0f32);
        for i in cells {
            let was = [self.soil[i], self.pool[i], self.cover[i]];
            fell += self.weather(t, i, sky, dt);
            let depth = self.depth(t, i);
            let thick = self.thick(t, i);
            let at = self.center(i);
            let mut glow = 0.;
            let wind = air.speed_at(i);

            if !self.cover[i].is_empty() {
                let has_air = depth < DROWN;
                let (cover, soil) = (self.cover.quiet(i), self.soil.quiet(i));
                if has_air {
                    air.exchange(t, cover, i, 1.0, dt, wind, 0.);
                }
                share_heat(t, cover, soil, area * 0.1, dt);
                share_water(t, cover, soil, area * 0.04, dt);
                let (was, had, whole) = (cover.stuff, cover.mass, cover.full);
                let left = surface_turn(t, cover, if has_air { breath(wind) } else { 0. }, dt);
                // What is left of a plant keeps how much there was of it: that is where something burnt.
                if left.became && !cover.is_empty() && t.get(was).phase == Phase::Plant { cover.full = cover.full.max(whole); }
                let gone = had - if cover.stuff == was { cover.mass } else { 0. };
                if cover.is_empty() {
                    soil.charge += std::mem::take(&mut cover.charge);
                }
                air.take(i, &left);
                if left.vapor > 0. { self.melts.steams.push((i, left.vapor)); }
                glow += cover.burn;
                let carries = (((cover.mass + cover.dead(t)) / (area * CARRIES) - 0.3) / 0.7).min(1.);
                if carries > 0. { flames.extend(Flame::over(cover, at, left.flame).map(|mut f| { f.burn *= carries; f })); }
                if left.lit {
                    events.push(Event { what: What::Ignite, at, size: cover.mass, stuff: was });
                }
                if left.out {
                    let what = if left.doused { What::Quench } else { What::Burnout };
                    events.push(Event { what, at, size: cover.mass, stuff: was });
                }
                if left.liquid > 0.0 {
                    let temp = self.cover[i].temp;
                    self.pour(t, i, left.liquid_of, left.liquid, temp);
                }
                if left.sap > 0. { self.sap(t, i, left.sap, self.cover[i].temp); }
                if gone > 0. && crate::terrain::grain(t, was) { self.rise(i, -gone / (area * t.get(was).density)); }
                for fell in left.fallen(area, self.cover[i].temp) {
                    self.heap(t, i, &fell);
                }
                let c = self.cover.quiet(i);
                if !c.is_empty() {
                    c.area = leaf_area(area, if c.burn <= 0. && t.get(c.stuff).burnt { 1. } else { c.mass / c.full.max(1e-6) });
                }
            } else {
                // Where nothing lies, nothing is hot but the ground.
                self.cover.quiet(i).temp = self.soil[i].temp;
            }

            if !self.pool[i].is_empty() {
                let airy = !self.melts.airless(i);
                let (pool, soil, cover) = (self.pool.quiet(i), self.soil.quiet(i), self.cover.quiet(i));
                share_heat(t, pool, soil, area, dt);
                if !cover.is_empty() {
                    share_heat(t, pool, cover, area, dt);
                }
                if pool.stuff == t.water {
                    sinks(t, area, pool, soil, dt);
                    // It wets what stands in it.
                    if !cover.is_empty() {
                        let room = (cover.water_room(t) - cover.water).max(0.0);
                        let kg = room.min(pool.mass * 0.5);
                        pool.mass -= kg;
                        cover.add_water(t, kg, pool.temp);
                    }
                }
                air.exchange(t, pool, i, 1.0, dt, wind, 0.);
                let was = pool.stuff;
                let left = surface_turn(t, pool, if airy { breath(wind) } else { 0. }, dt);
                if left.vapor > 0. && !pool.boiling {
                    events.push(Event { what: What::Boil, at, size: left.vapor, stuff: was });
                }
                pool.boiling = left.vapor > 0.;
                air.take(i, &left);
                if left.vapor > 0. { self.melts.steams.push((i, left.vapor)); }
                glow += pool.burn;
                if pool.burn > 0. && t.get(was).phase == Phase::Liquid { self.melts.alight.insert(i); }
                flames.extend(Flame::over(pool, at, left.flame));
                self.pool_events(t, i, was, &left, at, events);
            }

            let open = (1.0 - 0.6 * thick).min(if depth > SHELTER { 0.0 } else { 1.0 });
            if let Some(burn) = self.skin_turns(t, i, air, dt, events, flames) {
                glow += burn;
                most = f32::INFINITY;
            }
            air.exchange(t, self.soil.quiet(i), i, open, dt, wind, 0.);
            *air.glow.quiet(i) = glow;
            self.glows |= self.soil[i].temp.max(self.cover[i].temp).max(self.pool[i].temp) > GLOWS;
            if self.soil[i].temp.max(self.pool[i].temp) > GLOWS || self.thirsts(t, i) { self.melts.hot.push(i); }
            for (was, now) in was.iter().zip([&self.soil[i], &self.pool[i], &self.cover[i]]) {
                most = most.max(differs(t, was, now, area));
            }
        }
        (fell, most)
    }

    /// What withered over a column gave its sap back: the soil takes what it has room for.
    pub(crate) fn sap(&mut self, t: &Table, i: usize, kg: f32, temp: f32) {
        let soil = &mut self.soil[i];
        let takes = kg.min((soil.water_room(t) - soil.water).max(0.));
        soil.add_water(t, takes, temp);
        self.pour(t, i, t.water, kg - takes, temp);
    }

    /// The part of what grows on a column that is alive.
    fn alive(&self, t: &Table, i: usize) -> f32 {
        let c = &self.cover[i];
        if t.get(c.stuff).withered { 0. } else { c.mass / (c.mass + c.dead(t)).max(1e-6) }
    }

    fn pool_events(&mut self, t: &Table, i: usize, was: StuffId, left: &Left, at: [f32; 3], events: &mut Vec<Event>) {
        let p = self.pool.quiet(i);
        if left.lit {
            events.push(Event { what: What::Ignite, at, size: p.mass, stuff: was });
        }
        if left.out {
            let what = if left.doused { What::Quench } else { What::Burnout };
            events.push(Event { what, at, size: p.mass, stuff: was });
        }
        if left.liquid > 0.0 {
            // Even the last drop must end up in a real place, not in the
            // residue of an empty one.
            let temp = p.temp;
            self.pour(t, i, left.liquid_of, left.liquid, temp);
        }
        let p = self.pool.quiet(i);
        if p.mass + p.ash <= 1e-5 {
            self.soil.quiet(i).charge += p.charge;
            *p = Place::default();
        }
        if p.ash > 0. || t.get(p.stuff).phase == Phase::Solid || self.ice(i) > 0. {
            let (before, hard) = (self.ice(i), self.hardened(i));
            self.solid_surface(t, i, true);
            if self.drift.lies(i) && self.ice(i) > before { self.freezes_in(t, i, self.ice(i) - before); }
            let p = &self.pool[i];
            if hard || self.hardened(i) {
                // No ice: it is seen by its crust.
            } else if before > 0. && self.ice(i) == 0. && !p.is_empty() {
                events.push(Event { what: What::Melt, at, size: p.mass, stuff: p.stuff });
            } else if left.became && self.ice(i) > 0. {
                events.push(Event { what: What::Freeze, at, size: p.mass, stuff: p.stuff });
            }
        }
    }

    /// What a flame meets first on a cell, and what shines on it. A liquid that burns takes it however thin it lies.
    pub(crate) fn outer(&self, t: &Table, i: usize) -> Layer {
        if self.depth(t, i) > DROWN || self.ice(i) > 0. || self.pool[i].mass > 0. && crate::place::burns(t, self.pool[i].stuff) {
            Layer::Pool
        } else if !self.cover[i].is_empty() {
            Layer::Cover
        } else {
            Layer::Soil
        }
    }

    pub(crate) fn layer(&self, layer: Layer) -> &Sheet<Place> {
        match layer {
            Layer::Soil => &self.soil,
            Layer::Pool => &self.pool,
            Layer::Cover => &self.cover,
        }
    }

    pub(crate) fn layer_mut(&mut self, layer: Layer) -> &mut Sheet<Place> {
        match layer {
            Layer::Soil => &mut self.soil,
            Layer::Pool => &mut self.pool,
            Layer::Cover => &mut self.cover,
        }
    }

    /// What lies outermost on a column, under what swims on that.
    pub(crate) fn outside_of(&mut self, t: &Table, i: usize) -> &mut Place {
        let layer = self.outer(t, i);
        &mut self.layer_mut(layer)[i]
    }

    /// A flame heats what lies on top of every cell it reaches.
    pub fn lick(&mut self, t: &Table, flame: &Flame, wind: (f32, f32), dt: f32) {
        let r = flame.width() + 0.4 * (wind.0.abs() + wind.1.abs()).min(8.0) * 0.12 + self.cell;
        let (x0, x1) = (((flame.at[0] - r) / self.cell).floor() as i32, ((flame.at[0] + r) / self.cell).ceil() as i32);
        let (z0, z1) = (((flame.at[2] - r) / self.cell).floor() as i32, ((flame.at[2] + r) / self.cell).ceil() as i32);
        for z in z0.max(0)..=z1.min(self.h as i32 - 1) {
            for x in x0.max(0)..=x1.min(self.w as i32 - 1) {
                let i = z as usize * self.w + x as usize;
                let at = self.center(i);
                let share = flame.reaches(at, wind);
                if share <= 0.0 {
                    continue;
                }
                let most = flame.burn * share;
                if self.drift.lies(i) {
                    self.drift_lick(t, i, flame, most, dt);
                    continue;
                }
                if let Some(film) = self.top_film(t, i) {
                    bathe(t, film, flame.temp, most, most * flame.area, dt);
                    continue;
                }
                bathe(t, self.outside_of(t, i), flame.temp, most, most * flame.area, dt);
            }
        }
    }

    /// What soil grows comes up where the soil is damp and warm, and takes its water from the soil. What
    /// stands on it is as green as the soil has lately been damp, and what of it withered is not green at all. The new comes
    /// up among that, and takes its place.
    pub(crate) fn grow(&mut self, cells: impl Iterator<Item = usize>, t: &Table, sun: f32, dt: f32) {
        let area = self.area();
        for i in cells {
            let damp = self.soil[i].wet(t);
            let c = &self.cover[i];
            *self.green.quiet(i) = if c.is_empty() || t.get(c.stuff).phase != Phase::Plant {
                0.0
            } else {
                let (now, want) = (self.green[i], lush(damp));
                (now + (want - now) * (dt / if want > now { DRINK } else { WILT }).min(1.0)).min(self.alive(t, i))
            };
            let plant = t.get(self.soil[i].stuff).grows;
            if plant == NONE || self.depth(t, i) > DROWN || self.ice(i) > 0. {
                continue;
            }
            let warm = (4.0..40.0).contains(&self.soil[i].temp);
            let c = self.cover.quiet(i);
            let washes = |stuff: StuffId| damp > 0.3 && (t.get(stuff).burnt || stuff == t.get(plant).torn);
            let wash = washes_in(damp) * area * dt;
            // Through what lies there no thicker than dust it comes up all the same, and through ash as soon as the soil
            // has some of it, unless that is where it burnt itself.
            let fed = self.soil[i].ash > 0. && t.get(c.stuff).feeds > 0. && c.left() > 0.5;
            let thin = !c.is_empty() && c.stuff != plant && (fed || !washes(c.stuff)) && c.burn <= 0.
                && c.mass + c.ash < crate::aside::THIN * area * t.get(c.stuff).density;
            if c.is_empty() || thin {
                if damp > 0.3 && warm {
                    let dust = std::mem::take(c);
                    if thin && crate::terrain::grain(t, dust.stuff) { self.rise(i, -dust.mass / (area * t.get(dust.stuff).density)); }
                    self.soil[i].charge += dust.charge;
                    self.set_cover(t, i, plant, 0.02, self.soil[i].temp);
                    // A sprout starts with sap from this soil. Only a plant
                    // placed by the scene arrives with water of its own.
                    let sap = self.cover[i].water.min(self.soil[i].water);
                    self.cover[i].water = sap;
                    self.soil[i].water -= sap;
                    self.heap(t, i, &dust);
                    self.green[i] = self.green[i].min(self.alive(t, i));
                }
            } else if c.stuff == plant {
                // As it withered it grew no less than it can.
                c.full = c.full.max(t.get(plant).load * area);
                // What fire left of it before washes away under it as it does where nothing grows.
                if c.ash > 0. && washes(c.ash_of) {
                    let kg = wash.min(c.ash);
                    c.ash -= kg;
                    self.soil.quiet(i).takes_in(t, c.ash_of, kg);
                }
                if damp > 0.15 && warm && sun > 0.05 && c.mass < c.full && c.burn <= 0.0 {
                    let soil = self.soil.quiet(i);
                    let feeds = t.get(soil.ash_of).feeds;
                    let fast = if soil.ash * feeds > 0. { FED } else { 1. };
                    let kg = (fast * GROW * c.full * damp.min(1.0) * dt).min(c.full - c.mass);
                    let dead = c.dead(t);
                    c.mass += kg;
                    if dead > 0. { c.ash = (dead - kg).max(0.); }
                    // What feeds it is used up by that.
                    if fast > 1. {
                        soil.ash -= (kg / feeds).min(soil.ash);
                        if soil.ash < 1e-5 { (soil.ash, soil.ash_of) = (0., NONE); }
                    }
                    let sap = kg.min(soil.water).min((c.water_room(t) - c.water).max(0.));
                    c.water += sap;
                    soil.water -= sap;
                }
            } else if washes(c.stuff) {
                // What is left of a fire, or of what grew here and was torn, washes into wet soil; then
                // the soil can grow again. What else lies there stays, as itself, and so does the water.
                let kg = wash.min(c.mass);
                c.loses(kg);
                self.soil.quiet(i).takes_in(t, c.stuff, kg);
                if c.mass <= 1e-5 {
                    let (water, temp) = (c.water, c.temp);
                    self.soil[i].charge += c.charge;
                    *c = if c.ash > 0. { Place::of(c.ash_of, c.ash, c.area, c.temp) } else { Place::default() };
                    self.pour(t, i, t.water, water, temp);
                }
            }
        }
    }
}

// ── how the ground is kept: a column and a voxel of it, read and written ──
//
// A column is what is seen of it (`height`, its top with the ice and the loose cover on it, `soil` the skin, `pool`,
// `cover`, `aside`) and under that its layers from the bottom up (`Bed`): so many kilograms of a stuff, firm or loose, or
// a hollow (`Bed::gap`: metres, the water in it, how warm). There are no voxels in store: one of half a metre is cut out
// of the layers where one is asked for. A column nobody has touched has no layers of its own, they follow from how the
// scene made it (`first`, `lay_under`). Where the hollows are is worked out from the layers (`note`), and so is all that
// is seen and felt of them (`reshell`, for the columns in `land.changed`).
// To put the world away, next to the layers: `land.was`, `land.lined`, `washed`, `worn`, `silt`, `lain`, `World::hand`.
#[allow(dead_code)]
impl Ground {
    /// The layers of a column from the bottom up.
    pub(crate) fn read_column(&self, t: &Table, i: usize) -> Vec<Bed> {
        self.land.beds.get(&i).cloned().unwrap_or_else(|| self.first(t, i))
    }

    /// A column is to be so high and of these layers. None: as the scene made it. The soil, the water and what grows on it
    /// are for the caller to set. Whoever puts layers into `land.beds` without this calls `note` for the column.
    pub(crate) fn write_column(&mut self, t: &Table, i: usize, height: f32, beds: Option<Vec<Bed>>) {
        let made = self.land.was.get(&i).copied();
        self.rise(i, if beds.is_some() { height } else { made.unwrap_or(self.height[i]) } - self.height[i]);
        match beds {
            Some(beds) => { self.land.beds.insert(i, beds); }
            None => {
                self.land.beds.remove(&i);
                self.land.was.remove(&i);
            }
        }
        self.note(t, i);
        self.skin(t, i);
        self.land.loosened.push(i);
    }

    /// What is at a place: `NONE` in the air and in a hollow.
    pub fn read_voxel(&self, t: &Table, at: [f32; 3]) -> StuffId {
        let Some(i) = self.at(at[0], at[2]).filter(|&i| at[1] < self.height[i]) else { return NONE };
        let mut y = self.firm_top(t, i);
        if at[1] >= y { return if at[1] < y + self.crust(t, i) { self.cover[i].stuff } else { self.pool[i].stuff }; }
        let beds = self.read_column(t, i);
        for b in beds.iter().rev() {
            y -= b.depth(t, self.area());
            if at[1] >= y { return b.stuff; }
        }
        beds[0].stuff
    }

    /// The voxel about a place is to be of this, or of nothing. What was there comes back: of what, its water, how warm.
    /// It comes to lie loose on what is under it; what stands over it now with nothing to bear it falls (`roofs`).
    pub(crate) fn write_voxel(&mut self, t: &Table, at: [f32; 3], stuff: StuffId) -> Vec<Parcel> {
        let Some(i) = self.at(at[0], at[2]) else { return Vec::new() };
        let low = (at[1] / VOXEL).floor() * VOXEL;
        let out = self.carve(t, i, low, low + VOXEL);
        if stuff != NONE { self.lay_in(t, i, low + 0.5 * VOXEL, stuff, f64::from(VOXEL * self.area() * t.get(stuff).density), 0., self.mild); }
        out
    }
}

/// If neither the material nor the water it carries can cross a line,
/// turn would only clear an already empty flame. Leave all other cases to it.
#[inline]
pub(crate) fn surface_turn(t: &Table, p: &mut Place, air: f32, dt: f32) -> Left {
    if p.mass > 1e-6 && p.burn == 0. && p.ash == 0. && p.owed == 0.
        && !t.get(p.stuff).lines.iter().any(|l| l.drinks > 0. && p.water > 0. || (if l.over { p.temp > l.at } else { p.temp < l.at }))
        && (p.water <= 0. || !t.get(t.water).lines.iter().any(|l| l.over && l.heat < 0. && p.temp > l.at))
    {
        Left::default()
    } else {
        fanned(t, p, air, dt)
    }
}

/// Kilograms of what fire left that soil so wet takes from a square metre in a second.
pub(crate) fn washes_in(damp: f32) -> f32 {
    WASHES * (1. + (SOAKS_IN - 1.) * ((damp - 0.3) / 0.7).clamp(0., 1.))
}

impl Place {
    /// What was washed into the soil is kept in it as long as it feeds what grows there.
    pub(crate) fn takes_in(&mut self, t: &Table, stuff: StuffId, kg: f32) {
        if kg <= 0. || t.get(stuff).feeds <= 0. || self.ash > 0. && self.ash_of != stuff { return; }
        self.ash += kg;
        self.ash_of = stuff;
    }
}

/// Standing water sinks into soil that has room.
pub(crate) fn sinks(t: &Table, area: f32, water: &mut Place, soil: &mut Place, dt: f32) {
    let room = (soil.water_room(t) - soil.water).max(0.0);
    let open = 1. - crate::frozen::frozen(t.get(soil.stuff), soil.temp, soil.wet(t));
    let kg = (SINK * area * t.get(soil.stuff).seep * open * dt).min(room).min(water.mass);
    water.mass -= kg;
    soil.add_water(t, kg, water.temp);
}

/// How green a plant gets in soil this wet, 0..1.
pub fn lush(wet: f32) -> f32 {
    (wet / LUSH).clamp(0.0, 1.0)
}

/// Square metres of leaf a cover shows to the air: more the thicker it stands.
fn leaf_area(cell_area: f32, amount: f32) -> f32 {
    cell_area * (0.4 + 1.6 * amount.clamp(0.0, 1.0))
}

#[test]
fn skipping_an_inactive_line_is_exact() {
    let t = Table::built_in();
    for stuff in t.all() {
        // A wet line uses negative infinity to say no temperature can cross it.
        let limits = stuff.lines.iter().chain(&t.get(t.water).lines).map(|line| line.at).filter(|v| v.is_finite());
        for temp in limits.flat_map(|v| [v - 0.01, v, v + 0.01]).chain([20.]) {
            for (mass, water, burn, air) in [(1., 0., 0., true), (1., 0.2, 0., true), (1., 0., 1., false), (1e-7, 0., 0., true)] {
                let mut p = Place { water, burn, ..Place::of(stuff.id, mass, 0.25, temp) };
                let mut q = p;
                let fast = surface_turn(&t, &mut p, f32::from(air), crate::TICK);
                let full = crate::place::turn(&t, &mut q, air, crate::TICK);
                // The derived representations include every field, including negative zero.
                assert_eq!(format!("{p:?} {fast:?}"), format!("{q:?} {full:?}"));
            }
        }
    }
}

#[test]
fn a_wet_line_still_runs_at_room_temperature() {
    let t = Table::built_in();
    for water in [0., 0.2] {
        let mut p = Place { water, ..Place::of(t.id("quicklime"), 1., 0.25, 20.) };
        let mut q = p;
        let fast = surface_turn(&t, &mut p, 1., crate::TICK);
        let full = crate::place::turn(&t, &mut q, true, crate::TICK);
        assert_eq!(format!("{p:?} {fast:?}"), format!("{q:?} {full:?}"));
        assert_eq!(p.mass < 1. && p.temp > 20. && p.water < water, water > 0.);
        assert_eq!(fast.fell.iter().any(|&(id, kg)| id == t.id("slaked_lime") && kg > 0.), water > 0.);
    }
}
