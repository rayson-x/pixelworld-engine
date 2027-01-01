//! A land far wider than what is worked out of it at a time. It is a recipe (`Land`): how high it lies, where water stands
//! and woods grow, what was built where. A piece of it (`stow::TILE` squares along a side) is laid when somebody comes near,
//! sleeps when they are gone, and keeps what was done to it (`Tract`). What stands on it are kits: a house, a tree, put
//! together once in a small world of its own, and set down as often as the land asks for one.
//! Of what nobody touched only the recipe is ever kept.
use crate::air::holds;
use crate::drift::{Lies, FINE};
use crate::ground::{lush, Ground};
use crate::math::hypot;
use crate::squares::SQUARE;
use crate::stow::{Held, Kept, Seed, Worn, TILE};
use crate::stuff::{StuffId, Table, NONE};
use crate::things::{Spec, ThingId};
use crate::{World, TICK};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// Metres from whoever is about: what is nearer than that is there to be seen; is worked out; and what was, is left alone past
/// the last.
const SEEN: f32 = 104.;
const NEAR: f32 = 64.;
const LEFT: f32 = 88.;
/// So many things come in one step, and more only if they are one.
const AT_ONCE: usize = 24;
/// Steps between two looks for what has flown or run off to where nothing is worked out.
const STRAYS: u64 = 16;
/// Steps in which what has come back finds its rest again.
const SETTLES: u64 = 240;
/// Columns along one side of a piece.
const SIDE: usize = TILE * SQUARE;
/// Columns along each side of the pictures of such a land: they go round and round, and show what is about.
pub const WINDOW: usize = 512;
/// A thing no farther from where it was set down, in metres, and no lighter by more than this share, is as it was.
const SHIFTED: f32 = 0.04;
const LIGHTER: f32 = 0.01;
/// Seconds in which the weather makes a piece that was asleep for the most part like the land about.
const AGED: f32 = 60.;
/// Metres a bank takes to come down to a river, and how high it ends over the water.
const BANK: f32 = 13.;
const LIP: f32 = 0.25;
/// Metres of water in a ford, and at the most where the land only lies low.
const FORD: f32 = 0.22;
const LAKE: f32 = 2.2;
/// Metres up over a metre: more, and no earth stays on it.
const SHEER: f32 = 0.85;

/// A line across the land: so many metres to either side of it, and how deep the water in it stands.
#[derive(Clone, Default, Debug)]
pub struct Way {
    pub line: Vec<[f32; 2]>,
    pub half: f32,
    pub deep: f32,
}

/// Something built at one place: which kit, which way round in eighths of a turn, and metres about it that are flat and bare.
#[derive(Clone, Debug)]
pub struct House {
    pub kit: usize,
    pub at: [f32; 2],
    pub turn: u8,
    pub clear: f32,
    high: f32,
}

/// What stands all over the land or only in its woods.
#[derive(Clone, Debug)]
pub struct Sown {
    pub kit: usize,
    /// On ten thousand square metres, where it grows.
    pub many: f32,
    /// It grows where the woods are at least so thick, 0..1, and no more than that. 0 and 1: everywhere.
    pub woods: [f32; 2],
    /// At most so many metres up over a metre, and at least so high over the water.
    pub steep: f32,
    pub dry: f32,
}

/// How a land lies.
#[derive(Clone, Default, Debug)]
pub struct Land {
    pub seed: u32,
    /// Metres its plain lies high, how far hills go up and down from there, and how wide one is.
    pub high: f32,
    pub hills: f32,
    pub wide: f32,
    /// How high it goes up at its ends.
    pub rim: f32,
    /// How high water stands, wherever the land is lower than that.
    pub level: f32,
    /// How wet its soil is, 0..1.
    pub wet: f32,
    pub earth: StuffId,
    pub shore: StuffId,
    pub rock: StuffId,
    pub grass: StuffId,
    pub water: StuffId,
    pub rivers: Vec<Way>,
    pub roads: Vec<Way>,
    /// x, z, how wide, how high.
    pub peaks: Vec<[f32; 4]>,
    pub houses: Vec<House>,
    pub sown: Vec<Sown>,
    /// Metres along x and z: the world says.
    pub size: [f32; 2],
}

/// A kit, ready to be set down, in every way round there is of it, and the piece it was written down at.
#[derive(Clone, Default)]
struct Kit {
    name: String,
    turned: BTreeMap<u8, Vec<u8>>,
}

pub(crate) enum Stand {
    Kit { kit: usize, turn: u8, at: [f32; 3] },
    Lump(Box<Spec>),
}

/// What was set down of a stand: every thing, where and how heavy, and how many holds there were between them.
struct Placed {
    stand: u32,
    things: Vec<(ThingId, [f32; 3], f32)>,
    holds: usize,
}

/// What a piece keeps when nobody is near: what it set down and is as it was, what else there is (apart what does not hang
/// together), and which stands are not as they were.
#[derive(Default)]
pub(crate) struct Part {
    same: Vec<ThingId>,
    pub other: Vec<Vec<ThingId>>,
    pub gone: Vec<u32>,
}

/// A piece somebody has been near.
#[derive(Default)]
pub(crate) struct Tract {
    pub laid: bool,
    pub near: bool,
    /// Things can lie on it: as long as it or a piece next to it is worked out.
    floor: bool,
    /// How its columns were made, row by row.
    pub seeds: Vec<Seed>,
    stands: Vec<Stand>,
    /// Those that have yet to be set down, and those that are.
    wait: Vec<u32>,
    placed: Vec<Placed>,
    /// Those that are no longer as they were: what is left of them is in `lots`, as is all else that came to be there.
    pub gone: BTreeSet<u32>,
    pub lots: Vec<Vec<u8>>,
    /// Its ground as it was saved, until it is laid.
    pub kept: Option<Vec<Kept>>,
    /// The step since which the weather has not been worked out there.
    since: u64,
    /// What came back and may not move yet: a heap would fall where the rest of it is still to come.
    held: Vec<Held>,
    /// What is which of them now, by what it was when it was put away.
    came: HashMap<ThingId, ThingId>,
    /// The step something last came back.
    back: u64,
}

#[derive(Default)]
pub(crate) struct Vast {
    land: Land,
    kits: Vec<Kit>,
    pub tracts: BTreeMap<usize, Tract>,
    /// Where somebody was last.
    pub at: [f32; 3],
    /// Nothing is there yet: all that is near has to come before the world goes on.
    pub all: bool,
    /// The first of the squares the pictures show, along x and z.
    window: Option<[usize; 2]>,
}

fn eased(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// 0..1, by chance, and always the same.
fn dice(seed: u32, x: i32, z: i32) -> f32 {
    let mut h = seed ^ (x as u32).wrapping_mul(0x9E37_79B1) ^ (z as u32).wrapping_mul(0x85EB_CA77);
    h = (h ^ (h >> 15)).wrapping_mul(0x2C1B_3C6D);
    h = (h ^ (h >> 12)).wrapping_mul(0x297A_2D39);
    ((h ^ (h >> 15)) >> 8) as f32 / (1 << 24) as f32
}

/// -1..1, smooth, about as wide as 1.
pub(crate) fn noise(seed: u32, x: f32, z: f32) -> f32 {
    let (i, k) = (x.floor(), z.floor());
    let (u, v) = (eased(0., 1., x - i), eased(0., 1., z - k));
    let (i, k) = (i as i32, k as i32);
    let row = |k: i32| dice(seed, i, k) * (1. - u) + dice(seed, i + 1, k) * u;
    2. * (row(k) * (1. - v) + row(k + 1) * v) - 1.
}

fn rough(seed: u32, x: f32, z: f32, times: u32) -> f32 {
    let (mut sum, mut all, mut much, mut fine) = (0., 0., 1., 1.);
    for n in 0..times {
        sum += much * noise(seed.wrapping_add(n * 101), x * fine + 17.3 * n as f32, z * fine);
        all += much;
        much *= 0.5;
        fine *= 2.1;
    }
    sum / all
}

/// Metres from a point to a stretch of a line.
fn off(p: [f32; 2], [a, b]: [[f32; 2]; 2]) -> f32 {
    let (d, e) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let t = ((e[0] * d[0] + e[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-6)).clamp(0., 1.);
    hypot(e[0] - t * d[0], e[1] - t * d[1])
}

/// What of a land has a say within so far of a place.
struct About<'a> {
    land: &'a Land,
    rivers: Vec<(f32, f32, [[f32; 2]; 2])>,
    roads: Vec<(f32, [[f32; 2]; 2])>,
    peaks: Vec<[f32; 4]>,
    houses: Vec<&'a House>,
}

impl About<'_> {
    /// Metres to the edge of the nearest road: less than nought on it.
    fn road(&self, p: [f32; 2]) -> f32 {
        self.roads.iter().map(|r| off(p, r.1) - r.0).fold(f32::INFINITY, f32::min)
    }

    /// How high it would lie if nothing had been built.
    fn wild(&self, x: f32, z: f32) -> f32 {
        let l = self.land;
        let mut y = l.high + l.hills * rough(l.seed, x / l.wide, z / l.wide, 4);
        for p in &self.peaks {
            let d = hypot(x - p[0], z - p[1]) / p[2];
            if d < 1. {
                let ridge = 1. - noise(l.seed ^ 0x51, x / (0.3 * p[2]), z / (0.3 * p[2])).abs();
                y += p[3] * eased(0., 1., 1. - d) * (0.7 + 0.3 * ridge) + 0.05 * p[3] * (1. - d) * noise(l.seed ^ 0x52, x / 9., z / 9.);
            }
        }
        let rim = x.min(z).min(l.size[0] - x).min(l.size[1] - z);
        if rim < 80. { y += l.rim * eased(0., 1., 1. - rim / 80.) * (0.8 + 0.2 * noise(l.seed ^ 0x53, x / 23., z / 23.)); }
        y = y.max(l.level - LAKE);
        if !self.rivers.is_empty() {
            let p = [x + 5. * noise(l.seed ^ 0x54, x / 31., z / 31.), z + 5. * noise(l.seed ^ 0x55, x / 31., z / 31.)];
            let ford = eased(1.5, 7., self.road([x, z]));
            for &(half, deep, line) in &self.rivers {
                let d = off(p, line);
                let deep = FORD + (deep - FORD) * ford;
                y = y.min(if d < half {
                    l.level + LIP - (deep + LIP) * (1. - (d / half) * (d / half))
                } else {
                    l.level + LIP + (y - l.level - LIP) * eased(0., 1., (d - half) / BANK)
                });
            }
        }
        y
    }

    fn high(&self, x: f32, z: f32) -> f32 {
        let mut y = self.wild(x, z);
        for h in &self.houses {
            let d = hypot(x - h.at[0], z - h.at[1]);
            y = h.high + (y - h.high) * eased(h.clear, 1.6 * h.clear + 4., d);
        }
        y
    }

    /// Metres to the edge of what was cleared for a house.
    fn built(&self, x: f32, z: f32) -> f32 {
        self.houses.iter().map(|h| hypot(x - h.at[0], z - h.at[1]) - h.clear).fold(f32::INFINITY, f32::min)
    }

    fn steep(&self, x: f32, z: f32) -> f32 {
        let d = [self.high(x + 0.5, z) - self.high(x - 0.5, z), self.high(x, z + 0.5) - self.high(x, z - 0.5)];
        hypot(d[0], d[1])
    }
}

impl Land {
    fn about(&self, x: f32, z: f32, r: f32) -> About<'_> {
        let lines = |ways: &[Way], more: f32| {
            ways.iter().flat_map(|w| w.line.windows(2).map(move |l| (w.half, w.deep, [l[0], l[1]])))
                .filter(|w| off([x, z], w.2) < w.0 + more + r).collect::<Vec<_>>()
        };
        About {
            land: self,
            rivers: lines(&self.rivers, BANK + 8.),
            roads: lines(&self.roads, 9.).into_iter().map(|w| (w.0, w.2)).collect(),
            peaks: self.peaks.iter().filter(|p| hypot(x - p[0], z - p[1]) < p[2] + r).copied().collect(),
            houses: self.houses.iter().filter(|h| hypot(x - h.at[0], z - h.at[1]) < 1.6 * h.clear + 4. + r).collect(),
        }
    }

    /// How thick the woods are, 0..1.
    fn woods(&self, x: f32, z: f32) -> f32 {
        (0.5 + 0.75 * rough(self.seed ^ 0x77, x / 70., z / 70., 3)).clamp(0., 1.)
    }

    pub fn height(&self, x: f32, z: f32) -> f32 {
        self.about(x, z, 1.).high(x, z)
    }

    /// The lowest it can lie anywhere.
    pub(crate) fn lowest(&self) -> f32 {
        let deep = self.rivers.iter().map(|r| r.deep).fold(LAKE, f32::max);
        (self.level - deep).min(self.high - self.hills)
    }

    /// The ground of a piece as it was made, row by row, and how many metres of soil lie on the rock there.
    fn columns(&self, t: &Table, [x0, z0]: [usize; 2], cell: f32) -> Vec<(Seed, f32)> {
        let mid = |n: usize| (n + SIDE / 2) as f32 * cell;
        let about = self.about(mid(x0), mid(z0), 0.75 * SIDE as f32 * cell);
        let at = |n: usize, k: usize| ((n + k) as f32 - 0.5) * cell;
        let high: Vec<[f32; SIDE + 2]> = (0..SIDE + 2).into_par_iter().map(|z| std::array::from_fn(|x| about.high(at(x0, x), at(z0, z)))).collect();
        (0..SIDE).into_par_iter().flat_map_iter(|z| {
            let (about, high) = (&about, &high);
            (0..SIDE).map(move |x| {
                let y = high[z + 1][x + 1];
                let slope = hypot(high[z + 1][x + 2] - high[z + 1][x], high[z + 2][x + 1] - high[z][x + 1]) / (2. * cell);
                let p = [at(x0, x + 1), at(z0, z + 1)];
                let (road, built) = (about.road(p), about.built(p[0], p[1]));
                let deep = (self.level - y).max(0.);
                let soil = if y < self.level + 0.3 + 0.15 * noise(self.seed ^ 0x61, p[0] / 3., p[1] / 3.) { self.shore } else if slope > SHEER { self.rock } else { self.earth };
                let bare = soil != self.earth || t.get(self.grass).id == NONE;
                // Thinner in the shade of woods, up on steep ground, and here and there.
                let much = if bare { 0. } else {
                    let even = 0.62 + 0.38 * rough(self.seed ^ 0x62, p[0] / 11., p[1] / 11., 2);
                    even * eased(-0.3, 0.7, road).max(0.06) * eased(-0.8, 0.8, built).max(0.05) * (1. - eased(0.5, SHEER, slope)) * (1. - 0.35 * self.woods(p[0], p[1]))
                };
                let seed = Seed { height: y, soil, grows: if much > 0. { self.grass } else { NONE }, much, pool: if deep > 0. { self.water } else { NONE }, deep, aside: 0. };
                (seed, 0.35 + 1.9 * (1. - eased(0.1, SHEER, slope)))
            })
        }).collect()
    }

    /// What was built or grows on a piece.
    fn stands(&self, [x0, z0]: [usize; 2], cell: f32, kits: &[Kit]) -> Vec<Stand> {
        let side = SIDE as f32 * cell;
        let (x0, z0) = (x0 as f32 * cell, z0 as f32 * cell);
        let here = |p: [f32; 2]| p[0] >= x0 && p[0] < x0 + side && p[1] >= z0 && p[1] < z0 + side;
        let about = self.about(x0 + 0.5 * side, z0 + 0.5 * side, 0.75 * side);
        let turned = |kit: usize, turn: u8| {
            // The nearest way round there is.
            kits.get(kit).and_then(|k| k.turned.keys().copied().min_by_key(|&k| { let d = (k + 8 - turn) % 8; d.min(8 - d) }))
        };
        let mut out: Vec<Stand> = self.houses.iter().filter(|h| here(h.at)).filter_map(|h| {
            Some(Stand::Kit { kit: h.kit, turn: turned(h.kit, h.turn)?, at: [h.at[0], h.high, h.at[1]] })
        }).collect();
        for (n, s) in self.sown.iter().enumerate() {
            let apart = 100. / s.many.max(0.01).sqrt();
            let dice = |x: i32, z: i32, k: u32| dice(self.seed ^ (n as u32 * 31 + k).wrapping_mul(0x1000_193), x, z);
            let cells = |from: f32| (from / apart).floor() as i32..=((from + side) / apart).floor() as i32;
            for (cz, cx) in cells(z0).flat_map(|z| cells(x0).map(move |x| (z, x))) {
                let p = [(cx as f32 + 0.12 + 0.76 * dice(cx, cz, 1)) * apart, (cz as f32 + 0.12 + 0.76 * dice(cx, cz, 2)) * apart];
                let woods = self.woods(p[0], p[1]);
                if !here(p) || woods < s.woods[0] || woods > s.woods[1] || about.road(p) < 1.6 || about.built(p[0], p[1]) < 1.5 { continue; }
                let y = about.high(p[0], p[1]);
                if y < self.level + s.dry || about.steep(p[0], p[1]) > s.steep { continue; }
                let Some(turn) = turned(s.kit, (dice(cx, cz, 3) * 8.) as u8 % 8) else { continue };
                out.push(Stand::Kit { kit: s.kit, turn, at: [p[0], y, p[1]] });
            }
        }
        out
    }
}

// ── building it ──

impl World {
    /// Only some of it is worked out at a time.
    pub fn is_vast(&self) -> bool { !self.ground.near.is_empty() }

    /// This is how it lies. Before it begins; the world has to be wide enough (`ground::WIDE`).
    pub fn set_land(&mut self, mut land: Land) {
        let g = &self.ground;
        land.size = [g.w as f32 * g.cell, g.h as f32 * g.cell];
        land.wide = land.wide.max(1.);
        self.ground.set_floor(Some(land.lowest() - 9.));
        self.vast.land = land;
    }

    pub fn land(&self) -> &Land { &self.vast.land }

    /// The number of a kit, by its name.
    pub fn kit(&mut self, name: &str) -> usize {
        self.vast.kits.iter().position(|k| k.name == name).unwrap_or_else(|| {
            self.vast.kits.push(Kit { name: name.into(), ..Default::default() });
            self.vast.kits.len() - 1
        })
    }

    /// What is in that small world, put together and come to rest, is the kit, turned so far. It was built about `mid`.
    pub fn learn_kit(&mut self, kit: usize, turn: u8, from: &mut World, mid: [f32; 3], look: &mut dyn FnMut(ThingId) -> Vec<u8>) {
        from.begin();
        for _ in 0..90 { from.step(crate::bodies::STEP); }
        let bytes = from.written(&from.things.ids(), mid.map(|x| -x), look);
        self.vast.kits[kit].turned.insert(turn % 8, bytes);
    }

    /// Something is built there, and the ground about it is flat and bare for so many metres.
    pub fn build(&mut self, kit: usize, at: [f32; 2], turn: u8, clear: f32) {
        let l = &self.vast.land;
        let high = l.about(at[0], at[1], 1.).wild(at[0], at[1]).max(l.level + 0.9);
        self.vast.land.houses.push(House { kit, at, turn: turn % 8, clear, high });
    }

    pub fn sow(&mut self, what: Sown) { self.vast.land.sown.push(what); }

    // ── going about in it ──

    fn corner_of(&self, tile: usize) -> [usize; 2] {
        let n = self.tiles()[0];
        [tile % n * SIDE, tile / n * SIDE]
    }

    /// Metres from a place to the nearest of a piece, along the longer way.
    fn from(&self, tile: usize, [x, _, z]: [f32; 3]) -> f32 {
        let side = SIDE as f32 * self.ground.cell;
        let [a, b] = self.corner_of(tile).map(|c| c as f32 * self.ground.cell);
        let d = |x: f32, a: f32| (a - x).max(x - a - side).max(0.);
        hypot(d(x, a), d(z, b))
    }

    /// A piece and those next to it.
    fn round(&self, tile: usize) -> Vec<usize> {
        let [n, m] = self.tiles();
        let (x, z) = (tile % n, tile / n);
        (z.max(1) - 1..=(z + 1).min(m - 1)).flat_map(|z| (x.max(1) - 1..=(x + 1).min(n - 1)).map(move |x| z * n + x)).collect()
    }

    /// The pieces no farther from there than that, the nearest first.
    fn pieces_within(&self, at: [f32; 3], r: f32) -> Vec<usize> {
        let ([n, m], side) = (self.tiles(), SIDE as f32 * self.ground.cell);
        let range = |x: f32, n: usize| ((x - r) / side).max(0.) as usize..=(((x + r) / side).max(0.) as usize).min(n - 1);
        let mut out: Vec<(f32, usize)> = range(at[2], m).flat_map(|z| range(at[0], n).map(move |x| z * n + x)).map(|tile| (self.from(tile, at), tile)).filter(|d| d.0 < r).collect();
        out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        out.into_iter().map(|d| d.1).collect()
    }

    /// Somebody is there: what is about them comes, a little with every step, and what they have left falls asleep. Before
    /// every step. Where nothing is there at all, all that is near comes at once.
    pub fn roam(&mut self, at: [f32; 3], look: &mut dyn FnMut(ThingId) -> Vec<u8>) {
        if !self.is_vast() { return; }
        self.begin();
        self.vast.at = at;
        loop {
            let here = self.tile_at(at);
            self.vast.all |= !self.vast.tracts.get(&here).is_some_and(|t| t.near);
            if !self.tend(at, self.vast.all, look) { self.vast.all = false; }
            if !self.vast.all { break; }
        }
        self.show();
        if self.steps % STRAYS == 0 { self.strays(look); }
    }

    /// The next thing there is to do. False: there is none.
    fn tend(&mut self, at: [f32; 3], all: bool, look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> bool {
        let is = |w: &World, tile: usize, of: fn(&Tract) -> bool| w.vast.tracts.get(&tile).is_some_and(of);
        let near = self.pieces_within(at, NEAR);
        for &tile in &near {
            if is(self, tile, |t| t.near) { continue; }
            // Nothing is worked out next to where nothing is.
            let round = self.round(tile);
            if let Some(&next) = round.iter().find(|&&t| !is(self, t, |t| t.laid)) {
                self.lay_tile(next);
            } else if let Some(&next) = round.iter().find(|&&t| !is(self, t, |t| t.floor)) {
                for at in self.squares_of(next) { self.bodies.floor_on(&self.ground, at); }
                self.vast.tracts.get_mut(&next).unwrap().floor = true;
            } else {
                self.wake_tile(tile);
            }
            return true;
        }
        if let Some(&tile) = near.iter().find(|&&tile| is(self, tile, |t| !t.wait.is_empty() || !t.lots.is_empty())) {
            self.set_out(tile, all);
            return true;
        }
        let floor = |w: &World, h: &Held| w.things.get(h.id).is_none_or(|th| is(w, w.tile_at(th.pos), |t| t.floor));
        if let Some(tile) = near.iter().copied().find(|&tile| self.vast.tracts[&tile].held.iter().any(|h| floor(self, h))) {
            let held = std::mem::take(&mut self.vast.tracts.get_mut(&tile).unwrap().held);
            let (go, stay): (Vec<_>, Vec<_>) = held.into_iter().partition(|h| floor(self, h));
            for h in &go {
                if let Some(b) = self.things.get(h.id).filter(|th| th.free).and_then(|th| th.body) { self.bodies.go_on(b, h.how); }
            }
            let came = std::mem::take(&mut self.vast.tracts.get_mut(&tile).unwrap().came);
            for h in &go { if let Some(lies) = h.lies { self.lies_again(h.id, lies, &came); } }
            self.as_it_stood(go.iter().map(|h| h.id).collect());
            let t = self.vast.tracts.get_mut(&tile).unwrap();
            if !stay.is_empty() { t.came = came; }
            (t.held, t.back) = (stay, self.steps);
            return true;
        }
        let left = self.vast.tracts.iter().filter(|t| t.1.near).map(|t| *t.0).find(|&tile| self.from(tile, at) > LEFT);
        if let Some(tile) = left {
            let part = std::mem::take(&mut self.in_parts()[tile]);
            self.leave_tile(tile, part, look);
            return true;
        }
        if let Some(tile) = self.pieces_within(at, SEEN).into_iter().find(|&tile| !is(self, tile, |t| t.laid)) {
            self.lay_tile(tile);
            return true;
        }
        false
    }

    /// A piece is there: as the land has it, and as it was left.
    fn lay_tile(&mut self, tile: usize) {
        let _work = crate::trace::work(crate::trace::Terrain, "lay", tile);
        let corner = self.corner_of(tile);
        let (w, cell) = (self.ground.w, self.ground.cell);
        let made = self.vast.land.columns(&self.table, corner, cell);
        let temp = self.sky.temp;
        let wet = self.vast.land.wet;
        let as_made = Worn { soil: [temp, wet], cover: [1., temp, wet, lush(wet)], pool: [1., temp], air: [temp, self.sky.humid * holds(temp), 0.] };
        let columns: Vec<usize> = (0..SIDE * SIDE).map(|k| (corner[1] + k / SIDE) * w + corner[0] + k % SIDE).collect();
        let rock = self.vast.land.rock;
        for (&i, (seed, skin)) in columns.iter().zip(&made) {
            self.wear(i, seed, &as_made);
            self.ground.open[i] = 1.;
            self.ground.washed[i] = seed.deep > 0.;
            if rock != NONE { self.ground.lay_under(rock, i, *skin); }
        }
        self.ground.steep_beds(&self.table, columns.iter().copied());
        self.ground.grow(columns.iter().copied(), &self.table, self.sky.sun, TICK * 10.);
        let mut stands = self.vast.land.stands(corner, cell, &self.vast.kits);
        let taken: Vec<[f32; 2]> = stands.iter().filter_map(|s| match s { Stand::Kit { at, .. } => Some([at[0], at[2]]), _ => None }).collect();
        let [x, z] = corner.map(|c| (c + SIDE / 2) as f32 * cell);
        let about: Vec<([f32; 2], f32)> = self.vast.land.about(x, z, 0.75 * SIDE as f32 * cell).houses.iter().map(|h| (h.at, h.clear)).collect();
        let free = |[x, z]: [f32; 2]| taken.iter().all(|p| hypot(x - p[0], z - p[1]) > 1.3) && about.iter().all(|h| hypot(x - h.0[0], z - h.0[1]) > h.1);
        stands.extend(self.strewn_on(corner, SIDE, &free).into_iter().map(|s| Stand::Lump(Box::new(s))));
        let seeds = columns.iter().map(|&i| self.seed(i)).collect();
        let t = self.vast.tracts.entry(tile).or_default();
        (t.laid, t.seeds, t.stands) = (true, seeds, stands);
        if let Some(kept) = t.kept.take() { self.set_ground(tile, kept, &mut Vec::new()); }
        self.shades.anew(&self.ground, corner, SIDE);
        self.shaded = false;
        for at in self.squares_of(tile) { self.pace.changes(at, self.steps); }
        if !self.vast.all { self.catch_up(tile, f32::INFINITY); }
        self.vast.tracts.get_mut(&tile).unwrap().since = self.steps;
    }

    /// The weather was the same there as where it was worked out, for so many seconds: as warm and as wet is the piece now,
    /// and under as much snow.
    fn catch_up(&mut self, tile: usize, seconds: f32) {
        // By what the ground is of and whether anything grows on it: a bare path dries sooner.
        let (mut kinds, mut grown, mut snow) = (BTreeMap::<(StuffId, bool), [f32; 6]>::new(), [0f32; 4], Lies::default());
        let k = 1. - (-seconds / AGED).exp();
        if k < 0.01 { return; }
        let (w, warm) = (self.ground.w, self.sky.temp);
        let World { ground: g, table: t, air, vast, .. } = self;
        let corner = |tile: usize| { let n = w.div_ceil(SIDE); (tile / n * w + tile % n) * SIDE };
        for (&tile, tract) in vast.tracts.iter().filter(|t| t.1.near) {
            for k in (4..SIDE).step_by(8).flat_map(|z| (4..SIDE).step_by(8).map(move |x| z * SIDE + x)) {
                let (s, i) = (&tract.seeds[k], corner(tile) + k / SIDE * w + k % SIDE);
                let (soil, c) = (&g.soil[i], &g.cover[i]);
                if s.deep > 0. || soil.stuff != s.soil || soil.ash > 0. || soil.burn > 0. || c.burn > 0. || (soil.temp - warm).abs() > 25. { continue; }
                let lies = g.drift.at(i);
                if lies.kg > 0. { snow = lies; }
                for (sum, x) in kinds.entry((s.soil, s.much > 0.02)).or_default().iter_mut().zip([1., soil.temp, soil.water / soil.water_room(t).max(1e-6), air.temp[i], air.vapor[i], lies.kg]) { *sum += x; }
                if s.much <= 0.02 || c.stuff != s.grows || c.is_empty() { continue; }
                for (sum, x) in grown.iter_mut().zip([1., c.temp, c.water / c.water_room(t).max(1e-6), g.green[i]]) { *sum += x; }
            }
        }
        if kinds.is_empty() { return; }
        let any = kinds.values().fold([0f32; 6], |sum, x| std::array::from_fn(|k| sum[k] + x[k]));
        let grown = (grown[0] > 0.).then(|| grown.map(|x| x / grown[0]));
        for (i, s) in (0..SIDE * SIDE).map(|k| (corner(tile) + k / SIDE * w + k % SIDE, &vast.tracts[&tile].seeds[k])) {
            let mix = |a: &mut f32, b: f32| *a += (b - *a) * k;
            let (soil, c) = (&mut g.soil[i], &mut g.cover[i]);
            let all = kinds.get(&(s.soil, s.much > 0.02)).unwrap_or(&any);
            let all = all.map(|x| x / all[0]);
            let room = soil.water_room(t);
            mix(&mut soil.temp, all[1]);
            mix(&mut soil.water, all[2] * room);
            mix(&mut air.temp[i], all[3]);
            mix(&mut air.vapor[i], all[4]);
            mix(&mut air.smoke[i], 0.);
            if let Some([_, temp, wet, green]) = grown.filter(|_| !c.is_empty()) {
                let room = c.water_room(t);
                mix(&mut c.temp, temp);
                mix(&mut c.water, wet * room);
                mix(&mut g.green[i], green);
            }
            if !g.pool[i].is_empty() { continue; }
            let mut lies = g.drift.at(i);
            mix(&mut lies.kg, all[5]);
            if all[5] > 0. { (lies.stuff, lies.temp) = (snow.stuff, snow.temp); }
            g.snow(i, if lies.kg > 0.01 { lies } else { Lies::default() });
        }
    }

    /// From now on it is worked out.
    fn wake_tile(&mut self, tile: usize) {
        let slept = self.steps - self.vast.tracts[&tile].since;
        self.catch_up(tile, slept as f32 * crate::STEP);
        for at in self.squares_of(tile) {
            self.ground.near[at] = true;
            self.pace.anew(at, self.ticks, self.steps);
            let wet = self.ground.squares().rows(at).flatten().find(|&i| !self.ground.pool[i].is_empty());
            if let Some(i) = wet { self.ground.stir(i); }
        }
        let t = self.vast.tracts.get_mut(&tile).unwrap();
        t.near = true;
        t.wait = (0..t.stands.len() as u32).rev().filter(|k| !t.gone.contains(k)).collect();
    }

    /// Some of what stands there is set down; what was left there comes back at once.
    fn set_out(&mut self, tile: usize, all: bool) {
        let _work = crate::trace::work(crate::trace::Things, "set out", tile);
        let t = self.vast.tracts.get_mut(&tile).unwrap();
        if let Some(lot) = t.lots.pop() {
            let (mut held, mut came) = (std::mem::take(&mut t.held), std::mem::take(&mut t.came));
            self.set_down(&lot, [0.; 3], Some((&mut held, &mut came)));
            let t = self.vast.tracts.get_mut(&tile).unwrap();
            (t.held, t.came, t.back) = (held, came, self.steps);
            return;
        }
        let mut many = 0;
        while many < if all { usize::MAX } else { AT_ONCE } {
            let t = self.vast.tracts.get_mut(&tile).unwrap();
            let Some(stand) = t.wait.pop() else { break };
            let ids = match &t.stands[stand as usize] {
                Stand::Kit { kit, turn, at } => {
                    let (at, bytes) = (*at, self.vast.kits[*kit].turned[turn].clone());
                    self.set_down(&bytes, at, None)
                }
                Stand::Lump(spec) => {
                    let spec = Spec { cast: spec.cast.clone(), shape: spec.shape.clone(), ..**spec };
                    let id = self.add(spec);
                    if let Some(b) = self.things.get(id).and_then(|th| th.body) { self.bodies.lain(b); }
                    self.stow.back.push((id, Vec::new(), [0.; 3]));
                    vec![id]
                }
            };
            many += ids.len();
            let holds = self.holds_of(&ids);
            let things = ids.iter().filter_map(|&id| self.things.get(id)).map(|th| (th.id, th.pos, th.place.mass)).collect();
            self.vast.tracts.get_mut(&tile).unwrap().placed.push(Placed { stand, things, holds });
        }
    }

    /// What was left there has just come back: that it settles is no news.
    pub(crate) fn just_back(&self, at: [f32; 3]) -> bool {
        self.vast.tracts.get(&self.tile_at(at)).is_some_and(|t| t.back > 0 && self.steps < t.back + SETTLES)
    }

    fn holds_of(&self, ids: &[ThingId]) -> usize {
        ids.iter().map(|&id| self.holds.of(id).iter().filter(|&&k| { let h = &self.holds.list[k]; !h.broken && h.a == id }).count()).sum()
    }

    fn as_placed(&self, p: &Placed) -> bool {
        p.things.iter().all(|&(id, at, kg)| self.things.get(id).is_some_and(|th| {
            !th.spent && th.clefts.is_empty() && th.place.burn == 0. && (th.place.mass - kg).abs() <= LIGHTER * kg
                && (0..3).all(|k| (th.pos[k] - at[k]).abs() < SHIFTED)
        })) && self.holds_of(&p.things.iter().map(|t| t.0).collect::<Vec<_>>()) == p.holds
    }

    /// All there is, by the piece that keeps it. What is as it was set down is of the piece that did; of the rest a heap is of
    /// one piece only, even if it lies over two: one half of it would fall when the other goes.
    pub(crate) fn in_parts(&self) -> Vec<Part> {
        let [n, m] = self.tiles();
        let mut out: Vec<Part> = (0..n * m).map(|_| Part::default()).collect();
        let mut set: HashMap<ThingId, usize> = HashMap::new();
        for (&tile, t) in &self.vast.tracts {
            for p in &t.placed {
                if self.as_placed(p) { set.extend(p.things.iter().map(|t| (t.0, tile))); } else { out[tile].gone.push(p.stand); }
            }
        }
        let (mut lots, mut of): (Vec<Vec<ThingId>>, HashMap<ThingId, usize>) = Default::default();
        for lot in self.together().into_iter().flatten() {
            let (same, other): (Vec<_>, Vec<_>) = lot.into_iter().partition(|id| set.contains_key(id));
            for id in same { out[set[&id]].same.push(id); }
            if other.is_empty() { continue; }
            of.extend(other.iter().map(|&id| (id, lots.len())));
            lots.push(other);
        }
        let mut under: Vec<usize> = (0..lots.len()).collect();
        let first = |under: &[usize], mut k: usize| { while under[k] != k { k = under[k]; } k };
        for [a, b] in self.bodies.leaning() {
            let (Some(&a), Some(&b)) = (of.get(&a), of.get(&b)) else { continue };
            let (i, j) = (first(&under, a), first(&under, b));
            under[i.max(j)] = i.min(j);
            (under[a], under[b]) = (i.min(j), i.min(j));
        }
        let mut heaps: BTreeMap<usize, Vec<Vec<ThingId>>> = BTreeMap::new();
        for (k, lot) in lots.into_iter().enumerate() { heaps.entry(first(&under, k)).or_default().push(lot); }
        for heap in heaps.into_values() {
            let mut over: BTreeMap<usize, usize> = BTreeMap::new();
            for th in heap.iter().flatten().filter_map(|&id| self.things.get(id)) { *over.entry(self.tile_at(th.pos)).or_default() += 1; }
            let most = over.into_iter().max_by_key(|&(tile, many)| (self.vast.tracts.get(&tile).is_some_and(|t| t.near), many));
            if let Some((tile, _)) = most { out[tile].other.extend(heap); }
        }
        out
    }

    /// Nobody is near any more: it stays as it is, and what stands on it is put away.
    fn leave_tile(&mut self, tile: usize, Part { same, other, gone }: Part, look: &mut dyn FnMut(ThingId) -> Vec<u8>) {
        let _work = crate::trace::work(crate::trace::Things, "leave", same.len());
        let lots = self.in_lots(&other, look);
        self.lift(&same);
        self.lift(&other.concat());
        for at in self.squares_of(tile) {
            self.ground.near[at] = false;
            self.ground.halt(at);
        }
        let since = self.steps;
        let t = self.vast.tracts.entry(tile).or_default();
        for h in t.held.drain(..) { self.holds.again.remove(h.id); }
        t.came.clear();
        (t.near, t.since) = (false, since);
        t.placed.clear();
        t.wait.clear();
        t.gone.extend(gone);
        t.lots.extend(lots);
        for tile in self.round(tile) {
            if self.round(tile).iter().any(|t| self.vast.tracts.get(t).is_some_and(|t| t.near)) { continue; }
            let Some(t) = self.vast.tracts.get_mut(&tile).filter(|t| t.floor) else { continue };
            t.floor = false;
            for at in self.squares_of(tile) { self.bodies.floor_off(at); }
        }
    }

    /// What has come to where nothing is worked out stays there.
    fn strays(&mut self, look: &mut dyn FnMut(ThingId) -> Vec<u8>) {
        let off = |w: &World, tile: usize| !w.vast.tracts.get(&tile).is_some_and(|t| t.near);
        if !self.things.moving().any(|th| th.free && off(self, self.tile_at(th.pos))) { return; }
        for (tile, Part { other, .. }) in self.in_parts().into_iter().enumerate() {
            if other.is_empty() || !off(self, tile) { continue; }
            let lots = self.in_lots(&other, look);
            self.lift(&other.concat());
            self.vast.tracts.entry(tile).or_default().lots.extend(lots);
        }
    }

    /// None of it is there any more, nor what was done to it.
    pub(crate) fn clear_land(&mut self) {
        for (tile, t) in std::mem::take(&mut self.vast.tracts) {
            for h in t.held { self.holds.again.remove(h.id); }
            if !t.floor { continue; }
            for at in self.squares_of(tile) {
                self.bodies.floor_off(at);
                if !t.near { continue; }
                self.ground.near[at] = false;
                self.ground.halt(at);
            }
        }
        (self.vast.all, self.vast.window) = (true, None);
    }

    // ── showing it ──

    /// Columns along x and z of the pictures of the ground.
    pub fn chart(&self) -> [usize; 2] {
        if self.is_vast() { [WINDOW; 2] } else { [self.ground.w, self.ground.h] }
    }

    /// Where in them a column is.
    #[inline]
    pub fn spot(&self, i: usize) -> usize {
        if !self.is_vast() { return i; }
        let w = self.ground.w;
        i / w % WINDOW * WINDOW + i % w % WINDOW
    }

    /// Whether they show that square.
    pub fn shows(&self, square: usize) -> bool {
        if !self.is_vast() { return true; }
        let (Some([x, z]), n) = (self.vast.window, self.ground.w / SQUARE) else { return false };
        (square % n).wrapping_sub(x) < WINDOW / SQUARE && (square / n).wrapping_sub(z) < WINDOW / SQUARE
    }

    /// What was pressed into the snow there (`Drifts::prints`).
    pub fn prints_shown(&self) -> Vec<f32> {
        let (prints, _) = self.ground.drift.prints();
        let mut out = vec![0.; WINDOW * WINDOW * FINE * FINE];
        if prints.is_empty() { return out; }
        let (squares, w) = (self.ground.squares(), self.ground.w);
        for i in (0..squares.all()).filter(|&at| self.shows(at)).flat_map(|at| squares.rows(at)).map(|r| r.start) {
            for b in 0..FINE {
                let (from, to) = ((i / w * FINE + b) * w * FINE + i % w * FINE, (i / w % WINDOW * FINE + b) * WINDOW * FINE + i % w % WINDOW * FINE);
                out[to..to + SQUARE * FINE].copy_from_slice(&prints[from..from + SQUARE * FINE]);
            }
        }
        out
    }

    /// The pictures show what is about: what comes into them has to be painted.
    fn show(&mut self) {
        let many = WINDOW / SQUARE;
        let [n, m] = self.ground.squares().many();
        let first = |x: f32, n: usize| ((x / (SQUARE as f32 * self.ground.cell)) as isize - many as isize / 2).clamp(0, n as isize - many as isize) as usize;
        let now = [first(self.vast.at[0], n), first(self.vast.at[2], m)];
        if self.vast.window == Some(now) { return; }
        let squares: Vec<usize> = (now[1]..now[1] + many).flat_map(|z| (now[0]..now[0] + many).map(move |x| z * n + x)).filter(|&at| !self.shows(at)).collect();
        self.vast.window = Some(now);
        for at in squares { self.pace.changes(at, self.steps); }
    }
}

impl Vast {
    /// By what chance goes: of a land it is its own, whatever happened before a piece of it was laid.
    pub(crate) fn seed(&self, other: u32) -> u32 { if self.land.seed != 0 { self.land.seed } else { other } }
}

impl Ground {
    /// The middle of what is worked out, and how far it reaches: for what comes down anywhere.
    pub(crate) fn middle(&self) -> Option<([f32; 2], f32)> {
        let n = self.squares().many()[0];
        let (mut sum, mut many) = ([0.; 2], 0.);
        for at in (0..self.near.len()).filter(|&at| self.near[at]) {
            sum = [sum[0] + (at % n) as f32 + 0.5, sum[1] + (at / n) as f32 + 0.5];
            many += 1.;
        }
        (many > 0.).then(|| (sum.map(|s| s / many * SQUARE as f32 * self.cell), many.sqrt() * SQUARE as f32 * self.cell))
    }
}
