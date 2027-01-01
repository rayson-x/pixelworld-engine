//! A part of the world put away, and set back as it was.
//!
//! What hangs together is written as one (`Lot`): what each thing is of, how hot, wet and burnt that is, what holds what,
//! how it moves. Its bodies are not written, they are made anew. Of the ground only what is no longer as it was made is
//! written column by column (`Column`, and `column` and `set_column` are all that know how the ground keeps them); of a
//! square that nobody touched, what the weather made of it on the average. A save is all of it, piece by piece.
//! What is written is whatever its struct has: a new field in one goes along by itself.
use crate::bodies::Lying;
use crate::cuts::Notch;
use crate::drift::Blanket;
use crate::fields::Field;
use crate::folk::Somebody;
use crate::hollows::Handful;
use crate::holds::{Hold, Reserve};
use crate::isle::Isle;
use crate::joints::Link;
use crate::place::Place;
use crate::seam::Seams;
use crate::sky::Sky;
use crate::spray::Spray;
use crate::springs::Stem;
use crate::stuff::{StuffId, Table, NONE};
use crate::terrain::Layers;
use crate::things::{Shape, Slots, Thing, ThingId};
use crate::World;
use bincode::Options;
use serde::{de::DeserializeOwned, Deserialize, Serialize};
use std::any::Any;
use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;

/// Squares along one side of what is put away together.
pub const TILE: usize = 4;
/// Goes up when something is written another way than before.
const VERSION: u32 = 3;
/// Metres a column has to be higher or lower than it was made for it to be told apart, and metres of water.
const DUG: f32 = 0.004;
const PUDDLE: f32 = 0.006;
/// Of what grew on a column, less than this is left.
const TRODDEN: f32 = 0.7;
/// Steps in which what is back comes to bear on what it stands on again, and nothing of it gives.
const SETTLES: u64 = 120;
/// Metres a second of what is put back lying still and is to go on doing so.
const HAIR: f32 = 1e-5;
/// Metres a second: slower, something that lies on anything when nobody is near any more has come to rest until they are back.
const CALM: f32 = 2.5;
/// So many things are written down together, or what hangs together.
const LOT: usize = 120;

thread_local! {
    static OUT: RefCell<HashMap<usize, u32>> = Default::default();
    static IN: RefCell<HashMap<u32, Arc<dyn Any + Send + Sync>>> = Default::default();
}

fn pack<T: Serialize>(it: &T) -> Vec<u8> {
    OUT.with_borrow_mut(HashMap::clear);
    write(it)
}

/// Anything as bytes, and back: for what the outside has to say of a thing.
pub fn write<T: Serialize>(it: &T) -> Vec<u8> {
    // Gone through once only: `serialize` would first count how long it gets, and find everything `shared` known after that.
    let mut out = Vec::new();
    bincode::DefaultOptions::new().serialize_into(&mut out, it).expect("bytes in memory");
    out
}

pub fn read<T: DeserializeOwned>(bytes: &[u8]) -> Option<T> {
    bincode::DefaultOptions::new().deserialize(bytes).ok()
}

fn unpack<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, String> {
    IN.with_borrow_mut(HashMap::clear);
    let it = bincode::DefaultOptions::new().deserialize(bytes).map_err(|e| e.to_string());
    IN.with_borrow_mut(HashMap::clear);
    it
}

/// The same of what stands first in them; the rest is left.
fn unpack_from<T: DeserializeOwned>(bytes: &mut &[u8]) -> Result<T, String> {
    IN.with_borrow_mut(HashMap::clear);
    let it = bincode::DefaultOptions::new().deserialize_from(bytes).map_err(|e| e.to_string());
    IN.with_borrow_mut(HashMap::clear);
    it
}

/// What several have in common is written once, and is one again afterwards.
pub(crate) mod shared {
    use super::*;
    use serde::{de::Error, Deserializer, Serializer};

    pub fn serialize<T: Serialize, S: Serializer>(it: &Arc<T>, s: S) -> Result<S::Ok, S::Error> {
        let (n, new) = OUT.with_borrow_mut(|known| {
            let n = known.len() as u32;
            match known.entry(Arc::as_ptr(it) as usize) {
                std::collections::hash_map::Entry::Occupied(e) => (*e.get(), false),
                std::collections::hash_map::Entry::Vacant(e) => (*e.insert(n), true),
            }
        });
        (n, new.then_some(&**it)).serialize(s)
    }

    pub fn deserialize<'de, T: Deserialize<'de> + Send + Sync + 'static, D: Deserializer<'de>>(d: D) -> Result<Arc<T>, D::Error> {
        let (n, it): (u32, Option<T>) = Deserialize::deserialize(d)?;
        if let Some(it) = it {
            let it = Arc::new(it);
            IN.with_borrow_mut(|known| known.insert(n, it.clone()));
            return Ok(it);
        }
        let known = IN.with_borrow(|known| known.get(&n).cloned());
        known.and_then(|it| it.downcast::<T>().ok()).ok_or_else(|| D::Error::custom("shared with nothing"))
    }
}

/// The same, where there may be none.
pub(crate) mod perhaps {
    use super::*;
    use serde::{Deserializer, Serializer};

    struct Out<'a, T>(&'a Arc<T>);
    impl<T: Serialize> Serialize for Out<'_, T> {
        fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> { shared::serialize(self.0, s) }
    }
    struct In<T>(Arc<T>);
    impl<'de, T: Deserialize<'de> + Send + Sync + 'static> Deserialize<'de> for In<T> {
        fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> { shared::deserialize(d).map(In) }
    }

    pub fn serialize<T: Serialize, S: Serializer>(it: &Option<Arc<T>>, s: S) -> Result<S::Ok, S::Error> {
        it.as_ref().map(Out).serialize(s)
    }

    pub fn deserialize<'de, T: Deserialize<'de> + Send + Sync + 'static, D: Deserializer<'de>>(d: D) -> Result<Option<Arc<T>>, D::Error> {
        Ok(Option::<In<T>>::deserialize(d)?.map(|it| it.0))
    }
}

/// A word there are only a few of.
pub type Name = &'static str;
pub(crate) mod name {
    use super::*;
    use serde::{Deserializer, Serializer};
    const ALL: [&str; 4] = ["box", "rod", "ball", "hull"];

    pub fn serialize<S: Serializer>(it: &&'static str, s: S) -> Result<S::Ok, S::Error> {
        (ALL.iter().position(|n| n == it).unwrap_or(0) as u8).serialize(s)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<&'static str, D::Error> {
        Ok(ALL[usize::from(u8::deserialize(d)?) % ALL.len()])
    }
}

/// How a column was made: all there is to tell of one that nobody touched.
#[derive(Clone, Copy, Debug)]
pub struct Seed {
    pub height: f32,
    pub soil: StuffId,
    /// What grows there, 0..1 of what it can grow to.
    pub grows: StuffId,
    pub much: f32,
    /// What stands there, and metres of it.
    pub pool: StuffId,
    pub deep: f32,
    /// Kilograms of what lay there besides.
    pub aside: f32,
}

/// One column as it is.
#[derive(Serialize, Deserialize)]
pub(crate) struct Column {
    height: f32,
    layers: Layers,
    soil: Place,
    cover: Option<Place>,
    pool: Option<Place>,
    aside: Vec<Place>,
    green: f32,
    lie: [f32; 2],
    ice: f32,
    runs: [f32; 2],
    blanket: Option<Blanket>,
    /// Temperature, vapour and smoke of the air on it.
    air: [f32; 3],
}

/// What the weather made of a square, on the average: how warm and wet its soil is, how much of what grew there is there
/// now and how warm, wet and green that is, how much of the water, and the air over it.
#[derive(Serialize, Deserialize, Default)]
pub(crate) struct Worn {
    pub soil: [f32; 2],
    pub cover: [f32; 4],
    pub pool: [f32; 2],
    pub air: [f32; 3],
}

#[derive(Serialize, Deserialize)]
pub(crate) enum Kept {
    Worn(Worn),
    Columns(Vec<Column>),
}

/// Things, and all that is between them, as they were. `looks`: what the outside said of each, for itself.
#[derive(Serialize, Deserialize)]
struct Lot<T> {
    step: u64,
    tick: u64,
    /// Metres from where it was to where it is written down as being.
    shift: [f32; 3],
    things: Vec<T>,
    spins: Vec<[f32; 3]>,
    still: Vec<bool>,
    /// Those that have crumbled and lie on something (`Bodies::lying`).
    lies: Vec<Option<Lying>>,
    holds: Vec<Hold>,
    reserves: Vec<Reserve>,
    steadied: Vec<bool>,
    links: Vec<Link>,
    notches: Vec<Notch>,
    folk: Vec<Somebody>,
    stems: (Vec<Stem>, Vec<ThingId>),
    looks: Vec<Vec<u8>>,
}

/// A piece of the world: so many squares of ground, and the things on it.
#[derive(Serialize, Deserialize)]
struct Tile<T> {
    ground: Vec<Kept>,
    things: Lot<T>,
}

/// A piece of a land too wide to be all there (`vast`): its ground, if anybody was at it; which of what stood there is no
/// longer as it was; and what is there instead of that.
#[derive(Serialize, Deserialize)]
struct Left {
    ground: Option<Vec<Kept>>,
    gone: Vec<u32>,
    lots: Vec<Vec<u8>>,
}

/// What belongs to no place.
#[derive(Serialize, Deserialize)]
struct Rest {
    step: u64,
    sky: Sky,
    wind: ((f32, f32), f32),
    fields: Vec<(Field, u64)>,
    spray: Vec<Spray>,
    gas: Vec<([i32; 3], [f32; 7], f32)>,
    seams: Seams,
    springs: Vec<(usize, f32)>,
    floor: Option<f32>,
    /// What a hand had dug out, and the land it held up.
    hand: Vec<(StuffId, Handful)>,
    isle: Option<Isle>,
    sums: [f64; 12],
    counts: [u32; 4],
    /// Where somebody was last.
    at: [f32; 3],
}

#[derive(Serialize, Deserialize)]
struct Saved {
    version: u32,
    /// The rows of the table, and the size of the ground: in another one all of this means something else.
    stuffs: Vec<String>,
    size: [usize; 2],
    rest: Rest,
    tiles: Vec<(u32, Vec<u8>)>,
}

/// What came to be written down since: it stands after all the rest, and what was saved without it can still be read.
#[derive(Default, Serialize, Deserialize)]
struct More {
    clouds: crate::clouds::Clouds,
    plumes: crate::clouds::Plumes,
}

#[derive(Default)]
pub(crate) struct Stow {
    /// How each column was made.
    seeds: Vec<Seed>,
    /// Things that are back, with what the outside had said of them, until it asks.
    pub back: Vec<Back>,
    /// The step up to which these are taken as they stand (`Holds::again`).
    until: VecDeque<(u64, Vec<ThingId>)>,
}

/// A thing that is back and may not move until all that lies with it is there, and how it goes on then (`Bodies::go_on`).
pub(crate) struct Held {
    pub id: ThingId,
    pub how: Option<([f32; 3], [f32; 3])>,
    pub lies: Option<Lying>,
}

/// A thing that is back, what the outside had said of it, and how far it is now from where that was.
pub type Back = (ThingId, Vec<u8>, [f32; 3]);

fn thin(t: &Table, p: &Place) -> Option<Place> {
    (p.stuff != NONE && (!p.is_empty() || p.ash > 0.) || p.charge != 0.).then_some(*p).filter(|p| p.mass > 0. || p.ash > 0. || p.charge != 0. || t.get(p.stuff).id != NONE)
}

// ── the ground ──

impl World {
    /// The scene is built: that is how its columns were made.
    pub(crate) fn remember(&mut self) {
        if !self.is_vast() { self.stow.seeds = (0..self.ground.height.len()).map(|i| self.seed(i)).collect(); }
    }

    pub(crate) fn seed(&self, i: usize) -> Seed {
        let (g, t) = (&self.ground, &self.table);
        let (c, p) = (&g.cover[i], &g.pool[i]);
        let full = (t.get(c.stuff).load * g.area()).max(1e-6);
        Seed { height: g.height[i], soil: g.soil[i].stuff, grows: if c.mass > 0. { c.stuff } else { NONE }, much: c.mass / full, pool: if p.mass > 0. { p.stuff } else { NONE }, deep: g.depth(t, i), aside: self.lain(i) }
    }

    fn lain(&self, i: usize) -> f32 { self.ground.aside.range((i, 0)..=(i, StuffId::MAX)).map(|e| e.1.mass + e.1.ash).sum() }

    /// How a column was made.
    fn made(&self, i: usize) -> Seed {
        if !self.is_vast() { return self.stow.seeds[i]; }
        let (w, side) = (self.ground.w, TILE * crate::squares::SQUARE);
        let (x, z) = (i % w, i / w);
        self.vast.tracts[&(z / side * w.div_ceil(side) + x / side)].seeds[z % side * side + x % side]
    }

    fn column(&self, i: usize) -> Column {
        let (g, t) = (&self.ground, &self.table);
        Column {
            height: g.height[i],
            layers: g.layers(i),
            soil: g.soil[i],
            cover: thin(t, &g.cover[i]),
            pool: thin(t, &g.pool[i]),
            aside: g.aside.range((i, 0)..=(i, StuffId::MAX)).map(|e| *e.1).collect(),
            green: g.green[i],
            lie: g.lie[i],
            ice: g.ice(i),
            runs: g.speed(i),
            blanket: g.blanket(i),
            air: [self.air.temp[i], self.air.vapor[i], self.air.smoke[i]],
        }
    }

    fn set_column(&mut self, i: usize, c: Column) {
        let (g, t) = (&mut self.ground, &self.table);
        g.height[i] = c.height;
        g.soil[i] = c.soil;
        g.cover[i] = c.cover.unwrap_or_default();
        g.pool[i] = c.pool.unwrap_or_default();
        let old: Vec<_> = g.aside.range((i, 0)..=(i, StuffId::MAX)).map(|e| *e.0).collect();
        for key in old { g.aside.remove(&key); }
        g.aside.extend(c.aside.into_iter().map(|p| ((i, p.stuff), p)));
        g.green[i] = c.green;
        g.lie[i] = c.lie;
        g.set_ice(i, c.ice);
        g.sets(t, i, g.pool[i].stuff, c.ice);
        g.set_layers(t, i, c.layers);
        g.set_speed(i, c.runs);
        g.lay_blanket(i, c.blanket);
        if !g.pool[i].is_empty() { g.stir(i); }
        (self.air.temp[i], self.air.vapor[i], self.air.smoke[i]) = (c.air[0], c.air[1], c.air[2]);
    }

    /// Whether more than the weather has been at a column since it was made.
    fn touched(&self, i: usize, s: &Seed) -> bool {
        let (g, t) = (&self.ground, &self.table);
        let (soil, c, p) = (&g.soil[i], &g.cover[i], &g.pool[i]);
        let full = (t.get(s.grows).load * g.area()).max(1e-6);
        let grown = if s.much > 0.02 { c.stuff != s.grows || c.mass < TRODDEN * s.much * full } else { c.mass > 0.05 * (t.get(c.stuff).load * g.area()).max(0.1) };
        let deep = g.depth(t, i);
        (g.height[i] - s.height).abs() > DUG || soil.stuff != s.soil || soil.ash > 0. || soil.charge > 0.01 || soil.burn > 0.
            || grown || c.ash > 1e-3 || c.burn > 0. || p.ash > 0. || p.mass > 0. && deep > PUDDLE && p.stuff != s.pool || (deep - s.deep).abs() > PUDDLE + 0.1 * s.deep
            // What lies about from the start comes again by itself only where the land is laid anew.
            || g.delved(i) || if self.is_vast() { (self.lain(i) - s.aside).abs() > 0.05 } else { self.lain(i) > 0. }
            || g.blanket(i).is_some() || self.air.smoke[i] > 0.001
    }

    fn worn(&self, columns: &[usize]) -> Worn {
        let (g, t) = (&self.ground, &self.table);
        let mean = |of: &dyn Fn(usize) -> Option<f32>| {
            let (sum, n) = columns.iter().filter_map(|&i| of(i)).fold((0., 0), |(sum, n), x| (sum + x, n + 1));
            sum / n.max(1) as f32
        };
        let share = |p: &Place| p.water / p.water_room(t).max(1e-6);
        let grows = |i: usize| self.made(i).much > 0.02;
        let much = |i: usize| g.cover[i].mass / (t.get(g.cover[i].stuff).load * g.area()).max(1e-6) / self.made(i).much;
        let wet = |i: usize| self.made(i).deep > 0.;
        Worn {
            soil: [mean(&|i| Some(g.soil[i].temp)), mean(&|i| Some(share(&g.soil[i])))],
            cover: [mean(&|i| grows(i).then(|| much(i))), mean(&|i| grows(i).then(|| g.cover[i].temp)), mean(&|i| grows(i).then(|| share(&g.cover[i]))), mean(&|i| grows(i).then(|| g.green[i]))],
            pool: [mean(&|i| wet(i).then(|| g.depth(t, i) / self.made(i).deep)), mean(&|i| wet(i).then(|| g.pool[i].temp))],
            air: [mean(&|i| Some(self.air.temp[i])), mean(&|i| Some(self.air.vapor[i])), mean(&|i| Some(self.air.smoke[i]))],
        }
    }

    /// What the weather has done since to a column that is as it was made.
    fn weather(&mut self, i: usize, s: &Seed, w: &Worn) {
        let World { ground: g, table: t, air, .. } = self;
        g.soil[i].temp = w.soil[0];
        g.soil[i].water = w.soil[1] * g.soil[i].water_room(t);
        if s.much > 0.02 {
            let c = &mut g.cover[i];
            c.mass *= w.cover[0].min(1.);
            c.temp = w.cover[1];
            c.water = w.cover[2] * c.water_room(t);
            g.green[i] = w.cover[3];
        }
        if s.deep > 0. { g.set_pool(t, i, s.pool, s.deep * w.pool[0], w.pool[1]); }
        (air.temp[i], air.vapor[i], air.smoke[i]) = (w.air[0], w.air[1], w.air[2]);
    }

    /// A column as it was made, with what the weather has done to it since.
    pub(crate) fn wear(&mut self, i: usize, s: &Seed, w: &Worn) {
        self.set_column(i, Column {
            height: s.height, layers: Layers::default(), soil: Place::default(), cover: None, pool: None, aside: Vec::new(), green: 0., lie: [0.; 2],
            ice: 0., runs: [0.; 2], blanket: None, air: w.air,
        });
        let World { ground: g, table: t, .. } = self;
        g.set_soil(t, i, s.soil, w.soil[0]);
        g.soil[i].water = w.soil[1] * g.soil[i].water_room(t);
        if s.much > 0. {
            g.set_cover(t, i, s.grows, (s.much * if s.much > 0.02 { w.cover[0] } else { 1. }).min(1.), w.cover[1]);
            g.cover[i].water = w.cover[2] * g.cover[i].water_room(t);
            g.green[i] = w.cover[3];
        }
        if s.deep > 0. { g.set_pool(t, i, s.pool, s.deep * w.pool[0], w.pool[1]); }
    }
}

// ── pieces of it ──

impl World {
    /// Pieces along x and along z.
    pub(crate) fn tiles(&self) -> [usize; 2] {
        self.ground.squares().many().map(|n| n.div_ceil(TILE))
    }

    pub(crate) fn tile_at(&self, at: [f32; 3]) -> usize {
        let [n, m] = self.tiles();
        let side = (TILE * crate::squares::SQUARE) as f32 * self.ground.cell;
        let k = |x: f32, n: usize| ((x / side).max(0.) as usize).min(n - 1);
        k(at[2], m) * n + k(at[0], n)
    }

    /// The squares of a piece.
    pub(crate) fn squares_of(&self, tile: usize) -> Vec<usize> {
        let ([n, _], [w, h]) = (self.tiles(), self.ground.squares().many());
        let (x, z) = (tile % n * TILE, tile / n * TILE);
        (z..(z + TILE).min(h)).flat_map(|z| (x..(x + TILE).min(w)).map(move |x| z * w + x)).collect()
    }

    fn ground_of(&self, tile: usize) -> Vec<Kept> {
        let squares = self.ground.squares();
        self.squares_of(tile).into_iter().map(|at| {
            let columns: Vec<usize> = squares.rows(at).flatten().collect();
            if columns.iter().any(|&i| self.touched(i, &self.made(i))) {
                Kept::Columns(columns.iter().map(|&i| self.column(i)).collect())
            } else {
                Kept::Worn(self.worn(&columns))
            }
        }).collect()
    }

    /// The ground of a piece is as it was. Names the columns that are higher or lower now than just before.
    pub(crate) fn set_ground(&mut self, tile: usize, kept: Vec<Kept>, other: &mut Vec<usize>) {
        let squares = self.ground.squares();
        for (at, kept) in self.squares_of(tile).into_iter().zip(kept) {
            let columns: Vec<usize> = squares.rows(at).flatten().collect();
            let high: Vec<f32> = columns.iter().map(|&i| self.ground.height[i]).collect();
            match kept {
                Kept::Columns(all) => for (&i, c) in columns.iter().zip(all) { self.set_column(i, c); },
                Kept::Worn(w) => for &i in &columns { let s = self.made(i); if self.is_vast() { self.weather(i, &s, &w); } else { self.wear(i, &s, &w); } },
            }
            other.extend(columns.iter().zip(high).filter(|&(&i, high)| self.ground.height[i] != high).map(|(&i, _)| i));
            self.ground.laid.retain(|&i| squares.of(i) != at);
            self.ground.laid.extend(columns.iter().filter(|&&i| self.ground.lie[i] != [0.; 2]));
            self.pace.anew(at, self.ticks, self.steps);
        }
    }

    /// The surface things move on is as high as the ground is at these columns now.
    fn land_changed(&mut self, other: Vec<usize>) {
        self.ground.land.changed = other;
        self.ground.reshell(&self.table);
        self.bodies.refit(&self.ground, &self.ground.land.changed);
        self.ground.land.changed.clear();
    }

    /// The things there are, by the piece they are of: what hangs together is of the one its first part is over.
    pub(crate) fn by_tile(&self) -> Vec<Vec<ThingId>> {
        self.together().into_iter().map(|lots| { let mut all = lots.concat(); all.sort_unstable(); all }).collect()
    }

    /// The same, and apart what does not hang together.
    pub(crate) fn together(&self) -> Vec<Vec<Vec<ThingId>>> {
        let [n, m] = self.tiles();
        let mut out = vec![Vec::new(); n * m];
        let mut pinned: HashMap<ThingId, Vec<ThingId>> = HashMap::new();
        let limbs = self.folks().iter().flat_map(|s| s.parts.windows(2).map(|p| [p[0], p[1]]));
        for [a, b] in self.joints.ends().chain(limbs) {
            pinned.entry(a).or_default().push(b);
            pinned.entry(b).or_default().push(a);
        }
        let mut seen = Slots::default();
        for th in self.things.iter() {
            if seen.has(th.id) { continue; }
            seen.insert(th.id);
            let (mut lot, mut next) = (vec![th.id], 0);
            while let Some(&id) = lot.get(next) {
                let with = self.things.get(id).filter(|th| th.free).and_then(|th| th.body).map_or(Vec::new(), |b| self.bodies.members(b));
                let more = self.holds.joined(id).chain(pinned.get(&id).into_iter().flatten().copied()).chain(with);
                for other in more.collect::<Vec<_>>() {
                    if !seen.has(other) && self.things.get(other).is_some() { seen.insert(other); lot.push(other); }
                }
                next += 1;
            }
            lot.sort_unstable();
            out[self.tile_at(th.pos)].push(lot);
        }
        out
    }

    /// These things as they are. What they are joined to has to be among them.
    fn lot(&self, ids: &[ThingId], look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> Lot<&Thing> {
        let mut has = Slots::default();
        for &id in ids { has.insert(id); }
        let things: Vec<&Thing> = ids.iter().filter_map(|&id| self.things.get(id)).collect();
        let holds = things.iter().flat_map(|th| self.holds.of(th.id).iter().map(|&k| self.holds.list[k]).filter(|h| !h.broken && h.a == th.id && h.b.is_none_or(|b| has.has(b)))).collect();
        let pose = |th: &Thing| th.body.filter(|_| th.free).and_then(|b| self.bodies.pose(b));
        let lying = self.bodies.lying();
        Lot {
            step: self.steps,
            tick: self.ticks,
            shift: [0.; 3],
            spins: things.iter().map(|th| th.body.filter(|_| th.free).map_or([0.; 3], |b| self.bodies.spin(b))).collect(),
            still: things.iter().map(|th| pose(th).is_some_and(|p| p.3)).collect(),
            lies: things.iter().map(|th| th.body.filter(|_| th.spent).and_then(|b| lying.get(&b.key()).copied())).collect(),
            holds,
            reserves: things.iter().map(|th| self.holds.reserve.get(th.id as usize).copied().unwrap_or_default()).collect(),
            steadied: things.iter().map(|th| self.holds.steadied.get(th.id as usize).copied().unwrap_or_default()).collect(),
            links: self.joints.among(&|id| has.has(id)).collect(),
            notches: self.notches.iter().filter(|q| has.has(q.id)).copied().collect(),
            folk: self.folk_among(&|id| has.has(id)),
            stems: self.stems_among(&|id| has.has(id)),
            looks: things.iter().map(|th| look(th.id)).collect(),
            things,
        }
    }

    /// The same as bytes, as if they were so far from where they are.
    pub(crate) fn written(&self, ids: &[ThingId], shift: [f32; 3], look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> Vec<u8> {
        let mut lot = self.lot(ids, look);
        lot.shift = shift;
        pack(&lot)
    }

    /// These things, apart where they do not hang together, in lots that are not too large to come back in one step.
    pub(crate) fn in_lots(&self, all: &[Vec<ThingId>], look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> Vec<Vec<u8>> {
        let mut lots: Vec<Vec<ThingId>> = Vec::new();
        for ids in all {
            match lots.last_mut().filter(|l| l.len() + ids.len() <= LOT) { Some(l) => l.extend(ids), None => lots.push(ids.clone()) }
        }
        lots.iter().filter(|l| !l.is_empty()).map(|ids| {
            let mut lot = self.lot(ids, look);
            for (still, th) in lot.still.iter_mut().zip(&lot.things) {
                *still |= th.vel.iter().map(|v| v * v).sum::<f32>() < CALM * CALM && th.body.is_some_and(|b| self.bodies.borne(b));
            }
            pack(&lot)
        }).collect()
    }

    /// What was written there is in the world, so far from where it was written down as being: each thing, in the order they had.
    pub(crate) fn set_down(&mut self, bytes: &[u8], at: [f32; 3], held: Option<(&mut Vec<Held>, &mut HashMap<ThingId, ThingId>)>) -> Vec<ThingId> {
        let Ok(mut lot) = unpack::<Lot<Thing>>(bytes) else { return Vec::new() };
        let off: [f32; 3] = std::array::from_fn(|k| lot.shift[k] + at[k]);
        for th in &mut lot.things {
            for (x, d) in th.pos.iter_mut().zip(off) { *x += d; }
            if let Some(b) = &mut th.bath { b.top += off[1]; }
        }
        for l in lot.lies.iter_mut().flatten() { for (x, d) in l.2.iter_mut().zip(off) { *x += d; } }
        for h in &mut lot.holds { for (x, d) in h.at.iter_mut().zip(off) { *x += d; } }
        let (was, first) = (lot.things.iter().map(|th| th.id).collect::<Vec<_>>(), self.stow.back.len());
        let (held, came) = held.unzip();
        let to = self.put_back(lot, held);
        if let Some(came) = came { came.extend(&to); }
        for b in &mut self.stow.back[first..] { b.2 = off; }
        was.iter().filter_map(|id| to.get(id).copied()).collect()
    }

    /// These things are not in the world any more, and nothing comes of that.
    pub(crate) fn lift(&mut self, ids: &[ThingId]) {
        let snapped = self.holds.snapped;
        let mut has = Slots::default();
        for &id in ids { has.insert(id); }
        self.folk_lifted(&|id| has.has(id));
        self.stems_lifted(&|id| has.has(id));
        for &id in ids {
            let Some(th) = self.things.get_mut(id) else { continue };
            (th.turf, th.place.charge) = (None, 0.);
            if let Some(b) = th.body.take() { self.bodies.remove(b); }
        }
        for &id in ids { self.end(id); }
        self.holds.snapped = snapped;
    }

    /// They are back, each under a number of its own: which, by what it was.
    fn put_back(&mut self, lot: Lot<Thing>, held: Option<&mut Vec<Held>>) -> HashMap<ThingId, ThingId> {
        let (then, now) = ([lot.step, lot.tick], [self.steps, self.ticks]);
        let later = |at: u64, k: usize| if at == 0 || at == u64::MAX { at } else { (at + now[k]).saturating_sub(then[k]) };
        let mut to: HashMap<ThingId, ThingId> = HashMap::with_capacity(lot.things.len());
        let mut ids = Vec::with_capacity(lot.things.len());
        for ((mut th, look), &still) in lot.things.into_iter().zip(lot.looks).zip(&lot.still) {
            let was = th.id;
            if let Some(c) = &mut th.cells { c.embody(); }
            for c in &mut th.clefts { c.until = later(c.until, 0); }
            th.turn.later(then[1], now[1]);
            th.moved = true;
            // What is quite still is asked whether it stands: this was, and did.
            if still { th.vel = [0., -HAIR, 0.]; }
            let (carries, pole) = (th.vessel > 0., th.magnet != 0. || th.turns != 0.);
            let id = self.things.put(th);
            to.insert(was, id);
            ids.push(id);
            self.embody(id);
            if carries && !self.vessels.contains(&id) { self.vessels.push(id); }
            if pole { self.track_pole(id); }
            self.stow.back.push((id, look, [0.; 3]));
        }
        for h in lot.holds {
            let (Some(&a), b) = (to.get(&h.a), h.b.and_then(|b| to.get(&b).copied())) else { continue };
            self.holds.link(Hold { a, b, until: later(h.until, 0), met: later(h.met, 1), ..h });
        }
        self.holds.steadied.resize(self.things.span().max(self.holds.steadied.len()), false);
        for (k, &id) in ids.iter().enumerate() {
            self.holds.inherit(id, lot.reserves[k]);
            self.holds.steadied[id as usize] = lot.steadied[k];
            if let Some(b) = self.things.get(id).filter(|th| th.free && lot.spins[k] != [0.; 3]).and_then(|th| th.body) { self.bodies.set_spin(b, lot.spins[k]); }
        }
        let free: Vec<ThingId> = ids.iter().copied().filter(|&id| self.things.get(id).is_some_and(|th| th.free)).collect();
        self.regroup(&free);
        let waits = held.is_some();
        if let Some(held) = held {
            for (k, &id) in ids.iter().enumerate() {
                self.holds.again.insert(id);
                let free = self.things.get(id).filter(|th| th.free).and_then(|th| Some((th.body?, th.vel)));
                if let Some((b, _)) = free { self.bodies.hold(b); }
                held.push(Held { id, how: free.filter(|_| !lot.still[k]).map(|(_, vel)| (vel, lot.spins[k])), lies: lot.lies[k] });
            }
        } else {
            for (&id, _) in ids.iter().zip(&lot.still).filter(|s| *s.1) {
                if let Some(b) = self.things.get(id).and_then(|th| th.body) { self.bodies.lay(b); }
            }
            for (&id, lies) in ids.iter().zip(&lot.lies) { if let Some(lies) = *lies { self.lies_again(id, lies, &to); } }
        }
        let mut ties = HashMap::new();
        for l in lot.links {
            ties.extend(self.joints.put(l, |id| to.get(&id).copied()));
            let Some(area) = l.rope() else { continue };
            for id in l.ends() {
                let Some(th) = to.get(&id).and_then(|&id| self.things.get(id)) else { continue };
                let length = matches!(th.shape, Shape::Rod { r, .. } if (std::f32::consts::PI * r * r - area).abs() < 1e-3 * area);
                if let Some(b) = th.body.filter(|_| length) { self.bodies.chained(b); self.bodies.thin(b); }
            }
        }
        self.stems_back(lot.stems, &|id| to.get(&id).copied(), &|k| ties.get(&k).copied());
        for mut q in lot.notches {
            let Some(&id) = to.get(&q.id) else { continue };
            q.id = id;
            self.notches.push(q);
        }
        if !waits { self.as_it_stood(ids); }
        for s in lot.folk { self.folk_back(s, &|id| to.get(&id).copied()); }
        self.shaded = false;
        to
    }

    /// A crumbled piece lies on what it lay on. `to`: what is which now, by what it was.
    pub(crate) fn lies_again(&mut self, id: ThingId, lies: Lying, to: &HashMap<ThingId, ThingId>) {
        let body = |id: ThingId| self.things.get(id).and_then(|th| th.body);
        let on = lies.0.and_then(|id| to.get(&id)).and_then(|&id| body(id));
        if let Some(b) = body(id) { self.bodies.lies_as(b, on, lies); }
    }

    /// These are taken as they stand for a moment.
    pub(crate) fn as_it_stood(&mut self, ids: Vec<ThingId>) {
        for &id in &ids { self.holds.again.insert(id); }
        self.stow.until.push_back((self.steps + SETTLES, ids));
    }

    /// Before each step.
    pub(crate) fn run_stow(&mut self) {
        while self.stow.until.front().is_some_and(|u| self.steps > u.0) {
            for id in self.stow.until.pop_front().unwrap().1 { self.holds.again.remove(id); }
        }
    }

    /// The things that are back since this was last asked, and what the outside said of each when it was put away.
    pub fn returned(&mut self) -> Vec<Back> {
        std::mem::take(&mut self.stow.back)
    }
}

// ── all of it ──

impl World {
    /// Something is under way that cannot be written down: a blast that runs out, a cut that has yet to let go. It is over
    /// in a moment.
    pub fn unsettled(&self) -> bool {
        !(self.waves.is_empty() && self.blows.is_empty() && self.pits.is_empty() && self.breaking.is_empty() && self.strokes.is_empty()
            && self.rifts.is_empty() && self.jolts.is_empty() && self.isle.is_none()) || self.building.busy()
    }

    /// All there is. `look`: what the outside wants to know again of a thing when it is back.
    pub fn save(&mut self, look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> Vec<u8> {
        self.begin();
        let tiles = if self.is_vast() { self.left(look) } else {
            self.by_tile().iter().enumerate().map(|(at, ids)| (at as u32, pack(&Tile { ground: self.ground_of(at), things: self.lot(ids, look) }))).collect()
        };
        let g = &self.ground;
        let rest = Rest {
            step: self.steps,
            sky: self.sky.clone(),
            wind: (self.air.wind, self.air.gust),
            fields: self.fields.lasting(self.steps),
            spray: self.spray.clone(),
            gas: self.gas.kept(),
            seams: g.land.seams.clone(),
            springs: g.springs.clone(),
            floor: g.floor(),
            hand: self.hand.iter().map(|(&s, h)| (s, *h)).collect(),
            isle: self.isle.clone(),
            sums: [
                self.rained.into(), self.given.into(), self.charge_given, self.struck, self.induced, self.induction_work, self.grounded, self.joule_heat,
                g.sprung.into(), g.ran_off.into(), g.below, g.mild.into(),
            ],
            counts: [self.rng, self.cuts, self.turfs, self.riven],
            at: self.vast.at,
        };
        let saved = Saved { version: VERSION, stuffs: self.table.all().iter().map(|s| s.name.clone()).collect(), size: [g.w, g.h], rest, tiles };
        pack(&(saved, More { clouds: self.clouds.clone(), plumes: self.air.plumes.clone() }))
    }

    /// Of a land that is not all there: the pieces that are, and those somebody has been at.
    fn left(&self, look: &mut dyn FnMut(ThingId) -> Vec<u8>) -> Vec<(u32, Vec<u8>)> {
        let mut parts = self.in_parts();
        self.vast.tracts.iter().filter_map(|(&tile, t)| {
            // What is about looks the same again; of what is far only what somebody did to it is worth a word.
            let kept = if t.laid { Some(self.ground_of(tile)).filter(|g| t.near || g.iter().any(|k| matches!(k, Kept::Columns(_)))) } else { None };
            let crate::vast::Part { other, mut gone, .. } = std::mem::take(&mut parts[tile]);
            gone.extend(&t.gone);
            let mut lots = t.lots.clone();
            lots.extend(self.in_lots(&other, look));
            let at = tile as u32;
            if let (None, Some(ground)) = (&kept, &t.kept) { return Some((at, pack(&(Some(ground), gone, lots)))); }
            (kept.is_some() || !gone.is_empty() || !lots.is_empty()).then(|| (at, pack(&Left { ground: kept, gone, lots })))
        }).collect()
    }

    /// As it was when that was saved. If it cannot be, nothing happens, and why is said.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.begin();
        // What came to be written down later is not always there, or as it is now: then there is none of it.
        let mut left = bytes;
        let saved: Saved = unpack_from(&mut left)?;
        let more: More = unpack_from(&mut left).unwrap_or_default();
        if saved.version != VERSION { return Err("of another version".into()); }
        // Rows that came to the end of the table since then change nothing: each of the others has the number it had.
        let rows = self.table.all();
        if saved.stuffs.len() > rows.len() || saved.stuffs.iter().zip(rows).any(|(was, s)| *was != s.name) { return Err("its stuffs are others".into()); }
        if saved.size != [self.ground.w, self.ground.h] { return Err("of another place".into()); }
        let (mut tiles, mut left) = (Vec::new(), Vec::new());
        for (at, bytes) in &saved.tiles {
            if self.is_vast() { left.push((*at as usize, unpack::<Left>(bytes)?)); } else { tiles.push((*at as usize, unpack::<Tile<Thing>>(bytes)?)); }
        }
        self.lift(&self.things.ids());
        self.waves.clear();
        self.blows.clear();
        self.pits.clear();
        self.breaking.clear();
        self.strokes.clear();
        self.rifts.clear();
        self.notches.clear();
        self.jolts.clear();
        self.sways.clear();
        self.rides.clear();
        self.passing.clear();
        self.impacts.clear();
        self.touches.clear();
        self.backs.clear();
        self.lain.clear();
        self.palm = Default::default();
        self.pulled = None;
        let Rest { step, sky, wind, fields, spray, gas, mut seams, springs, floor, hand, isle, sums, counts, at } = saved.rest;
        let g = &mut self.ground;
        for s in &mut seams.list { s.born = (s.born + self.steps).saturating_sub(step); }
        seams.turn = g.land.seams.turn.wrapping_add(1);
        g.springs = springs;
        g.set_floor(floor);
        (g.sprung, g.ran_off, g.below) = (sums[8] as f32, sums[9] as f32, sums[10]);
        if self.is_vast() { self.clear_land(); }
        for (at, l) in left {
            let t = self.vast.tracts.entry(at).or_default();
            (t.kept, t.gone, t.lots) = (l.ground, l.gone.into_iter().collect(), l.lots);
        }
        let (mut other, mut things) = (Vec::new(), Vec::new());
        for (at, tile) in tiles {
            self.set_ground(at, tile.ground, &mut other);
            things.push(tile.things);
        }
        self.ground.mild = sums[11] as f32;
        self.ground.land.seams = seams;
        self.land_changed(other);
        let mut to = HashMap::new();
        for lot in things { to.extend(self.put_back(lot, None)); }
        self.hand = hand.into_iter().collect();
        self.isle = isle.map(|isle| isle.again(|id| to.get(&id).copied()));
        self.ground.land.lift = None;
        (self.sky, self.air.wind, self.air.gust) = (sky, wind.0, wind.1);
        (self.clouds, self.air.plumes) = (more.clouds, more.plumes);
        self.fields.put_back(fields, self.steps);
        self.spray = spray;
        self.gas.put_back(gas);
        (self.rained, self.given) = (sums[0] as f32, sums[1] as f32);
        (self.charge_given, self.struck, self.induced, self.induction_work, self.grounded, self.joule_heat) = (sums[2], sums[3], sums[4], sums[5], sums[6], sums[7]);
        self.rng = counts[0].max(1);
        (self.cuts, self.turfs, self.riven) = (counts[1], self.turfs.max(counts[2]) + 1, self.riven.max(counts[3]));
        self.roam(at, &mut |_| Vec::new());
        self.shade();
        self.notice(true);
        Ok(())
    }
}
