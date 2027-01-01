//! A world, and the book kept of it: what each step cost, what was born, broke and was lost, and what has to hold.
use std::collections::{BTreeMap, HashMap, HashSet};
use std::time::Instant;
use world::bodies::STEP;
use world::sky::Pin;
use world::things::{Shape, Spec, ThingId};
use world::World;

/// Milliseconds a step may take.
const ROOM: f32 = 8.;
pub const G: f32 = 9.81;

pub type V3 = [f32; 3];

pub fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub fn by(a: V3, k: f32) -> V3 { a.map(|x| x * k) }
pub fn long(a: V3) -> f32 { (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt() }
pub fn at_most(a: V3, most: f32) -> V3 { let l = long(a); if l > most { by(a, most / l) } else { a } }

// ── the words after the name ──

pub struct Words(pub HashMap<String, String>);

impl Words {
    pub fn num(&self, k: &str, or: f32) -> f32 { self.0.get(k).map_or(or, |v| v.parse().unwrap_or_else(|_| panic!("{k}={v} is no number"))) }
    pub fn many(&self, k: &str, or: usize) -> usize { self.num(k, or as f32) as usize }
    pub fn word<'a>(&'a self, k: &str, or: &'a str) -> &'a str { self.0.get(k).map_or(or, |v| v.as_str()) }
}

// ── a world and the book kept of it ──

pub struct Yard {
    pub w: World,
    /// Milliseconds of each step, and of what was asked of the world before it.
    pub steps: Vec<f32>,
    pub asked: Vec<f32>,
    /// What happened, by its name: how often, and how big all together.
    pub told: BTreeMap<&'static str, (usize, f32)>,
    pub hits: usize,
    pub born: usize,
    pub gone: usize,
    /// The most there ever were of: things, loose, awake, crumbs.
    pub peak: [usize; 4],
    pub began: world::Spent,
    pub failed: usize,
}

impl Yard {
    /// Flat ground, `side` metres each way in cells of half a metre, without wind or rain.
    pub fn new(side: f32, seed: u32) -> Yard {
        let n = (side / 0.5) as usize;
        let mut w = World::new(n, n, 0.5, seed);
        for key in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] { w.sky.pin(key, Some(0.)); }
        let began = w.spent;
        Yard { w, steps: Vec::new(), asked: Vec::new(), told: BTreeMap::new(), hits: 0, born: 0, gone: 0, peak: [0; 4], began, failed: 0 }
    }

    pub fn put(&mut self, stuff: &str, shape: Shape, pos: V3, held: bool) -> ThingId {
        let stuff = self.w.table.id(stuff);
        self.w.add(Spec { stuff, shape, cast: Default::default(), pos, rot: [0., 0., 0., 1.], held, vessel: 0., water: 0., assembly: 0 })
    }

    pub fn block(&mut self, stuff: &str, size: V3, pos: V3, held: bool) -> ThingId { self.put(stuff, Shape::Box { half: by(size, 0.5) }, pos, held) }

    /// Four walls of brick, storey on storey with a floor of beams on each, its middle there. What is added are its parts.
    pub fn house(&mut self, mid: [f32; 2], side: f32, storeys: usize) -> Vec<ThingId> { self.house_at([mid[0], 0., mid[1]], side, storeys) }

    /// The same, on ground that high.
    pub fn house_at(&mut self, [x, foot, z]: V3, side: f32, storeys: usize) -> Vec<ThingId> {
        let mid = [x, z];
        const THICK: f32 = 0.3;
        const COURSE: f32 = 0.5;
        const ROWS: usize = 6;
        const SLAB: f32 = 0.2;
        let mut out = Vec::new();
        for storey in 0..storeys {
            let low = foot + storey as f32 * (ROWS as f32 * COURSE + SLAB);
            for row in 0..ROWS {
                let y = low + (row as f32 + 0.5) * COURSE;
                for (along_x, sign) in [(true, 1.), (true, -1.), (false, 1.), (false, -1.)] {
                    // Every other course the other two walls go to the corner, and the joints lie half a brick aside.
                    let long = if along_x == (row % 2 == 0) { side } else { side - 2. * THICK };
                    let n = (long / 1.0).round().max(1.) as usize + row % 2;
                    let each = long / n as f32;
                    for k in 0..n {
                        let s = -0.5 * long + (k as f32 + 0.5) * each;
                        let off = sign * 0.5 * (side - THICK);
                        let (size, at) = if along_x { ([each, COURSE, THICK], [mid[0] + s, y, mid[1] + off]) } else { ([THICK, COURSE, each], [mid[0] + off, y, mid[1] + s]) };
                        out.push(self.block("brick", size, at, true));
                    }
                }
            }
            let n = (side / 0.5) as usize;
            for k in 0..n {
                let z = mid[1] - 0.5 * side + (k as f32 + 0.5) * side / n as f32;
                out.push(self.block("wood", [side, SLAB, side / n as f32], [mid[0], low + ROWS as f32 * COURSE + 0.5 * SLAB, z], true));
            }
        }
        out
    }

    /// Ask something of the world between two steps: its time is counted with the next one.
    pub fn ask<T>(&mut self, f: impl FnOnce(&mut World) -> T) -> T {
        let at = Instant::now();
        let out = f(&mut self.w);
        if self.asked.len() <= self.steps.len() { self.asked.resize(self.steps.len() + 1, 0.); }
        self.asked[self.steps.len()] += at.elapsed().as_secs_f32() * 1000.;
        out
    }

    pub fn step(&mut self) {
        let at = Instant::now();
        self.w.step(STEP);
        self.steps.push(at.elapsed().as_secs_f32() * 1000.);
        for e in self.w.drain_events() {
            let (n, size) = self.told.entry(e.what.name()).or_default();
            *n += 1;
            *size += e.size;
        }
        self.hits += self.w.drain_impacts().len();
        let (gone, born) = (std::mem::take(&mut self.w.things.gone), std::mem::take(&mut self.w.things.born));
        self.gone += gone.len();
        self.born += born.len();
        self.w.things.recycle(&gone);
        let c = self.now();
        for k in 0..4 { self.peak[k] = self.peak[k].max(c[k]); }
    }

    /// How many things there are, how many of them have come free, how many bodies are awake, and how many crumbs fly.
    pub fn now(&self) -> [usize; 4] {
        let c = self.w.census();
        [c[0], self.w.things.iter().filter(|th| th.free).count(), c[2], c[3]]
    }

    /// What is left of something built of these parts, their pieces counted with them: megajoules it still has for lying
    /// above the ground, metres up to its top, parts that stand, and bodies that what came free of it makes.
    pub fn left(&self, parts: &[ThingId]) -> ([f32; 2], [usize; 2]) {
        let of: HashSet<ThingId> = parts.iter().copied().collect();
        let (mut mj, mut top, mut stand, mut bodies) = (0f64, 0f32, 0, 0f32);
        for th in self.w.things.iter().filter(|th| of.contains(&th.whole.id)) {
            mj += 1e-6 * f64::from(th.mass()) * f64::from(G) * f64::from(th.pos[1]);
            top = top.max(th.pos[1]);
            // Each is so large a share of the body it moves with: together the shares say how many bodies there are.
            if th.free { bodies += th.mass() / self.w.weight_with(th.id).max(th.mass()); } else { stand += 1; }
        }
        ([mj as f32, top], [stand, bodies.round() as usize])
    }

    pub fn run(&mut self, seconds: f32) { for _ in 0..(seconds / STEP).round() as usize { self.step(); } }

    /// Until nothing is awake, for so many seconds at most. How many it took.
    pub fn settle(&mut self, most: f32) -> f32 {
        let from = self.steps.len();
        while self.w.awake() > 0 && (self.steps.len() - from) as f32 * STEP < most { self.step(); }
        (self.steps.len() - from) as f32 * STEP
    }

    /// Count the cost from here on only.
    pub fn anew(&mut self) {
        (self.steps, self.asked, self.began) = (Vec::new(), Vec::new(), self.w.spent);
        (self.born, self.gone, self.hits, self.told) = (0, 0, 0, BTreeMap::new());
        self.peak = [0; 4];
    }

    pub fn check(&mut self, what: &str, holds: bool, how: String) {
        println!("{} {what}: {how}", if holds { "holds " } else { "BROKEN" });
        self.failed += usize::from(!holds);
    }

    /// Kilograms of a stuff: in things, of that in loose ones, in crumbs, and all that is in the world: what is missing in
    /// the first and the third is ground now.
    pub fn kilograms(&self, stuff: &str) -> [f64; 4] {
        let s = self.w.table.id(stuff);
        let (mut things, mut loose) = (0., 0.);
        for th in self.w.things.iter().filter(|th| th.place.stuff == s) {
            let kg = f64::from(th.place.mass + th.place.ash);
            things += kg;
            if th.free { loose += kg; }
        }
        let crumbs = self.w.spray.iter().filter(|p| p.stuff == s).map(|p| f64::from(p.kg)).sum();
        [things, loose, crumbs, self.w.earth_mass(s)]
    }

    /// The same in words: how much of it can still be used, and how much of it is beyond use: too small to be held, thrown
    /// or cut again, or crumbled into the ground.
    pub fn lies(&self, stuff: &str) -> String {
        let (s, kg) = (self.w.table.id(stuff), self.kilograms(stuff));
        let of = |f: &dyn Fn(&world::things::Thing) -> bool| self.w.things.iter().filter(|th| th.place.stuff == s && f(th)).fold((0, 0.), |(n, kg), th| (n + 1, kg + 0.001 * th.mass()));
        let (stand, whole, piece, spent) = (of(&|th| !th.free), of(&|th| th.free && !th.spent && !th.piece), of(&|th| th.free && !th.spent && th.piece), of(&|th| th.free && th.spent));
        format!("of {:.1} t of {stuff} {:.1} t stand in {} parts, {:.1} t lie whole in {}, {:.1} t in {} pieces, {:.1} t in {} spent ones, {:.1} t in crumbs, {:.1} t are ground",
            kg[3] / 1000., stand.1, stand.0, whole.1, whole.0, piece.1, piece.0, spent.1, spent.0, kg[2] / 1000., (kg[3] - kg[0] - kg[2]) / 1000.)
    }

    /// Kilojoules of going and turning aside: of all that is loose, by its mass and speed.
    pub fn motion(&self) -> f64 {
        self.w.things.iter().filter(|th| th.free).map(|th| 0.0005 * f64::from(th.mass()) * f64::from(long(th.vel)).powi(2)).sum()
    }

    /// The few things that have the most of it.
    pub fn movers(&self, most: usize) -> String {
        let mut all: Vec<_> = self.w.things.iter().filter(|th| th.free).map(|th| (0.0005 * th.mass() * long(th.vel).powi(2), th)).collect();
        all.sort_by(|a, b| b.0.total_cmp(&a.0));
        all.iter().take(most).map(|(kj, th)| format!("{kj:.0} kJ in {:.0} kg of {} at {:.0} m/s at {:.0?}", th.mass(), self.w.table.get(th.place.stuff).name, long(th.vel), th.pos)).collect::<Vec<_>>().join("; ")
    }

    /// One number for where everything is and how it goes.
    pub fn state(&self) -> u64 {
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        let mut word = |x: u32| h = (h ^ u64::from(x)).wrapping_mul(0x100_0000_01b3);
        for th in self.w.things.iter() {
            word(th.id);
            for v in th.pos.iter().chain(&th.rot).chain(&th.vel).chain([&th.place.temp, &th.place.mass, &th.place.water]) { word(v.to_bits()); }
        }
        for p in &self.w.spray { for v in p.at { word(v.to_bits()); } }
        self.w.ground.height.iter().for_each(|v| word(v.to_bits()));
        h
    }

    pub fn report(&mut self) {
        let spread = |ms: &[f32]| {
            let mut all = ms.to_vec();
            all.sort_by(f32::total_cmp);
            let at = |p: f32| all.get(((all.len() as f32 * p) as usize).min(all.len().saturating_sub(1))).copied().unwrap_or(0.);
            format!("p50 {:.2}  p95 {:.2}  p99 {:.2}  max {:.2}", at(0.5), at(0.95), at(0.99), all.last().copied().unwrap_or(0.))
        };
        let n = self.steps.len().max(1);
        self.asked.resize(self.steps.len(), 0.);
        let whole: Vec<f32> = self.steps.iter().zip(&self.asked).map(|(a, b)| a + b).collect();
        let over = whole.iter().filter(|&&t| t > ROOM).count();
        let run = whole.iter().fold((0usize, 0usize), |(most, now), &t| if t > ROOM { (most.max(now + 1), now + 1) } else { (most, 0) }).0;
        println!("cost   step  ms: {}", spread(&self.steps));
        println!("cost   asked ms: {}", spread(&self.asked));
        println!("cost   of {n} steps {over} took over {ROOM} ms, {run} of them in a row at the most; worst at step {}", whole.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).map_or(0, |m| m.0));
        let (a, b) = (self.began, self.w.spent);
        let each = |x: f64, y: f64| (y - x) * 1000. / n as f64;
        println!("cost   ms a step: moving {:.2}  breaking {:.2}  weighing {:.2}  things {:.2}  ground {:.2}  air {:.2}  terrain {:.2}  spray {:.2}", each(a.moving, b.moving), each(a.breaking, b.breaking), each(a.weighing, b.weighing), each(a.things, b.things), each(a.ground, b.ground), each(a.air, b.air), each(a.terrain, b.terrain), each(a.spray, b.spray));
        let c = self.now();
        println!("now    things {}  loose {}  awake {}  crumbs {};  at the most {:?};  born {}  gone {}  fast hits {}", c[0], c[1], c[2], c[3], self.peak, self.born, self.gone, self.hits);
        if !self.told.is_empty() { println!("told   {}", self.told.iter().map(|(k, (n, s))| format!("{k} {n} ({s:.1})")).collect::<Vec<_>>().join("  ")); }
        println!("state  {:016x}", self.state());
        if self.failed > 0 { println!("{} of the checks did not hold", self.failed); }
    }
}
