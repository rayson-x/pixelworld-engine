//! How often the rules look at a square of the ground and the air over it: as often as something changes there. Where it
//! burns, smokes, or somebody has just done something, every tick. Where next to nothing changes only now and then, and
//! what went on in between is worked out in one go. So ground that lies quiet costs next to nothing, however much there
//! is of it.
use crate::place::{differs, Place};
use crate::sky::Sky;
use crate::squares::Squares;
use crate::stuff::Table;

/// Sum the weather while a square sleeps, including the heat brought by the rain.
/// The history has a fixed bound, independent of the area of the world.
#[derive(Clone, Copy, Default)]
pub(crate) struct Weather {
    pub sun: f32,
    pub rain: f32,
    pub temp: f32,
}

/// Ticks between two looks at a quiet square, a power of two. What the sun, the rain and the wind do in that time cannot be
/// seen.
const REST: u32 = 32;
/// Ticks between two looks at what grows.
pub(crate) const GROWS: u32 = 10;

/// A square that is looked at in this tick, and for how many ticks.
#[derive(Clone, Copy)]
pub(crate) struct Look {
    pub at: usize,
    pub coarse: bool,
    pub ticks: u32,
    /// Weather owed, even if an external change must only act for the current tick.
    pub elapsed: u32,
    /// How much another it is, 1: as much as may go by between two looks.
    pub change: f32,
    /// The squares about it that what is in its air gets to: three rows of three, itself in the middle.
    goes: [bool; 9],
}

impl Look {
    /// The air over a column, so many columns from its near and far sides, is on its way and gets `far` columns in a tick.
    pub fn follow(&mut self, near: [usize; 2], far: [usize; 2], gets: usize) {
        self.change = f32::INFINITY;
        let side = |k: usize| [near[k] < gets, true, far[k] < gets];
        for (z, down) in side(1).into_iter().enumerate() {
            for (x, along) in side(0).into_iter().enumerate() {
                self.goes[z * 3 + x] |= down && along;
            }
        }
    }
}

/// When a thing is looked at again, and what it was after the last look.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Turn {
    /// Ticks between two looks at it. 0: it has only just come to be.
    every: u32,
    /// The tick up to which it has been worked out.
    done: u64,
    was: Place,
}

impl Turn {
    /// So many ticks went by while it was put away, and it is worked out as if they had not.
    pub fn later(&mut self, then: u64, now: u64) {
        self.done = (self.done + now).saturating_sub(then).min(now);
    }

    /// The look at it is over: when the next one is.
    pub fn end(&mut self, t: &Table, now: &Place, ticks: u32) {
        self.every = calms(self.every.max(1), ticks, differs(t, &self.was, now, now.area));
        self.was = *now;
    }
}

/// Ticks to the next look at something that was looked at every so many, and in that time has become so much another. No
/// more than twice as many: it has to have been quiet that long.
fn calms(every: u32, ticks: u32, change: f32) -> u32 {
    let fits = ticks as f32 / change.max(1e-6);
    let mut next = 1;
    while next <= every && 2 * next <= REST && (2 * next) as f32 <= fits {
        next *= 2;
    }
    next
}

/// What there is to see of a square: the ground with what grows and lies there, the water on it, the air over it.
pub(crate) const LAND: usize = 0;
pub(crate) const WATER: usize = 1;
pub(crate) const AIR: usize = 2;

pub(crate) struct Pace {
    squares: Squares,
    /// Ticks between two looks at each square.
    every: Vec<u32>,
    /// It is looked at in the next tick, whatever that says.
    roused: Vec<bool>,
    /// The tick up to which each has been worked out, and up to which what grows there has.
    done: Vec<u64>,
    grown: Vec<u64>,
    /// The step of motion in which something there was last another, for the pictures: `LAND`, `WATER`, `AIR`.
    pub changed: [Vec<u64>; 3],
    /// Untouched ground whose neighbouring columns started alike.
    pub grouped: Vec<bool>,
    pub patches: Vec<u32>,
    weather: [Weather; REST as usize],
    pub due: Vec<Look>,
    /// Where the second pass begins, kept fixed until it finishes.
    pub half: usize,
    /// Up to which step of motion a square that was disturbed is looked at more often, while that settles.
    recent: Vec<u64>,
    /// Ticks between two looks at the most, and at the most in the weather there is now.
    pub rest: u32,
    most: u32,
}

impl Pace {
    pub fn new(squares: Squares) -> Pace {
        let n = squares.all();
        Pace { squares, weather: [Weather::default(); REST as usize], grouped: vec![false; n], patches: vec![0; n], every: vec![1; n], roused: vec![true; n], done: vec![0; n], grown: vec![1; n], changed: std::array::from_fn(|_| vec![0; n]), due: Vec::new(), half: 0, recent: vec![0; n], rest: REST, most: 1 }
    }

    /// Something was done there in this step of motion.
    pub fn rouse(&mut self, at: usize, step: u64) {
        self.grouped[at] = false;
        self.roused[at] = true;
        if step > 3 { self.recent[at] = step + 3 * REST as u64; }
    }

    /// All there is to see there is another in this step of motion.
    pub fn changes(&mut self, at: usize, step: u64) {
        self.changed.iter_mut().for_each(|part| part[at] = step);
    }

    /// A square was set back as it once was: it is looked at from now on.
    pub fn anew(&mut self, at: usize, tick: u64, step: u64) {
        (self.every[at], self.done[at], self.grown[at]) = (1, tick, tick);
        self.changes(at, step);
        self.rouse(at, step);
    }

    /// A new tick: which squares are to be looked at in it. Those that are quiet take turns.
    pub fn begin(&mut self, tick: u64, step: u64, sky: &Sky, near: &[bool]) {
        let now = Weather { sun: sky.sun, rain: sky.wets(), temp: sky.wets() * sky.rain_temp() };
        for n in (1..self.weather.len()).rev() {
            let old = self.weather[n - 1];
            self.weather[n] = Weather { sun: old.sun + now.sun, rain: old.rain + now.rain, temp: old.temp + now.temp };
        }
        self.weather[0] = now;
        self.due.clear();
        // Do not let a shower arrive a full dry-weather interval late.
        self.most = if sky.rain > 0. { self.rest.min(8) } else { self.rest };
        for at in 0..self.every.len() {
            if near.get(at) == Some(&false) { continue; }
            let awake = std::mem::take(&mut self.roused[at]);
            if !awake {
                let every = if self.recent[at] >= step { self.every[at].min(8) } else { self.every[at] };
                if !self.turns(at, tick, every) {
                    continue;
                }
            } else {
                self.every[at] = 1;
            }
            let ticks = (tick + 1 - self.done[at]) as u32;
            self.done[at] = tick + 1;
            self.changes(at, step);
            self.due.push(Look { at, coarse: false, elapsed: ticks, ticks: if awake { 1 } else { ticks }, change: 0., goes: [false; 9] });
        }
        // Divide the work, keeping row order. A full square of shared
        // patches needs four samples. Mixed squares still do the unshared
        // columns individually, with a little work left to distribute samples.
        let work = |l: &Look| match self.patches[l.at] {
            _ if !self.grouped[l.at] => 18,
            crate::ground::UNIFORM => 1,
            mask => 18 - mask.count_ones(),
        };
        let total = self.due.iter().map(work).sum::<u32>();
        let mut seen = 0;
        self.half = self.due.iter().take_while(|l| {
            let amount = work(l);
            seen += amount;
            2 * seen - amount < total
        }).count();
    }

    /// Whether what is looked at every so many ticks on that square has its turn in this one.
    fn turns(&self, at: usize, tick: u64, every: u32) -> bool {
        let [n, _] = self.squares.many();
        let turn = (at % n + at / n * 5) as u64;
        (tick + turn) % u64::from(every.min(self.most)) == 0
    }

    /// For how many ticks a thing on that square is looked at now, and for how many it is owed the weather. None: not now.
    /// What is quiet has its turn with the square it is on; what somebody has changed, or what `stirs`, is looked at at
    /// once, and so is everything on a square where something goes on.
    pub fn thing(&self, turn: &mut Turn, t: &Table, now: &Place, at: usize, tick: u64, stirs: bool) -> Option<[u32; 2]> {
        let was = &turn.was;
        let touched = || (now.temp, now.water, now.mass, now.ash, now.burn) != (was.temp, was.water, was.mass, was.ash, was.burn) && differs(t, was, now, now.area) > 1.;
        let owed = if turn.every == 0 { 1 } else { (tick + 1 - turn.done).min(REST as u64) as u32 };
        let ticks = if stirs || turn.every <= 1 || self.every[at] == 1 || touched() {
            turn.every = 1;
            1
        } else if self.turns(at, tick, turn.every) {
            owed
        } else {
            return None;
        };
        turn.done = tick + 1;
        Some([ticks, owed])
    }

    pub fn weather(&self, elapsed: u32, ticks: u32) -> Weather {
        let sum = self.weather[elapsed as usize - 1];
        Weather { sun: sum.sun / ticks as f32, rain: sum.rain / ticks as f32, temp: sum.temp / sum.rain.max(1e-20) }
    }

    /// A hot object or a flame may have appeared after we picked the squares.
    /// Keep the original spacing there, even if the ground had been asleep.
    pub fn parcels(&mut self) {
        for look in &mut self.due {
            look.coarse = !self.roused[look.at] && look.ticks > 1 && look.change.is_finite();
        }
    }

    /// For how many ticks what grows on a square is to grow now. None: later.
    pub fn grows(&mut self, at: usize) -> Option<u32> {
        let ticks = (self.done[at] - self.grown[at]) as u32;
        (ticks >= GROWS).then(|| {
            self.grown[at] = self.done[at];
            ticks
        })
    }

    /// The looks of this tick are done: when each square is to be looked at again.
    pub fn end(&mut self, step: u64) {
        let [n, m] = self.squares.many();
        for look in &self.due {
            self.changed.iter_mut().for_each(|part| part[look.at] = step);
            self.every[look.at] = calms(self.every[look.at], look.ticks, look.change);
            let (x, z) = (look.at % n, look.at / n);
            for (k, _) in look.goes.iter().enumerate().filter(|(k, &goes)| goes && *k != 4) {
                let (x, z) = ((x + k % 3).wrapping_sub(1), (z + k / 3).wrapping_sub(1));
                if x < n && z < m {
                    self.roused[z * n + x] = true;
                    self.grouped[z * n + x] = false;
                }
            }
        }
    }
}
