//! Liquid on the ground runs. Over the edge between a column and the next it keeps the speed it has: the higher level
//! drives it, what it runs over holds it back, and where it goes its speed goes along. So it surges, laps at a bank and
//! comes back, and shoots out where a bank gives way. What lies still costs nothing: it is only looked at now and then.
//!
//! Shallow water on a staggered grid, the speed carried along by the water that has it as in Stelling and Duinmeijer
//! (2003), "A staggered conservative scheme for every Froude number in rapidly varied shallow water flows".
#[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
mod four;

use crate::fields::{Field, Fields};
use crate::ground::{Ground, DROWN, FILM, SHELTER};
use crate::squares::Squares;
use crate::stuff::{Phase, StuffId, Table, NONE};

/// Ticks a square is still worked out after nothing in it moves faster than `CREEP`, metres per second. A long basin
/// that swings stands still for a while each time it turns.
const LINGER: u8 = 60;
const CREEP: f32 = 0.005;
/// Metres. A level that is higher than the next by this, in water deeper than that over its film, wakes a square.
const UNEVEN: f32 = 0.002;
const MOVES: f32 = 0.0005;
/// The sleeping squares are looked over in so many turns, one a tick.
const TURNS: usize = 16;
/// The bed holds a shallow stream back more than a deep one: this much more, over the root of its depth in metres.
const ROUGH: f32 = 0.32;
/// How many times as much standing plants hold it back, and up to what depth, metres.
const STALKS: f32 = 8.;
const TALL: f32 = 0.3;
/// Columns along the slope of a river, up to the edge of the ground, that tell how it goes on beyond.
const REACH: usize = 8;
/// Metres per second: running so fast it lays over what grows in it, and all of it so much faster.
const COMBS: f32 = 0.4;
const LAYS: f32 = 0.8;
/// Share of its speed water loses in a second that hardly moves, slower than `IDLE` metres per second: a pond that was
/// stirred does not go on swinging for minutes.
const CALM: f32 = 0.08;
const IDLE: f32 = 0.1;
/// Share it takes on in a go of the speed of what runs beside it. With less a stream heaps up in ridges along its way.
const EDDY: f32 = 0.02;
/// Columns it may cross in one go: its speed both ways and √2 times that of a wave on it, together. Beyond 1 it heaps up
/// into needles. For more a tick is taken in so many goes, `GOES` at the most; a wave on deep water does not ask for
/// more than `WAVE` of it. What is still beyond is held back: speeds to `SWIFT`, and waves to what is left, `LEFT` at
/// the least.
const COURANT: f32 = 0.8;
const GOES: usize = 4;
const WAVE: f32 = 0.6;
const SWIFT: f32 = 0.7;
const LEFT: f32 = 0.2;

#[derive(Default)]
pub(crate) struct Water {
    /// Metres per second over the edge between a column and the one before it, along x and along z. There is a row of
    /// columns more all round than the ground has: beyond its edge.
    speed: Vec<[f32; 2]>,
    /// Metres of a column that went over there in the last go, and how long that was.
    went: Vec<[f32; 2]>,
    last: f32,
    /// Metres per second, what counts for `COURANT`.
    swiftest: f32,
    /// Ticks each square will go on being worked out. 0: it sleeps.
    awake: Vec<u8>,
    /// The flow can send a little water into a sleeping neighbour. It needs
    /// a picture update even when its weather did not change.
    fringe: Vec<usize>,
    /// The squares where a field reaches into the liquid. Empty: none anywhere.
    pulled: Vec<bool>,
    turn: usize,
    /// The columns at the edge of the ground where liquid stood from the start, how high it stands just beyond the edge
    /// for ever, and what. In their order.
    rim: Vec<(usize, f32, StuffId)>,
    next: Vec<[f32; 2]>,
    wet: Vec<Wet>,
    /// The plants it runs through, and how.
    combed: Vec<(usize, [f32; 2])>,
}

// SAFETY: numbers, and no stuff.
unsafe impl crate::squares::Nought for Wet {}

/// A column while it is worked out.
#[derive(Clone, Copy, Default)]
struct Wet {
    bed: f32,
    deep: f32,
    /// Metres under that which stay where they are (`lumps`).
    rests: f32,
    /// What holds it back: the stuff's own `friction`, more among plants.
    hold: f32,
    out: f32,
    gain: f32,
    /// Metres gained times how much warmer they were.
    warm: f32,
    kind: StuffId,
}

/// The columns of a square, the first and past the last each way, and whether the edges past its last are its own to
/// work out: what lies there sleeps or is no ground.
#[derive(Clone, Copy)]
struct Square {
    at: usize,
    x: [usize; 2],
    z: [usize; 2],
    far: [bool; 2],
    all: [usize; 2],
}

/// The grid with a row more all round.
#[derive(Clone, Copy)]
struct Grid {
    w: usize,
    h: usize,
}

impl Grid {
    fn of(g: &Ground) -> Grid {
        Grid { w: g.w, h: g.h }
    }
    fn wide(self) -> usize {
        self.w + 2
    }
    fn all(self) -> usize {
        (self.w + 2) * (self.h + 3)
    }
    fn of_column(self, i: usize) -> usize {
        (i / self.w + 1) * (self.w + 2) + i % self.w + 1
    }
    fn squares(self) -> Squares {
        Squares { w: self.w, h: self.h }
    }
    fn square(self, at: usize, awake: &[u8]) -> Square {
        let [n, m] = self.squares().many();
        let (i, j) = (at % n, at / n);
        let [x, z] = self.squares().span(at).map(|r| [r.start, r.end]);
        Square { at, x, z, far: [i + 1 == n || awake[at + 1] == 0, j + 1 == m || awake[at + n] == 0], all: [self.w, self.h] }
    }
}

impl Square {
    /// Every edge that is this square's to work out: which axis, the column (with the row more all round) after it, and
    /// whether the ground ends there, with what comes after or with what comes before.
    #[inline(always)]
    fn edges(&self, wide: usize, mut f: impl FnMut(usize, usize, [bool; 2])) {
        let [w, h] = self.all;
        for z in self.z[0]..self.z[1] + self.far[1] as usize {
            let row = (z + 1) * wide + 1;
            let inside = z < self.z[1];
            if inside {
                for x in self.x[0]..self.x[1] + self.far[0] as usize {
                    f(0, row + x, [x == 0, x == w]);
                }
            }
            for x in self.x[0]..self.x[1] {
                f(1, row + x, [z == 0, z == h]);
            }
        }
    }
}

impl Ground {
    /// Something has been done to the water here, or to what it lies on.
    pub(crate) fn stir(&mut self, i: usize) {
        let at = self.squares().of(i);
        if self.far(at) { return; }
        if let Some(a) = self.water.awake.get_mut(at) {
            *a = LINGER;
        }
    }

    /// Which way and how fast the liquid on a column is running, metres per second along x and z.
    pub fn flow(&self, t: &Table, i: usize) -> (f32, f32) {
        if self.water.speed.is_empty() || self.depth(t, i) <= FILM {
            return (0., 0.);
        }
        let (grid, s) = (Grid::of(self), &self.water.speed);
        let c = grid.of_column(i);
        (0.5 * (s[c][0] + s[c + 1][0]), 0.5 * (s[c][1] + s[c + grid.wide()][1]))
    }

    /// What goes through liquid takes it along, and what stands in it holds it back: `push` newton-seconds along x and z
    /// for all these columns together. None gets to run faster that way than what pushes, `by` metres per second.
    pub(crate) fn shove(&mut self, t: &Table, on: &[usize], push: [f32; 2], by: [f32; 2]) {
        if self.water.speed.is_empty() {
            return;
        }
        let wet = |g: &Ground, i: usize| g.depth(t, i) > FILM;
        let mass: f32 = on.iter().filter(|&&i| wet(self, i)).map(|&i| self.pool[i].mass).sum();
        let grid = Grid::of(self);
        for &i in on {
            if !wet(self, i) {
                continue;
            }
            self.stir(i);
            let c = grid.of_column(i);
            for (k, on) in [(0, 1), (1, grid.wide())] {
                for e in [c, c + on] {
                    let v = &mut self.water.speed[e][k];
                    let (more, room) = (0.5 * push[k] / mass, by[k] - *v);
                    if more * room > 0. {
                        *v += more.clamp(-room.abs(), room.abs());
                    }
                }
            }
        }
    }

    /// Nobody is near that square any more: what runs there stands still till somebody is.
    pub(crate) fn halt(&mut self, at: usize) {
        if let Some(a) = self.water.awake.get_mut(at) { *a = 0; }
    }

    /// Columns whose liquid is being worked out.
    pub fn running(&self) -> usize {
        self.awake().map(|at| self.squares().span(at).map(|side| side.len()).iter().product::<usize>()).sum()
    }

    /// The squares they are in.
    pub(crate) fn awake(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.water.awake.len()).filter(|&at| self.water.awake[at] > 0)
    }

    pub(crate) fn fringe(&self) -> &[usize] {
        &self.water.fringe
    }

    /// What liquid stood on as the world begins has drunk its fill, and beyond the edge that goes on.
    pub(crate) fn steep_beds(&mut self, t: &Table, columns: impl Iterator<Item = usize>) {
        for i in columns {
            let deep = self.depth(t, i);
            if deep <= FILM {
                continue;
            }
            if self.pool[i].stuff == t.water {
                for p in [&mut self.soil[i], &mut self.cover[i]] {
                    p.water = p.water.max(p.water_room(t));
                }
            }
            // A river goes on beyond with the slope it has here.
            let inward = match self.beside(i) {
                [None, Some(_), Some(_), Some(_)] => 1,
                [Some(_), None, Some(_), Some(_)] => -1,
                [Some(_), Some(_), None, Some(_)] => self.w as isize,
                [Some(_), Some(_), Some(_), None] => -(self.w as isize),
                [Some(_), Some(_), Some(_), Some(_)] => continue,
                _ => 0,
            };
            let level = |i: usize| self.height[i] + self.depth(t, i);
            let wet = |k: usize| self.pool.get((i as isize + inward * k as isize) as usize).is_some_and(|p| p.stuff == self.pool[i].stuff);
            let far = (1..=REACH).take_while(|&k| inward != 0 && wet(k)).last().unwrap_or(0);
            let falls = if far > 0 { (level(i) - level((i as isize + inward * far as isize) as usize)) / far as f32 } else { 0. };
            self.water.rim.push((i, level(i) + falls, self.pool[i].stuff));
        }
        self.water.rim.sort_by_key(|r| r.0);
        self.water.rim.dedup_by_key(|r| r.0);
    }

    /// Springs feed it. The edge of the ground is open: what runs over it is gone from here, and where a lake or a river
    /// goes on beyond, that feeds it too.
    pub fn run(&mut self, t: &Table, spring_temp: f32, dt: f32) {
        self.run_under(t, spring_temp, dt, &Fields::default());
    }

    pub(crate) fn run_under(&mut self, t: &Table, spring_temp: f32, dt: f32, fields: &Fields) {
        let _work = crate::trace::work(crate::trace::Ground, "run_under", 0);
        self.water.fringe.clear();
        for k in 0..self.springs.len() {
            let (i, rate) = self.springs[k];
            if self.far(self.squares().of(i)) { continue; }
            self.pour(t, i, t.water, rate * dt, spring_temp);
            self.sprung += rate * dt;
        }
        self.wake(t);
        self.pull(t, fields);
        if self.water.awake.iter().any(|&a| a > 0) {
            let mut water = std::mem::take(&mut self.water);
            water.run(self, t, dt, fields);
            self.water = water;
        }
    }

    /// Where a field reaches into liquid that does not sleep.
    fn pull(&mut self, t: &Table, fields: &Fields) {
        self.water.pulled.clear();
        let grid = Grid::of(self);
        let [n, m] = grid.squares().many();
        for f in fields.all().filter(|f| f.pushes()) {
            let square = |d: f32| (d.max(0.) / self.cell) as usize / crate::squares::SQUARE;
            for j in square(f.at[2] - f.radius)..=square(f.at[2] + f.radius).min(m - 1) {
                for i in square(f.at[0] - f.radius)..=square(f.at[0] + f.radius).min(n - 1) {
                    if self.far(j * n + i) { continue; }
                    let s = grid.square(j * n + i, &self.water.awake);
                    let into = |i: usize| {
                        let ([x, bed, z], deep) = (self.center(i), self.depth(t, i));
                        deep > FILM && takes(f, t, self.pool[i].stuff) && f.over([x, z]).is_some_and(|[low, high]| low < bed + deep && high > bed)
                    };
                    if (s.z[0]..s.z[1]).any(|z| (s.x[0]..s.x[1]).any(|x| into(z * self.w + x))) {
                        self.water.awake[s.at] = LINGER;
                        self.water.pulled.resize(n * m, false);
                        self.water.pulled[s.at] = true;
                    }
                }
            }
        }
    }

    /// Look over some of what sleeps: rain, the sun and the soil change the level little by little.
    fn wake(&mut self, t: &Table) {
        let grid = Grid::of(self);
        let [n, m] = grid.squares().many();
        // The first time all of it.
        let turns = if self.water.awake.is_empty() { 1 } else { TURNS };
        self.water.awake.resize(n * m, 0);
        self.water.turn = (self.water.turn + 1) % turns;
        for &(i, top, _) in &self.water.rim {
            let at = grid.squares().of(i);
            if at % turns == self.water.turn && self.water.awake[at] == 0 && !self.far(at) && self.pool[i].ash == 0. && (self.height[i] + self.depth(t, i) - top.max(self.height[i])).abs() > UNEVEN {
                self.water.awake[at] = LINGER;
            }
        }
        for at in (self.water.turn..n * m).step_by(turns) {
            if self.water.awake[at] > 0 || self.far(at) {
                continue;
            }
            let s = grid.square(at, &self.water.awake);
            let uneven = |i: usize, j: usize| {
                let (p, q) = (self.height[i] + self.blocked(i), self.height[j] + self.blocked(j));
                let (a, b) = (p + self.depth(t, i), q + self.depth(t, j));
                (a - b).abs() > UNEVEN && a.max(b) - p.max(q) > FILM + MOVES
            };
            let any = (s.z[0]..s.z[1]).any(|z| {
                (s.x[0]..s.x[1]).any(|x| {
                    let i = z * self.w + x;
                    let wet = |i: usize| self.pool[i].mass > 0.;
                    (x + 1 < self.w && (wet(i) || wet(i + 1)) && uneven(i, i + 1)) || (z + 1 < self.h && (wet(i) || wet(i + self.w)) && uneven(i, i + self.w))
                })
            });
            if any {
                self.water.awake[at] = LINGER;
            }
        }
    }
}

fn takes(f: &Field, t: &Table, kind: StuffId) -> bool {
    !f.magnetic || t.get(kind).magnetic
}

/// What drives liquid over an edge, metres per second squared from the one column to the other, where fields reach.
#[derive(Default)]
struct Pull {
    /// By what stands on it, heavier or lighter than elsewhere.
    press: f32,
    /// Towards where the level is drawn, or away from where it is pushed off.
    lean: f32,
    side: f32,
    /// Inverse seconds, of the speed it has.
    along: f32,
    /// How heavy it is on the whole, and at the most.
    down: f32,
    heavy: f32,
}

impl Pull {
    /// Two columns, where they are and how high they stand over the brink between them, along the axis `k`.
    fn of<'a>(fields: impl Iterator<Item = &'a Field>, k: usize, brink: f32, two: [([f32; 2], f32); 2], per: f32) -> Pull {
        let mut p = Pull { heavy: 9.81, ..Pull::default() };
        // Half the square of the depth times its weight: what a column presses sideways with.
        let mut press = two.map(|(_, deep)| 0.5 * 9.81 * deep * deep);
        let deep = two[0].1 + two[1].1;
        for f in fields {
            p.heavy += f.radial.abs() + (-f.acceleration[1]).max(0.);
            for (n, (at, over)) in two.into_iter().enumerate() {
                // Drawn to a point or pushed off it the level comes to rest where that and its height balance.
                p.lean += [1., -1.][n] * f.uphill([at[0], brink + over, at[1]]) * per;
                let Some([low, high]) = f.over(at) else { continue };
                let (low, high) = ((low - brink).max(0.), (high - brink).min(over));
                if high > low {
                    let part = f.part([at[0], brink + 0.5 * (low + high), at[1]]);
                    press[n] -= f.acceleration[1] * part * 0.5 * (high * high - low * low);
                    p.side += f.acceleration[2 * k] * part * (high - low) / deep;
                    p.along += f.velocity * part * (high - low) / deep;
                }
            }
        }
        for (press, (_, deep)) in press.iter_mut().zip(two) {
            *press = press.max(0.05 * 9.81 * deep * deep);
        }
        p.press = 2. * (press[0] - press[1]) / deep * per;
        p.down = 2. * (press[0] + press[1]) / (two[0].1 * two[0].1 + two[1].1 * two[1].1);
        p
    }
}

impl Water {
    fn run(&mut self, g: &mut Ground, t: &Table, dt: f32, fields: &Fields) {
        let goes = ((self.swiftest * dt / (COURANT * g.cell)).ceil() as usize).clamp(1, GOES);
        for left in (0..goes).rev() {
            self.go::<true>(g, t, dt / goes as f32, WAVE * g.cell / dt, fields, left == 0);
        }
        for (i, run) in self.combed.drain(..) {
            g.lay_over(t, i, run, ((crate::math::hypot(run[0], run[1]) - COMBS) / LAYS).min(1.), 0.3);
        }
    }

    fn go<const GROUPS: bool>(&mut self, g: &mut Ground, t: &Table, dt: f32, wave: f32, fields: &Fields, last: bool) {
        let grid = Grid::of(g);
        let wide = grid.wide();
        if self.speed.is_empty() {
            for v in [&mut self.speed, &mut self.went, &mut self.next] {
                *v = crate::squares::blank(grid.all());
            }
            self.wet = crate::squares::blank(grid.all());
        }
        let on: Vec<Square> = (0..self.awake.len()).filter(|&at| self.awake[at] > 0).map(|at| grid.square(at, &self.awake)).collect();
        self.combed.clear();
        for s in &on {
            self.load(g, t, grid, s);
        }
        let mut fastest = vec![0f32; on.len()];
        self.swiftest = 0.;
        for (s, most) in on.iter().zip(&mut fastest) {
            *most = self.drive::<GROUPS>(g, t, s, wide, dt, wave, fields);
        }
        self.last = dt;
        self.send(&on, wide, dt / g.cell);
        self.move_on(g, t, grid, &on, CREEP * dt / g.cell);
        if !last {
            return;
        }
        for (s, most) in on.iter().zip(fastest) {
            self.awake[s.at] = if most > CREEP { LINGER } else { self.awake[s.at] - 1 };
        }
        for s in &on {
            if self.awake[s.at] == 0 {
                self.still(grid, s);
            }
        }
    }

    /// Read the columns of a square, and those along its sides that sleep.
    fn load(&mut self, g: &Ground, t: &Table, grid: Grid, s: &Square) {
        let area = g.area();
        let mut read = |x: usize, z: usize| {
            // Beyond the edge the ground goes on at the same height, dry, or with what stood there from the start. Under
            // ice nothing comes in: that has taken the room.
            let (cx, cz) = (x.clamp(1, grid.w), z.clamp(1, grid.h));
            let i = (cz - 1) * grid.w + cx - 1;
            let c = z * grid.wide() + x;
            let mut wet = Wet { bed: g.height[i] + g.blocked(i), ..Wet::default() };
            if (cx, cz) != (x, z) {
                if let Ok(k) = self.rim.binary_search_by_key(&i, |r| r.0) {
                    let (_, top, kind) = self.rim[k];
                    if g.pool[i].ash > 0. {
                        wet.bed = wet.bed.max(top);
                    } else {
                        (wet.deep, wet.kind) = ((top - wet.bed).max(0.), kind);
                    }
                }
            }
            let p = &g.pool[i];
            if (cx, cz) == (x, z) && p.mass > 0. {
                let s = t.get(p.stuff);
                if s.phase == Phase::Liquid {
                    wet.deep = p.mass / (s.density * area);
                    wet.kind = p.stuff;
                    if p.stuff != t.water {
                        wet.rests = crate::lumps::stands(t, p.stuff).min(wet.deep);
                        (wet.bed, wet.deep) = (wet.bed + wet.rests, wet.deep - wet.rests);
                    }
                    if wet.deep > FILM {
                        let thick = g.thick(t, i);
                        wet.hold = s.friction * (1. + STALKS * thick * TALL / (TALL + wet.deep));
                        if thick > 0. {
                            let run = [(0, 1), (1, grid.wide())].map(|(k, on)| 0.5 * (self.speed[c][k] + self.speed[c + on][k]));
                            if run[0].abs().max(run[1].abs()) > COMBS {
                                self.combed.push((i, run));
                            }
                        }
                    }
                }
            }
            self.wet[c] = wet;
        };
        for z in s.z[0] + 1..=s.z[1] {
            for x in s.x[0] + 1..=s.x[1] {
                read(x, z);
            }
        }
        // The rows just outside. Those of a square that is awake are read with it, to the same numbers.
        for z in s.z[0] + 1..=s.z[1] {
            read(s.x[0], z);
            read(s.x[1] + 1, z);
        }
        for x in s.x[0] + 1..=s.x[1] {
            read(x, s.z[0]);
            read(x, s.z[1] + 1);
        }
    }

    /// How fast it goes over every edge from here on. Returns the fastest.
    fn drive<const GROUPS: bool>(&mut self, g: &Ground, t: &Table, s: &Square, wide: usize, dt: f32, wave: f32, fields: &Fields) -> f32 {
        let Water { speed, went, next, wet, last, swiftest, .. } = self;
        let (per, one) = (1. / g.cell, g.cell / dt);
        let went_so = if *last > 0. { dt / *last } else { 1. };
        let pulled = self.pulled.get(s.at) == Some(&true);
        // Scalar rule for every platform. Groups of four bypass it only
        // when all four faces can be evaluated without a boundary or field.
        let scalar = |k: usize, c: usize, ends: [bool; 2]| {
            let (on, side) = if k == 0 { (1, wide) } else { (wide, 1) };
            let (a, b) = (&wet[c - on], &wet[c]);
            let was = speed[c][k];
            let (la, lb, brink) = (a.bed + a.deep, b.bed + b.deep, a.bed.max(b.bed));
            // As deep as it stands over the brink on the side it comes from.
            let deep = if was > 0. { la } else if was < 0. { lb } else { la.max(lb) } - brink - FILM;
            if deep <= 0. || (a.kind != b.kind && a.kind != NONE && b.kind != NONE) {
                return (0., 0.);
            }
            // What stands higher over the brink pushes it over; down a slope its weight takes it along.
            let (over, under) = ((la - brink).max(0.), (lb - brink).max(0.));
            let (step, slope) = ((over - under) * per, (la - lb) * per);
            let slope = slope / (1. + slope * slope);
            let mut pull = Pull { press: 9.81 * step, down: 9.81, heavy: 9.81, ..Pull::default() };
            if pulled {
                let place = |c: usize| [((c % wide) as f32 - 0.5) * g.cell, ((c / wide) as f32 - 0.5) * g.cell];
                let kind = if a.kind == NONE { b.kind } else { a.kind };
                pull = Pull::of(fields.all().filter(|f| f.pushes() && takes(f, t, kind)), k, brink, [(place(c - on), over), (place(c), under)], per);
            }
            let j = 1 - k;
            let across = [c, c - on, c + side, c - on + side].into_iter().fold(0f32, |m, e| m.max(speed[e][j].abs()));
            let crest = pull.heavy * over.max(under);
            let left = (COURANT * one - was.abs() - across).max(LEFT * one);
            let falls = if slope.abs() > step.abs() { pull.down * slope } else { pull.press };
            let drive = (0.5 * left * left / crest).min(1.) * (falls + pull.lean) + pull.side;

            // What runs in here from every side brings the speed it had there; from beyond the edge, the speed it has here.
            let from = [
                if ends[0] { 0. } else { 0.5 * (went[c - on][k] + went[c][k]) },
                if ends[1] { 0. } else { -0.5 * (went[c][k] + went[c + on][k]) },
                0.5 * (went[c - on][j] + went[c][j]),
                -0.5 * (went[c - on + side][j] + went[c + side][j]),
            ].map(|m| m.max(0.) * went_so);
            let there = [c - on, c + on, c - side, c + side].map(|e| speed[e][k]);
            let part = 1. / (0.5 * (a.deep + b.deep)).max(from[0] + from[1] + from[2] + from[3]);
            let mut v = was;
            for (m, u) in from.into_iter().zip(there) {
                v += (m * part + if u != 0. { EDDY } else { 0. }) * (u - was);
            }

            v = (v + drive * dt) / (1. + CALM * dt / (1. + was * was / (IDLE * IDLE)));
            if pulled {
                v *= if pull.along > 0. { 1. + pull.along * dt } else { 1. / (1. - pull.along * dt) };
            }
            let root = deep.sqrt();
            let hold = a.hold.max(b.hold) * (1. + ROUGH / root) / deep;
            v = 2. * v / (1. + (1. + 4. * dt * hold * v.abs()).sqrt());
            let swift = (SWIFT * one - across).max(0.5 * SWIFT * one);
            v = v.clamp(-swift, swift);
            (v, v.abs() + across + (2. * crest).sqrt().min(wave))
        };
        let mut most = 0f32;
        let mut group = |k: usize, start: usize, boundary: [bool; 2], n: usize| {
            #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
            if GROUPS && n == 4 && !pulled && !boundary[0] && !boundary[1] {
                let solved = if k == 0 {
                    four::solve::<0>(start, wide, wet, speed, went, per, one, went_so, dt, wave)
                } else {
                    four::solve::<1>(start, wide, wet, speed, went, per, one, went_so, dt, wave)
                };
                if let Some((values, fastest, high)) = solved {
                    for (pair, v) in next[start..start + 4].iter_mut().zip(values) { pair[k] = v; }
                    most = most.max(fastest);
                    *swiftest = swiftest.max(high);
                    return;
                }
            }
            for j in 0..n {
                let ends = if k == 0 {
                    [boundary[0] && j == 0, boundary[1] && j + 1 == n]
                } else { boundary };
                let (v, high) = scalar(k, start + j, ends);
                next[start + j][k] = v;
                most = most.max(v.abs());
                *swiftest = swiftest.max(high);
            }
        };
        #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
        if GROUPS && !pulled {
            s.groups(wide, group);
            return most;
        }
        s.edges(wide, |k, c, ends| group(k, c, ends, 1));
        most
    }

    /// How much of the column it comes from that takes over every edge.
    fn send(&mut self, on: &[Square], wide: usize, per: f32) {
        let Water { speed, went, next, wet, .. } = self;
        for s in on {
            s.edges(wide, |k, c, _| {
                let v = next[c][k];
                let (a, b) = (if k == 0 { c - 1 } else { c - wide }, c);
                let from = if v > 0. { a } else { b };
                let deep = wet[from].bed + wet[from].deep - wet[a].bed.max(wet[b].bed) - FILM;
                if v == 0. || deep <= 0. {
                    (speed[c][k], went[c][k]) = (0., 0.);
                    return;
                }
                let m = v * deep * per;
                (speed[c][k], went[c][k]) = (v, m);
                wet[from].out += m.abs();
            });
        }
    }

    /// Take it there: no more from a column than it has, and what it is as warm as it was. A square that sleeps is woken
    /// by what runs into it, if a column there gains more than `creep` of what it has.
    fn move_on(&mut self, g: &mut Ground, t: &Table, grid: Grid, on: &[Square], creep: f32) {
        let Water { went, wet, awake, fringe, .. } = self;
        let wide = grid.wide();
        let column = |c: usize| (c / wide - 1) * grid.w + c % wide - 1;
        let inside = |c: usize| (1..=grid.w).contains(&(c % wide)) && (1..=grid.h).contains(&(c / wide));
        let (mut off, mut came) = (0., 0.);
        for s in on {
            s.edges(wide, |k, c, _| {
                let mut m = went[c][k];
                if m == 0. {
                    return;
                }
                let before = if k == 0 { c - 1 } else { c - wide };
                let (from, to) = if m > 0. { (before, c) } else { (c, before) };
                let has = wet[from].deep - FILM;
                if wet[from].out > has {
                    m *= has / wet[from].out;
                }
                let kind = wet[from].kind;
                let kg = m.abs() * g.area() * t.get(kind).density;
                if !inside(to) {
                    off += kg;
                } else if wet[to].kind == NONE || wet[to].kind == kind {
                    wet[to].kind = kind;
                    wet[to].gain += m.abs();
                    if inside(from) {
                        wet[to].warm += m.abs() * (g.pool[column(from)].temp - g.pool[column(to)].temp);
                    } else {
                        came += kg;
                    }
                } else {
                    m = 0.;
                }
                went[c][k] = m;
                wet[from].gain -= m.abs();
            });
        }
        g.ran_off += off;
        g.sprung += came;
        // The flow solver still writes every moving column every tick. Small
        // changes within one body of water need not rerun the weather over its
        // whole bank. The active squares already have a picture stamp. A sleeping
        // neighbour, a different material or a changed thermal boundary needs one.
        let mut write = |c: usize, outside: bool| {
            let w = &mut wet[c];
            if w.gain == 0. && w.warm == 0. {
                return false;
            }
            let i = column(c);
            let (gain, warm, deep) = (std::mem::take(&mut w.gain), std::mem::take(&mut w.warm), w.deep + w.rests);
            let s = t.get(w.kind);
            let kg = gain * g.area() * s.density;
            let p = g.pool.quiet(i);
            if p.stuff == w.kind {
                let before = p.temp;
                p.mass += kg;
                p.full = p.full.max(p.mass);
                let ice = if p.ash > 0. { p.ash * t.get(p.ash_of).heat / (s.heat * g.cell * g.cell * s.density) } else { 0. };
                p.temp += warm / (deep + gain.max(0.) + ice).max(1e-6);
                if outside { fringe.push(grid.squares().of(i)); }
                if p.ash > 0. || (p.temp - before).abs() > 2.
                    || ((deep <= SHELTER) != (deep + gain <= SHELTER) || (deep < DROWN) != (deep + gain < DROWN))
                       && (g.cover[i].burn > 0. || (g.soil[i].temp - p.temp).abs() > 10.)
                {
                    g.pool.mark(i);
                }
            } else {
                let temp = p.temp + warm / gain;
                g.pour(t, i, w.kind, kg, temp);
            }
            gain > creep * (deep + gain)
        };
        for s in on {
            for z in s.z[0] + 1..=s.z[1] {
                for x in s.x[0] + 1..=s.x[1] {
                    write(z * wide + x, false);
                }
            }
        }
        // Keep the original set of sleepers until every boundary is paid.
        // Two neighbours can send water through different sides of the same
        // square. Waking it on the first side would skip the second transfer.
        let mut waking = Vec::new();
        for s in on {
            let [n, _] = grid.squares().many();
            let (left, top) = (s.x[0] + 1, (s.z[0] + 1) * wide);
            for (there, at, first, on, many) in [
                (s.x[0] > 0, s.at.wrapping_sub(1), top + left - 1, wide, s.z[1] - s.z[0]),
                (s.x[1] < grid.w, s.at + 1, top + s.x[1] + 1, wide, s.z[1] - s.z[0]),
                (s.z[0] > 0, s.at.wrapping_sub(n), top + left - wide, 1, s.x[1] - s.x[0]),
                (s.z[1] < grid.h, s.at + n, (s.z[1] + 1) * wide + left, 1, s.x[1] - s.x[0]),
            ] {
                if there && awake[at] == 0 && (0..many).fold(false, |any, k| write(first + k * on, true) || any) {
                    waking.push(at);
                }
            }
        }
        for at in waking {
            if !g.far(at) { awake[at] = LINGER; }
        }
    }

    /// A square falls asleep: nothing goes over its edges any more.
    fn still(&mut self, grid: Grid, s: &Square) {
        let Water { speed, went, next, .. } = self;
        s.edges(grid.wide(), |k, c, _| {
            (speed[c][k], went[c][k], next[c][k]) = (0., 0., 0.);
        });
    }
}

impl Ground {
    /// Metres per second over the near edges of a column, along x and along z.
    pub(crate) fn speed(&self, i: usize) -> [f32; 2] {
        self.water.speed.get(Grid::of(self).of_column(i)).copied().unwrap_or_default()
    }

    pub(crate) fn set_speed(&mut self, i: usize, v: [f32; 2]) {
        let at = Grid::of(self).of_column(i);
        if let Some(now) = self.water.speed.get_mut(at) { *now = v; }
    }
}
