//! The air lying on the ground: one cell over every ground cell, holding heat, water vapour and smoke.
//! The wind carries all three along. This is how a fire reaches what it does not touch, how wet things dry,
//! and why both go with the wind.

use crate::fields::Fields;
use crate::ground::Ground;
use crate::pace::Look;
use crate::place::{Left, Place};
use crate::squares::{blank, Sheet, Squares, SQUARE};
use crate::stuff::Table;
use crate::TICK;
use rapier3d::math::Vector as V;
use std::ops::Range;

/// Kilojoules to warm one air cell by one degree. Far more than real air weighs: the cell stands for the
/// whole plume over it.
const AIR_CAP: f32 = 1.0;
/// How fast a place and the air over it trade heat, kJ per second per m² per degree.
const TOUCH: f32 = 0.5;
/// Of the wind so much gets at the heat of what burns.
const HUGS: f32 = 0.3;
/// How fast heat, vapour and smoke spread sideways through still air, m² per second.
const SPREAD: f32 = 0.42;
/// Share of the heat above the day's temperature that rises away each second.
const RISE: f32 = 1.2;
/// Share of the smoke that rises away each second.
const SMOKE_RISE: f32 = 0.35;
/// And so much more of it comes down with a downpour.
pub(crate) const WASHES: f32 = 0.8;
/// Share of the gap between the damp over the ground and the damp of the open sky that mixes away each second.
const MIX: f32 = 0.5;
/// Kilograms of water a square metre of soaked surface gives up per second to dry, still, 20° air.
const DRY: f32 = 0.012;
/// A plume rises at this many m/s in ordinary gravity. Near the ground it picks up
/// the sideways acceleration of a field for about a third of a second before mixing.
const UP: f32 = 3.0;
const DRIFT: f32 = 0.35;
const STILL: [f32; 3] = [0.0, UP, 0.0];
/// Nothing is kept of a column nobody draws at: it is `STILL`. One where nothing rises at all is as good as that.
fn drawn_to(kept: [f32; 3]) -> [f32; 3] {
    if kept == [0.; 3] { STILL } else { kept }
}
/// More smoke than this, air so many degrees warmer than the day's, or so much more damp than that of all it can hold, is
/// on its way somewhere and has to be followed tick by tick.
const SMOKES: f32 = 0.01;
const HOT: f32 = 12.0;
const STEAMS: f32 = 0.5;
/// Columns it may go in a tick at the most, near enough.
const FAR: usize = 2;
/// Side of a parcel of quiet air, in ground cells.
const PARCEL: usize = 4;

pub struct Air {
    pub w: usize,
    pub h: usize,
    pub cell: f32,
    pub temp: Sheet<f32>,
    pub vapor: Sheet<f32>,
    pub smoke: Sheet<f32>,
    /// How hard what lies and grows under each cell is burning right now.
    pub glow: Sheet<f32>,
    /// The wind over the whole ground, metres per second along x and z. The sky sets it.
    pub wind: (f32, f32),
    /// Strength of the gusts, 0..1.
    pub gust: f32,
    /// How hard it rains through it all, 0..1.
    pub(crate) rain: f32,
    /// Kilograms of water that have risen out of this air into the open sky so far (rule 1: it is not lost,
    /// it is up there; negative when the sky has given more than it took).
    pub risen: f32,
    /// The same, exactly: it is a sum of a great many small amounts.
    pub(crate) up: f64,
    /// The temperature of the day.
    day: f32,
    drift: (f32, f32),
    gusts: Gusts,
    spare: Vec<[f32; 3]>,
    /// Local drift beyond the day's wind, and the signed speed of buoyant rise.
    draft: Vec<[f32; 3]>,
    affected: Vec<usize>,
    /// The squares that have such a column.
    drawn: Vec<bool>,
    parcels: Vec<(usize, [f32; 3])>,
    /// What went up out of it that is more than the breath of the land: clouds come of that.
    pub(crate) plumes: crate::clouds::Plumes,
    /// What blows through it in one place for a moment.
    pub(crate) shoves: Vec<Shove>,
}

/// The air about a point goes outward from there, and along `way`, in metres a second where that is strongest: the less the
/// farther off, and the less the longer ago. `left`: the part of its time that is still to come.
pub(crate) struct Shove {
    pub at: V,
    pub reach: f32,
    pub out: f32,
    pub way: V,
    pub left: f32,
}
/// Seconds it takes to be over, and metres a second that are a storm even for what stands there.
const BLOWS: f32 = 0.5;
const STORMS: f32 = 18.;

/// Two long waves over the ground, each slanting a little. Split into what goes by x and what goes by z, a row of numbers
/// along either side is enough to have them everywhere.
#[derive(Default)]
struct Gusts {
    x: Vec<[f32; 4]>,
    z: Vec<[f32; 4]>,
}

impl Gusts {
    fn set(&mut self, w: usize, h: usize, cell: f32, drift: (f32, f32)) {
        let of = |a: f32, b: f32| [crate::math::sin(a), crate::math::cos(a), crate::math::sin(b), crate::math::cos(b)];
        self.x.clear();
        self.x.extend((0..w).map(|x| x as f32 * cell).map(|x| of(x * 0.11 - drift.0 * 0.11, x * 0.04)));
        self.z.clear();
        self.z.extend((0..h).map(|z| z as f32 * cell).map(|z| of(z * 0.05, z * 0.13 - drift.1 * 0.13 + 1.7)));
    }

    /// How much more than the day's wind blows there, 0: as much, 1: twice as much in a full gust.
    #[inline]
    fn at(&self, x: usize, z: usize) -> f32 {
        let (a, b) = (self.x[x], self.z[z]);
        (a[0] * b[1] + a[1] * b[0]) * (b[2] * a[3] - b[3] * a[2])
    }
}

/// Kilograms of vapour one cell of air can carry at this temperature before it mists.
pub fn holds(temp: f32) -> f32 {
    0.012 * crate::math::exp2(temp.clamp(-30.0, 60.0) / 12.0)
}

impl Air {
    pub fn new(w: usize, h: usize, cell: f32, temp: f32, humid: f32) -> Air {
        let n = w * h;
        let wide = n > crate::ground::WIDE;
        let mut gusts = Gusts::default();
        gusts.set(w, h, cell, (0.0, 0.0));
        Air {
            w,
            h,
            cell,
            temp: Sheet::of(if wide { blank(n) } else { vec![temp; n] }),
            vapor: Sheet::of(if wide { blank(n) } else { vec![humid * holds(temp); n] }),
            smoke: Sheet::of(blank(n)),
            glow: Sheet::of(blank(n)),
            wind: (0.0, 0.0),
            gust: 0.0,
            rain: 0.0,
            risen: 0.0,
            up: 0.0,
            day: temp,
            drift: (0.0, 0.0),
            gusts,
            spare: Vec::new(),
            draft: Vec::new(),
            affected: Vec::new(),
            drawn: Vec::new(),
            parcels: Vec::new(),
            plumes: Default::default(),
            shoves: Vec::new(),
        }
    }

    /// The wind over one cell: the day's wind, stronger and weaker in slow patches that drift along with it.
    pub(crate) fn breeze(&self, i: usize) -> (f32, f32) {
        if self.gust <= 0.0 {
            return self.wind;
        }
        let k = 1.0 + self.gust * 0.6 * self.gusts.at(i % self.w, i / self.w);
        (self.wind.0 * k, self.wind.1 * k)
    }

    /// Hot gas rises against the local weight. A horizontal pull carries the whole
    /// air with it. Sample at the flame itself as well as in the layer along the ground.
    pub(crate) fn draft_at(fields: &Fields, at: [f32; 3], wind: (f32, f32)) -> [f32; 3] {
        let [x, y, z] = fields.at(at, [wind.0, 0.0, wind.1], false);
        let weight = 1.0 - y / 9.81;
        let drift = DRIFT.min(12.0 / crate::math::hypot(x, z).max(0.01));
        [x * drift, UP * weight.signum() * weight.abs().sqrt(), z * drift]
    }

    pub(crate) fn fields(&mut self, ground: &Ground, fields: &Fields, _dt: f32) {
        for i in self.affected.drain(..) {
            self.draft[i] = [0.; 3];
            self.temp.mark(i);
        }
        self.drawn.fill(false);
        if !fields.active() {
            return;
        }
        if self.draft.is_empty() { self.draft = blank(self.temp.len()); }
        let squares = ground.squares();
        self.drawn.resize(squares.all(), false);
        for i in fields.cells(ground) {
            let mut at = ground.center(i);
            at[1] += 0.5;
            let v = Self::draft_at(fields, at, self.breeze(i));
            if v != STILL {
                self.draft[i] = if v == [0.; 3] { [0., f32::MIN_POSITIVE, 0.] } else { v };
                self.drawn[squares.of(i)] = true;
                self.affected.push(i);
                self.temp.mark(i);
            }
        }
    }

    /// What blows through it for a moment, on top of what the fields do to it.
    pub(crate) fn shoved(&mut self, ground: &Ground, dt: f32) {
        if self.shoves.is_empty() { return; }
        if self.draft.is_empty() { self.draft = blank(self.temp.len()); }
        let squares = ground.squares();
        self.drawn.resize(squares.all(), false);
        for g in &mut self.shoves {
            for (i, far) in ground.about([g.at.x, g.at.z], g.reach) {
                let off = V::from(ground.center(i)) - g.at;
                let near = (1. - far.max(off.y.abs()) / g.reach).max(0.) * g.left;
                let v = (V::new(off.x, 0., off.z).normalize_or_zero() * g.out + g.way) * near;
                if v.length_squared() < 0.04 { continue; }
                if self.draft[i] == [0.; 3] {
                    self.affected.push(i);
                    self.drawn[squares.of(i)] = true;
                    self.temp.mark(i);
                }
                let [x, y, z] = drawn_to(self.draft[i]);
                let all = V::new(x + v.x, 0., z + v.z).clamp_length_max(STORMS.max(crate::math::hypot(x, z)));
                self.draft[i] = [all.x, y, all.z];
            }
            g.left -= dt / BLOWS;
        }
        self.shoves.retain(|g| g.left > 0.);
    }

    /// Metres per second, including wind along the ground and the lift of hot gas.
    pub fn plume_at(&self, i: usize) -> [f32; 3] {
        let (x, z) = self.breeze(i);
        let [dx, y, dz] = self.draft.get(i).copied().map_or(STILL, drawn_to);
        [x + dx, y, z + dz]
    }

    pub(crate) fn wind_key(&self) -> [f32; 5] {
        [self.wind.0, self.wind.1, self.gust, self.drift.0, self.drift.1]
    }

    /// Whether a field stirs the air over a square.
    pub(crate) fn drawn(&self, square: usize) -> bool {
        self.drawn.get(square).is_some_and(|d| *d)
    }

    /// No gust can exceed the sum of the day's wind and its envelope, except where a field stirs the air.
    pub(crate) fn max_wind2(&self) -> f32 {
        let (x, z) = self.wind;
        (x * x + z * z) * crate::math::square(1. + 0.6 * self.gust)
    }

    pub fn wind_at(&self, i: usize) -> (f32, f32) {
        let [x, _, z] = self.plume_at(i);
        (x, z)
    }

    pub fn speed_at(&self, i: usize) -> f32 {
        let (x, z) = self.wind_at(i);
        (x * x + z * z).sqrt()
    }

    /// How damp the air is over a cell, 0..1 (past 1: mist).
    pub fn damp(&self, i: usize) -> f32 {
        self.vapor[i] / holds(self.temp[i])
    }

    /// Rule 1: what left a place goes into the air over it.
    pub fn take(&mut self, i: usize, left: &Left) {
        if left.heat > 0.0 {
            let hot = (self.temp[i] + left.heat / AIR_CAP).min(left.flame);
            self.temp[i] = self.temp[i].max(hot);
        }
        self.steam(i, left.vapor);
        if left.smoke > 0.0 {
            self.smoke[i] += left.smoke;
        }
    }

    /// So many kilograms of vapour go up there.
    pub(crate) fn steam(&mut self, i: usize, kg: f32) {
        if kg > 0.0 {
            self.vapor[i] += kg;
        }
    }

    /// Rule 2 between a place and the air over it: heat both ways, and water out of the place while the air
    /// can still carry more. `open` is how much of the place the air can reach, 0..1. In more than one tick other air has
    /// come by: what has more surface than the ground under that air would find itself in its own warmth otherwise.
    pub fn meet(&mut self, t: &Table, p: &mut Place, i: usize, open: f32, dt: f32) {
        let wind = self.speed_at(i);
        let more = 1. - (self.cell * self.cell / (p.area * open).max(1e-6)).min(1.);
        let goes = more * (dt - TICK).max(0.) * (4. * SPREAD / (self.cell * self.cell) + wind / self.cell);
        // What was heated from one side is as hot as that there only: over half of its outside it is no warmer than all
        // of it.
        let cooler = 0.5 * (p.temp - p.through(t));
        p.temp -= cooler;
        self.exchange(t, p, i, open, dt, wind, goes);
        p.temp += cooler;
    }

    /// The same in a wind of so many metres a second, of which `goes` times as much more air comes by. Over the ground
    /// that is air as warm and as damp as what was there: it comes from more of the same.
    pub(crate) fn exchange(&mut self, t: &Table, p: &mut Place, i: usize, open: f32, dt: f32, wind: f32, goes: f32) {
        if p.is_empty() || open <= 0.0 {
            return;
        }
        let (cap, air) = (p.cap(t), AIR_CAP * (1. + goes));
        // What burns sits in its own hot gas: the wind gets less of its heat than it fans out of it (`breath`).
        let chills = if p.burn > 0. { HUGS * wind } else { wind };
        let g = TOUCH * p.area * open * (1.0 + 0.25 * chills);
        let f = 1.0 - crate::math::exp(-g * (1.0 / cap + 1.0 / air) * dt);
        let q = (self.temp[i] - p.temp) * f * (cap * air / (cap + air));
        p.temp += q / cap;
        *self.temp.quiet(i) -= q / air;
        if self.temp[i] > self.day + HOT {
            self.temp.mark(i);
        }

        let is_water = p.stuff == t.water;
        let has = if is_water { p.mass } else { p.water };
        if has > 0.0 {
            let wet = if is_water { 1.0 } else { p.wet(t).min(1.0) };
            let thirst = (1.0 - self.damp(i)).max(0.0);
            let warm = crate::math::exp2((p.temp - 20.0) / 15.0).clamp(0.2, 8.0);
            let mut kg = (DRY * p.area * open * wet * thirst * warm * (1.0 + 0.4 * wind) * dt).min(has);
            if goes > 0. {
                let room = holds(self.temp[i]) * thirst * (1. + goes);
                kg = room * (1. - crate::math::exp(-kg / room.max(1e-9)));
            }
            if is_water {
                p.mass -= kg;
            } else {
                p.water -= kg;
            }
            *self.vapor.quiet(i) += kg / (1. + goes);
            if goes > 0. {
                self.goes_up((kg - kg / (1. + goes)) as f64);
            }
        }
    }

    /// So many kilograms of vapour have left this air for the open sky.
    pub(crate) fn goes_up(&mut self, kg: f64) {
        self.up += kg;
        self.risen = self.up as f32;
    }

    /// The day's wind drifts on, and its gusts with it.
    pub(crate) fn blow(&mut self, dt: f32) {
        let _work = crate::trace::work(crate::trace::Air, "blow", 0);
        // A change in wind changes the speed of the patches, never where they are.
        self.drift.0 += self.wind.0 * dt;
        self.drift.1 += self.wind.1 * dt;
        self.gusts.set(self.w, self.h, self.cell, self.drift);
    }

    /// The air itself, over the squares that are looked at: the wind carries it, it spreads, and what is hot or smoky rises
    /// away. `day_temp` and `day_damp` are what the sky brings the air back to.
    pub(crate) fn step(&mut self, squares: Squares, due: &mut [Look], day_temp: f32, day_damp: f32, dt: f32) {
        // Fast fronts, fields and partial rows use the original grid. Quiet
        // parcels sample the same upwind stencil on a wider grid.
        let drawn = std::mem::take(&mut self.drawn);
        let wide = |look: &Look| look.coarse && !drawn.get(look.at).is_some_and(|d| *d)
            && squares.span(look.at).iter().all(|r| r.len() % PARCEL == 0);
        self.spare.clear();
        self.day = day_temp;
        for look in due.iter() {
            let span = squares.span(look.at);
            let seconds = look.ticks as f32 * dt;
            if wide(look) { self.carry::<PARCEL>(span, seconds); }
            else { self.carry::<1>(span, seconds); }
        }
        // Charge the sky for actual vapour leaving the grid. A coarse sample
        // replaces the air over all its columns, including any local evaporation.
        let mut fresh = self.spare.iter();
        let mut left = 0f64;
        for look in due.iter() {
            let (mut before, mut after) = (0.0, 0.0);
            if wide(look) {
                let [xs, zs] = squares.span(look.at);
                for row in squares.rows(look.at) {
                    for i in row { before += self.vapor[i]; }
                }
                for z in zs.step_by(PARCEL) {
                    for x in xs.clone().step_by(PARCEL) {
                        let i = z * self.w + x;
                        let &[temp, vapor, smoke] = fresh.next().unwrap();
                        after += vapor * (PARCEL * PARCEL) as f32;
                        (*self.temp.quiet(i), *self.vapor.quiet(i), *self.smoke.quiet(i)) = (temp, vapor, smoke);
                    }
                }
            } else {
                for (i, &[temp, vapor, smoke]) in squares.rows(look.at).flatten().zip(&mut fresh) {
                    before += self.vapor[i];
                    after += vapor;
                    (*self.temp.quiet(i), *self.vapor.quiet(i), *self.smoke.quiet(i)) = (temp, vapor, smoke);
                }
            }
            left += (before - after) as f64;
        }
        self.goes_up(left);
        let base = day_damp * holds(day_temp);
        if !self.affected.is_empty() {
            self.draw(day_temp, base, dt);
        }
        for look in due {
            if wide(look) { self.rise::<PARCEL>(squares, look, day_temp, base, dt); }
            else { self.rise::<1>(squares, look, day_temp, base, dt); }
        }
        self.drawn = drawn;
    }

    /// What is hot or smoky rises away, for as many ticks as the look is for. It notes where the air goes on to that has to
    /// be followed.
    fn rise<const N: usize>(&mut self, squares: Squares, look: &mut Look, day_temp: f32, base: f32, dt: f32) {
        // The part that is gone after so many ticks, of which each takes its share of what is left.
        let gone = |rate: f32| if look.ticks == 1 { (rate * dt).min(1.) } else { 1.0 - (0..look.ticks).fold(1.0, |left, _| left * (1.0 - (rate * dt).min(1.0))) };
        let (rise, smoke_rise, cool, cloud, mix) = (gone(RISE), gone(SMOKE_RISE + WASHES * self.rain), gone(0.05), gone(0.8), gone(MIX));
        let steams = base + STEAMS * holds(day_temp);
        let [xs, zs] = squares.span(look.at);
        let mut gone_up = 0.;
        for z in zs.clone().step_by(N) {
            for x in xs.clone().step_by(N) {
                let i = z * self.w + x;
                let (mut temp, mut vapor, mut smoke) = (self.temp[i], self.vapor[i], self.smoke[i]);
                let (over, had) = (temp - day_temp, [temp, vapor, smoke]);
                // When the plume cannot rise out of the layer only slow mixing remains.
                let lift = if self.affected.is_empty() { 1.0 } else { (drawn_to(self.draft[i])[1] / UP).clamp(0.1, 4.0) };
                // Hot air rises away fast; cool air just drifts back to the day's temperature.
                temp -= over * if over > 0.0 { (rise * lift).min(1.0) } else { cool };
                smoke -= smoke * (smoke_rise * lift).min(1.0);
                // Vapour over what the air can carry rises as cloud; the rest drifts toward the day's damp.
                let hold = holds(temp);
                let before = vapor;
                if vapor > hold * 1.6 {
                    vapor -= (vapor - hold * 1.6) * cloud;
                }
                vapor += (base - vapor) * mix;
                gone_up += (before - vapor) * (N * N) as f32;
                if over > HOT || had[1] > steams {
                    let at = [x, z].map(|k| (k as f32 + 0.5 * N as f32) * self.cell);
                    let [heat, water, soot] = [had[0] - temp, had[1] - vapor, had[2] - smoke].map(|gone| gone * (N * N) as f32);
                    self.plumes.add(at, heat * AIR_CAP, water, soot);
                }
                for row in 0..N {
                    let j = i + row * self.w;
                    self.temp.row(j, N).fill(temp);
                    self.vapor.row(j, N).fill(vapor);
                    self.smoke.row(j, N).fill(smoke);
                }
                if smoke > SMOKES || temp > day_temp + HOT || vapor > steams {
                    look.follow([x - xs.start, z - zs.start], [xs.end - N - x, zs.end - N - z], FAR);
                }
            }
        }
        self.goes_up(gone_up as f64);
    }

    /// A pull can bring many plumes into one cell. Carry the excess over the day's
    /// air forward once from each source, so converging currents do not lose smoke.
    fn draw(&mut self, temp: f32, damp: f32, dt: f32) {
        for k in 0..self.affected.len() {
            let i = self.affected[k];
            let [x, _, z] = self.draft[i];
            if x == 0.0 && z == 0.0 {
                continue;
            }
            let heat = (self.temp[i] - temp).max(0.0);
            let steam = (self.vapor[i] - damp).max(0.0);
            let smoke = std::mem::take(&mut self.smoke[i]);
            self.temp[i] -= heat;
            self.vapor[i] -= steam;
            if heat + steam + smoke > 0.0 {
                self.parcels.push((i, [heat, steam, smoke]));
            }
        }
        for (i, [heat, steam, smoke]) in std::mem::take(&mut self.parcels) {
            let [vx, _, vz] = self.draft[i];
            let x = (i % self.w) as f32 + vx * dt / self.cell;
            let z = (i / self.w) as f32 + vz * dt / self.cell;
            let (x0, z0) = (x.floor(), z.floor());
            let (tx, tz) = (x - x0, z - z0);
            for (row, rz) in [(z0, 1.0 - tz), (z0 + 1.0, tz)] {
                for (col, rx) in [(x0, 1.0 - tx), (x0 + 1.0, tx)] {
                    let part = rz * rx;
                    if row < 0.0 || row >= self.h as f32 || col < 0.0 || col >= self.w as f32 {
                        self.goes_up((part * steam) as f64);
                        continue;
                    }
                    let j = row as usize * self.w + col as usize;
                    // Where two plumes meet, air hotter than its surroundings can
                    // escape above the layer but cannot get hotter by mixing.
                    self.temp[j] += (heat * part).min((temp + heat - self.temp[j]).max(0.0));
                    self.vapor[j] += steam * part;
                    self.smoke[j] += smoke * part;
                }
            }
        }
    }

    /// One parcel brings its heat, vapour and smoke from the very same point. Puts down what comes to these columns, row
    /// by row.
    fn carry<const N: usize>(&mut self, span: [Range<usize>; 2], dt: f32) {
        let (w, h, cell) = (self.w / N, self.h / N, self.cell * N as f32);
        let [xs, zs] = span.map(|range| range.start / N..range.end / N);
        let width = self.w;
        let index = |x: usize, z: usize| (z * N + N / 2) * width + x * N + N / 2;
        let spread = (SPREAD * dt / (cell * cell)).min(0.24);
        // What comes to them and to the columns just outside, for it to spread among.
        const WIDE: usize = SQUARE + 2;
        let mut out = [[0.0f32; 3]; WIDE * WIDE];
        for z in zs.start.saturating_sub(1)..(zs.end + 1).min(h) {
            for x in xs.start.saturating_sub(1)..(xs.end + 1).min(w) {
                let (wx, wz) = self.breeze(index(x, z));
                let fx = (x as f32 - wx * dt / cell).clamp(0.0, (w - 1) as f32);
                let fz = (z as f32 - wz * dt / cell).clamp(0.0, (h - 1) as f32);
                let (x0, z0) = (fx as usize, fz as usize);
                let (x1, z1) = ((x0 + 1).min(w - 1), (z0 + 1).min(h - 1));
                let (tx, tz) = (fx - x0 as f32, fz - z0 as f32);
                let at = |src: &[f32]| {
                    let a = src[index(x0, z0)] * (1.0 - tx) + src[index(x1, z0)] * tx;
                    let b = src[index(x0, z1)] * (1.0 - tx) + src[index(x1, z1)] * tx;
                    a * (1.0 - tz) + b * tz
                };
                out[(z + 1 - zs.start) * WIDE + x + 1 - xs.start] = [at(&self.temp), at(&self.vapor), at(&self.smoke)];
            }
        }
        for z in zs.clone() {
            for x in xs.clone() {
                let i = (z + 1 - zs.start) * WIDE + x + 1 - xs.start;
                let c = out[i];
                let l = out[if x > 0 { i - 1 } else { i }];
                let r = out[if x + 1 < w { i + 1 } else { i }];
                let u = out[if z > 0 { i - WIDE } else { i }];
                let d = out[if z + 1 < h { i + WIDE } else { i }];
                self.spare.push(std::array::from_fn(|k| c[k] + spread * (l[k] + r[k] + u[k] + d[k] - 4.0 * c[k])));
            }
        }
    }
}
