//! What lies loose and light goes where the wind goes: ash, snow, torn leaves. It creeps along the ground and flies in low
//! hops, round what stands in its way, and stays where something keeps the wind off it. How much wind it takes is read off
//! how heavy it is and how fine it falls apart; what is wet, pressed firm or lies among what grows holds on. A push, a blast
//! and a field that stirs the air are a wind to it like any other.
use crate::air::Air;
use crate::drift::Lies;
use crate::ground::{Ground, FILM};
use crate::math::{exp, hypot, square};
use crate::place::Place;
use crate::spray::{number, Spray};
use crate::squares::blank;
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::terrain::grain;
use crate::{World, TICK};
use rapier3d::math::Vector as V;

/// Metres a second of wind that take a stuff along: so many times the root of the kilograms in a cubic metre of it, and of
/// the root of what it holds together with. What holds to nothing lies as dust.
const LOFT: f32 = 0.24;
/// Each column is looked at once in so many ticks; where a field stirs the air in every one, and there it is snatched up.
const TURNS: usize = 4;
const SNATCHES: f32 = 3.;
/// The part of it that goes in a second when the wind presses on it twice as hard as it stands, and the kilograms on a
/// square metre that the wind gets at from above.
const RATE: f32 = 0.5;
const SKIN: f32 = 6.;
/// Kilograms on a square metre: no less than this stays behind.
const LAST: f32 = 0.002;
/// And of what burnt where it stood so much is held by the roots and the stubble: there it stays black.
const STUBBLE: f32 = 0.03;
/// Kilograms at once that are no flakes any more but fall as a clump: a shovel of it.
const CLUMP: f32 = 0.6;
/// Kilograms: less than this does not part on its way.
const WHOLE: f32 = 0.03;
/// Parcels that go up in one tick, near enough, and no more in the air for that than so many.
const HOPS: f32 = 48.;
const ALOFT: usize = 2500;
/// How many times as much wind it takes among plants grown full, soaked, and right before it melts; and metres of a blanket
/// that come up over the plants.
const AMONG: f32 = 2.;
const SOAKED: f32 = 4.;
const CLINGS: f32 = 0.8;
const OVER: f32 = 0.12;
/// Behind what stands the wind comes down by so many metres in one; it has all its strength so many metres over the calm.
const COMES_DOWN: f32 = 0.28;
const EDGE: f32 = 0.8;
/// Ticks in which all of that is worked out once.
const ROUND: usize = 20;
/// Metres: what stands higher than this is in the way, and so is a step in the ground.
const IN_THE_WAY: f32 = 0.35;
const STEP_UP: f32 = 0.5;

#[derive(Default)]
pub(crate) struct Wafts {
    /// The least wind that takes anything along.
    least: f32,
    /// Metres over the ground of each column up to which something keeps the wind off, and that stand there.
    calm: Vec<f32>,
    stands: Vec<f32>,
    /// The way the wind blew when that was begun, and how many lines across it are done.
    along: [f32; 2],
    line: usize,
    lines: usize,
    /// The tick in which something was last seen to lie loose, and how much of it went in the last ones.
    seen: u64,
    went: f32,
}

/// How something lies loose on a column: as snow does, as what covers it, mixed in with that, or besides.
#[derive(Clone, Copy)]
enum How {
    Blanket,
    Cover,
    Mixed,
    Aside(StuffId),
}

struct Goes {
    from: usize,
    how: How,
    kg: f32,
    wind: [f32; 2],
}

/// Metres a second of wind that take along what lies loose of a stuff. Infinite: none does.
pub(crate) fn lofts(t: &Table, stuff: StuffId) -> f32 {
    let s = t.get(stuff);
    if stuff == NONE || matches!(s.phase, Phase::Liquid | Phase::Gas) || grain(t, stuff) { return f32::INFINITY; }
    LOFT * (s.density * s.strong.max(0.25).sqrt()).sqrt()
}

/// How many times as much it takes as warm as it is: near to where it melts it sticks.
fn clings(t: &Table, stuff: StuffId, temp: f32) -> f32 {
    let melts = t.get(stuff).lines.iter().find(|l| l.over && t.get(l.into).phase == Phase::Liquid);
    melts.map_or(1., |l| 1. + CLINGS * (1. - (l.at - temp) / 15.).clamp(0., 1.))
}

impl Wafts {
    /// Of the wind over a column, the part that something keeps off so high over the ground.
    fn lee(&self, i: usize, high: f32) -> f32 {
        self.calm.get(i).map_or(0., |c| ((c - high) / EDGE).clamp(0., 1.))
    }

    /// The wind there. What stirs the air of itself gets everywhere.
    fn wind(&self, g: &Ground, air: &Air, i: usize, high: f32) -> [f32; 2] {
        let (day, all) = (air.breeze(i), air.wind_at(i));
        let off = self.lee(i, high).max(if high < 1. { 1. - g.open[i] } else { 0. });
        [all.0 - day.0 * off, all.1 - day.1 * off]
    }

    /// What the wind does to a light crumb that flies, in metres per second squared: it takes it along, and bears it.
    pub(crate) fn bears(&self, t: &Table, g: &Ground, air: &Air, p: &Spray) -> V {
        let line = lofts(t, p.stuff) * (1. + p.wet) * (1. + (p.kg / CLUMP).min(3.));
        let Some(i) = g.at(p.at[0], p.at[2]).filter(|_| line.is_finite()) else { return V::ZERO };
        let [x, z] = self.wind(g, air, i, (p.at[1] - g.height[i]).max(0.));
        let pulls = 9.81 / line;
        V::new((x - p.vel[0]) * pulls, 9.81 * (0.5 * (x * x + z * z) / (line * line)).min(0.8) - p.vel[1] * pulls, (z - p.vel[2]) * pulls)
    }

    /// Where what goes with the wind from a column gets to, and how much of it: on, and to a side of that, rather where it is
    /// calmer, and along what is in the way. None: over the edge of the world.
    fn ways(&self, t: &Table, g: &Ground, i: usize, [wx, wz]: [f32; 2]) -> Vec<(f32, Option<usize>)> {
        let (x, z, speed) = ((i % g.w) as i32, (i / g.w) as i32, hypot(wx, wz).max(1e-3));
        let (dx, dz) = (wx / speed, wz / speed);
        let on = |x: i32, z: i32| (x >= 0 && z >= 0 && x < g.w as i32 && z < g.h as i32).then(|| z as usize * g.w + x as usize);
        let (mut ways, mut sides) = (Vec::new(), Vec::new());
        // Over the edge as much comes as goes.
        if on(x - dx.round() as i32, z - dz.round() as i32).is_none() { return ways; }
        let top = |j: usize| g.height[j] + g.drifted(t, j);
        let here = self.calm.get(i).copied().unwrap_or(0.);
        for (ax, az) in [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)] {
            let along = (ax as f32 * dx + az as f32 * dz) / if ax != 0 && az != 0 { std::f32::consts::SQRT_2 } else { 1. };
            if along < -0.1 { continue; }
            let to = on(x + ax, z + az);
            if let Some(j) = to {
                if self.stands.get(j).is_some_and(|&s| s > IN_THE_WAY) || top(j) - top(i) > STEP_UP || g.far(g.squares().of(j)) { continue; }
                if along < 0.3 { sides.push((1., to)); continue; }
                ways.push((square(square(along)) * (1. + 3. * (self.calm.get(j).map_or(0., |c| c - here) / EDGE).clamp(0., 1.)), to));
            } else if along > 0.3 { ways.push((square(square(along)), to)); }
        }
        let mut ways = if ways.is_empty() { sides } else { ways };
        let all: f32 = ways.iter().map(|w| w.0).sum();
        for w in &mut ways { w.0 /= all; }
        ways
    }
}

impl Place {
    /// So much of it goes, and none of that burnt: it is as whole as it was.
    pub(crate) fn loses(&mut self, kg: f32) {
        let left = self.left();
        self.mass -= kg;
        self.full = if left > 0. { self.mass / left } else { self.mass };
    }
}

impl Ground {
    /// What lies loose on a column: how, of what, how much, and metres a second of wind that take it along.
    fn litters(&self, t: &Table, i: usize, rain: f32) -> Vec<(How, StuffId, f32, f32)> {
        let c = &self.cover[i];
        let snow = self.drift.at(i);
        let grows = t.get(c.stuff).phase == Phase::Plant;
        let among = if grows { AMONG * self.thick(t, i) } else { 0. };
        if snow.kg > 0. {
            let deep = self.drifted(t, i);
            let firm = 1. / (1. - (self.pressed(i) / deep.max(1e-3)).min(0.75));
            let line = lofts(t, snow.stuff) * clings(t, snow.stuff, snow.temp) * firm * (1. + among * (1. - deep / OVER).max(0.));
            return vec![(How::Blanket, snow.stuff, snow.kg, line)];
        }
        let wet = ((c.wet(t) - 0.35) / 0.45).clamp(0., 1.).max((4. * rain * self.open[i]).min(1.));
        let holds = (1. + among) * (1. + SOAKED * wet);
        let mut all = Vec::new();
        if !grows && c.mass > 0. { all.push((How::Cover, c.stuff, c.mass, holds * lofts(t, c.stuff))); }
        if c.ash > 0. { all.push((How::Mixed, c.ash_of, c.ash - c.dead(t), holds * lofts(t, c.ash_of))); }
        if !self.aside.is_empty() {
            all.extend(self.dust(t, i).map(|p| (How::Aside(p.stuff), p.stuff, p.mass, holds * lofts(t, p.stuff))));
        }
        if !c.is_empty() && c.left() < 0.5 {
            for l in &mut all { if t.get(l.1).burnt { l.2 -= STUBBLE * self.area(); } }
        }
        all.retain(|l| l.2 > 0. && l.3.is_finite());
        all
    }

    /// So many kilograms of it come off the column.
    fn loosen(&mut self, t: &Table, i: usize, how: How, kg: f32) -> Place {
        let area = self.area();
        match how {
            How::Blanket => {
                let l = self.drift.at(i);
                let some = self.drift_out(i, kg / l.kg.max(1e-6));
                Place::of(some.stuff, some.kg, area, some.temp)
            }
            How::Aside(stuff) => {
                let Some(p) = self.aside.remove(&(i, stuff)) else { return Place::default() };
                self.cover.mark(i);
                let part = (kg / p.mass.max(1e-6)).min(1.);
                if part < 0.99 { self.aside.insert((i, stuff), p.part(1. - part)); } else { self.soil[i].charge += p.charge; }
                Place { charge: 0., ..p.part(part) }
            }
            How::Cover | How::Mixed => {
                let c = &mut self.cover[i];
                let (stuff, has) = if matches!(how, How::Cover) { (c.stuff, c.mass) } else { (c.ash_of, c.ash) };
                let kg = if kg > 0.98 * has { has } else { kg };
                let water = c.water * kg / (c.mass + c.ash).max(1e-6);
                c.water -= water;
                if matches!(how, How::Mixed) { c.ash -= kg; } else { c.loses(kg); }
                let gone = Place { water, ..Place::of(stuff, kg, area, c.temp) };
                if c.mass <= 1e-6 && t.get(c.stuff).phase != Phase::Plant {
                    let left = *c;
                    *c = if left.ash > 0. { Place { water: left.water, charge: left.charge, ..Place::of(left.ash_of, left.ash, area, left.temp) } } else { Place::default() };
                    if left.ash <= 0. {
                        self.soil[i].charge += left.charge;
                        self.pour(t, i, t.water, left.water, left.temp);
                    }
                }
                gone
            }
        }
    }
}

impl World {
    /// The wind over what lies loose: a part of the columns in every tick.
    pub(crate) fn wafts(&mut self) {
        if self.wafts.least == 0. {
            self.wafts.least = self.table.all().iter().map(|s| lofts(&self.table, s.id)).fold(f32::INFINITY, f32::min);
        }
        let (stirs, least) = (self.fields.active(), square(self.wafts.least));
        if !stirs && self.air.max_wind2() < least { return; }
        let _work = crate::trace::work(crate::trace::Phase, "wafts", 0);
        if self.wafts.seen + 2 * TURNS as u64 > self.ticks { self.lees(); }
        let World { table: t, ground: g, air, sky, wafts, ticks, .. } = self;
        let (squares, area, rain) = (g.squares(), g.area(), sky.wets());
        let mut goes: Vec<Goes> = Vec::new();
        let mut look = |i: usize, dt: f32| {
            let c = &g.cover[i];
            if !g.drift.lies(i) && c.ash <= 0. && (c.mass <= 0. || t.get(c.stuff).phase == Phase::Plant) && g.aside.is_empty() { return; }
            let all = g.litters(t, i, rain);
            if all.is_empty() { return; }
            wafts.seen = *ticks + 1;
            let wind = wafts.wind(g, air, i, g.drifted(t, i));
            let press = square(wind[0]) + square(wind[1]);
            if press < least || g.depth(t, i) > FILM && g.ice(i) <= 0. { return; }
            for (how, _, has, line) in all {
                let over = press / (line * line) - 1.;
                if over <= 0. { continue; }
                let kg = has.min(SKIN * area) * (1. - exp(-RATE * over.min(8.) * dt));
                goes.push(Goes { from: i, how, kg: if has - kg < LAST * area { has } else { kg }, wind });
            }
        };
        if stirs {
            for at in (0..squares.all()).filter(|&at| air.drawn(at) && !g.far(at)) {
                for i in squares.rows(at).flatten() { look(i, TICK * SNATCHES); }
            }
        }
        for z in (*ticks as usize % TURNS..g.h).step_by(TURNS) {
            for i in z * g.w..(z + 1) * g.w {
                let at = squares.of(i);
                if !g.far(at) && !(stirs && air.drawn(at)) { look(i, TICK * TURNS as f32); }
            }
        }
        // As many go up as one can have in the air; the rest creeps on along the ground.
        wafts.went += 0.2 * (goes.len() as f32 - wafts.went);
        let hops = HOPS / wafts.went.max(1.);
        for (k, one) in goes.into_iter().enumerate() {
            let roll = |n: usize| (number(one.from ^ (self.ticks as usize) << 9, n ^ k) >> 12) as f32 / (1u32 << 20) as f32;
            let fast = hypot(one.wind[0], one.wind[1]) > 8.;
            if roll(1) < if fast { 0.5 } else { hops } && self.spray.len() < ALOFT {
                let p = self.ground.loosen(&self.table, one.from, one.how, one.kg);
                let up = 0.6 + 1.3 * roll(2);
                self.flies_off(one.from, &p, V::new(0.6 * one.wind[0], up, 0.6 * one.wind[1]), [roll(3), roll(4)]);
                continue;
            }
            let mut ways = self.wafts.ways(&self.table, &self.ground, one.from, one.wind);
            if ways.is_empty() { continue; }
            let p = self.ground.loosen(&self.table, one.from, one.how, one.kg);
            // A little goes one way.
            if p.mass < WHOLE {
                let mut left = roll(5);
                let to = ways.iter().find(|w| { left -= w.0; left <= 0. }).unwrap_or(&ways[0]).1;
                ways = vec![(1., to)];
            }
            for (share, to) in ways {
                match to {
                    Some(j) => self.ground.comes_to(&self.table, j, &p.part(share)),
                    None if self.table.get(self.table.water).flakes == p.stuff => self.ground.ran_off += p.mass * share,
                    None => {}
                }
            }
        }
    }

    /// It goes up from a column as one parcel. It is too light to be heard when it is down again.
    fn flies_off(&mut self, i: usize, p: &Place, vel: V, [a, b]: [f32; 2]) {
        if p.stuff == NONE || p.mass <= 0. { return; }
        let (g, t) = (&self.ground, &self.table);
        let [x, y, z] = g.center(i);
        let at = [x + (a - 0.5) * g.cell, y + g.drifted(t, i) + 0.06, z + (b - 0.5) * g.cell];
        let wet = (p.water / (t.get(p.stuff).soak * p.mass).max(1e-6)).min(1.);
        let seed = number(i ^ (self.ticks as usize) << 8, 3) >> 1 | 1 << 31;
        self.spray.push(Spray { at, vel: vel.into(), kg: p.mass, stuff: p.stuff, temp: p.temp, wet, seed });
    }

    /// What keeps the wind off the ground: whatever stands or rises upwind. A few lines across the wind in every tick.
    fn lees(&mut self) {
        self.nearby.refresh(&self.ground, &self.things);
        let (w, h, n) = (self.ground.w, self.ground.h, self.ground.height.len());
        if self.wafts.calm.is_empty() { (self.wafts.calm, self.wafts.stands) = (blank(n), blank(n)); }
        if self.wafts.line >= self.wafts.lines {
            let (x, z) = self.air.wind;
            let speed = hypot(x, z);
            if speed < 0.3 { return; }
            (self.wafts.along, self.wafts.line) = ([x / speed, z / speed], 0);
        }
        // Of a wide land only what is worked out.
        let (mut xs, mut zs) = (0..w, 0..h);
        if !self.ground.near.is_empty() {
            let squares = self.ground.squares();
            let spans = || (0..self.ground.near.len()).filter(|&at| self.ground.near[at]).map(|at| squares.span(at));
            let side = |k: usize| spans().map(|s| s[k].start).min().unwrap_or(0)..spans().map(|s| s[k].end).max().unwrap_or(0);
            (xs, zs) = (side(0), side(1));
        }
        let [ax, az] = self.wafts.along;
        let by_x = ax.abs() >= az.abs();
        let (major, slant, lines, across) = if by_x { (ax, az / ax.abs(), xs, zs) } else { (az, ax / az.abs(), zs, xs) };
        self.wafts.lines = lines.len();
        let drop = self.ground.cell * (1. + slant * slant).sqrt() * COMES_DOWN;
        let column = |line: usize, m: usize| if by_x { m * w + line } else { line * w + m };
        let (mut calm, mut stands) = (std::mem::take(&mut self.wafts.calm), std::mem::take(&mut self.wafts.stands));
        for _ in 0..lines.len().div_ceil(ROUND) {
            let k = self.wafts.line;
            if k >= lines.len() { break; }
            self.wafts.line += 1;
            let (at, before) = if major > 0. { (lines.start + k, (lines.start + k).wrapping_sub(1)) } else { (lines.end - 1 - k, lines.end - k) };
            for m in across.clone() {
                let (g, i) = (&self.ground, column(at, m));
                stands[i] = if self.nearby.over(i).is_empty() { 0. } else { self.taken_up(i) };
                let own = g.drifted(&self.table, i) + stands[i];
                let behind = if k == 0 { 0. } else {
                    let p = (m as f32 - slant).clamp(across.start as f32, across.end as f32 - 1.);
                    let (a, f) = (p as usize, p.fract());
                    let top = |m: usize| { let j = column(before, m.min(across.end - 1)); g.height[j] + calm[j] };
                    top(a) * (1. - f) + top(a + 1) * f - drop - g.height[i]
                };
                calm[i] = own.max(behind);
            }
        }
        (self.wafts.calm, self.wafts.stands) = (calm, stands);
    }

    /// Of what lies loose on a column such a part flies off, no faster than it can be made to.
    fn blows_off(&mut self, i: usize, part: f32, vel: V) {
        let all = self.ground.litters(&self.table, i, 0.);
        for (k, (how, _, has, line)) in all.into_iter().enumerate() {
            if vel.length() < 0.3 * line { continue; }
            let p = self.ground.loosen(&self.table, i, how, if part > 0.9 { has } else { part * has });
            let roll = |n: usize| (number(i ^ (self.steps as usize) << 9, n + 4 * k) >> 12) as f32 / (1u32 << 20) as f32;
            if self.spray.len() < 2 * ALOFT {
                self.flies_off(i, &p, vel * (0.6 + 0.6 * roll(0)), [roll(1), roll(2)]);
            } else {
                let at = V::from(self.ground.center(i)) + vel * 0.4;
                let to = self.ground.at(at.x, at.z).unwrap_or(i);
                self.ground.comes_to(&self.table, to, &p);
            }
        }
    }

    /// Where a field lifts it more than it weighs it goes up as well.
    pub(crate) fn lift_litter(&mut self, i: usize) -> bool {
        let c = &self.ground.cover[i];
        if c.ash <= 0. && (c.mass <= 0. || self.table.get(c.stuff).phase == Phase::Plant) { return false; }
        let up = self.fields.at(self.ground.center(i), [0.; 3], false)[1] - 9.81;
        if up <= 0. { return false; }
        let some = self.ground.litters(&self.table, i, 0.).len();
        self.blows_off(i, 1., V::Y * (0.3 * up).clamp(2., 6.));
        some > 0
    }

    /// A push over the ground takes along what lies loose there, as it does snow (`blow_drift`).
    pub(crate) fn blow_litter(&mut self, at: [f32; 3], radius: f32, impulse: [f32; 3]) {
        let (at, push) = (V::from(at), V::from(impulse));
        let way = push.normalize_or_zero();
        let r = radius.max(self.ground.cell);
        if push.length() < 1. { return; }
        for (i, far) in self.ground.about([at.x, at.z], r) {
            if self.ground.drift.lies(i) || (self.ground.height[i] - at.y).abs() > r { continue; }
            let near = 1. - far / (r + 0.5);
            self.blows_off(i, near.sqrt(), way * (12. * near) + V::Y * (3. * near * (1. - way.y.abs())));
        }
    }

    /// What is let loose in one spot blows away what lies about it.
    pub(crate) fn blast_litter(&mut self, at: V, kj: f32) {
        let r = 4. * crate::blast::size(kj);
        for (i, far) in self.ground.about([at.x, at.z], r) {
            let c = self.ground.center(i);
            if at.y - c[1] > r || c[1] - at.y > 1. { continue; }
            let near = 1. - far / r;
            let out = V::new(c[0] - at.x, 0., c[2] - at.z).normalize_or_zero();
            self.blows_off(i, 1.3 * near, out * (3. + 15. * near) + V::Y * (1. + 5. * near));
        }
    }
}

impl Ground {
    /// What the wind brought lies down.
    fn comes_to(&mut self, t: &Table, i: usize, p: &Place) {
        if p.stuff == NONE || p.mass <= 0. { return; }
        if t.get(p.stuff).packs > 1. {
            let heaped = self.drifted(t, i) > OVER;
            return self.drift_in(t, i, Lies { stuff: p.stuff, kg: p.mass, temp: p.temp }, heaped);
        }
        self.heap(t, i, p);
    }
}
