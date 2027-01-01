//! What is in the air where it is not just air: the smoke and the heat of a fire under a roof, steam in a room, a gas
//! that was poured out. Cubes of air, kept only where there is something in them. What is lighter than air goes up and
//! what is heavier goes down. Where that way is shut it spreads there: smoke gathers under a ceiling and comes lower the
//! more there is of it, cold fog runs down steps and fills a hollow. Whether a way is shut is asked of whatever stands
//! there. So a house, a cave and an upturned cart are the same to it, and nothing here knows what a room is.

use crate::ground::Ground;
use crate::place::{shone, Flame, Left, Place};
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::things::{rotate, Thing, ThingId};
use crate::World;
use rapier3d::math::Vector as V;
use std::collections::HashMap;

/// Metres along one side of a cube, and its cubic metres.
pub const SIDE: f32 = 0.5;
const VOLUME: f32 = SIDE * SIDE * SIDE;
/// So many kinds of gas can be in one cube, and there are no more cubes than this.
const KINDS: usize = 6;
const MOST: usize = 9000;
/// Kilograms a cubic metre of air weighs on a mild day, and °C of that day.
const AIR: f32 = 1.2;
const MILD: f32 = 293.;
/// Kilojoules to warm one cube by one degree.
const CAP: f32 = 0.3;
/// The part of what one cube has over the next that goes there in a turn: in passing, and where its own way is shut.
const MIXES: f32 = 0.02;
const SPREADS: f32 = 0.2;
/// A heavy gas lying no thicker than this part of a cube stays where it is.
const CLINGS: f32 = 0.16;
/// Of what goes up in the open so much is gone in a second, and so many times as much more where there is nothing but that:
/// the thicker it is the faster it goes and the more air it takes in. And so much of the heat there and under a roof.
const THINS: f32 = 0.3;
const TAKES_IN: f32 = 3.;
const COOLS: f32 = 1.2;
const LEAKS: f32 = 0.03;
/// Less of a cube filled than this, and no more degrees over the day than that, is just air.
const TRACE: f32 = 0.01;
const WARM: f32 = 12.;
/// Turns in which every cube has looked round once.
const LOOKS: usize = 12;
/// Metres of room between the ground and what covers it that make a roof of it.
const ROOM: f32 = 1.2;
/// Kilojoules a second that hot gas gives a square metre of what stands in it, for each degree.
const TOUCH: f32 = 0.03;
/// Kilograms of a gas that the air of one cube lets burn in a second at the most.
const FEEDS: f32 = 0.5;
/// What burns in so much smoke that there is no air left still smoulders this hard.
const SMOULDERS: f32 = 0.2;
/// Smoke takes air along as it goes up: there is so many times as much of it under a roof as the fire made.
const DRAWS: f32 = 1.6;
/// Metres about an opening from a closed place into the open within which hot gas makes for it, and how far it shoots on
/// out of it; how many of them are kept, and for how many turns is waited till what broke there is out of the way.
const NEARS: f32 = 4.5;
const SHOOTS: f32 = 1.6;
const DRAFTS: usize = 24;
const CLEARS: u32 = 40;
/// Seconds in which what was shoved has slowed to a third.
const CALMS: f32 = 0.4;
/// Metres a second a push makes no more than of the air.
const GALES: f32 = 16.;
/// Metres a second of wind that what lies along the ground stays in, the part of the rest that it goes with, and how much of
/// it each of those metres frays away in a second.
const STAYS: f32 = 2.5;
const CRAWLS: f32 = 0.6;
const FRAYS: f32 = 0.05;
/// Of what hangs in the air so much comes down with a downpour in a second.
const WASHES: f32 = 0.5;
/// °C: what is no warmer takes steam out of the air that touches it, so much of that in a second when it is ice cold. The
/// part of it that soaks in there, and the kilograms that gather of the rest before a drop falls.
const DEW: f32 = 50.;
const DEWS: f32 = 1.5;
const WETS: f32 = 0.3;
const DROP: f32 = 0.012;
/// °C of the air that a stroke goes through.
const FLASH: f32 = 1100.;
/// Turns in which one of those falls that do not get any larger. °C in which steam freezes as it cools.
const HANGS: u32 = 60;
const FROST: f32 = -2.;
const NO: u32 = u32::MAX;
/// Up, down, and the four sides; `w ^ 1` is the way back.
const WAYS: [[i32; 3]; 6] = [[0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, 1], [0, 0, -1]];

/// Kilograms of each kind, and kilojoules last.
type Load = [f32; KINDS + 1];

#[derive(Clone, Copy)]
struct Cube {
    at: [i32; 3],
    /// What is in it. Its heat is what it has over the air of the day.
    has: Load,
    near: [u32; 6],
    /// How open each side is, 0..1, and which thing stands there.
    open: [f32; 6],
    by: [Option<ThingId>; 6],
    /// The part of its height that is ground.
    floor: f32,
    /// Nothing is over it.
    sky: bool,
    /// Metres per second it goes on, and those that something shoved it with.
    drift: V,
    push: V,
    /// Kilograms of water that hang on what is beside it.
    dew: f32,
    /// How hard what is in it burns, 0..1, and how hot that is.
    burn: f32,
    flame: f32,
}

/// Something that goes into the air at a point, at the next turn.
struct Puff {
    at: [f32; 3],
    has: Load,
    /// It makes the air there no hotter than this.
    flame: f32,
}

/// An opening from a closed place into the open: where, and which way is out.
#[derive(Clone, Copy)]
struct Draft {
    at: V,
    way: usize,
}

#[derive(Default)]
pub struct Gas {
    /// The rows of the table that are gases, and what one kilogram of each fills of a cube.
    kinds: Vec<StuffId>,
    per: [f32; KINDS],
    /// The one that water boils to.
    steam: Option<StuffId>,
    cubes: Vec<Cube>,
    index: HashMap<[i32; 3], u32>,
    puffs: Vec<Puff>,
    /// Where what is let go inside of something solid comes out.
    homes: HashMap<[i32; 3], [i32; 3]>,
    drafts: Vec<Draft>,
    /// Where something broke, and for how many turns still to look whether that is an opening.
    broke: Vec<(V, u32)>,
    /// °C of the day.
    day: f32,
    turn: usize,
}

fn key(at: [f32; 3]) -> [i32; 3] {
    at.map(|v| (v / SIDE).floor() as i32)
}

fn middle(at: [i32; 3]) -> V {
    V::new(at[0] as f32 + 0.5, at[1] as f32 + 0.5, at[2] as f32 + 0.5) * SIDE
}

fn step(at: [i32; 3], way: usize) -> [i32; 3] {
    [0, 1, 2].map(|k| at[k] + WAYS[way][k])
}

fn dice(at: [i32; 3], turn: usize) -> u32 {
    let mix = at.iter().fold(turn as u32, |h, &v| (h ^ v as u32).wrapping_mul(0x9e37_79b9).rotate_left(13));
    mix ^ mix >> 15
}

impl Gas {
    pub fn new(t: &Table) -> Gas {
        let kinds: Vec<StuffId> = t.all().iter().filter(|s| s.phase == Phase::Gas).map(|s| s.id).take(KINDS).collect();
        let per = std::array::from_fn(|k| kinds.get(k).map_or(0., |&s| 1. / (t.get(s).density * VOLUME)));
        let steam = t.get(t.water).lines.iter().map(|l| l.into).find(|&s| t.get(s).phase == Phase::Gas);
        Gas { kinds, per, steam, ..Default::default() }
    }

    fn kind(&self, stuff: StuffId) -> Option<usize> {
        self.kinds.iter().position(|&s| s == stuff)
    }

    fn temp(&self, c: &Cube) -> f32 {
        self.day + c.has[KINDS] / CAP
    }

    /// How many times the room it needs on a mild day.
    fn swells(&self, c: &Cube) -> f32 {
        ((self.temp(c) + 273.) / MILD).max(0.5)
    }

    /// How full of what is not air a cube is. Over 1 it presses on what is round it.
    fn fills(&self, c: &Cube) -> f32 {
        let kg: f32 = (0..self.kinds.len()).map(|k| c.has[k] * self.per[k]).sum();
        kg * self.swells(c) / (1. - c.floor)
    }

    fn cube(&self, at: [f32; 3]) -> Option<&Cube> {
        if self.cubes.is_empty() { return None; }
        self.index.get(&key(at)).map(|&k| &self.cubes[k as usize])
    }

    /// How much air there is at a point for a fire to burn with, 0..1.
    pub fn fresh(&self, at: [f32; 3]) -> f32 {
        self.cube(at).map_or(1., |c| (1.25 * (1. - self.fills(c))).clamp(0., 1.))
    }

    /// The kilograms of a stuff that are in the air as a gas.
    pub fn mass(&self, stuff: StuffId) -> f32 {
        let hangs = if Some(stuff) == self.steam { self.cubes.iter().map(|c| c.dew).sum() } else { 0. };
        self.kind(stuff).map_or(0., |k| hangs + self.cubes.iter().map(|c| c.has[k]).sum::<f32>())
    }

    pub fn len(&self) -> usize {
        self.cubes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cubes.is_empty()
    }

    /// So much of a gas is let go at a point.
    pub(crate) fn let_out(&mut self, at: [f32; 3], stuff: StuffId, kg: f32, temp: f32) {
        let Some(k) = self.kind(stuff) else { return };
        let mut has = [0.; KINDS + 1];
        has[k] = kg;
        has[KINDS] = (temp - self.day) * CAP * (kg * self.per[k]).min(1.);
        self.puffs.push(Puff { at, has, flame: temp.max(self.day) });
    }

    /// What left something under a roof goes into the air there. With only so much fresh air to burn with, the rest of its
    /// smoke is not burnt out yet.
    pub(crate) fn take(&mut self, t: &Table, at: [f32; 3], left: &Left, fresh: f32) {
        let mut has = [0.; KINDS + 1];
        let steam = t.get(t.water).lines.iter().map(|l| l.into).find(|&s| t.get(s).phase == Phase::Gas).and_then(|s| self.kind(s));
        if let Some(k) = steam { has[k] += left.vapor; }
        let smoke = t.id("smoke");
        if let Some(k) = self.kind(smoke) {
            let raw = self.kind(t.get(smoke).raw).map_or(0., |raw| {
                has[raw] += left.smoke * (1. - fresh);
                1. - fresh
            });
            has[k] += DRAWS * left.smoke * (1. - raw);
        }
        has[KINDS] = left.heat;
        if left.vapor + left.smoke + left.heat > 0. {
            self.puffs.push(Puff { at, has, flame: if left.heat > 0. { left.flame } else { 100. } });
        }
    }

    /// Kilojoules given to the air about a point.
    pub(crate) fn heat(&mut self, at: [f32; 3], radius: f32, kj: f32) {
        if self.cubes.is_empty() || kj == 0. { return; }
        let r = radius.max(0.6 * SIDE);
        let on: Vec<usize> = (0..self.cubes.len()).filter(|&k| middle(self.cubes[k].at).distance(at.into()) <= r).collect();
        let each = kj / on.len().max(1) as f32;
        for k in on {
            let c = &mut self.cubes[k];
            c.has[KINDS] = (c.has[KINDS] + each).min((1200. - self.day) * CAP).max(c.has[KINDS]);
        }
    }

    /// Something shoves the air about a point: outward from there so many metres a second, and along `way`, the less the
    /// farther off.
    pub(crate) fn shoved(&mut self, at: V, reach: f32, out: f32, way: V) {
        for c in &mut self.cubes {
            let off = middle(c.at) - at;
            let near = 1. - off.length() / reach;
            if near > 0. { c.push += (off.try_normalize().unwrap_or(V::Y) * out + way) * near; }
        }
    }

    /// A stroke comes down through it there: the air in its way is as hot as fire.
    pub(crate) fn struck(&mut self, at: [f32; 3]) {
        let [x, y, z] = key(at);
        let hot = (FLASH - self.day) * CAP;
        for c in self.cubes.iter_mut().filter(|c| c.at[0] == x && c.at[2] == z && c.at[1] >= y - 1) { c.has[KINDS] = c.has[KINDS].max(hot); }
    }

    /// How hot the air is that a thing stands in: beside its broad faces, on whichever side that is hotter, and there where
    /// along it that is hottest.
    fn beside(&self, th: &Thing) -> Option<f32> {
        if self.cubes.is_empty() { return None; }
        let half = th.shape.half();
        let thin = (0..3).min_by(|&a, &b| half[a].total_cmp(&half[b])).unwrap();
        let mut axis = [0.; 3];
        axis[thin] = half[thin] + 0.2;
        let off = V::from(rotate(th.rot, axis));
        let (spots, n) = th.spots(0.8);
        let at = spots[..n].iter().flat_map(|&p| [V::from(p) + off, V::from(p) - off, V::from(p)]);
        at.filter_map(|p| self.cube(p.into())).map(|c| self.temp(c)).max_by(f32::total_cmp)
    }

    /// Hot gas warms what stands in it. How much air there is for it to burn with, 0..1.
    pub(crate) fn meet(&self, t: &Table, th: &mut Thing, dt: f32) -> f32 {
        if self.cubes.is_empty() { return 1.; }
        if let Some(temp) = self.beside(th).filter(|&temp| temp > th.place.temp + 20.) {
            let (lit, gets) = (0.5 * th.place.area, TOUCH * (temp - th.place.temp));
            shone(t, &mut th.place, temp, gets, lit, dt);
        }
        if th.place.burn <= 0. { return 1.; }
        let (spots, n) = th.spots(0.8);
        let most = spots[..n].iter().map(|&p| self.fresh([p[0], p[1] - 0.4, p[2]]).max(self.fresh(p))).fold(0., f32::max);
        most.max(SMOULDERS)
    }

    /// The flames of what burns in the air itself.
    pub(crate) fn flames(&self, out: &mut Vec<Flame>) {
        for c in self.cubes.iter().filter(|c| c.burn > 0.05) {
            let p = Place { burn: 0.6 * c.burn, area: 0.6 * SIDE * SIDE, ..Default::default() };
            out.extend(Flame::over(&p, middle(c.at).into(), c.flame));
        }
    }

    fn drop(&mut self, k: usize) {
        let c = self.cubes[k];
        self.index.remove(&c.at);
        for way in 0..6 {
            if c.near[way] != NO { self.cubes[c.near[way] as usize].near[way ^ 1] = NO; }
        }
        self.cubes.swap_remove(k);
        if let Some(&moved) = self.cubes.get(k) {
            self.index.insert(moved.at, k as u32);
            for way in 0..6 {
                if moved.near[way] != NO { self.cubes[moved.near[way] as usize].near[way ^ 1] = k as u32; }
            }
        }
    }

    /// One turn of what goes where. What goes where there is no cube yet is put into `out`.
    fn flow(&mut self, g: &Ground, wind: (f32, f32), dt: f32, out: &mut Vec<([i32; 3], Load, V)>) {
        let n = self.cubes.len();
        let kinds = self.kinds.len();
        let full: Vec<f32> = self.cubes.iter().map(|c| self.fills(c)).collect();
        let temps: Vec<f32> = self.cubes.iter().map(|c| self.temp(c)).collect();
        let mut comes = vec![[0f32; KINDS + 1]; n];
        let mut coming = vec![0f32; n];
        // What comes along with a shove, and the kilograms of it.
        let mut shoves = vec![(V::ZERO, 0f32); n];
        let drawn = self.drawn();
        let wind = V::new(wind.0, 0., wind.1);
        // Along the ground there is less of it.
        let crawls = CRAWLS * (1. - STAYS / wind.length().max(STAYS));
        for k in 0..n {
            let c = self.cubes[k];
            let (temp, hot) = (temps[k], self.swells(&c));
            let mut goes = [[0f32; KINDS + 1]; 6];
            // The part of it that goes each way with so much of the wind, and as it was shoved.
            let blows = |part: f32| -> [f32; 6] {
                let v = (if c.sky { wind * part } else { V::ZERO }) + c.push;
                WAYS.map(|w| (v.dot(V::new(w[0] as f32, w[1] as f32, w[2] as f32)) * dt / SIDE).clamp(0., 0.45))
            };
            let blown = [blows(1.), blows(crawls)];
            let there = |way: usize| self.cubes.get(c.near[way] as usize);
            let filled = |way: usize| if c.near[way] == NO { 0. } else { full[c.near[way] as usize] + coming[c.near[way] as usize] };
            for j in (0..kinds).filter(|&j| c.has[j] > 0.) {
                let (kg, part) = (c.has[j], self.per[j] * hot / (1. - c.floor));
                let much = kg * part;
                let lean = 1. - 1. / (self.per[j] * VOLUME * hot * AIR);
                let on = usize::from(lean < 0.);
                // In the open what is over it is on its way up too, and out of its way.
                let goes_up = c.sky && lean > 0.;
                let fast = (2. * 9.81 * SIDE * lean.abs()).sqrt() * if goes_up { 1.5 + full[k].min(1.) } else { 1. };
                let room = if goes_up { 1. } else { ((1. - filled(on)).max(0.) / much.max(1e-6)).min(1.) };
                goes[on][j] += kg * (fast * dt / SIDE).min(0.5) * c.open[on] * room;
                let blown = &blown[usize::from(lean < 0.)];
                for way in 0..2 { goes[way][j] += kg * blown[way] * c.open[way]; }
                let shut = 1. - c.open[on] * room;
                let side = MIXES + (SPREADS - MIXES) * shut;
                for way in 2..6 {
                    if c.open[way] <= 0. { continue; }
                    let next = there(way);
                    let has = next.map_or(0., |o| o.has[j] * self.per[j] * self.swells(o) / (1. - o.floor));
                    let over = if lean < 0. {
                        // It lies on the floor of each, however high that is.
                        let floor = next.map_or_else(|| bottom(g, step(c.at, way)), |o| o.floor);
                        (c.floor + much * (1. - c.floor)) - (floor + has * (1. - floor)) - CLINGS * (1. - c.floor)
                    } else {
                        much - has - 0.02
                    };
                    goes[way][j] += c.open[way] * (over.clamp(0., 1.) * side / part).max(kg * blown[way]);
                }
            }
            // Heat goes up as far as it is cooler there, and spreads below that.
            let heat = c.has[KINDS];
            if temp > self.day + 1. {
                let next = |way: usize| if c.near[way] == NO { self.day } else { temps[c.near[way] as usize] };
                let over = temp - next(0);
                let fast = (2. * 9.81 * SIDE * over.max(0.) / (temp + 273.)).sqrt();
                goes[0][KINDS] += 0.5 * over.max(0.) * CAP * c.open[0] * (3. * fast * dt / SIDE).min(1.);
                let shut = 1. - c.open[0] * (over / (temp - self.day)).clamp(0., 1.);
                for way in 1..6 {
                    let over = (temp - next(way)).max(0.) * CAP * c.open[way];
                    let side = if way == 1 { 0.004 } else { MIXES + (SPREADS - MIXES) * shut };
                    goes[way][KINDS] += (over * side).max(heat * blown[0][way] * c.open[way]);
                }
            }
            // Hot gas near an opening makes for it, and shoots on beyond it.
            if let Some((way, part)) = drawn.get(k).copied().flatten().filter(|d| c.open[d.0] > 0.) {
                for (to, has) in goes[way].iter_mut().zip(c.has) { *to += has.max(0.) * part * c.open[way]; }
            }
            // What does not fit in presses out wherever it can.
            if full[k] > 1. {
                let press: [f32; 6] = std::array::from_fn(|way| c.open[way] * (full[k] - filled(way).max(1.)).max(0.));
                let all: f32 = press.iter().sum();
                if all > 0. {
                    let part = 0.45 * (1. - 1. / full[k]);
                    for way in 0..6 {
                        for (to, has) in goes[way].iter_mut().zip(c.has) { *to += has.max(0.) * part * press[way] / all; }
                    }
                }
            }
            let mut drift = V::ZERO;
            let kg: f32 = c.has[..KINDS].iter().sum();
            for j in 0..=KINDS {
                let all: f32 = goes.iter().map(|w| w[j]).sum();
                if all > 0.9 * c.has[j] && all > 0. { goes.iter_mut().for_each(|w| w[j] *= (0.9 * c.has[j]).max(0.) / all); }
            }
            for (way, load) in goes.iter().enumerate() {
                let much: f32 = (0..kinds).map(|j| load[j] * self.per[j]).sum::<f32>() * hot;
                if much <= 0. && load[KINDS] <= 0. { continue; }
                if c.near[way] == NO {
                    // Not for a breath of it.
                    if much < 0.4 * TRACE && load[KINDS] < WARM * CAP { continue; }
                    if load.iter().sum::<f32>() <= 0. { continue; }
                    out.push((step(c.at, way), *load, c.push));
                } else {
                    let to = c.near[way] as usize;
                    coming[to] += much;
                    let kg = load[..KINDS].iter().sum::<f32>();
                    shoves[to] = (shoves[to].0 + c.push * kg, shoves[to].1 + kg);
                    for (sum, has) in comes[to].iter_mut().zip(load) { *sum += has; }
                }
                for (sum, has) in comes[k].iter_mut().zip(load) { *sum -= has; }
                let w = WAYS[way];
                drift += V::new(w[0] as f32, w[1] as f32, w[2] as f32) * (load[..KINDS].iter().sum::<f32>() / kg.max(1e-6));
            }
            let c = &mut self.cubes[k];
            c.drift += (drift * (SIDE / dt) - c.drift) * 0.15;
        }
        let calms = crate::math::exp(-dt / CALMS);
        for ((c, load), (shove, kg)) in self.cubes.iter_mut().zip(comes).zip(shoves) {
            for (has, more) in c.has.iter_mut().zip(load) { *has += more; }
            let all: f32 = c.has[..KINDS].iter().sum::<f32>().max(1e-6);
            c.push = (c.push + (shove - c.push * kg) / all.max(kg)) * calms;
            if c.push.length_squared() < 1e-3 { c.push = V::ZERO; }
        }
    }

    /// Which way each cube is drawn by an opening near it, and the part of what is in it that goes in a turn.
    fn drawn(&self) -> Vec<Option<(usize, f32)>> {
        if self.drafts.is_empty() { return Vec::new(); }
        self.cubes.iter().map(|c| {
            let over = self.temp(c) - self.day;
            if over < 20. { return None; }
            let (mid, hot) = (middle(c.at), (over / 150.).clamp(0.15, 1.));
            let near = self.drafts.iter().map(|d| (d.at.distance_squared(mid), d)).min_by(|a, b| a.0.total_cmp(&b.0))?;
            let (far, d) = (near.0.sqrt(), near.1);
            let w = WAYS[d.way];
            let out = V::new(w[0] as f32, w[1] as f32, w[2] as f32);
            let past = (mid - d.at).dot(out);
            if past > -0.3 {
                let aside = (mid - d.at - out * past).length();
                return (past < SHOOTS && aside < 0.8).then_some((d.way, 0.45 * hot * (1. - 0.5 * past.max(0.) / SHOOTS)));
            }
            if far > NEARS { return None; }
            let to = d.at - mid;
            let way = (0..6).filter(|&w| c.open[w] > 0.5).max_by(|&a, &b| {
                let along = |w: usize| (0..3).map(|k| WAYS[w][k] as f32 * to[k]).sum::<f32>();
                along(a).total_cmp(&along(b))
            })?;
            Some((way, 0.35 * hot * (1. - far / (NEARS + 0.5))))
        }).collect()
    }

    /// Something broke here: perhaps it kept the smoke in.
    pub(crate) fn hears(&mut self, at: [f32; 3]) {
        let at = V::from(at);
        if self.cubes.is_empty() || self.broke.len() >= 64 || self.broke.iter().any(|b| b.0.distance(at) < 0.4) { return; }
        self.broke.push((at, CLEARS));
    }

    /// What is in it for the eye: for each cube where, how it goes, how full, of which colour, how hot and how hard it burns.
    pub fn seen(&self, t: &Table) -> impl Iterator<Item = Seen> + '_ {
        let colors: Vec<([f32; 3], f32)> = self.kinds.iter().map(|&s| (t.get(s).color, t.get(s).density)).collect();
        self.cubes.iter().filter_map(move |c| {
            let (mut much, mut color, mut lies) = (0f32, [0f32; 3], 0f32);
            for (k, (rgb, density)) in colors.iter().enumerate() {
                let part = c.has[k] * self.per[k] / (1. - c.floor);
                much += part;
                if *density > AIR { lies += part; }
                for (sum, v) in color.iter_mut().zip(rgb) { *sum += v * part; }
            }
            if much < TRACE && c.burn <= 0.05 { return None; }
            // What lies on the ground is near it, what hangs from above is near that.
            let mut at = middle(c.at);
            let part = lies / much.max(1e-6);
            at.y += part * (c.floor + 0.5 * much.min(1.) * (1. - c.floor) - 0.5) * SIDE;
            Some(Seen { at: at.into(), drift: c.drift.into(), full: much.min(2.), lies: part, color: color.map(|v| v / much.max(1e-6)), temp: self.temp(c), burn: c.burn, sky: c.sky })
        })
    }
}

/// One cube as it looks.
pub struct Seen {
    pub at: [f32; 3],
    pub drift: [f32; 3],
    pub full: f32,
    /// How much of it is heavier than air, 0..1.
    pub lies: f32,
    pub color: [f32; 3],
    pub temp: f32,
    pub burn: f32,
    pub sky: bool,
}

/// The part of a cube that is ground, or water standing on it.
fn bottom(g: &Ground, at: [i32; 3]) -> f32 {
    let p = middle(at);
    if g.at(p.x, p.z).is_none() { return 0.; }
    let floor = hollow(g, p).unwrap_or_else(|| g.height_at(p.x, p.z));
    ((floor - at[1] as f32 * SIDE) / SIDE).clamp(0., 0.95)
}

/// The middle of what of a cube is not ground.
fn heart(g: &Ground, at: [i32; 3]) -> V {
    middle(at) + V::Y * (0.5 * SIDE * bottom(g, at))
}

/// The floor of the hollow in the ground that a point is in, if it is in one.
fn hollow(g: &Ground, p: V) -> Option<f32> {
    if !g.hollow_near(p.x, p.z) { return None; }
    g.land.caves.room(g.at(p.x, p.z)?, p.y).map(|r| r.lo)
}

impl World {
    /// How open the way from one point to the next is, and what stands in it.
    fn gap(&self, from: V, to: V) -> (f32, Option<ThingId>) {
        let g = &self.ground;
        let under = |p: V| g.at(p.x, p.z).is_some() && g.inside(p.into());
        if under(to) || under(from) { return (0., None); }
        let way = to - from;
        let far = way.length();
        let Some((_, id)) = self.bodies.ray(from.into(), (way / far).into(), far) else { return (1., None) };
        let seep = self.things.get(id).map_or(0., |th| self.table.get(th.place.stuff).seep);
        (0.6 * seep * seep, Some(id))
    }

    /// Whether nothing is over a point but the sky.
    fn in_open(&self, p: V) -> bool {
        self.shades.over(&self.ground, p.into()) < p.y && hollow(&self.ground, p).is_none()
    }

    fn cube(&self, at: [i32; 3]) -> Cube {
        let mid = middle(at);
        let mut c = Cube {
            at, has: [0.; KINDS + 1], near: [NO; 6], open: [0.; 6], by: [None; 6], floor: bottom(&self.ground, at),
            sky: self.in_open(mid), drift: V::ZERO, push: V::ZERO, dew: 0., burn: 0., flame: 0.,
        };
        for way in 0..6 {
            (c.open[way], c.by[way]) = self.gap(heart(&self.ground, at), heart(&self.ground, step(at, way)));
            if let Some(&k) = self.gas.index.get(&step(at, way)) { c.near[way] = k; }
        }
        c
    }

    /// The cube there; a new one if there is room for more of them.
    fn cube_at(&mut self, at: [i32; 3]) -> Option<usize> {
        if let Some(&k) = self.gas.index.get(&at) { return Some(k as usize); }
        if self.gas.cubes.len() >= MOST { return None; }
        let c = self.cube(at);
        let k = self.gas.cubes.len();
        for way in 0..6 {
            if c.near[way] != NO { self.gas.cubes[c.near[way] as usize].near[way ^ 1] = k as u32; }
        }
        self.gas.index.insert(at, k as u32);
        self.gas.cubes.push(c);
        Some(k)
    }

    /// Where something that is let go at a point gets out into the air.
    fn way_out(&mut self, at: [i32; 3]) -> [i32; 3] {
        if self.gas.index.get(&at).is_some_and(|&k| self.gas.cubes[k as usize].open[0] > 0.5) { return at; }
        if let Some(&home) = self.gas.homes.get(&at).filter(|h| h[0] != i32::MIN) { return home; }
        let near = [at, step(at, 0)].into_iter().chain((2..6).map(|way| step(at, way))).chain([step(at, 1), step(step(at, 1), 1)]);
        // Rather where it can go up from: what comes off a floor is over it and not in it.
        let open: Vec<([i32; 3], [f32; 6])> = near.into_iter().map(|p| (p, self.cube(p).open)).collect();
        let home = open.iter().find(|p| p.1[0] > 0.5).or_else(|| open.iter().find(|p| p.1.iter().any(|&o| o > 0.5))).map_or(at, |p| p.0);
        self.gas.homes.insert(at, home);
        home
    }

    /// Whether something with room under it covers a thing, or the ground it is in.
    pub(crate) fn roofed(g: &Ground, shades: &crate::shade::Shade, th: &Thing, i: usize) -> bool {
        if th.sky > 0. { return false; }
        if hollow(g, th.pos.into()).is_some() { return true; }
        let over = shades.over(g, th.pos);
        over > th.crest() + 0.02 && over - g.height[i] > ROOM
    }

    /// One turn of all that is in the air besides air.
    pub(crate) fn gases(&mut self, dt: f32) {
        let _work = crate::trace::work(crate::trace::Air, "gases", self.gas.cubes.len());
        self.gas.day = self.sky.temp;
        self.gas.turn += 1;
        if self.gas.turn % 40 == 0 { self.gas.homes.clear(); }
        self.under_roofs();
        let puffs = std::mem::take(&mut self.gas.puffs);
        for p in puffs {
            let home = self.way_out(key(p.at));
            let Some(k) = self.cube_at(home) else {
                self.gives_back(p.at, &p.has);
                continue;
            };
            let most = (p.flame - self.gas.day) * CAP;
            let c = &mut self.gas.cubes[k];
            for j in 0..KINDS { c.has[j] += p.has[j]; }
            let heat = c.has[KINDS] + p.has[KINDS];
            c.has[KINDS] = if p.has[KINDS] > 0. { heat.min(most.max(c.has[KINDS])) } else { heat.max(most.min(c.has[KINDS])) };
        }
        if self.gas.cubes.is_empty() { return; }
        self.look_round();
        self.openings();
        self.flames_warm(dt);
        if self.fields.active() {
            for c in &mut self.gas.cubes { c.push += V::from(self.fields.at(middle(c.at).into(), c.push.into(), false)) * dt; }
        }
        for _ in 0..2 {
            let mut out = Vec::new();
            let World { gas, ground, sky, .. } = self;
            gas.flow(ground, sky.wind, 0.5 * dt, &mut out);
            for (at, load, push) in out {
                let mid = middle(at);
                let outside = self.ground.at(mid.x, mid.z).is_none();
                match if outside { None } else { self.cube_at(at) } {
                    Some(k) => {
                        let c = &mut self.gas.cubes[k];
                        let (had, kg) = (c.has[..KINDS].iter().sum::<f32>(), load[..KINDS].iter().sum::<f32>());
                        c.push += (push - c.push) * (kg / (had + kg).max(1e-6));
                        for (has, more) in c.has.iter_mut().zip(load) { *has += more; }
                    }
                    None => self.gives_back(mid.into(), &load),
                }
            }
        }
        self.gas_turns(dt);
    }

    /// Where something broke: whether a closed place is open to the sky there now. And those that are none any more.
    fn openings(&mut self) {
        let roofed = |w: &World, at: V| !w.in_open(at + V::Y * 0.3);
        let leads = |w: &World, at: V, way: usize| {
            let out = V::new(WAYS[way][0] as f32, 0., WAYS[way][2] as f32);
            let (a, b) = (at - out * 0.7, at + out * 0.9);
            roofed(w, a) && !roofed(w, b) && w.gap(a, b).0 > 0.5
        };
        let mut broke = std::mem::take(&mut self.gas.broke);
        broke.retain_mut(|(at, left)| {
            if *left % 4 == 0 && self.gas.drafts.len() < DRAFTS && !self.gas.drafts.iter().any(|d| d.at.distance(*at) < 0.7) {
                if let Some(way) = (2..6).find(|&way| leads(self, *at, way)) {
                    self.gas.drafts.push(Draft { at: *at, way });
                    return false;
                }
            }
            *left -= 1;
            *left > 0
        });
        self.gas.broke = broke;
        if self.gas.turn % 30 == 0 {
            let drafts = std::mem::take(&mut self.gas.drafts);
            self.gas.drafts = drafts.into_iter().filter(|d| leads(self, d.at, d.way)).collect();
        }
    }

    /// Smoke, heat and steam that the ground gives off under a roof do not get out.
    fn under_roofs(&mut self) {
        let World { ground: g, air, shades, gas, table: t, .. } = self;
        let Some(smoke) = gas.kind(t.id("smoke")) else { return };
        let mut from = Vec::new();
        for i in g.in_use() {
            if g.open[i] > 0.5 || air.smoke[i] < 2e-4 && air.temp[i] < gas.day + 30. { continue; }
            let mut at = g.center(i);
            if shades.over(g, at) - at[1] < ROOM { continue; }
            at[1] += g.depth(t, i) + 0.4 * SIDE;
            let mut has = [0.; KINDS + 1];
            has[smoke] = std::mem::take(air.smoke.quiet(i));
            let over = (air.temp[i] - gas.day - 10.).max(0.);
            has[KINDS] = 0.5 * over;
            *air.temp.quiet(i) -= 0.5 * over;
            let flame = gas.day + 10. + over;
            from.push(Puff { at, has, flame });
        }
        // Under a floor that lies on the ground there is no room for it.
        for p in from {
            let at = key(p.at);
            let room = self.gas.index.contains_key(&at) || match self.gas.homes.get(&at) {
                Some(&home) => home == at,
                None => {
                    let free = self.cube(at).open[0] > 0.5;
                    self.gas.homes.insert(at, if free { at } else { [i32::MIN; 3] });
                    free
                }
            };
            if room { self.gas.puffs.push(p); }
        }
    }

    /// What does not stay goes into the air over the ground there, or up into the open sky.
    fn gives_back(&mut self, at: [f32; 3], load: &Load) {
        let water = self.steam_kind();
        let i = self.ground.at(at[0], at[2]);
        for (k, &kg) in load[..KINDS].iter().enumerate().filter(|l| *l.1 > 0.) {
            match i {
                // In a hard frost it comes down as what falls from the sky in one.
                Some(i) if Some(k) == water && self.sky.temp < FROST && self.table.get(self.table.water).flakes != NONE => {
                    let l = crate::drift::Lies { stuff: self.table.get(self.table.water).flakes, kg, temp: self.sky.temp };
                    self.ground.drift_in(&self.table, i, l, false);
                }
                Some(i) if Some(k) == water => self.air.steam(i, kg),
                None if Some(k) == water => self.air.goes_up(kg as f64),
                _ => {}
            }
        }
    }

    fn steam_kind(&self) -> Option<usize> {
        let t = &self.table;
        t.get(t.water).lines.iter().find(|l| t.get(l.into).phase == Phase::Gas).and_then(|l| self.gas.kind(l.into))
    }

    /// Whether what shuts the ways out of a cube is still there. All of them are asked again in turn, each time a little
    /// beside where it was asked last: a hole smaller than a cube lets some through.
    fn look_round(&mut self) {
        let turn = self.gas.turn;
        for k in 0..self.gas.cubes.len() {
            let c = self.gas.cubes[k];
            let all = (dice(c.at, 0) as usize + turn) % LOOKS == 0;
            if all {
                let mid = middle(c.at);
                let c = &mut self.gas.cubes[k];
                c.floor = bottom(&self.ground, c.at);
                let sky = self.in_open(mid);
                self.gas.cubes[k].sky = sky;
            }
            for way in 0..6 {
                let gone = c.by[way].is_some_and(|id| self.things.get(id).is_none_or(|th| th.free && V::from(th.vel).length_squared() > 0.04));
                if !all && !gone { continue; }
                let seed = dice(c.at, turn + way);
                let off = |k: u32| ((seed >> k & 0xff) as f32 / 255. - 0.5) * 0.7 * SIDE;
                let shift = match way { 0 | 1 => V::new(off(0), 0., off(8)), 2 | 3 => V::new(0., off(0), off(8)), _ => V::new(off(0), off(8), 0.) };
                let (open, by) = self.gap(heart(&self.ground, c.at) + shift, heart(&self.ground, step(c.at, way)) + shift);
                let c = &mut self.gas.cubes[k];
                c.open[way] = if gone { open } else { 0.5 * (c.open[way] + open) };
                c.by[way] = by;
            }
        }
    }

    /// Flames heat the air they stand in.
    fn flames_warm(&mut self, dt: f32) {
        let gas = &mut self.gas;
        for f in &self.visible_flames {
            for up in 0..3 {
                let at = [f.at[0], f.at[1] + up as f32 * SIDE, f.at[2]];
                let Some(&k) = gas.index.get(&key(at)) else { continue };
                let most = (f.temp - gas.day) * CAP;
                let c = &mut gas.cubes[k as usize];
                if c.has[KINDS] < most { c.has[KINDS] += (most - c.has[KINDS]) * (3. * f.burn * dt).min(1.); }
            }
        }
    }

    /// Past its lines a gas turns as anything does; what stays too thin or too cool to be told from air is air.
    fn gas_turns(&mut self, dt: f32) {
        let steam = self.steam_kind();
        self.dews(steam, dt);
        let t = &self.table;
        let mut lost: Vec<([f32; 3], Load)> = Vec::new();
        let (kinds, day) = (self.gas.kinds.clone(), self.gas.day);
        let (fell, local) = (self.sky.rain, self.clouds.rains());
        let frays = FRAYS * (crate::math::hypot(self.sky.wind.0, self.sky.wind.1) - STAYS).max(0.);
        for k in (0..self.gas.cubes.len()).rev() {
            let mut c = self.gas.cubes[k];
            let mut fresh = (1. - self.gas.fills(&c)).clamp(0., 1.);
            // Air is drawn in from beside it.
            for way in 0..6 {
                let next = if c.near[way] == NO { 1. } else { 1. - self.gas.fills(&self.gas.cubes[c.near[way] as usize]) };
                fresh = fresh.max(0.6 * c.open[way] * next.clamp(0., 1.));
            }
            c.burn = 0.;
            for (j, &stuff) in kinds.iter().enumerate() {
                for line in &t.get(stuff).lines {
                    let temp = self.gas.temp(&c);
                    let past = if line.over { temp - line.at } else { line.at - temp };
                    if past <= 0. || c.has[j] <= 0. { continue; }
                    let mut kg = (line.rate * 6. * SIDE * SIDE * dt).min(c.has[j]);
                    if line.air { kg = kg.min(FEEDS * fresh * dt); }
                    if (line.heat < 0.) == line.over && line.heat != 0. { kg = kg.min(past * CAP / line.heat.abs()); }
                    if kg <= 0. { continue; }
                    c.has[j] -= kg;
                    if let Some(to) = self.gas.kind(line.into) { c.has[to] += kg * line.keep; }
                    let q = kg * line.heat;
                    c.has[KINDS] = if q > 0. { (c.has[KINDS] + q).min(((line.flame - day) * CAP).max(c.has[KINDS])) } else { c.has[KINDS] + q };
                    if line.air && q > 0. {
                        c.burn = c.burn.max((kg / dt / (0.3 * FEEDS)).min(1.));
                        c.flame = line.flame;
                    }
                }
            }
            let light = |j: usize| t.get(kinds[j]).density < AIR;
            if c.sky {
                // What goes up from there, over the air along the ground.
                let mid = middle(c.at);
                self.air.plumes.add([mid.x, mid.z], c.has[KINDS] * COOLS * dt, 0., 0.);
                // Rain takes some of it down, the wind some of what lies there along.
                let rain = (fell + if local { self.clouds.wets(mid.x, mid.z) } else { 0. }).min(2.);
                let thins = THINS * (1. + TAKES_IN * self.gas.fills(&c).min(1.));
                for j in 0..kinds.len() {
                    let gone = c.has[j] * (if light(j) { thins } else { frays } * dt);
                    let washed = if Some(j) == steam { 0. } else { (c.has[j] - gone) * (WASHES * rain * dt) };
                    c.has[j] -= gone + washed;
                    if light(j) && Some(j) != steam { self.air.plumes.soot(gone); }
                    let mut load = [0.; KINDS + 1];
                    load[j] = gone;
                    if Some(j) == steam { lost.push((middle(c.at).into(), load)); }
                }
            }
            c.has[KINDS] *= 1. - if c.sky { COOLS } else { LEAKS } * dt;
            // Steam that has cooled is damp air.
            if let Some(j) = steam {
                if self.gas.temp(&c) < 70. {
                    let mut load = [0.; KINDS + 1];
                    load[j] = c.has[j] * (0.4 * dt);
                    c.has[j] -= load[j];
                    lost.push((middle(c.at).into(), load));
                }
            }
            self.gas.cubes[k] = c;
            if self.gas.fills(&c) < TRACE && (self.gas.temp(&c) - day).abs() < WARM {
                if let Some(j) = steam { c.has[j] += c.dew; }
                lost.push((middle(c.at).into(), c.has));
                self.gas.drop(k);
            }
        }
        for (at, load) in lost { self.gives_back(at, &load); }
    }

    /// What is cold takes steam out of the air that touches it: some soaks in, the rest gathers there and falls in drops.
    fn dews(&mut self, steam: Option<usize>, dt: f32) {
        let Some(j) = steam else { return };
        let World { gas, things, ground: g, table: t, spray, steps, .. } = self;
        let boils = t.get(t.water).lines.iter().find(|l| Some(l.into) == gas.steam).map_or(0., |l| -l.heat);
        for c in gas.cubes.iter_mut().filter(|c| c.has[j] > 0.002 || c.dew > 0.) {
            let falls = c.dew > 0.002 && dice(c.at, *steps as usize) % HANGS == 0;
            for way in 0..6 {
                if c.open[way] > 0.5 { continue; }
                let mid = middle(c.at);
                let takes = |temp: f32| DEWS * (1. - temp / DEW).clamp(0., 1.) * dt;
                let (kg, soaks) = if c.has[j] <= 0.002 { (0., 0.) } else { match c.by[way].and_then(|id| things.get_mut(id)) {
                    Some(th) => {
                        let (kg, temp) = (c.has[j] * takes(th.place.temp), 0.5 * (th.place.temp + DEW));
                        let soaks = WETS * kg;
                        th.place.add_water(t, soaks, temp);
                        // It gives back what boiled it.
                        th.place.add_heat(t, kg * boils);
                        (kg, soaks)
                    }
                    None => match g.at(mid.x, mid.z) {
                        Some(i) if way == 1 => {
                            let kg = c.has[j] * takes(g.soil[i].temp);
                            if kg > 0. { g.pour(t, i, t.water, kg, 0.5 * (g.soil[i].temp + DEW)); }
                            (kg, kg)
                        }
                        _ => continue,
                    },
                } };
                c.has[j] -= kg;
                c.dew += kg - soaks;
                if c.dew < DROP && !falls || way == 1 { continue; }
                let w = WAYS[way];
                let at = mid + V::new(w[0] as f32, w[1] as f32, w[2] as f32) * (0.4 * SIDE);
                let seed = crate::spray::number(dice(c.at, *steps as usize) as usize >> 4, way);
                let aside = (seed >> 8 & 0xff) as f32 / 255. - 0.5;
                let at = at + V::new(w[2] as f32, 0., w[0] as f32) * (aside * SIDE) + if way == 0 { V::new(aside, 0., 0.5 - (seed & 0xff) as f32 / 255.) * SIDE } else { V::ZERO };
                spray.push(crate::Spray { at: at.into(), vel: [0.; 3], kg: c.dew, stuff: t.water, temp: DEW, wet: 0., seed });
                c.dew = 0.;
            }
        }
    }

    /// A push moves the air it goes through: as many newton seconds as that weighs kilograms is a metre a second.
    pub(crate) fn blow_air(&mut self, at: [f32; 3], radius: f32, impulse: [f32; 3]) {
        let reach = radius + 1.;
        let way = V::from(impulse) / (AIR * 0.5 * std::f32::consts::PI * 4. / 3. * reach * reach * reach);
        if way.length() > 0.5 { self.stirs(at.into(), reach, 0., way.clamp_length_max(GALES)); }
    }

    /// The air about a point is shoved: outward from there so many metres a second, and along `way`. What is in it goes along.
    pub(crate) fn stirs(&mut self, at: V, reach: f32, out: f32, way: V) {
        self.gas.shoved(at, reach, out, way);
        self.air.shoves.push(crate::air::Shove { at, reach, out, way, left: 1. });
        let torn = self.clouds.shoved(at, reach, out, way);
        self.air.goes_up(torn.into());
    }

    /// Let so many kilograms of any stuff out at a point, going so fast: a gas goes into the air there, all else falls from
    /// there as it would. Without a temperature it is as it has to be to stay what it is.
    pub fn pour(&mut self, stuff: StuffId, at: [f32; 3], vel: [f32; 3], kg: f32, temp: Option<f32>) {
        if stuff == NONE || kg <= 0. { return; }
        let s = self.table.get(stuff);
        let day = self.sky.temp;
        let temp = temp.unwrap_or_else(|| {
            // Safely on this side of every line it has, those that need a fire aside.
            let low = s.lines.iter().filter(|l| !l.over).map(|l| l.at + 150.).fold(f32::NEG_INFINITY, f32::max);
            let high = s.lines.iter().filter(|l| l.over && !l.air).map(|l| l.at - 8.).fold(f32::INFINITY, f32::min);
            if low > day { low } else { day.min(high) }
        });
        if s.phase == Phase::Gas {
            self.gas.day = day;
            self.gas.let_out(at, stuff, kg, temp);
            return;
        }
        let n = ((kg / 2.).ceil() as usize).clamp(1, 12);
        for k in 0..n {
            let [x, y, z]: [f32; 3] = std::array::from_fn(|_| self.rand() - 0.5);
            let seed = crate::spray::number((self.steps as usize) << 3 ^ stuff as usize, k);
            let at = [at[0] + 0.25 * x, at[1] + 0.4 * y, at[2] + 0.25 * z];
            let vel = [vel[0] + 0.5 * x, vel[1] + 0.3 * y, vel[2] + 0.5 * z];
            self.spray.push(crate::Spray { at, vel, kg: kg / n as f32, stuff, temp, wet: 0., seed });
        }
        if stuff == self.table.water { self.given += kg; }
    }
}

impl Gas {
    /// What is in the air, cube by cube, as it is put away.
    pub(crate) fn kept(&self) -> Vec<([i32; 3], Load, f32)> {
        let steam = self.steam.and_then(|s| self.kind(s));
        self.cubes.iter().map(|c| {
            let mut has = c.has;
            if let Some(j) = steam { has[j] += c.dew; }
            (c.at, has, c.flame)
        }).collect()
    }

    /// The air is as it was then: it goes in with the next turn.
    pub(crate) fn put_back(&mut self, all: Vec<([i32; 3], Load, f32)>) {
        self.cubes.clear();
        self.index.clear();
        self.homes.clear();
        self.puffs = all.into_iter().map(|(at, has, flame)| Puff { at: middle(at).into(), has, flame: flame.max(self.day + has[KINDS] / CAP) }).collect();
    }
}
