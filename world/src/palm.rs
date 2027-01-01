//! The open hand. It takes motion, heat or charge out of a place and gives what it holds to a thing or to a place.
//! What it gets is measured on what gave it: no more comes out than was there. What it gives is in the world from then on,
//! and what becomes of either is for the rules to say. A quantity that a hand can hold is a row of `KINDS`.

use crate::bodies::Body;
use crate::charge::Site;
use crate::ground::{Layer, FILM};
use crate::place::Place;
use crate::stuff::{Phase, Table, NONE};
use crate::things::{Thing, ThingId};
use crate::{Event, Quantity, What, World};
use rapier3d::math::Vector as V;
use std::collections::{HashMap, HashSet};

/// The share of the motion taken that is lost on the way, as heat in what had it.
const LOST: f32 = 0.1;
/// Degrees. What is no warmer than the first gives no heat, and what is colder than the second only slowly, `HARDLY` as
/// fast: a fire goes out before what is round it freezes.
const COLD: f32 = -30.;
const HOT: f32 = 60.;
const HARDLY: f32 = 0.15;
/// Metres per second. The hand makes nothing loose go faster than the first, and no water faster than the second.
const SWIFTEST: f32 = 2000.;
const RUSH: f32 = 25.;
/// Kilojoules. Less motion than this is rest.
const REST: f32 = 1e-5;
/// Of the heat that liquid gets from a hand, or gives it, the share that boils it away or sets it where the hand is,
/// before the rest is warm or cold.
const SEETHES: f32 = 0.5;
/// Steps a hand held out for charge goes on waiting for a stroke from the sky, the share of it that it gets, and how much
/// higher than it is the place it waits at counts for the stroke, metres.
const WAITS: u64 = 3;
const CATCHES: f32 = 0.9;
const DRAWS: f32 = 1000.;

/// Where a hand reaches.
struct Reach {
    at: V,
    radius: f32,
}

struct Kind {
    of: Quantity,
    /// Take such a share out of all that is in reach, and no more than the last says.
    out: fn(&mut World, &Reach, f32, f32) -> f32,
    /// Give so much of it to a thing, or to what is in reach, that way. Returns what went in.
    into: fn(&mut World, &Reach, Option<ThingId>, f32, V) -> f32,
}

const KINDS: [Kind; 3] = [
    Kind { of: Quantity::Motion, out: stop, into: throw },
    Kind { of: Quantity::Heat, out: chill, into: kindle },
    Kind { of: Quantity::Charge, out: draw, into: shock },
];

/// A hand held out for charge, and what has come down into it meanwhile.
#[derive(Default)]
pub(crate) struct Palm {
    at: V,
    radius: f32,
    until: u64,
    caught: f32,
}

impl Reach {
    fn disc(&self) -> f32 {
        std::f32::consts::PI * self.radius * self.radius
    }

    fn holds(&self, th: &Thing) -> bool {
        let far = self.radius + th.shape.reach();
        V::from(th.pos).distance_squared(self.at) <= far * far && V::from(th.nearest(self.at.into())).distance(self.at) <= self.radius
    }

    /// How much of a thing is in reach, 0..1: as much of its outside as fits under the hand.
    fn part(&self, th: &Thing) -> f32 {
        if self.holds(th) { (self.disc() / (0.25 * th.shape.surface()).max(1e-6)).min(1.) } else { 0. }
    }
}

impl World {
    /// The hand: take a share, 0..1, of a quantity out of everything within `radius` of a point, `most` of it at most.
    /// Returns what the hand got of it: kilojoules, or charge.
    pub fn take(&mut self, q: Quantity, at: [f32; 3], radius: f32, share: f32, most: f32) -> f32 {
        self.begin();
        let Some(kind) = KINDS.iter().find(|k| k.of == q).filter(|_| share > 0. && most > 0.) else { return 0. };
        (kind.out)(self, &Reach { at: at.into(), radius }, share.min(1.), most)
    }

    /// The hand: give so much of a quantity to one thing, or with `None` to what is within `radius` of a point. Motion goes
    /// `way`, whatever else moves it. Returns what went in; the rest is still in the hand.
    pub fn give_to(&mut self, q: Quantity, who: Option<ThingId>, at: [f32; 3], radius: f32, amount: f32, way: [f32; 3]) -> f32 {
        self.begin();
        if !(amount > 0. && amount.is_finite()) { return 0. }
        let Some(kind) = KINDS.iter().find(|k| k.of == q) else {
            self.give(q, at, radius, amount);
            return amount;
        };
        let who = who.filter(|&id| self.things.get(id).is_some_and(|th| !th.spent));
        (kind.into)(self, &Reach { at: at.into(), radius }, who, amount, V::from(way).try_normalize().unwrap_or(V::Y))
    }

    /// Columns whose top is in reach.
    fn under(&self, r: &Reach) -> Vec<usize> {
        let g = &self.ground;
        let side = |v: f32, n: usize| ((v / g.cell).floor().max(0.) as usize).min(n);
        let (x0, x1) = (side(r.at.x - r.radius, g.w), side(r.at.x + r.radius + g.cell, g.w));
        let (z0, z1) = (side(r.at.z - r.radius, g.h), side(r.at.z + r.radius + g.cell, g.h));
        (z0..z1).flat_map(|z| (x0..x1).map(move |x| z * g.w + x)).filter(|&i| {
            let c = g.center(i);
            crate::math::hypot(c[0] - r.at.x, c[2] - r.at.z) <= r.radius.max(g.cell * 0.71)
                && (c[1] - r.at.y).abs() <= r.radius + 0.75 + g.depth(&self.table, i)
        }).collect()
    }

    fn within(&self, r: &Reach) -> Vec<(ThingId, f32)> {
        self.things.iter().map(|th| (th.id, r.part(th))).filter(|p| p.1 > 0.).collect()
    }

    /// Everything loose in reach that moves as one, once, with how many kilograms of it are in reach and which parts.
    fn wholes(&self, r: &Reach) -> Vec<(Body, f32, Vec<ThingId>)> {
        let mut all: Vec<(Body, f32, Vec<ThingId>)> = Vec::new();
        let mut known = HashMap::new();
        for th in self.things.moving().filter(|th| th.free && !th.spent && r.holds(th)) {
            let Some(b) = th.body else { continue };
            let k = *known.entry(b.key()).or_insert(all.len());
            if k == all.len() { all.push((b, 0., Vec::new())); }
            all[k].1 += r.part(th) * th.mass();
            all[k].2.push(th.id);
        }
        all
    }

    /// What a stroke from the sky has left for what it came down on, once a hand that waits for it there has had its share.
    pub(crate) fn spared(&mut self, site: Site, at: [f32; 3], amount: f32) -> f32 {
        if self.steps > self.palm.until { return amount; }
        let r = Reach { at: self.palm.at, radius: self.palm.radius };
        if V::from(at).distance(r.at) > r.radius && !self.wired(site, &r) { return amount; }
        self.palm.caught += CATCHES * amount;
        amount * (1. - CATCHES)
    }

    /// Whether what conducts well leads from there to something in reach.
    fn wired(&self, site: Site, r: &Reach) -> bool {
        let Site::Body(first) = site else { return false };
        let (mut seen, mut next) = (HashSet::from([first]), vec![first]);
        while let Some(id) = next.pop() {
            let Some(th) = self.things.get(id).filter(|th| th.place.spark(&self.table) > 0.5) else { continue };
            if r.holds(th) { return true; }
            next.extend(self.holds.joined(id).filter(|&o| seen.insert(o)));
        }
        false
    }

    /// How much higher a point counts for lightning because a hand waits for it there, metres.
    pub(crate) fn draws(&self, at: [f32; 3]) -> f32 {
        let p = &self.palm;
        if self.steps <= p.until && crate::math::hypot(at[0] - p.at.x, at[2] - p.at.z) <= p.radius { DRAWS } else { 0. }
    }
}

// ── motion ──

fn stop(w: &mut World, r: &Reach, share: f32, most: f32) -> f32 {
    let wholes = w.wholes(r);
    let parts: Vec<f32> = wholes.iter().map(|(b, kg, _)| share * (kg / w.bodies.heft(*b).max(1e-6)).min(1.)).collect();
    let drops: Vec<usize> = (0..w.spray.len()).filter(|&k| V::from(w.spray[k].at).distance(r.at) <= r.radius).collect();
    let runs: Vec<(usize, V, f32)> = w.under(r).into_iter().filter_map(|i| {
        let (x, z) = w.ground.flow(&w.table, i);
        (x * x + z * z > 0.0025).then(|| (i, V::new(x, 0., z), w.ground.pool[i].mass))
    }).collect();
    let swift = |v: V, kg: f32| 0.0005 * kg * v.length_squared();
    let all = wholes.iter().zip(&parts).map(|((b, ..), part)| part * w.bodies.kinetic(*b)).sum::<f32>()
        + drops.iter().map(|&k| share * swift(w.spray[k].vel.into(), w.spray[k].kg)).sum::<f32>()
        + runs.iter().map(|&(_, v, kg)| share * swift(v, kg)).sum::<f32>();
    let scale = (most / ((1. - LOST) * all).max(1e-9)).min(1.);
    let mut got = 0.;
    for ((b, _, ids), part) in wholes.into_iter().zip(parts) {
        let before = w.bodies.kinetic(b);
        if before < REST { continue; }
        w.bodies.slow(b, (1. - part * scale).max(0.).sqrt());
        let gone = before - w.bodies.kinetic(b);
        for id in &ids {
            if let Some(th) = w.things.get_mut(*id) { th.place.add_heat(&w.table, LOST * gone / ids.len() as f32); }
        }
        let lot = w.bodies.members(b);
        w.sync(&lot);
        got += gone;
    }
    let keeps = (1. - share * scale).max(0.).sqrt();
    for k in drops {
        let s = &mut w.spray[k];
        got += share * scale * swift(s.vel.into(), s.kg);
        s.vel = s.vel.map(|v| v * keeps);
    }
    for (i, v, kg) in runs {
        got += share * scale * swift(v, kg);
        let push = v * (-kg * (1. - keeps));
        w.ground.shove(&w.table, &[i], [push.x, push.z], [0., 0.]);
    }
    got * (1. - LOST)
}

fn throw(w: &mut World, r: &Reach, who: Option<ThingId>, kj: f32, way: V) -> f32 {
    let on = |w: &World, id: ThingId| w.things.get(id).filter(|th| th.free).and_then(|th| th.body);
    let stands = who.is_some_and(|id| on(w, id).is_none());
    let wholes: Vec<Body> = match who {
        Some(id) => on(w, id).into_iter().collect(),
        None => w.wholes(r).into_iter().map(|b| b.0).collect(),
    };
    // All of them get as much faster that way as makes up what they are given, on top of how they go now.
    let (mut kg, mut along) = (0., 0.);
    for &b in &wholes {
        kg += w.bodies.heft(b);
        along += w.bodies.heft(b) * w.bodies.going(b).dot(way);
    }
    if kg > 0. {
        let more = way * (((along * along + 2000. * kg * kj).sqrt() - along) / kg).min(SWIFTEST);
        let mut went = 0.;
        for b in wholes {
            let before = w.bodies.kinetic(b);
            w.bodies.launch(b, w.bodies.going(b) + more);
            went += w.bodies.kinetic(b) - before;
            let lot = w.bodies.members(b);
            for &id in &lot {
                if let Some(th) = w.things.get_mut(id) { th.moved = true; }
            }
            w.sync(&lot);
        }
        return went.clamp(0., kj);
    }
    // What stands is struck with as much as would throw that much of it so hard.
    let near = who.filter(|_| stands).or_else(|| {
        w.within(r).into_iter().map(|p| p.0).min_by(|&a, &b| {
            let far = |id: ThingId| w.things.get(id).map_or(f32::INFINITY, |th| V::from(th.nearest(r.at.into())).distance(r.at));
            far(a).total_cmp(&far(b)).then(a.cmp(&b))
        })
    });
    if let Some(heft) = near.and_then(|id| w.things.get(id)).map(|th| w.heft(th).max(0.05)) {
        w.push(r.at.into(), r.radius.max(0.05), (way * (2000. * heft * kj).sqrt()).into());
        return kj;
    }
    let cells = w.under(r);
    let kg: f32 = cells.iter().filter(|&&i| w.ground.depth(&w.table, i) > FILM).map(|&i| w.ground.pool[i].mass).sum();
    if kg > 0. {
        let by = (2000. * kj / kg).sqrt().min(RUSH);
        let push = way * (kg * by);
        w.ground.shove(&w.table, &cells, [push.x, push.z], [way.x * by, way.z * by]);
        return (0.0005 * kg * by * by).min(kj);
    }
    w.blast(r.at.into(), kj);
    kj
}

// ── heat ──

/// Kilojoules that a place has over what is as cold as can be taken from, as far as it is ready to give them.
fn warmth(w: &World, p: &Place) -> f32 {
    if p.is_empty() { 0. } else { ready(p) * ((p.temp - COLD) * p.cap(&w.table) - p.owed).max(0.) }
}

fn ready(p: &Place) -> f32 {
    if p.temp > HOT { 1. } else { HARDLY }
}

/// So much of what it has over that is gone: from its outside as from what that still owes the rest of it.
fn cool(p: &mut Place, part: f32) {
    if !p.is_empty() {
        let part = part * ready(p);
        p.temp -= part * (p.temp - COLD).max(0.);
        p.owed *= 1. - part;
    }
}

/// The same for a liquid: heat that is taken out faster than it comes up from below is what sets on top gives off.
/// Returns the kilograms that set.
fn skins(t: &Table, p: &mut Place, part: f32) -> f32 {
    let s = t.get(p.stuff);
    let line = s.lines.iter().find(|l| !l.over && l.heat > 0. && t.get(l.into).phase == Phase::Solid && (p.ash <= 0. || p.ash_of == l.into));
    let (cap, was) = (p.cap(t), p.temp);
    cool(p, part);
    let Some(line) = line else { return 0. };
    let kg = (SEETHES * (was - p.temp) * cap / ((was - line.at).max(0.) * s.heat + line.heat)).min(0.5 * p.mass);
    p.mass -= kg;
    p.ash += kg;
    p.ash_of = line.into;
    p.temp += kg * line.heat / cap;
    kg
}

const LAYERS: [Layer; 3] = [Layer::Pool, Layer::Cover, Layer::Soil];

fn layer(w: &World, at: Layer, i: usize) -> &Place {
    match at {
        Layer::Soil => &w.ground.soil[i],
        Layer::Pool => &w.ground.pool[i],
        Layer::Cover => &w.ground.cover[i],
    }
}

fn chill(w: &mut World, r: &Reach, share: f32, most: f32) -> f32 {
    let (things, cells) = (w.within(r), w.under(r));
    let all = things.iter().map(|&(id, part)| w.things.get(id).map_or(0., |th| part * warmth(w, &th.place))).sum::<f32>()
        + cells.iter().map(|&i| LAYERS.into_iter().map(|at| warmth(w, layer(w, at, i))).sum::<f32>()).sum::<f32>();
    let share = share * (most / (share * all).max(1e-9)).min(1.);
    for (id, part) in things {
        if let Some(th) = w.things.get_mut(id) { cool(&mut th.place, part * share); }
    }
    let (mut set, mut of) = (0., NONE);
    for i in cells {
        for at in LAYERS {
            if warmth(w, layer(w, at, i)) <= 0. { continue; }
            let p = &mut w.ground.layer_mut(at)[i];
            if at != Layer::Pool { cool(p, share); continue; }
            let new = p.ash <= 0.;
            let kg = skins(&w.table, p, share);
            if new && kg > 0. { (set, of) = (set + kg, p.stuff); }
        }
    }
    if set > 0. {
        w.events.push(Event { what: What::Freeze, at: r.at.into(), size: set, stuff: of });
    }
    share * all
}

fn kindle(w: &mut World, r: &Reach, who: Option<ThingId>, kj: f32, _: V) -> f32 {
    if let Some(th) = who.and_then(|id| w.things.get_mut(id)) {
        let took = th.place.takes(&w.table, kj);
        if th.place.burn == 0. { th.hot = th.to_local(r.at.into()); }
        th.place.heat_patch(&w.table, took, 4. * r.disc().min(0.25 * th.shape.surface()));
        return took;
    }
    let cells = w.under(r);
    let room = |p: &Place| if p.is_empty() { 0. } else { p.takes(&w.table, f32::INFINITY) };
    let kj = kj.min(w.within(r).iter().map(|&(id, part)| w.things.get(id).map_or(0., |th| part * room(&th.place))).sum::<f32>()
        + cells.iter().map(|&i| LAYERS.into_iter().map(|at| room(layer(w, at, i))).sum::<f32>()).sum::<f32>());
    // Liquid that is heated faster than it can pass that on seethes on top.
    let mut left = kj;
    let wet: Vec<usize> = cells.into_iter().filter(|&i| w.ground.depth(&w.table, i) > FILM).collect();
    let each = SEETHES * kj / wet.len().max(1) as f32;
    let mut boiled = 0.;
    for i in wet {
        let p = &w.ground.pool[i];
        let Some(line) = w.table.get(p.stuff).lines.iter().find(|l| l.over && l.heat < 0.) else { continue };
        let kg = (each / ((line.at - p.temp).max(0.) * w.table.get(p.stuff).heat - line.heat)).min(0.5 * p.mass);
        let took = kg * ((line.at - p.temp).max(0.) * w.table.get(p.stuff).heat - line.heat);
        w.ground.pool[i].mass -= kg;
        w.ground.stir(i);
        w.air.steam(i, kg);
        left -= took;
        boiled += kg;
    }
    if boiled > 0. {
        w.events.push(Event { what: What::Boil, at: r.at.into(), size: boiled, stuff: w.table.water });
    }
    let temp = w.sky.temp;
    w.spread(Quantity::Heat, r.at.into(), r.radius, left, temp, false);
    kj
}

// ── charge ──

const SITES: [fn(usize) -> Site; 3] = [Site::Pool, Site::Cover, Site::Soil];

fn draw(w: &mut World, r: &Reach, share: f32, most: f32) -> f32 {
    let mut from: Vec<(Site, f32)> = w.within(r).into_iter().map(|(id, part)| (Site::Body(id), part)).collect();
    from.extend(w.under(r).into_iter().flat_map(|i| SITES.map(|at| (at(i), 1.))));
    from.retain(|(site, _)| site.place(w).is_some_and(|p| p.charge > 0.));
    let all: f32 = from.iter().map(|(site, part)| share * part * site.place(w).map_or(0., |p| p.charge)).sum();
    let caught = w.palm.caught.min(most);
    let scale = ((most - caught) / all.max(1e-9)).min(1.);
    for (site, part) in from {
        if let Some(p) = site.place_mut(w) { p.charge *= 1. - share * part * scale; }
    }
    // What comes down here before the hand is held out again is the hand's as well.
    w.palm = Palm { at: r.at, radius: r.radius, until: w.steps + WAITS, caught: w.palm.caught - caught };
    caught + all * scale
}

fn shock(w: &mut World, r: &Reach, who: Option<ThingId>, amount: f32, _: V) -> f32 {
    let temp = w.sky.temp;
    if let Some(id) = who {
        w.charge_given += f64::from(amount);
        w.electrify(Site::Body(id), amount);
        return amount;
    }
    if w.spread(Quantity::Charge, r.at.into(), r.radius, amount, temp, false) { amount } else { 0. }
}
