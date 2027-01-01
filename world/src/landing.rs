//! A whole slab can land on four posts at once. Count its motion once,
//! before the solver stops it, and once after everything that gave way.

use std::collections::HashMap;

use crate::bodies::{Body, Touch};
use crate::breaks::{Knock, PRESSING};
use crate::stuff::NONE;
use crate::things::ThingId;
use crate::World;
use rapier3d::math::Vector as V;

/// Totals over impacts, in kilojoules. A thing can land more than once.
/// 'after' includes motion passed on to other bodies and fragments.
#[derive(Default, Debug, Clone, Copy)]
pub struct Landing {
    pub before: f64,
    pub crushed: f64,
    pub after: f64,
    pub broken: f64,
    pub ground: f64,
    /// Let loose as a wave.
    pub loose: f64,
    pub heat: f64,
    pub down: f32,
    pub up: f32,
}

#[derive(Default)]
pub(crate) struct Watch {
    of: Vec<bool>,
    totals: Landing,
}

#[derive(Default)]
struct Fall {
    // All the moving bodies exchanging momentum, and any fixed ends they hit.
    bodies: Vec<Body>,
    parts: Vec<(ThingId, f32, f32, bool)>,
    fixed: Vec<ThingId>,
    contacts: Vec<usize>,
    at: [f32; 3],
    down: f32,
    fastest: f32,
    before: f32,
    crushed: f32,
    ground: f32,
    share: f32,
    receiver: Option<ThingId>,
}

#[derive(Default)]
pub(crate) struct Falls {
    lots: Vec<Fall>,
    born: usize,
}

impl Falls {
    pub fn dent(&mut self, id: ThingId, kj: f32) {
        if let Some(lot) = self.lots.iter_mut().find(|l| l.parts.iter().any(|p| p.0 == id)) {
            lot.ground += kj;
        }
    }
}

fn speed(v: [f32; 3]) -> f32 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

impl World {
    /// Start a new count for these original things and their pieces.
    pub fn watch_landings(&mut self, ids: &[ThingId]) {
        self.landings = Watch::default();
        self.landings.of.resize(self.things.span(), false);
        for &id in ids {
            if let Some(w) = self.landings.of.get_mut(id as usize) { *w = true; }
        }
    }

    pub fn landings(&self) -> Landing { self.landings.totals }

    /// A swept part never reaches the contact solver this step. Its target
    /// can supply energy too, if it was already moving towards the part.
    pub(crate) fn swept_landing(&mut self, id: ThingId, down: f32, up: f32, before: f32, after: f32, passed: f32, broken: f32, ground: f32, loose: f32, heat: f32) {
        if down <= PRESSING || !self.thing(id).is_some_and(|t| self.landings.of.get(t.whole.id as usize) == Some(&true)) { return; }
        let e = &mut self.landings.totals;
        e.before += (before + (-passed).max(0.)) as f64;
        e.after += (after + passed.max(0.)) as f64;
        e.broken += broken as f64;
        e.ground += ground as f64;
        e.loose += loose as f64;
        e.heat += heat as f64;
        e.down = e.down.max(down);
        e.up = e.up.max(up);
    }

    /// What a blow leaves as heat goes to all that met in it, so that each is as much the warmer: a chip
    /// under a slab takes a chip's share. `soil`: the column of ground that was one of them.
    pub(crate) fn warm(&mut self, kj: f32, met: &[ThingId], soil: Option<usize>) {
        let t = &self.table;
        let mut room = soil.map_or(0., |i| self.ground.soil[i].cap(t));
        room += met.iter().filter_map(|&id| self.things.get(id)).map(|th| th.place.cap(t)).sum::<f32>();
        let each = kj / room.max(1e-6);
        for &id in met {
            let Some(th) = self.things.get_mut(id) else { continue };
            let cap = th.place.cap(t);
            th.place.add_heat(t, each * cap);
        }
        if let Some(i) = soil {
            let cap = self.ground.soil[i].cap(t);
            self.ground.soil[i].add_heat(t, each * cap);
        }
    }

    /// These go as their bodies do.
    pub(crate) fn sync(&mut self, ids: &[ThingId]) {
        for &id in ids {
            if let Some(th) = self.things.get_mut(id) {
                if let Some((_, _, vel, _)) = th.body.and_then(|b| self.bodies.pose(b)) {
                    th.vel = vel;
                }
            }
        }
    }

    pub(crate) fn arrive(&mut self, touches: &mut Vec<Touch>) -> Falls {
        let _work = crate::trace::work(crate::trace::Breaking, "arrive", touches.len());
        let mut falls = Falls { born: self.things.born.len(), ..Default::default() };
        // Which contact first had a body, or something that stands, in it; and of each contact one of those it goes with, or
        // itself. Contact chains share a single budget, including a common support.
        let (mut first, mut with) = (HashMap::new(), Vec::<usize>::new());
        fn lead(with: &[usize], mut k: usize) -> usize {
            while with[k] != k { k = with[k]; }
            k
        }
        let mut met = Vec::new();
        for (i, t) in touches.iter().enumerate() {
            if t.closing <= PRESSING || t.dir[1].abs() < 0.5 { continue; }
            let (above, below) = if t.dir[1] > 0. { (t.b, t.a) } else { (t.a, t.b) };
            let Some(body) = above.and_then(|id| self.thing(id)).filter(|a| a.free && a.was[1] < -PRESSING).and_then(|a| a.body) else { continue };
            let lower = below.and_then(|id| self.thing(id));
            let other = lower.filter(|b| b.free).and_then(|b| b.body);
            let fixed = lower.filter(|b| !b.free).map(|b| b.id);
            let k = met.len();
            with.push(k);
            let keys = [Some(Ok(body.key())), other.map(|o| Ok(o.key())), fixed.map(Err)];
            for key in keys.into_iter().flatten() {
                let (a, b) = (lead(&with, *first.entry(key).or_insert(k)), lead(&with, k));
                with[a.max(b)] = a.min(b);
            }
            met.push((i, body, other, fixed, below));
        }
        if met.is_empty() { return falls; }
        let mut slot = vec![usize::MAX; met.len()];
        let lots = &mut falls.lots;
        for (k, (i, body, other, fixed, below)) in met.into_iter().enumerate() {
            let to = &mut slot[lead(&with, k)];
            if *to == usize::MAX {
                *to = lots.len();
                lots.push(Fall::default());
            }
            let lot = &mut lots[*to];
            lot.contacts.push(i);
            (lot.at, lot.receiver) = (touches[i].at, below);
            // Each is taken in where it was first met.
            for b in [Some(body), other].into_iter().flatten().filter(|b| first.remove(&Ok(b.key())).is_some()) { lot.bodies.push(b); }
            lot.fixed.extend(fixed.filter(|&f| first.remove(&Err(f)).is_some()));
        }
        let mut paid = Vec::new();
        for lot in lots {
            let (mut kg, mut watched) = (0., 0.);
            for &b in &lot.bodies {
                let (v, _, e) = self.bodies.arrival(b);
                lot.before += e;
                lot.down = lot.down.max(-v[1]);
                lot.fastest = lot.fastest.max(speed(v));
                let shared = !self.bodies.alone(b);
                for id in self.bodies.members(b) {
                    let Some(t) = self.thing(id) else { continue };
                    lot.fastest = lot.fastest.max(speed(t.was));
                    let limit = self.cracks(t);
                    lot.parts.push((id, if t.spent { 0. } else { limit }, t.mass(), shared));
                    kg += t.mass();
                    if self.landings.of.get(t.whole.id as usize) == Some(&true) { watched += t.mass(); }
                }
            }
            lot.share = watched / kg.max(0.05);
            if self.break_through(lot, touches, kg) {
                if paid.is_empty() { paid.resize(touches.len(), false); }
                for &i in &lot.contacts { paid[i] = true; }
            }
        }
        if !paid.is_empty() {
            let mut skip = paid.into_iter();
            touches.retain(|_| !skip.next().unwrap());
        }
        falls
    }

    /// A square landing on brittle supports backed by the ground. A glancing
    /// blow can turn the body instead. Never spend more than the actual stop.
    fn break_through(&mut self, lot: &mut Fall, touches: &[Touch], kg: f32) -> bool {
        if lot.fixed.is_empty() || lot.bodies.len() != 1 { return false; }
        let b = lot.bodies[0];
        let (mut v, spin, before) = self.bodies.arrival(b);
        let normal = 0.0005 * kg * v[1] * v[1];
        if normal < 0.8 * before || v[1] >= 0. { return false; }
        let mut cost = 0.;
        for &id in &lot.fixed {
            let Some(th) = self.thing(id) else { return false };
            let s = self.table.get(th.place.stuff);
            if s.tough <= 0. || th.spent || !self.low_down(th) { return false; }
            cost += s.strong * th.sound() * (th.place.mass + th.place.ash) / s.density;
        }
        if cost >= normal || cost > before - self.bodies.kinetic(b) { return false; }
        for &i in &lot.contacts {
            let t = &touches[i];
            if t.a.is_none() || t.b.is_none() || t.dir[1].abs() < 0.95 { return false; }
        }
        for &id in &lot.fixed {
            self.things.get_mut(id).unwrap().piece = true;
            self.shatter(Knock { id, dir: [0., -1., 0.], speed: -v[1], ..Default::default() }, 1.);
        }
        v[1] = -(2000. * (normal - cost) / kg).sqrt();
        self.bodies.set_spin(b, spin);
        self.bodies.launch(b, v.into());
        self.sync(&self.bodies.members(b));
        lot.crushed = cost;
        true
    }

    pub(crate) fn landed(&mut self, falls: Falls) {
        let _work = crate::trace::work(crate::trace::Breaking, "landed", 0);
        let mut pieces: HashMap<ThingId, Vec<ThingId>> = HashMap::new();
        for &(piece, from) in &self.things.born[falls.born..] { pieces.entry(from).or_default().push(piece); }
        for mut lot in falls.lots {
            // Follow pieces born in this collision only. No number is reused
            // until the outside world has heard of its disappearance.
            let mut broken = 0.;
            for &(id, limit, mass, _) in &lot.parts {
                if self.thing(id).is_none_or(|t| t.spent) {
                    broken += 0.0005 * mass * limit * limit;
                }
            }
            let mut ids: Vec<_> = lot.parts.iter().map(|p| p.0).chain(lot.fixed.iter().copied()).collect();
            let mut next = 0;
            while !pieces.is_empty() && next < ids.len() {
                ids.extend(pieces.remove(&ids[next]).into_iter().flatten());
                next += 1;
            }
            lot.bodies.clear();
            let mut seen = std::collections::HashSet::new();
            let mut after = 0.;
            let mut up = 0f32;
            for &id in &ids {
                let Some(t) = self.thing(id).filter(|t| t.free) else { continue };
                up = up.max(t.vel[1]);
                let Some(b) = t.body else { continue };
                if seen.insert(b.key()) {
                    after += self.bodies.kinetic(b);
                    lot.bodies.push(b);
                }
            }
            // A return of momentum after the solver ran cannot also leave
            // that energy with the target. Bound the whole, including spin.
            let available = (lot.before - lot.crushed - lot.ground).max(0.);
            if lot.down > 1. && (after > available || up > lot.fastest) {
                let f = (available / after.max(1e-8)).sqrt().min(lot.fastest / up.max(1e-8));
                after = 0.;
                for &b in &lot.bodies {
                    self.bodies.slow(b, f);
                    self.sync(&self.bodies.members(b));
                    after += self.bodies.kinetic(b);
                }
                up *= f;
            }
            let spent = (available - after).max(0.);
            // A row of contacts can arrest a whole body, and a member that touched nothing is
            // pulled up short with it, by where it is held.
            let shock = lot.down * (spent / lot.before.max(1e-6)).sqrt();
            if crate::trace::debug(crate::trace::Breaking) && lot.parts.len() > 20 {
                let slowed: Vec<f32> = lot.parts.iter().filter_map(|p| self.thing(p.0)).map(|t| t.vel[1] - t.was[1]).collect();
                let mean = slowed.iter().sum::<f32>() / slowed.len().max(1) as f32;
                crate::trace::said!(Breaking, "landed: {} parts of {} bodies down at {:.2}, {:.0} kJ before, {spent:.0} spent, shock {shock:.2}; slowed by {mean:.2} in the mean, most {:.2}; {} would shatter", lot.parts.len(), lot.bodies.len(), lot.down, lot.before,
                    slowed.iter().copied().fold(0., f32::max), lot.parts.iter().filter(|&&(id, limit, _, shared)| shared && limit > 0. && shock > limit && self.thing(id).is_some_and(|t| !t.spent && t.vel[1] - t.was[1] >= limit)).count());
            }
            if shock > 1. {
                // What touched already took the knock where it did. Only a connected member can also be struck via a joint.
                for &(id, limit, _, shared) in &lot.parts {
                    if !shared || limit <= 0. || shock <= limit || !self.holds.jolted.contains(&id) { continue; }
                    let Some(t) = self.thing(id) else { continue };
                    let shock = self.cushioned(t, lot.receiver, lot.down, [0., 1., 0.], lot.at, shock);
                    if shock <= limit { continue; }
                    let cost = 0.0005 * t.mass() * limit * limit;
                    if t.spent || broken + cost > spent || t.vel[1] - t.was[1] < limit { continue; }
                    broken += cost;
                    self.shatter(Knock { id, dir: [0., 1., 0.], speed: shock, ..Default::default() }, limit);
                }
            }
            broken = broken.min(spent);
            let mut heat = spent - broken;
            if heat > 0. {
                let soil = self.ground.at(lot.at[0], lot.at[2]);
                let stuff = soil.map_or(NONE, |i| self.ground.soil[i].stuff);
                let at = V::from(lot.at);
                let wide = ids.iter().filter_map(|&id| self.thing(id)).filter(|t| t.free).map(|t| at.distance(V::from(t.pos)) + t.shape.reach()).fold(0., f32::max);
                heat = self.burst(at, V::NEG_Y, wide, lot.down, heat, stuff);
                ids.extend(lot.receiver);
                ids.sort_unstable();
                ids.dedup();
                self.warm(heat, &ids, soil.filter(|_| lot.receiver.is_none()));
            }
            if lot.share > 0. {
                let sum = &mut self.landings.totals;
                let part = |kj: f32| kj as f64 * lot.share as f64;
                sum.before += part(lot.before);
                sum.crushed += part(lot.crushed);
                sum.after += part(after);
                sum.broken += part(broken);
                sum.ground += part(lot.ground);
                sum.loose += part(spent - broken - heat);
                sum.heat += part(heat);
                sum.down = sum.down.max(lot.down);
                sum.up = sum.up.max(up);
            }
        }
    }
}
