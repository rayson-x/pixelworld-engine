//! What a giant comes down on. A mountain does not feel a house: whatever lies in its way in the coming step, and is light
//! against it, is ground to rubble before the two ever press on each other, and the giant pays for that out of its motion.
//! What of it sticks out past the giant flies off in lumps that are rubble themselves. What is too strong to break, or too
//! heavy, it meets like anything else.
use crate::bodies::STEP;
use crate::place::Place;
use crate::things::{Shape, Thing, ThingId};
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;
use std::collections::HashMap;

/// Half as thick as this all over, metres, makes a giant.
const THICK: f32 = 2.5;
/// Metres per second: slower than this it only presses.
const GRINDS: f32 = 1.5;
/// So many times as heavy as what is in its way.
const HEAVIER: f32 = 20.;
/// It slides over what it grinds as over balls: the friction that is left to it.
const GLIDES: f32 = 0.38;
/// Things are looked up by squares so wide, metres, and none but what reaches farther than this from its middle is in the way
/// from another square.
const SQUARE: f32 = 16.;
const LONG: f32 = 8.;
/// Steps from one beat of it on the ground to the next.
const BEATS: u8 = 12;
/// Of what it takes to break all there is of a thing, this much: it goes to lumps, not to dust. And so much of its weight
/// is taken along, the rest stays where it was.
const COARSE: f32 = 0.2;
const ALONG: f32 = 0.4;
/// What it grinds it rolls out no thicker than this, metres: no heap of it stands in its own way.
const ROLLED: f32 = 0.25;
/// So many things at the most leave lumps in one step, and into so many each goes.
const THROWN: usize = 3;
const LUMPS: usize = 4;
/// What is beside it goes as well: so far behind its own front, as a cosine.
const BESIDE: f32 = -0.3;
/// How fast they fly, as a share of what the giant came at, and the steps they have to come clear of it.
const FAST: f32 = 0.55;
const CLEAR: u64 = 30;

impl Thing {
    /// It is thicker than it goes in a step however fast it is: it gets through nothing unseen, and does not bore. Nor does it
    /// bend or burst open: it has to be cut.
    pub(crate) fn huge(&self) -> bool {
        self.shape.sides().into_iter().all(|half| half > THICK)
    }
}

/// A point is no nearer to a thing than this: as far as it is out over one of its faces.
fn off(th: &Thing, at: [f32; 3]) -> f32 {
    let Shape::Hull(hull) = &th.shape else { return 0. };
    let at = V::from(th.to_local(at));
    hull.planes.iter().map(|(n, d)| n.dot(at) - d).fold(0., f32::max)
}

/// Where two come nearest to each other: on the one, on the other.
fn nearest(a: &Thing, b: &Thing) -> (V, V) {
    let mut q = a.nearest(b.pos);
    let mut p = b.nearest(q);
    for _ in 0..3 {
        q = a.nearest(p);
        p = b.nearest(q);
    }
    (V::from(a.nearest(p)), V::from(p))
}

impl World {
    pub(crate) fn giants(&mut self) {
        let all: Vec<_> = self.things.moving().filter(|th| th.free && !th.spent && !th.earth() && th.huge() && V::from(th.vel).length() > GRINDS)
            .filter_map(|th| Some((th.id, th.body?, V::from(th.vel), self.heft(th)))).collect();
        self.bodies.giants(all.iter().map(|g| g.1), GLIDES);
        let mut thrown = if self.crowd() > 1. { THROWN } else { 0 };
        let near = self.about(&all);
        for ((id, body, vel, kg), near) in all.into_iter().zip(near) {
            self.ploughs(id, vel, kg);
            let Some(th) = self.thing(id) else { continue };
            let far = vel.length() * STEP + 0.05;
            let mut met = Vec::new();
            for o in near.into_iter().filter_map(|o| self.thing(o)) {
                // Loose and not to be shattered: it is shoved along.
                if o.mass() * HEAVIER > kg || o.free && self.limit(o) <= 0. || off(th, o.pos) > o.shape.reach() + far { continue; }
                let (on, at) = nearest(th, o);
                // What it is leaving behind it is not in its way.
                if on.distance(at) < far && (at - on).dot(vel) >= BESIDE * on.distance(at) * vel.length() && V::from(o.vel).dot(vel) < 0.9 * vel.length_squared() { met.push((o.id, at)); }
            }
            let (mut mass, mut cost) = (0., 0.);
            for (other, at) in met {
                let Some(o) = self.thing(other) else { continue };
                let (m, takes) = (ALONG * o.mass(), COARSE * self.takes(o) * self.solid(o));
                // It has no more to spend than it goes with.
                if cost + takes > 0.0005 * kg * vel.length_squared() { break; }
                (mass, cost) = (mass + m, cost + takes);
                thrown += usize::from(self.ground_up(id, other, at, vel, thrown < THROWN));
            }
            if mass == 0. { continue; }
            let went = vel * (kg / (kg + mass));
            let left = went * (1. - 2000. * cost / (kg * went.length_squared()).max(1e-6)).max(0.).sqrt();
            // All that moves as one with it is held back, and turns on.
            self.bodies.slow(body, left.length() / vel.length());
            if let Some(th) = self.things.get_mut(id) { th.vel = left.into(); }
            self.warm(cost, &[id], None);
        }
    }

    /// Who is near each of them in the coming step. There may be a city of things: each is looked at once.
    fn about(&self, all: &[(ThingId, crate::bodies::Body, V, f32)]) -> Vec<Vec<ThingId>> {
        let boxes: Vec<(V, V)> = all.iter().map(|g| (g, self.thing(g.0).unwrap()))
            .map(|(g, th)| (V::from(th.pos), V::from(th.extent()) + g.2.abs() * STEP + V::splat(0.1))).collect();
        let square = |x: f32| (x / SQUARE).floor() as i32;
        let mut squares: HashMap<[i32; 2], Vec<usize>> = HashMap::new();
        for (k, (mid, half)) in boxes.iter().enumerate() {
            let span = |a: f32, h: f32| square(a - h - LONG)..=square(a + h + LONG);
            for z in span(mid.z, half.z) { for x in span(mid.x, half.x) { squares.entry([x, z]).or_default().push(k); } }
        }
        let (mut out, every) = (vec![Vec::new(); all.len()], (0..all.len()).collect::<Vec<_>>());
        for o in self.things.iter().filter(|o| !o.huge() && !o.earth()) {
            let (at, reach) = (V::from(o.pos), o.shape.reach());
            let some = if reach > LONG { Some(&every) } else { squares.get(&[square(at.x), square(at.z)]) };
            for &k in some.into_iter().flatten() {
                if ((at - boxes[k].0).abs() - boxes[k].1).max_element() <= reach { out[k].push(o.id); }
            }
        }
        out
    }

    /// Sliding on over the ground it beats on it all the while, with the force that holds it back.
    fn ploughs(&mut self, id: ThingId, vel: V, kg: f32) {
        let Some(th) = self.thing(id) else { return };
        let (low, along) = (V::from(th.low()), vel.with_y(0.));
        if th.quiet > 0 || along.length() < GRINDS || low.y > self.ground.height_at(low.x, low.z) + 0.5 { return; }
        // Heard and seen where it goes in, at its front.
        let front = V::from(th.nearest((V::from(th.pos) + along.normalize() * th.shape.reach()).into()));
        let (at, stuff) = (V::new(front.x, low.y, front.z), th.place.stuff);
        self.events.push(Event { what: What::Thud, at: at.into(), size: GLIDES * 9.81 * kg * f32::from(BEATS) * STEP / 100., stuff });
        if let Some(th) = self.things.track_motion(id) { th.quiet = BEATS; }
    }

    /// Ground to rubble, which lies where it was. `lumps`: what of it is clear of the giant flies off. Whether any did.
    /// What does not shatter is torn off what holds it, whole.
    fn ground_up(&mut self, giant: ThingId, id: ThingId, at: V, vel: V, lumps: bool) -> bool {
        let th = self.thing(id).unwrap();
        if self.limit(th) <= 0. {
            let s = self.table.get(th.place.stuff);
            let (bends, v) = (s.bend > s.strong, vel * FAST + V::Y * (0.5 * vel.length() * self.rand()));
            self.let_go(id, v.into());
            let Some(th) = self.things.get_mut(id) else { return false };
            th.spent = !bends;
            if let Some(b) = th.body { self.bodies.fling(b, v, self.bodies.after(CLEAR)); }
            return false;
        }
        let (stuff, mass, soaked) = (th.place.stuff, th.mass(), self.table.get(th.place.stuff).soak * (th.place.mass + th.place.ash));
        let over = th.place.water - soaked;
        if over > 0. {
            let (vel, temp) = (th.vel, th.place.temp);
            self.lets_out(id, vel, temp);
            if let Some(th) = self.things.get_mut(id) { th.place.water = soaked; }
        }
        self.events.push(Event { what: What::Shatter, at: at.into(), size: mass / BUCKET, stuff });
        let whole = lumps && self.solid(self.thing(id).unwrap()) > 0.05 && !self.thing(id).unwrap().piece;
        let parts = if whole { self.apart(id, LUMPS, [0.; 3]) } else { vec![id] };
        let (until, mut flew) = (self.bodies.after(CLEAR), false);
        for p in parts {
            let (Some(part), Some(big)) = (self.thing(p), self.thing(giant)) else { continue };
            let (pos, mid) = (V::from(part.pos), V::from(big.pos));
            let out = (pos - mid).with_y(0.).normalize_or_zero();
            if whole && V::from(big.nearest(part.pos)).distance(pos) > 0.05 {
                let fast = vel.length() * FAST;
                let v = (out * (0.4 + 0.6 * self.rand()) + V::Y * (0.5 * self.rand())) * fast + vel.with_y(0.);
                let Some(part) = self.things.get_mut(p) else { continue };
                (part.vel, part.spent) = (v.into(), true);
                if let Some(b) = part.body { self.bodies.fling(b, v, until); }
                flew = true;
                continue;
            }
            let (place, pos) = (Place { vessel: 0., ..part.place }, part.pos);
            let foot = part.foot().max(place.mass / (self.table.get(place.stuff).density * ROLLED));
            self.end(p);
            self.ground.strew(&self.table, pos, foot, &place);
        }
        flew
    }
}
