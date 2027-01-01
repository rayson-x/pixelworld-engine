//! A pin keeps two points together and lets them turn about one axis.
//! Between knots a rope is ordinary material: it gets wet, burns and can be cut.
use crate::bodies::{Joint, STEP};
use crate::breaks::KNOCK;
use crate::jolt::{Soft, Thread};
use crate::stuff::{Phase, StuffId, NONE};
use crate::things::{rotate, Shape, Spec, Thing, ThingId};
use crate::{Cut, Event, What, World};
use rapier3d::math::{Rotation, Vector as V};
use std::f32::consts::PI;

#[derive(Default)]
pub(crate) struct Joints {
    next: u32,
    list: Vec<Link>,
    reactions: Vec<(V, V)>,
}

#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Link {
    id: u32,
    #[serde(skip, default = "Joint::invalid")]
    joint: Joint,
    ends: [ThingId; 2],
    // Where it is fastened in the first part. An assembly can lose a
    // member and get a different body without losing its axis.
    at: [f32; 3],
    axis: Option<[f32; 3]>,
    stuff: StuffId,
    area: f32,
    /// How hard it pulls at its ends, newtons on the first of them: a jerk spread over the time a knock takes.
    pull: V,
    /// It is what is left of a hold that gave.
    soft: Option<Soft>,
    /// It is a place where something long bends, and springs back.
    flex: Option<Flex>,
    /// It is only a loop laid round the second of its ends.
    loose: Option<Loop>,
}

/// How long its rope is, whether it was pulled tight yet, and for how many steps it has been slack since.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Loop {
    long: f32,
    tight: bool,
    slack: u8,
}

/// How a join lies in either of its ends when it is not bent; the newton metres it pushes back with for each radian, and
/// for each radian a second; and how far it bends before it breaks.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Flex {
    lies: [([f32; 3], Rotation); 2],
    stiff: f32,
    damp: f32,
    pub far: f32,
}

/// Metres from a thing where what it is joined by cannot be in it any more.
const FRAYS: f32 = 0.06;
/// A rope is tight when its ends are such a share of its length apart, and slack when they are no further than that.
const TIGHT: f32 = 0.985;
const SLACK: f32 = 0.95;

impl Flex {
    /// Radians it is bent by, its ends being turned so.
    pub fn bent(&self, a: Rotation, b: Rotation) -> f32 {
        (a * self.lies[0].1).angle_between(b * self.lies[1].1)
    }
}

impl Joints {
    pub fn active(&self) -> bool {
        !self.list.is_empty()
    }

    /// Those with both ends among these, as they are put away.
    pub fn among<'a>(&'a self, has: &'a dyn Fn(ThingId) -> bool) -> impl Iterator<Item = Link> + 'a {
        self.list.iter().filter(move |l| l.ends.iter().all(|&id| has(id))).copied()
    }

    /// The parts a part hangs on by a pin.
    pub fn ends(&self) -> impl Iterator<Item = [ThingId; 2]> + '_ {
        self.list.iter().map(|l| l.ends)
    }

    /// One that was put away: its ends have other numbers now, and so has it: which it had, which it has. It is coupled again
    /// with the next step of motion.
    pub fn put(&mut self, l: Link, now: impl Fn(ThingId) -> Option<ThingId>) -> Option<(u32, u32)> {
        let [Some(a), Some(b)] = l.ends.map(now) else { return None };
        self.next += 1;
        self.list.push(Link { id: self.next, joint: Joint::invalid(), ends: [a, b], ..l });
        Some((l.id, self.next))
    }

    /// How many holds that gave still hang on.
    pub fn soft(&self) -> usize {
        self.list.iter().filter(|l| l.soft.is_some()).count()
    }
}

impl Link {
    pub fn ends(&self) -> [ThingId; 2] { self.ends }

    /// So thick are the lengths of the rope it is a knot of, if it is one.
    pub fn rope(&self) -> Option<f32> {
        (self.stuff != NONE && self.soft.is_none() && self.flex.is_none()).then_some(self.area)
    }
}

impl World {
    /// World coordinates. One or both ends must be free to move.
    pub fn hinge(&mut self, a: ThingId, b: ThingId, at: [f32; 3], axis: [f32; 3]) -> u32 {
        self.begin();
        let Some(n) = V::from(axis).try_normalize() else { return 0 };
        if !V::from(at).is_finite() {
            return 0;
        }
        self.tie([a, b], at.into(), Some(n), NONE, 0., None)
    }

    pub(crate) fn tie_soft(&mut self, t: &Thread) {
        let [Some(a), Some(b)] = t.ends.map(|id| self.thing(id)) else { return };
        let turned = Rotation::from_array(a.rot).inverse() * Rotation::from_array(b.rot);
        self.tie(t.ends, t.at, t.axis, t.stuff, t.area, Some(Soft { face: a.turned_back(t.face.into()), turned, far: t.far, moment: t.moment }));
    }

    pub fn spin(&self, id: ThingId) -> [f32; 3] {
        self.thing(id).and_then(|t| t.body).map_or([0.; 3], |b| self.bodies.spin(b))
    }

    pub fn joints(&self) -> usize {
        self.joints.list.len()
    }

    pub fn unhook(&mut self, id: u32) -> bool {
        let Some(i) = self.joints.list.iter().position(|l| l.id == id) else { return false };
        self.bodies.unlink(self.joints.list.swap_remove(i).joint);
        true
    }

    fn tie(&mut self, ends: [ThingId; 2], at: V, axis: Option<V>, stuff: StuffId, area: f32, soft: Option<Soft>) -> u32 {
        let [Some(a), Some(b)] = ends.map(|id| self.things.get(id)) else { return 0 };
        let (Some(one), Some(two)) = (a.body, b.body) else { return 0 };
        if one.with(&two) || (!a.free && !b.free) {
            return 0;
        }
        let Some(joint) = self.bodies.couple(one, two, at, axis, soft.map(|s| s.moment)) else { return 0 };
        self.joints.next += 1;
        let id = self.joints.next;
        let axis = axis.map(|n| a.turned_back(n.into()));
        self.joints.list.push(Link { id, ends, joint, at: a.to_local(at.into()), axis, stuff, area, pull: V::ZERO, soft, flex: None, loose: None });
        id
    }

    /// Two lengths of what bends, as they stand now.
    pub(crate) fn tie_flex(&mut self, ends: [ThingId; 2], at: V, stiff: f32, damp: f32, far: f32) -> u32 {
        let [Some(a), Some(b)] = ends.map(|id| self.things.get(id)) else { return 0 };
        let (Some(one), Some(two)) = (a.body, b.body) else { return 0 };
        let lies = [a, b].map(|th| (th.to_local(at.into()), Rotation::from_array(th.rot).inverse()));
        let (stuff, near) = (a.place.stuff, a.to_local(at.into()));
        let Some(joint) = self.bodies.flex(one, two, [(at, Rotation::IDENTITY); 2], stiff, damp) else { return 0 };
        self.joints.next += 1;
        let id = self.joints.next;
        self.joints.list.push(Link { id, ends, joint, at: near, axis: None, stuff, area: 0., pull: V::ZERO, soft: None, flex: Some(Flex { lies, stiff, damp, far }), loose: None });
        id
    }

    /// The end of a rope so long is not knotted to a thing but lies round it in a loop.
    pub(crate) fn loops(&mut self, rope: ThingId, id: ThingId, long: f32) {
        if let Some(l) = self.joints.list.iter_mut().find(|l| l.ends == [rope, id] && l.soft.is_none() && l.flex.is_none()) { l.loose = Some(Loop { long, tight: false, slack: 0 }); }
    }

    /// A loop that was pulled tight comes off what runs ahead of its rope.
    pub(crate) fn slip_loops(&mut self) {
        for i in (0..self.joints.list.len()).rev() {
            let l = self.joints.list[i];
            let Some(mut o) = l.loose else { continue };
            // Where the other end of the rope is now.
            let (mut first, mut steps) = (l, 0);
            while let Some(k) = self.joints.list.iter().find(|k| k.ends[1] == first.ends[0] && k.stuff == l.stuff && k.soft.is_none() && k.flex.is_none()).filter(|_| steps < 64) {
                (first, steps) = (*k, steps + 1);
            }
            let [Some(a), Some(b)] = [first, l].map(|l| self.thing(l.ends[0]).map(|th| V::from(th.to_world(l.at)))) else { continue };
            let straight = a.distance(b) / o.long;
            o.tight |= straight > TIGHT;
            o.slack = if o.tight && straight < SLACK && self.pulled.is_none_or(|p| p.0 != l.ends[1]) { o.slack + 1 } else { 0 };
            if o.slack > 3 {
                self.joints.list.swap_remove(i);
                self.bodies.unlink(l.joint);
            } else {
                self.joints.list[i].loose = Some(o);
            }
        }
    }

    pub(crate) fn flex(&self, id: u32) -> Option<Flex> {
        self.joints.list.iter().find(|l| l.id == id)?.flex
    }

    /// Does a rope or a pin pull at one of these, with more than so many newtons?
    pub(crate) fn tugs_at(&self, newtons: f32, one: impl Fn(ThingId) -> bool) -> bool {
        let ties = self.joints.list.iter().filter(|l| l.soft.is_none() && l.flex.is_none() && l.ends.iter().any(|&e| one(e)));
        ties.filter_map(|l| self.bodies.load(l.joint)).any(|j| j > newtons * STEP)
    }

    /// The ropes and pins of a thing that goes on in parts: where each is, and at which end of it.
    pub(crate) fn tied_to(&self, id: ThingId) -> Vec<(u32, V)> {
        let all = self.joints.list.iter().filter(|l| l.ends.contains(&id) && l.soft.is_none() && l.flex.is_none());
        all.filter_map(|l| Some((l.id, V::from(self.thing(l.ends[0])?.to_world(l.at))))).collect()
    }

    /// They hold on to the part that is there now.
    pub(crate) fn tie_on(&mut self, ties: Vec<(Link, V)>, from: ThingId, parts: &[ThingId]) {
        for (l, at) in ties {
            let far = |id: &ThingId| self.thing(*id).map_or(f32::INFINITY, |th| V::from(th.nearest(at.into())).distance_squared(at));
            let Some(&part) = parts.iter().min_by(|a, b| far(a).total_cmp(&far(b))) else { continue };
            let ends = l.ends.map(|e| if e == from { part } else { e });
            let axis = l.axis.and_then(|n| Some(V::from(rotate(self.thing(ends[0])?.rot, n))));
            self.tie(ends, at, axis, l.stuff, l.area, None);
        }
    }

    pub(crate) fn untied(&mut self, id: ThingId) -> Vec<(Link, V)> {
        let ties = self.tied_to(id);
        ties.into_iter().filter_map(|(k, at)| {
            let i = self.joints.list.iter().position(|l| l.id == k)?;
            let l = self.joints.list.swap_remove(i);
            self.bodies.unlink(l.joint);
            Some((l, at))
        }).collect()
    }

    /// Supply a length of material. A little slack hangs in a curve. A shorter
    /// length cannot reach: do not stretch it, or pull the ends together for free.
    pub fn rope(&mut self, a: ThingId, b: ThingId, from: [f32; 3], to: [f32; 3], length: f32, radius: f32, stuff: StuffId) -> Vec<ThingId> {
        self.begin();
        let start = V::from(from);
        let chord = V::from(to) - start;
        if a == b
            || self.thing(a).is_none()
            || self.thing(b).is_none()
            || stuff == NONE
            || stuff as usize > self.table.all().len()
            || self.table.get(stuff).phase != Phase::Solid
            || radius <= 0.
            || !radius.is_finite()
            || !length.is_finite()
            || length < 0.02
            || !chord.is_finite()
            || chord.length() < 0.001
            || chord.length() > length + 0.0001
        {
            return Vec::new();
        }
        let n = ((length / 0.4).ceil() as usize).clamp(2, 64);
        let line = chord.normalize();
        let down = (-V::Y + line * line.y).try_normalize().unwrap_or(V::X);
        let point = |i: usize, sag: f32| {
            let u = i as f32 / n as f32;
            start + chord * u + down * (4. * u * (1. - u) * sag)
        };
        let (mut lo, mut hi) = (0., length);
        if length > chord.length() + 1e-5 {
            for _ in 0..20 {
                let sag = (lo + hi) * 0.5;
                let actual = (0..n).map(|i| point(i, sag).distance(point(i + 1, sag))).sum::<f32>();
                if actual > length {
                    hi = sag
                } else {
                    lo = sag
                }
            }
        }
        let mut parts = Vec::with_capacity(n);
        let mut last = a;
        let area = PI * radius * radius;
        for i in 0..n {
            let (p, q) = (point(i, lo), point(i + 1, lo));
            let axis = q - p;
            let id = self.add(Spec {
                cast: Default::default(),
                pos: ((p + q) * 0.5).into(),
                rot: Rotation::from_rotation_arc(V::Y, axis.normalize()).to_array(),
                shape: Shape::Rod { r: radius, half: 0.5 * axis.length() },
                stuff,
                held: false,
                vessel: 0.,
                water: 0.,
                assembly: 0,
            });
            self.things.born.push((id, id));
            self.tie([last, id], p, None, stuff, area, None);
            if let Some(body) = self.thing(id).and_then(|th| th.body) {
                self.bodies.chained(body);
                self.bodies.thin(body);
            }
            parts.push(id);
            last = id;
        }
        self.tie([last, b], to.into(), None, stuff, area, None);
        parts
    }

    pub(crate) fn untie(&mut self, id: ThingId) {
        let mut i = 0;
        while i < self.joints.list.len() {
            if self.joints.list[i].ends.contains(&id) {
                self.bodies.unlink(self.joints.list.swap_remove(i).joint);
            } else {
                i += 1
            }
        }
    }

    /// Losing a companion, or coming loose, can change a part's body.
    pub(crate) fn bind_again(&mut self) {
        self.joints.list.retain_mut(|l| {
            if self.bodies.load(l.joint).is_some() {
                return true;
            }
            let [Some(a), Some(b)] = l.ends.map(|id| self.things.get(id)) else { return false };
            let (Some(one), Some(two)) = (a.body, b.body) else { return false };
            let axis = l.axis.map(|n| V::from(rotate(a.rot, n)));
            if let Some(f) = &l.flex {
                let lies = [(a, f.lies[0]), (b, f.lies[1])].map(|(th, (at, turn))| (V::from(th.to_world(at)), Rotation::from_array(th.rot) * turn));
                let Some(joint) = self.bodies.flex(one, two, lies, f.stiff, f.damp) else { return false };
                l.joint = joint;
                return true;
            }
            // What is left of a hold does not hold any longer where nothing hangs on it.
            if l.soft.is_some() && !a.free && !b.free { return false; }
            let Some(joint) = self.bodies.couple(one, two, a.to_world(l.at).into(), axis, l.soft.map(|s| s.moment)) else { return false };
            l.joint = joint;
            true
        })
    }

    /// Apply the other side of each constraint to what is still standing.
    /// Do not charge the moving end twice: its solver already applied this impulse.
    pub(crate) fn bear_joints(&mut self) {
        let out = &mut self.joints.reactions;
        out.clear();
        for l in &mut self.joints.list {
            let [Some(a), Some(b)] = l.ends.map(|id| self.things.get(id)) else { continue };
            let Some(now) = self.bodies.reaction(l.joint) else { continue };
            // The further it is bent the less keeps it from bending on: in the end it swings by a few fibres.
            if let Some(s) = l.soft {
                let left = 1. - s.bent(Rotation::from_array(a.rot), Rotation::from_array(b.rot)).min(1.);
                self.bodies.slacken(l.joint, s.moment * left * left);
            }
            l.pull += (now - l.pull) * (STEP / KNOCK);
            let f = l.pull;
            let at = V::from(a.to_world(l.at));
            // A sling carries a loose assembly through the part it is tied
            // to. Record that load for the joins only, never as a second push.
            for (part, pull) in [(a, f), (b, -f)] {
                if part.free {
                    self.bearing.apply(part.id, pull, (at - V::from(part.pos)).cross(pull));
                }
            }
            if a.free == b.free {
                continue;
            }
            let (standing, force) = if a.free { (b, -f) } else { (a, f) };
            // A foot stands what is bent over it.
            if l.flex.is_some() { continue; }
            if force.length_squared() > 2500. { self.tugs.push((standing.id, at, force)); }
            let arm = at - V::from(standing.pos);
            let k = standing.id as usize;
            if k >= out.len() {
                out.resize(k + 1, (V::ZERO, V::ZERO));
            }
            out[k].0 += force;
            out[k].1 += arm.cross(force);
        }
        let last = &mut self.fields.reactions;
        if out.len() != last.len()
            || out
                .iter()
                .zip(last.iter())
                .any(|((f, t), (a, b))| f.distance(*a) > 1. + 0.02 * f.length() || t.distance(*b) > 1. + 0.02 * t.length())
        {
            self.holds.forces_changed(last, out);
            std::mem::swap(out, last);
        }
    }

    /// Whether both of these still have something of themselves where they are joined, a place in the frame of the first. A join
    /// is gone with the material it was in.
    pub(crate) fn reaches(&self, [a, b]: [ThingId; 2], at: [f32; 3]) -> Option<bool> {
        let (a, b) = (self.thing(a)?, self.thing(b)?);
        let at = a.to_world(at);
        Some([a, b].iter().all(|th| V::from(th.nearest(at)).distance(at.into()) < FRAYS))
    }

    /// Only the most overloaded knot goes first. Once it gives the next one
    /// no longer carries that load.
    pub(crate) fn tension(&mut self) {
        if let Some(i) = self.joints.list.iter().position(|l| l.soft.is_some() && self.reaches(l.ends, l.at) == Some(false)) { self.snap_knot(i, 0.); }
        let mut worst = 1.;
        let mut snapped = None;
        for (i, l) in self.joints.list.iter().enumerate() {
            if l.axis.is_some() && l.soft.is_none() || l.flex.is_some() {
                continue;
            }
            let Some(j) = self.bodies.load(l.joint) else { continue };
            let sound = l.ends.into_iter().filter_map(|n| self.thing(n)).map(|t| if t.spent { 0. } else { t.sound() }).fold(1., f32::min);
            let strength = self.table.get(l.stuff).strong * l.area * sound;
            let ratio = match (l.soft, l.ends.map(|n| self.thing(n))) {
                // What is left of a hold jerks and rattles: it is what goes on pulling that parts it, or being bent too far.
                // Pressed together the two bear on each other.
                (Some(s), [Some(a), Some(b)]) => {
                    let face = V::from(rotate(a.rot, s.face));
                    let pressed = (-l.pull.dot(face)).max(0.);
                    let rest = (l.pull + face * pressed).length() + pressed * self.table.get(l.stuff).strong / self.table.get(l.stuff).press.max(1e-3);
                    (rest / (strength * 1000.).max(1e-6)).max(s.bent(Rotation::from_array(a.rot), Rotation::from_array(b.rot)))
                }
                _ => j / (strength * 1000. * STEP).max(1e-6),
            };
            if ratio > worst || strength <= 0. {
                worst = ratio;
                snapped = Some((i, strength));
            }
        }
        if let Some((i, strength)) = snapped {
            self.snap_knot(i, strength);
        }
    }

    fn snap_knot(&mut self, i: usize, strength: f32) {
        let l = self.joints.list.swap_remove(i);
        self.bodies.unlink(l.joint);
        if let Some(t) = self.thing(l.ends[0]) {
            self.events.push(Event { what: What::Snap, at: t.to_world(l.at), stuff: l.stuff, size: strength / 3. });
        }
    }

    /// A cut exactly between two lengths can miss both solid sections.
    pub(crate) fn cut_knots(&mut self, reach: &crate::cuts::Reach, out: &mut Cut) {
        let (at, n) = (reach.at, reach.n);
        for i in (0..self.joints.list.len()).rev() {
            let l = self.joints.list[i];
            if out.left <= 0. {
                break;
            }
            if l.axis.is_some() {
                continue;
            }
            let [Some(a), Some(b)] = l.ends.map(|id| self.thing(id)) else { continue };
            let d = V::from(a.to_world(l.at)) - at;
            if reach.off(at + d) > 0. || d.dot(n).abs() > 1e-5 || n.dot(V::from(a.pos) - at) * n.dot(V::from(b.pos) - at) >= 0. {
                continue;
            }
            let need = l.area * self.table.get(l.stuff).rigidity * a.sound().min(b.sound());
            let spent = out.left.min(need);
            out.spent += spent;
            out.left -= spent;
            out.depth = if need > 0. { spent / need } else { 1. };
            out.area += l.area;
            for id in l.ends {
                self.things.get_mut(id).unwrap().place.add_heat(&self.table, 0.5 * spent);
            }
            if spent < need {
                self.joints.list[i].area *= 1. - out.depth;
                break;
            }
            self.snap_knot(i, l.area * self.table.get(l.stuff).strong);
            out.snapped += 1;
        }
    }

    /// A thin board offers a different area to a stream along each of its axes.
    /// Use the speed there, so a moving board cannot take more from the stream
    /// once it has caught up. Work can go back into the fluid as well.
    pub(crate) fn flow_on(&self, th: &Thing) -> V {
        let Some(i) = self.ground.at(th.pos[0], th.pos[2]) else { return V::ZERO };
        let (x, z) = self.air.wind_at(i);
        let wind = V::new(x, 0., z);
        let mut under = 0.;
        let (mut run, mut dense) = (V::ZERO, 0.);
        if let Some(b) = th.bath {
            dense = b.dense;
            let h = th.tall();
            under = ((b.top - th.base()) / (2. * h).max(0.01)).clamp(0., 1.);
            run = V::new(b.run[0], 0., b.run[1]);
        }
        let mut force = th.air_load(wind - V::from(th.vel), 1. - under, 0.);
        if under == 0. { return force; }
        let [x, y, z] = th.shape.fronts();
        let mass = th.mass();
        for (axis, area) in [(V::X, x), (V::Y, y), (V::Z, z)] {
            let n = V::from(rotate(th.rot, axis.into()));
            let along = n.dot(run - V::from(th.vel));
            let pressure = along * (0.5 * dense * area * along.abs()).min(0.5 * mass / STEP);
            force += n * (pressure * under);
        }
        force
    }
}
