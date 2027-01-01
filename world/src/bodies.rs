//! Motion: how things fall, roll, rest and hit. A thin layer over the rapier physics library, so that the
//! rest of the world never sees it: things go in with a shape and a mass, poses and touches come out.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, Once};

use rapier3d::prelude::*;
use rayon::prelude::*;
use rapier3d::parry::shape::HeightFieldFlags;

use crate::cuts::Cleft;
use crate::facet::Faceted;
use crate::ground::Ground;
use crate::things::{Shape, Slots, Thing, ThingId};

mod beds;
#[cfg(test)]
mod rain;

/// Seconds between two steps of motion.
pub const STEP: f32 = 1.0 / 60.0;
/// Metres a loose thing may be in the ground before it is set back on it.
const SUNK: f32 = 0.02;
/// What ropes go through: leaves, straw.
const YIELDS: Group = Group::GROUP_1;
/// Rounds more in which a chain of joins is worked out.
const CHAINED: usize = 12;
/// Radians per second from which on what is left of a hold resists being bent with all it has. And how such a joint is told
/// from a rope or a hinge.
const BENDS: f32 = 0.2;
const SOFT: u128 = 1;
/// A joint of a body (`folk.rs`).
const LIMB: u128 = 2;
/// What rubble that lies on something can stir by for ever: it sinks into one face, is set back out of it by as
/// much as `SUNK`, and into the next. Within this it has got nowhere.
const ASTIR: f32 = 0.05;
/// Metres per second. Going into the ground faster than this, a thing is landing; slower, it lies there.
const LANDS: f32 = 0.5;
/// The share of what a lying thing has sunk too deep that it is eased back by in one step.
const EASED: f32 = 0.5;
/// How upright a thing must stand (the cosine of its lean) for what it has in the ground to be left out
/// of its shape, and the share of its length that is left to it at the least.
const STANDS: f32 = 0.7;
const STUMP: f32 = 0.3;
/// What the ground's own collider is marked with, and the walls at its edges. A thing's is its id plus
/// one in the low quarter, see `tag`.
const SOIL: u128 = 0;
const WALL: u128 = 1 << 64;
/// Half as long as this, metres, and the walls at the edges do not hold it: a giant comes in over them and goes out.
const GIANT: f32 = 6.;
/// In the broad phase, but not part of the world yet. A zero low word
/// leaves these out of the hand and every other query using `thing`.
const WAITING: u128 = 2 << 64;
/// Metres per second a thing may go with nothing to account for it: what eases things out of each other
/// when they lie in one another, and no faster however long that takes.
const EASE: f32 = 0.5;
/// Seconds after which what has got nowhere in a heap is at rest there; how many touch each other to be a heap; and how
/// much of its speed a tenth of a second of grinding on its neighbours leaves what is slow in one.
const SETTLES: f32 = 1.;
const HEAP: usize = 8;
/// The speed the library lets what was put to rest be shifted by and still sleep.
const LAID: f32 = 1000.;
const GRINDS: f32 = 0.8;
/// Seconds without anything fast in it after which it leaves less and less, and after twice as many nothing.
const HALTS: f32 = 2.5;
/// Metres per second under which a thing only creeps. What is out of balance by as much as one can see is faster within a
/// second.
const CREEPS: f32 = 0.05;
/// Metres a piece wedged in a heap may be thrown to and fro and still have got nowhere.
const RATTLES: f32 = 0.06;
/// Metres. Two things deeper in each other than this when one of them comes loose, or comes to be, were
/// built so (a log notched over another, a beam let into a wall): that is room they keep in each other.
const NOTCH: f32 = 0.02;
/// The share of its speed a thing may come back with from what it ran into, and metres per second it
/// may come back with besides: nothing in this world is springy.
const BOUNCE: f32 = 0.1;
const REBOUND: f32 = 0.5;
/// The share of what bears it that holds back a thing that rolls: a ball set going on the flat comes to lie.
const ROLLS: f32 = 0.01;

/// The handles of one thing inside the physics library. Things that move as one share a body there.
#[derive(Clone, Copy, Debug)]
pub struct Body {
    body: RigidBodyHandle,
    collider: ColliderHandle,
}

pub(crate) type Joint = ImpulseJointHandle;

impl Body {
    /// True when the two move as one.
    pub fn with(&self, other: &Body) -> bool {
        self.body == other.body
    }

    /// The same for all that move as one.
    pub(crate) fn key(&self) -> (u32, u32) {
        self.body.into_raw_parts()
    }
}

/// The state a released piece inherits if no impulse reached it.
/// Parts split at their current pose. Bring only their offset from the
/// current centre back to the orientation at the start of the step.
#[derive(Clone, Copy)]
pub(crate) struct Unhindered {
    centre: Vector,
    back: Rotation,
    velocity: Vector,
    pub spin: Vector,
}

impl Unhindered {
    pub fn at(self, point: Vector) -> Vector {
        let arm = self.back * (point - self.centre);
        self.velocity + self.spin.cross(arm)
    }
}

/// Two things pressing on each other during one step of motion, or a thing and the ground (`None`).
#[derive(Clone, Copy, Debug)]
pub struct Touch {
    pub a: Option<ThingId>,
    pub b: Option<ThingId>,
    /// How fast the two faces approached each other there before this step.
    pub closing: f32,
    /// Convert the speed here to a speed of the whole of equal impact energy.
    pub share: f32,
    /// Centre of the contact pressure in the world.
    pub at: [f32; 3],
    /// Newton-seconds that passed between them in this step.
    pub impulse: f32,
    /// The way `b` was pushed (unit vector); `a` was pushed the other way.
    pub dir: [f32; 3],
}

/// How a body went into a step of motion: how fast at its middle, how it turned, where that middle was,
/// the energy of its motion (joules), the speed its weight and what pushes it steadily can add in the
/// step, and which way they pull it; the work what it touches does on it in the step
/// (joules), and the fastest any of that came on where it touched (metres per second).
#[derive(Clone, Copy)]
struct Went {
    step: u64,
    /// How it lay, also if it slept: where two touched is where they were then, not where the step took them.
    pose: Pose,
    vel: Vector,
    spin: Vector,
    mid: Vector,
    energy: f32,
    gain: f32,
    pull: Vector,
    work: f32,
    fast: f32,
    /// Upward contact impulse this step, excluding buoyancy and the hand.
    support: f32,
    /// Metres per second that all but its weight and the fields took from it in the step, where a field pulled at it.
    held: Vector,
}

/// What the solver put between two bodies in a step, or a body and what stands (`FIRM`).
struct Link {
    ends: [usize; 2],
    /// The way the first end pushes the second.
    way: Vector,
    push: f32,
    /// How much of that each end has to give.
    given: [f32; 2],
    /// How fast each end came on at the other there.
    came: [f32; 2],
    high: f32,
    /// Its place among the touches told of.
    touch: usize,
}

/// A knock passed on within one step.
struct Transfer {
    to: RigidBodyHandle,
    from: RigidBodyHandle,
    /// By which link.
    link: usize,
    /// How much faster the pusher goes there now than it came, and how fast.
    faster: f32,
    speed: f32,
}

const FIRM: usize = usize::MAX;
/// Down and up through a heap, how often what presses on what is added up.
const SWEEPS: usize = 8;
/// A push is taken for what the solver says up to this many times what the two have to give.
const OWNS: f32 = 1.5;

/// What is loose, by where it is as a step begins, for what flies fast through that step: by squares of `SQUARE` metres, and
/// what is wider than `BROAD` apart. Each with how far it reaches from its middle.
#[derive(Default)]
struct Mobile {
    at: HashMap<[i32; 2], Vec<(ColliderHandle, f32)>>,
    broad: Vec<(ColliderHandle, f32)>,
}
const SQUARE: f32 = 4.;
const BROAD: f32 = 2.;
/// Metres that what is hit in a step may have gone from where it was at its beginning.
const THROWN: f32 = 3.;

impl Mobile {
    /// All that can be within so far of there.
    fn near(&self, at: Vector, far: f32) -> impl Iterator<Item = &(ColliderHandle, f32)> {
        let far = far + BROAD + THROWN;
        let span = move |x: f32| ((x - far) / SQUARE).floor() as i32..=((x + far) / SQUARE).floor() as i32;
        self.broad.iter().chain(span(at.z).flat_map(move |z| span(at.x).map(move |x| [x, z])).filter_map(|k| self.at.get(&k)).flatten())
    }
}

/// What a crumbled piece lies on (none: the ground), the point of that in its own frame, and where that point was.
pub(crate) type Lying = (Option<ThingId>, [f32; 3], [f32; 3]);

/// What bears something: the part, the point of it that does, in its own frame, and where that point was.
type On = (ColliderHandle, Vector, Vector);

fn bears(all: &ColliderSet, part: ColliderHandle, at: Vector) -> On {
    let pose = all[part].position();
    (part, pose.rotation.inverse() * (at - pose.translation), at)
}

/// It is still there, and where it was.
fn there(all: &ColliderSet, &(part, local, was): &On) -> bool {
    all.get(part).is_some_and(|c| (c.position().rotation * local + c.position().translation).distance_squared(was) <= SUNK * SUNK)
}

/// The body of something that has broken past holding together: what stopped it last, and how long it has kept still.
struct Rubble {
    body: RigidBodyHandle,
    on: Option<On>,
    /// When that last stopped it.
    met: u64,
    rest: Rest,
}

/// What a piece of rubble came to: the part, a point of its face, the way that looks, and how far the piece is beyond it.
type Met = (ColliderHandle, (Vector, Vector, f32));

/// Rubble has corners: it bites into what it falls on, whatever the two are.
const BITES: f32 = 1.5;
/// Seconds rubble has to get nowhere until it lies.
const CALM: f32 = 0.6;
/// Metres in a step. For what gets on less only the way it is pulled is looked at.
const GETS_ON: f32 = 0.02;
/// Up to so many pieces of rubble are looked after by one thread.
const ALONE: usize = 160;

/// A load at rest against a stop may still rock back and forth within the
/// contact solver's tolerance. Remember its pose, not only the last velocity.
struct Rest {
    since: u64,
    last: u64,
    pose: Pose,
    /// Metres per second squared its fastest end had when it was last looked at, if it was borne and slow.
    quick: f32,
    /// Since when it has been slow, and when it last was fast.
    slow: u64,
    fast: u64,
}

impl Rest {
    /// Upper bound on how far any corner could have moved since the
    /// start of this spell at rest, including rotation about the centre.
    fn still(&mut self, b: &RigidBody, now: u64, interval: u64, within: f32, long: f32) -> bool {
        let pose = *b.position();
        let drift = strays(&self.pose, &pose, b);
        if self.last + interval != now {
            // It slept, or was away: what it did before that tells nothing.
            (self.slow, self.fast, self.quick) = (now, now, 0.);
        }
        if self.last + interval != now || drift > within {
            self.since = now;
            self.pose = pose;
        }
        self.last = now;
        (now - self.since) as f32 * STEP >= long
    }
}

impl Went {
    /// What slept, or was not there yet: it goes into the step with nothing.
    fn still(step: u64) -> Went {
        Went { step, pose: Pose::IDENTITY, vel: Vector::ZERO, spin: Vector::ZERO, mid: Vector::ZERO, energy: 0.0, gain: 9.81 * STEP, pull: Vector::Y * (-9.81 * STEP), work: 0.0, fast: 0.0, support: 0.0, held: Vector::ZERO }
    }

    /// Metres per second a body of this weight has behind it to press on something that way: its own going
    /// and turning any way, its weight and the fields the way they pull it and across that, never back.
    fn behind(&self, mass: f32, way: Vector) -> f32 {
        let (all, along) = (self.pull.length_squared(), self.pull.dot(way));
        (2. * self.energy / mass).sqrt() + if along > 0. { all.sqrt() } else { (all - along * along).max(0.).sqrt() }
    }

    /// The most motion a body of this weight may come out of the step with (joules), and the most of it
    /// that may be its going, or its turning: as much as going at the fastest of what pushed it, or at
    /// what it had and gained by its weight.
    fn may(&self, mass: f32) -> (f32, f32) {
        let was = self.vel.length();
        let floor = 0.5 * mass * EASE * EASE;
        let whole = (self.energy + self.work + 0.5 * mass * (crate::math::square(was + self.gain) - was * was)).max(floor);
        let top = ((2.0 * self.energy / mass).sqrt() + self.gain).max(self.fast);
        (whole, (0.5 * mass * top * top).max(floor))
    }

    /// True when a body came out of the step with no more than `may` gives it.
    fn sound(&self, body: &RigidBody) -> bool {
        let mass = body.mass().max(0.05);
        let (whole, part) = self.may(mass);
        let (has, going) = (body.kinetic_energy(), 0.5 * mass * body.linvel().length_squared());
        has <= whole * 1.001 && going <= part * 1.001 && has - going <= part * 1.001
    }
}

/// A shallow bowl, centred where the round part was laid in the soil.
/// Its slope takes speed out of something rolling up the side.
struct Hollow {
    at: Vector,
    depth: f32,
}

impl Hollow {
    fn floor(&self, p: Vector) -> (f32, Vector) {
        let slope = (p - self.at).with_y(0.) / (2. * self.depth);
        (self.depth * (1. - slope.length_squared()).max(0.), slope)
    }
}

/// Changing a collider wakes everything on it. Neighbouring patches share
/// one row of samples but never a triangle. The walls still span the map.
pub(crate) const PATCH: usize = 16;
/// Metres one column of the floor of a hollow stands over the next at the most, as a rule.
const STEPS: f32 = 0.45;
/// Friction of a face a blade has just left. Under seven degrees nothing slides on it by itself.
pub(crate) const SLICK: f32 = 0.12;
/// Metres off the plane of a cut in which an edge that catches on another is only the two faces meeting.
const LIP: f32 = 0.04;

#[derive(Default)]
struct Floor {
    handles: Vec<ColliderHandle>,
    cols: usize,
    cell: f32,
    /// Where the walls stand: the least and greatest x and z anything loose can have.
    edge: [Vector; 2],
    /// The skin of the hollows in each patch, and where they are.
    skins: HashMap<usize, ColliderHandle>,
    caves: crate::hollows::Caves,
}

impl Floor {
    fn shape(g: &Ground, col: usize, row: usize) -> (SharedShape, Vector) {
        let (x, z) = (col * PATCH, row * PATCH);
        let (w, h) = (PATCH.min(g.w - 1 - x), PATCH.min(g.h - 1 - z));
        let heights = Array2::from_fn(h + 1, w + 1, |j, i| g.height[(z + j) * g.w + x + i]);
        let size = Vector::new(w as f32 * g.cell, 1., h as f32 * g.cell);
        let middle = Vector::new((x as f32 + 0.5) * g.cell + size.x * 0.5, 0.,
                                 (z as f32 + 0.5) * g.cell + size.z * 0.5);
        let mut field = rapier3d::parry::shape::HeightField::with_flags(heights, size, HeightFieldFlags::FIX_INTERNAL_EDGES);
        // Where a hollow comes out the skin of that is the ground.
        if let Some(shell) = g.land.shells.get(&(row * (g.w - 1).div_ceil(PATCH) + col)) {
            for &i in &shell.mouths {
                let (cx, cz) = (i % g.w - x, i / g.w - z);
                if cx < w && cz < h { field.set_cell_status(cz, cx, rapier3d::parry::shape::HeightFieldCellStatus::CELL_REMOVED); }
            }
        }
        (SharedShape::new(field), middle)
    }

    fn below(&self, p: Vector) -> Option<ColliderHandle> {
        if self.handles.is_empty() { return None; }
        let index = |v: f32| ((v / self.cell - 0.5) as usize) / PATCH;
        let col = index(p.x).min(self.cols - 1);
        let row = index(p.z).min(self.handles.len() / self.cols - 1);
        Some(self.handles[row * self.cols + col])
    }
}

/// The room things have in each other: what was built into something else (a log notched over another,
/// a beam let into a wall) is not pushed out of it when it comes loose. For two things, the lower id
/// first, the metres they may be in each other.
#[derive(Default)]
struct Room {
    /// Faces sharing an analytic support reaction cannot also get one from the solver.
    seated: Vec<u32>,
    of: HashMap<(ThingId, ThingId), f32>,
    /// Parts put in as loose since the last step: how deep they are in what they touch is measured once.
    fresh: HashSet<ColliderHandle>,
    /// A freshly split edge may already fit tightly, even in a shallow notch.
    shards: HashSet<ColliderHandle>,
    /// Small overlaps matter only where two fixed faces oppose each other.
    tight: Mutex<Vec<(ThingId, ThingId, Vector, f32)>>,
    /// Depth of the hollow in the soil under a loose round part, until lifted clear.
    hollow: HashMap<ColliderHandle, Hollow>,
    /// The faces a blade left on a part a short while ago.
    cloven: HashMap<ColliderHandle, Vec<Cleft>>,
    /// Blocks just cut out of the ground: which way the cut faces, and up to which step. The samples of the
    /// ground run aslant up to the sides of the hole, half a cell into the block.
    hewn: HashMap<ColliderHandle, (Vector, u64)>,
    /// Pieces that just broke out of a hole they still fill, and up to which step they do not catch on its sides.
    flung: HashMap<ColliderHandle, u64>,
    /// Giants on their way: the ground bears them, and does not stop them sideways.
    giants: HashSet<ColliderHandle>,
    /// What was measured during a step.
    found: Mutex<Vec<((ThingId, ThingId), f32)>>,
    /// Things that ceased to be since the last step.
    gone: Vec<ThingId>,
    /// Whose body a thing is a part of, by its number: 0 of none. Such parts go through each other.
    kin: Vec<u32>,
    /// Of those the ones that do not catch on what stands still, as long as the whole is on its feet; and who is.
    feet: Slots,
    stands: Slots,
}

impl Room {
    fn kin(&self, id: Option<ThingId>) -> u32 {
        id.and_then(|id| self.kin.get(id as usize).copied()).unwrap_or(0)
    }

    /// A leg of somebody on his feet: the rest of him is carried over what lies there (`folk.rs`).
    fn strides(&self, id: Option<ThingId>) -> bool {
        id.is_some_and(|id| self.feet.has(id)) && self.stands.has(self.kin(id))
    }

    fn forget_cuts(&mut self, part: ColliderHandle) {
        self.cloven.remove(&part);
        self.hewn.remove(&part);
        self.flung.remove(&part);
    }

    /// Whether a face of the ground is only the side of the hole a block is just leaving: neither the cut
    /// it slides on nor level ground it comes down on.
    fn beside(&self, part: ColliderHandle, face: Vector) -> bool {
        self.hewn.get(&part).is_some_and(|c| face.dot(c.0).abs() < 0.97 && face.y.abs() < 0.97)
    }

    /// Where the two sides of one cut meet: the way out of the first into the second, a point of the cut, and
    /// the same of the second's face.
    fn cut(&self, all: &ColliderSet, one: ColliderHandle, two: ColliderHandle) -> Option<[Vector; 4]> {
        let (p, q) = (self.cloven.get(&one)?, self.cloven.get(&two)?);
        let world = |h: ColliderHandle, c: &Cleft| {
            let pose = all[h].position();
            (pose.rotation * c.n, pose.rotation * (c.n * c.d) + pose.translation)
        };
        // Both in the order they were cut.
        let (mut i, mut j) = (0, 0);
        while i < p.len() && j < q.len() {
            match p[i].cut.cmp(&q[j].cut) {
                std::cmp::Ordering::Less => i += 1,
                std::cmp::Ordering::Greater => j += 1,
                std::cmp::Ordering::Equal => {
                    let ((n, at), (m, on)) = (world(one, &p[i]), world(two, &q[j]));
                    if n.dot(m) < -0.9 { return Some([n, at, -m, on]); }
                    (i, j) = (i + 1, j + 1);
                }
            }
        }
        None
    }
}

impl PhysicsHooks for Room {
    // During extraction the side of the hole is already excluded by
    // beside(). Skip the terrain query only when even the slowest point
    // is separating along every admissible supporting normal.
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        let colliders = context.colliders;
        if colliders[context.collider1].user_data == WAITING || colliders[context.collider2].user_data == WAITING {
            return None;
        }
        if !self.kin.is_empty() {
            let [a, b] = [context.collider1, context.collider2].map(|c| thing(&colliders[c]));
            if self.kin(a) != 0 && self.kin(a) == self.kin(b) { return None; }
            let still = |c: ColliderHandle| colliders[c].parent().and_then(|h| context.bodies.get(h)).is_none_or(|b| b.is_fixed());
            if self.strides(a) && still(context.collider2) || self.strides(b) && still(context.collider1) { return None; }
        }
        for (wall, part) in [(context.collider1, context.collider2), (context.collider2, context.collider1)] {
            if colliders[wall].user_data == WALL {
                let long = colliders[part].shape().compute_local_aabb().half_extents().max_element();
                return (long < GIANT).then_some(SolverFlags::COMPUTE_RIGID_IMPULSES);
            }
        }
        let (part, soil) = if colliders[context.collider1].user_data == SOIL {
            (context.collider2, context.collider1)
        } else {
            (context.collider1, context.collider2)
        };
        if colliders[soil].user_data == SOIL && self.hewn.get(&part).is_some_and(|c| c.0 == Vector::Y) {
            if let Some(b) = colliders[part].parent().and_then(|h| context.bodies.get(h)) {
                let v = b.linvel();
                let slowest = v.y * 0.97 - 0.244 * (v.x * v.x + v.z * v.z).sqrt()
                    - b.angvel().length() * b.mass_properties().max_extent();
                if slowest > 0. && b.user_force().y > 9.81 * b.mass() {
                    return None;
                }
            }
        }
        Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
    }

    fn modify_solver_contacts(&self, context: &mut ContactModificationContext) {
        let ids = (context.colliders.get(context.collider1).and_then(thing), context.colliders.get(context.collider2).and_then(thing));
        let (Some(a), Some(b)) = ids else {
            if !self.hollow.is_empty() || !self.hewn.is_empty() || !self.giants.is_empty() {
                let (soil, part) = if ids.0.is_none() { (context.collider1, context.collider2) } else { (context.collider2, context.collider1) };
                if context.colliders[soil].user_data != SOIL { return; }
                if self.giants.contains(&part) {
                    if let Some(touch) = context.rigid_mut() {
                        let n = *touch.normal;
                        if n.y.abs() < 0.3 { touch.solver_contacts.clear(); }
                        *touch.normal = Vector::Y * n.y.signum();
                        for c in touch.solver_contacts.iter_mut() { c.dist *= n.y.abs(); }
                    }
                    return;
                }
                if self.hewn.contains_key(&part) {
                    if let Some(touch) = context.rigid_mut() {
                        let (side, down) = (self.beside(part, *touch.normal), touch.normal.y.abs() >= 0.97);
                        if side { touch.solver_contacts.clear(); }
                        if !down || self.hewn[&part].0.y >= 0.97 { *touch.friction = SLICK; }
                    }
                    return;
                }
                let Some(h) = self.hollow.get(&part) else { return };
                let (depth, slope) = h.floor(context.colliders[part].position().translation);
                if let Some(touch) = context.rigid_mut().filter(|_| depth > 0.) {
                    let n = *touch.normal;
                    *touch.normal = (n - slope * n.y).normalize_or_zero();
                    for c in touch.solver_contacts.iter_mut() {
                        c.dist = (c.dist + depth) * n.dot(*touch.normal);
                    }
                }
            }
            return;
        };
        let stack = self.seated.get(a as usize);
        if stack.is_some_and(|&i| i != 0) && stack == self.seated.get(b as usize) {
            if let Some(touch) = context.rigid_mut() { touch.solver_contacts.clear(); }
            return;
        }
        if !self.flung.is_empty() && [context.collider1, context.collider2].iter().any(|c| self.flung.contains_key(c)) {
            if let Some(touch) = context.rigid_mut() { *touch.friction = 0.; }
        }
        if let Some([n, at, m, on]) = self.cut(context.colliders, context.collider1, context.collider2) {
            if let Some(touch) = context.rigid_mut() {
                *touch.friction = SLICK;
                // Edges that only just overlap would stop each other sideways: there it slides on as well.
                if touch.normal.dot(n) < 0.9 {
                    let gap = |c: &SolverContact| {
                        let q = (c.anchor1 + c.anchor2) * 0.5;
                        (q - at).dot(n) - (q - on).dot(m)
                    };
                    if touch.solver_contacts.iter().all(|c| gap(c).abs() < LIP) {
                        *touch.normal = n;
                        for c in touch.solver_contacts.iter_mut() {
                            c.dist = gap(c);
                        }
                    }
                }
            }
            return;
        }
        let key = (a.min(b), a.max(b));
        let new = self.fresh.contains(&context.collider1) || self.fresh.contains(&context.collider2);
        let mut room = self.of.get(&key).copied().unwrap_or(0.0);
        if !new && room <= 0.0 {
            return;
        }
        // A slow shard already let into a fixed wall keeps its shallow
        // groove. A flying edge striking a moving neighbour still hits.
        let fixed = |h: Option<RigidBodyHandle>| h.is_some_and(|b| context.bodies[b].is_fixed());
        let shard = if self.shards.contains(&context.collider1) && fixed(context.rigid_body2) {
            Some((a, b, 1.))
        } else if self.shards.contains(&context.collider2) && fixed(context.rigid_body1) {
            Some((b, a, -1.))
        } else { None };
        let Some(touch) = context.rigid_mut() else { return };
        if new {
            let deep = touch.solver_contacts.iter().map(|c| -c.dist).fold(0.0f32, f32::max);
            if deep > 0.001 {
                if let Some((part, wall, sign)) = shard {
                    if let Ok(mut tight) = self.tight.lock() {
                        tight.push((part, wall, *touch.normal * sign, deep));
                    }
                }
            }
            if deep > NOTCH && deep > room {
                room = deep;
                if let Ok(mut found) = self.found.lock() {
                    found.push((key, deep));
                }
            }
        }
        if room > 0.0 {
            for c in touch.solver_contacts.iter_mut() {
                c.dist += room;
            }
        }
    }
}

pub struct Bodies {
    dynamic: Slots,
    phys: PhysicsWorld,
    floor: Floor,
    /// Shapes the ray can meet before the next update of the spatial index.
    unindexed: Vec<ColliderHandle>,
    /// Moving targets can fly into a path from outside its bounding box.
    mobile: Mobile,
    /// Bodies that were given a force for the coming step.
    forced: Vec<RigidBodyHandle>,
    fields: Vec<(RigidBodyHandle, Vector, Vector, f32)>,
    /// Steps of motion so far, and how every body awake went into the last of them.
    steps: u64,
    went: Vec<Went>,
    /// Knocks passed on within the last step.
    passed: Vec<Transfer>,
    room: Room,
    /// What pushes steadily at a body, and those it pushes at in this step.
    leans: HashMap<RigidBodyHandle, Leaning>,
    leaning: Vec<RigidBodyHandle>,
    /// Parts whose weight varies. Keep their inertia on the body, separate from the contact shapes.
    varying: HashMap<ColliderHandle, MassProperties>,
    reweigh: Vec<RigidBodyHandle>,
    /// What bodies of many parts weigh, once somebody asked, until one of the parts goes or weighs something else.
    hefts: std::cell::RefCell<HashMap<RigidBodyHandle, f32>>,
    /// Some of those lost a part.
    parted: bool,
    resting: HashMap<RigidBodyHandle, Rest>,
    rocking: HashMap<RigidBodyHandle, Rest>,
    balance: HashMap<RigidBodyHandle, Vector>,
    /// What has broken past holding together (see `crumble`): adrift, or lying on something.
    rubble: Vec<Rubble>,
    beds: beds::Beds,
    /// So many move at once as what they are (see `beds`).
    pub(crate) most: usize,
    sharing: crate::sharing::Sharing,
}

impl Default for Bodies {
    fn default() -> Self {
        Bodies::new()
    }
}

/// The threads that parts of a step are shared out to: three at the most, which leaves a fast core to the
/// picture, as each part of a step waits for the slowest. However many there are, the outcome is the same to the
/// last bit. `PW_THREADS` sets another number, to check just that. `first`: what each of them does before anything
/// else; the game tells the machine there that a picture is waiting for it. Whoever asks first has his way.
///
/// A step itself is never taken on one of them. The library hands work on and then waits for it, holding its
/// thread; rayon is sure to wake somebody only for work that comes from outside its threads. Handed on by one of
/// them it could lie there with everybody asleep, for ever.
pub fn crew(first: fn()) {
    static CREW: Once = Once::new();
    CREW.call_once(|| {
        let _ = crate::sums::FIRST.set(first);
        let asked = std::env::var("PW_THREADS").ok().and_then(|n| n.parse().ok());
        let n = asked.unwrap_or_else(|| std::thread::available_parallelism().map_or(1, |n| n.get().div_ceil(2).min(3)));
        // It fails if there are such threads already: they serve as well.
        let _ = rayon::ThreadPoolBuilder::new().num_threads(n).thread_name(|i| format!("motion {i}")).start_handler(move |_| first()).build_global();
    });
}

/// What pushes at a body all the time besides its weight, for each kilogram of it: the wind, what runs past it, what
/// bears it up. And the moment of all that about its middle.
#[derive(Clone, Copy, Default)]
struct Lean {
    push: Vector,
    turn: Vector,
}

/// How a body is pushed in this step; and what it has stood where it is, `at`: the last of it, and the least and the
/// most of it along each axis.
#[derive(Clone, Copy, Default)]
struct Leaning {
    step: u64,
    now: Lean,
    stood: Lean,
    least: Vector,
    most: Vector,
    at: Vector,
}

/// What lies still is tried anew when what pushes at it has changed by this share of what would move it, and by no less
/// than so many metres per second squared.
const ANEW: f32 = 0.3;
const FAINT: f32 = 0.15;
/// The share of its weight a thing slides at, or more if it has the grip of something slick. And how far it is taken to
/// lean already as it is asked about which edge it would tip: so a ball rolls at that share of its weight, and what
/// stands on a foot narrower than that falls over.
const GRIP: f32 = 0.6;
const LEANS: f32 = 0.05;

/// An as yet completely fixed scene can have every collider still waiting
/// for its first broad-phase pass. Prepare that pass on a copy. Doing it
/// eagerly at normal world startup changes the solver's first contact order.
pub(crate) struct FixedIndex {
    bodies: RigidBodySet,
    colliders: ColliderSet,
    broad: BroadPhaseBvh,
    narrow: NarrowPhase,
}

impl Bodies {
    pub(crate) fn awake(&self) -> usize {
        dynamic_bodies(&self.phys.bodies, &self.dynamic).filter(|(_, b)| b.is_dynamic() && !b.is_sleeping()).count()
    }

    fn waiting_for_index(&self) -> bool {
        !self.unindexed.is_empty() && self.steps == 0 && !self.phys.bodies.iter().any(|(_, b)| b.is_dynamic())
    }

    pub(crate) fn prepare_index(&self) -> Option<Box<FixedIndex>> {
        if !self.waiting_for_index() { return None; }
        let mut copy = PhysicsWorld::new();
        copy.integration_parameters = self.phys.integration_parameters;
        copy.bodies = self.phys.bodies.clone();
        copy.colliders = self.phys.colliders.clone();
        copy.broad_phase = self.phys.broad_phase.clone();
        copy.narrow_phase = self.phys.narrow_phase.clone();
        copy.detect_collisions(&self.room, &());
        Some(Box::new(FixedIndex { bodies: copy.bodies, colliders: copy.colliders,
            broad: copy.broad_phase, narrow: copy.narrow_phase }))
    }

    /// Do not restore an old set of handles. A moved or replaced surface
    /// invalidates the index, including a change to a single terrain tile.
    pub(crate) fn take_index(&mut self, prepared: Option<Box<FixedIndex>>) -> bool {
        if !self.waiting_for_index() { return true; }
        let Some(saved) = prepared else { return false };
        let p = &mut self.phys;
        if p.colliders.len() != saved.colliders.len() || p.bodies.len() != saved.bodies.len()
            // A fixed body can have sunk into the ground since preparation,
            // before its new pose has propagated to the collider.
            || p.bodies.iter().any(|(h, b)| saved.bodies.get(h).is_none_or(|was| was.position() != b.position()))
            || p.colliders.iter().any(|(h, c)| saved.colliders.get(h).is_none_or(|d| {
                c.user_data != d.user_data || c.parent() != d.parent() || c.position() != d.position()
                    || !Arc::ptr_eq(&c.shared_shape().0, &d.shared_shape().0)
                    || c.is_enabled() != d.is_enabled() || c.friction() != d.friction()
                    || c.mass() != d.mass() || c.active_hooks() != d.active_hooks()
            })) {
            return false;
        }
        p.bodies = saved.bodies;
        p.colliders = saved.colliders;
        p.broad_phase = saved.broad;
        p.narrow_phase = saved.narrow;
        self.unindexed.clear();
        true
    }
}

impl Bodies {
    pub fn new() -> Bodies {
        crew(|| ());
        let mut phys = PhysicsWorld::new();
        phys.gravity = Vector::new(0.0, -9.81, 0.0);
        phys.integration_parameters.dt = STEP;
        // Things that come loose while still sunk into what held them are eased out, not shot out.
        phys.integration_parameters.normalized_max_corrective_velocity = 1.5;
        // The library stops what is fast 5 mm short of what it would go through, and looks at nothing again that has moved
        // by less than this. Seen from just past 20 mm, where a contact begins, and stopped there, it went on through.
        phys.integration_parameters.normalized_contact_recycle_distance = 0.014;
        // The default ceiling (400 m/s) would throw away energy before the next sweep.
        phys.integration_parameters.normalized_max_linear_velocity = f32::MAX;
        // What breaks leaves many convex blocks side by side, whose boxes overlap.
        phys.narrow_phase = NarrowPhase::with_query_dispatcher(crate::facet::ground::Contacts);
        Bodies { phys, dynamic: Slots::default(), floor: Floor::default(), unindexed: Vec::new(), mobile: Mobile::default(), fields: Vec::new(), forced: Vec::new(), steps: 0, went: Vec::new(), passed: Vec::new(), room: Room::default(), leans: HashMap::new(), leaning: Vec::new(), varying: HashMap::new(), reweigh: Vec::new(), hefts: Default::default(), parted: false, resting: HashMap::new(), rocking: HashMap::new(), balance: HashMap::new(), rubble: Vec::new(), beds: Default::default(), most: beds::MOST, sharing: Default::default() }
    }

    /// Give the ground its shape, and a wall at each edge of it: nothing loose leaves the world. Call once,
    /// when the scene is built.
    pub fn set_ground(&mut self, g: &Ground) {
        let (w, h) = (g.w, g.h);
        let size = Vector::new((w - 1) as f32 * g.cell, 1.0, (h - 1) as f32 * g.cell);
        // The library centres a height field on its own origin; ours starts half a cell in from the corner.
        let middle = Vector::new(w as f32 * g.cell * 0.5, 0.0, h as f32 * g.cell * 0.5);
        // Without internal-edge normals a sliding block trips over the diagonals of flat cells.
        self.floor.cols = (w - 1).div_ceil(PATCH);
        self.floor.cell = g.cell;
        self.floor.edge = [middle - size * 0.5, middle + size * 0.5];
        for row in 0..(h - 1).div_ceil(PATCH) {
            for col in 0..self.floor.cols {
                // Of a wide land only what somebody is near (`floor_on`).
                if !g.near.is_empty() { self.floor.handles.push(ColliderHandle::invalid()); continue; }
                let (shape, at) = Floor::shape(g, col, row);
                let c = ColliderBuilder::new(shape).translation(at).friction(0.9).user_data(SOIL);
                self.floor.handles.push(self.phys.insert_collider(c, None));
            }
        }
        // A wall at each edge, thick enough that nothing gets through. Not the endless half of space beyond
        // it: that is near everything there is, and every loose thing would be tried against all four.
        let (thick, tall) = (20.0, 500.0);
        let half = size * 0.5;
        for (out, half) in [
            (Vector::X * (half.x + thick), Vector::new(thick, tall, half.z + 2.0 * thick)),
            (Vector::Z * (half.z + thick), Vector::new(half.x + 2.0 * thick, tall, thick)),
        ] {
            for at in [middle - out, middle + out] {
                let wall = ColliderBuilder::cuboid(half.x, half.y, half.z).translation(at).friction(0.3).user_data(WALL).active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS);
                self.phys.insert_collider(wall, None);
            }
        }
        // An empty step, so that the library can be asked about the ground before anything moves on it.
        self.phys.step();
    }

    /// Keep the walls and all the bodies in place while the ground changes under them.
    pub(crate) fn refit(&mut self, g: &Ground, changed: &[usize]) {
        let _work = crate::trace::work(crate::trace::Terrain, "refit", changed.len());
        let cols = self.floor.cols;
        if self.floor.handles.is_empty() { return; }
        let mut dirty = vec![false; self.floor.handles.len()];
        for &i in changed {
            let (x, z) = (i % g.w, i / g.w);
            // A sample at a corner belongs to all four patches.
            for row in z.saturating_sub(1) / PATCH..=z.min(g.h - 2) / PATCH {
                for col in x.saturating_sub(1) / PATCH..=x.min(g.w - 2) / PATCH {
                    dirty[row * cols + col] = true;
                }
            }
        }
        for (i, changed) in dirty.into_iter().enumerate() {
            if !changed || self.floor.handles[i] == ColliderHandle::invalid() { continue; }
            let tile = self.floor.handles[i];
            self.phys.colliders[tile].set_shape(Floor::shape(g, i % cols, i / cols).0);
            self.unindexed.push(tile);
            // What a hand is moving has no underside until it hangs still.
            let felt = |s: &crate::hollows::Shell| if g.land.lift.is_some() { s.fixed } else { s.tris.len() };
            let skin = g.land.shells.get(&i).filter(|s| felt(s) > 0).and_then(|s| {
                use rapier3d::parry::shape::TriMeshFlags as Flags;
                let build = |flags| SharedShape::trimesh_with_flags(s.at.clone(), s.tris[..felt(s)].to_vec(), flags).ok();
                build(Flags::FIX_INTERNAL_EDGES | Flags::DELETE_DEGENERATE_TRIANGLES).or_else(|| build(Flags::empty()))
            });
            let old = self.floor.skins.get(&i).copied();
            match (skin, old) {
                (Some(shape), Some(old)) => {
                    self.phys.colliders[old].set_shape(shape);
                    self.phys.colliders[old].set_enabled(true);
                    self.unindexed.push(old);
                }
                (Some(shape), None) => {
                    let c = self.phys.insert_collider(ColliderBuilder::new(shape).friction(0.9).user_data(SOIL), None);
                    self.floor.skins.insert(i, c);
                    self.unindexed.push(c);
                }
                (None, Some(old)) => self.phys.colliders[old].set_enabled(false),
                _ => {}
            }
        }
        self.floor.caves = g.land.caves.clone();
    }

    /// The plain surface of some patches, where it goes up or down with what is on it.
    pub(crate) fn lift_floor(&mut self, g: &Ground, tiles: &std::collections::BTreeSet<usize>) {
        let cols = self.floor.cols;
        for &i in tiles {
            let Some(&tile) = self.floor.handles.get(i).filter(|&&tile| tile != ColliderHandle::invalid()) else { continue };
            self.phys.colliders[tile].set_shape(Floor::shape(g, i % cols, i / cols).0);
            self.unindexed.push(tile);
        }
        self.floor.caves = g.land.caves.clone();
    }

    /// Things can move on that square of a wide land from now on.
    pub(crate) fn floor_on(&mut self, g: &Ground, at: usize) {
        let (col, row) = (at % self.floor.cols, at / self.floor.cols);
        if self.floor.handles[at] != ColliderHandle::invalid() { return; }
        let (shape, mid) = Floor::shape(g, col, row);
        let c = self.phys.insert_collider(ColliderBuilder::new(shape).translation(mid).friction(0.9).user_data(SOIL), None);
        self.floor.handles[at] = c;
        self.unindexed.push(c);
        if g.land.shells.contains_key(&at) { self.refit(g, &[(row * PATCH + 1) * g.w + col * PATCH + 1]); }
    }

    /// Nothing is there any more that could.
    pub(crate) fn floor_off(&mut self, at: usize) {
        let gone = std::mem::replace(&mut self.floor.handles[at], ColliderHandle::invalid());
        if gone != ColliderHandle::invalid() { self.phys.remove_collider(gone); }
        if let Some(skin) = self.floor.skins.remove(&at) { self.phys.remove_collider(skin); }
    }

    /// Use the surface under this moving part, then restore the usual
    /// combination when it moves on. Whether it holds clearly less than before.
    pub(crate) fn friction(&mut self, b: Body, own: f32, floor: Option<f32>) -> bool {
        let Some(c) = self.phys.colliders.get(b.collider) else { return false };
        let value = floor.map_or(own, |f| f.min(own));
        let rule = if floor.is_some() || own < 0.7 { CoefficientCombineRule::Min } else { CoefficientCombineRule::Average };
        let was = c.friction();
        if was != value || c.friction_combine_rule() != rule {
            let c = &mut self.phys.colliders[b.collider];
            c.set_friction(value);
            c.set_friction_combine_rule(rule);
        }
        value < was - 0.05
    }

    pub(crate) fn seats(&mut self, rest: &[u32]) {
        self.room.seated.clear();
        self.room.seated.extend_from_slice(rest);
    }

    /// A static reaction balances gravity. The new colliders can still
    /// wake on insertion or an impact, so sleep alone is not sufficient.
    pub(crate) fn seat(&mut self, b: Body) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_gravity_scale(0., false);
            if !body.is_sleeping() { body.sleep(); }
        }
    }

    pub(crate) fn unseat(&mut self, b: Body) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) { body.set_gravity_scale(1., true); }
    }

    pub(crate) fn sweep_debris(&mut self, b: Body) {
        self.phys.bodies[b.body].enable_ccd(true);
    }

    /// What has broken past holding together presses on nothing any more. Its own motion carries it; it
    /// stops where the ground or something still is in its way (`drift`), and is never weighed against
    /// its like. Its weight goes with the body.
    pub(crate) fn crumble(&mut self, b: Body) {
        // What it goes as one with has not crumbled: that is itself again when it lies.
        if !self.alone(b) { return; }
        self.beds.light.remove(b.body.into_raw_parts().0);
        if self.solid(b) && self.moves(b) && !self.joined(b) { self.lighten(b.body); }
    }

    fn lighten(&mut self, h: RigidBodyHandle) {
        self.up(h);
        for collider in self.phys.bodies[h].colliders().to_vec() {
            let mass = self.part_mass(collider);
            self.set_mass(Body { body: h, collider }, mass);
            self.room.fresh.remove(&collider);
            self.room.shards.remove(&collider);
            self.room.hollow.remove(&collider);
            self.room.forget_cuts(collider);
            self.phys.colliders[collider].set_enabled(false);
        }
        let body = &mut self.phys.bodies[h];
        // Only `drift` puts it to rest: the library knows of nothing that holds it up, or that would wake it.
        *body.activation_mut() = RigidBodyActivation::cannot_sleep();
        body.enable_ccd(false);
        body.wake_up(true);
        let rest = Rest { since: self.steps, last: self.steps, pose: *body.position(), quick: 0., slow: self.steps, fast: self.steps };
        self.rubble.push(Rubble { body: h, on: None, met: 0, rest });
    }

    /// What has crumbled and lies: on which part (none: the ground), at which point of it in its own frame, and where that is.
    pub(crate) fn lying(&self) -> HashMap<(u32, u32), Lying> {
        self.rubble.iter().filter(|r| self.phys.bodies.get(r.body).is_some_and(|b| b.is_sleeping())).map(|r| {
            let on = r.on.map(|(c, local, at)| (self.phys.colliders.get(c).and_then(thing), local.into(), at.into()));
            (r.body.into_raw_parts(), on.unwrap_or_default())
        }).collect()
    }

    /// What is loose and borne by something: each part of it, one of what bears it, and the share of all those that is.
    pub(crate) fn borne_by(&self) -> Vec<(ThingId, ThingId, f32)> {
        let who = |c: ColliderHandle| self.phys.colliders.get(c).and_then(thing);
        let mut on: Vec<(RigidBodyHandle, ColliderHandle, f32)> = Vec::new();
        for r in &self.rubble {
            let Some((c, ..)) = r.on else { continue };
            if r.met + 3 > self.steps || self.phys.bodies.get(r.body).is_some_and(|b| b.is_sleeping()) { on.push((r.body, c, 1.)); }
        }
        for (h, bed) in self.beds.each() {
            on.extend(bed.iter().map(|o| (self.phys.bodies.get_unknown_gen(h).unwrap().1, o.0, 1. / bed.len() as f32)));
        }
        for (h, b) in dynamic_bodies(&self.phys.bodies, &self.dynamic).filter(|(_, b)| b.is_dynamic()) {
            let from = on.len();
            for &c in b.colliders() {
                let pairs = self.phys.narrow_phase.contact_pairs_with(c).filter(|p| p.has_any_active_contact());
                on.extend(pairs.map(|p| (h, if p.collider1 == c { p.collider2 } else { p.collider1 }, 1.)));
            }
            let many = (on.len() - from) as f32;
            for o in &mut on[from..] { o.2 /= many; }
        }
        on.into_iter().filter_map(|(h, c, share)| Some((self.phys.bodies.get(h)?, who(c)?, share)))
            .flat_map(|(b, on, share)| b.colliders().iter().filter_map(move |&c| Some((who(c)?, on, share)))).collect()
    }

    /// It had crumbled and lay there when it was put away: it goes on doing so.
    pub(crate) fn lies_as(&mut self, b: Body, on: Option<Body>, (_, local, at): Lying) {
        self.crumble(b);
        let Some(r) = self.rubble.last_mut().filter(|r| r.body == b.body) else { return };
        (r.on, r.met) = (on.map(|on| (on.collider, local.into(), at.into())), self.steps);
        lay(&mut self.phys.bodies[b.body]);
    }

    /// Others run into it. Not so into what goes as rubble does.
    pub(crate) fn solid(&self, b: Body) -> bool {
        self.phys.colliders.get(b.collider).is_some_and(|c| c.is_enabled())
    }

    /// How many pieces of rubble are on their way. What floats, or what the snow bears, is awake and yet gets nowhere.
    pub(crate) fn adrift(&self) -> usize {
        let goes = |r: &&Rubble| (self.steps.saturating_sub(r.rest.since) as f32) * STEP < CALM;
        self.rubble.iter().filter(goes).filter(|r| !self.beds.light.has(r.body.into_raw_parts().0) && self.phys.bodies.get(r.body).is_some_and(|b| !b.is_sleeping())).count()
    }

    /// The step of everything `crumble` took out of the library's contacts, each by itself. Whatever stands or lies still
    /// stops it where its middle goes, as far ahead as it reaches that way itself (`ahead`). What has not got anywhere
    /// for a while, and is borne, lies there (`land`), and presses on nothing, until something stirs it or what stopped it
    /// last goes. The ground is `keep_out`'s, as for everything loose.
    // shortcut: what moves faster than `EASE` passes through it, and a corner of it may stick in a wall; upgrade when rubble must be swept along by what moves.
    fn drift(&mut self, out: &mut Vec<Touch>) {
        let steps = self.steps;
        {
            let (bodies, colliders) = (&mut self.phys.bodies, &self.phys.colliders);
            self.rubble.retain_mut(|r| {
                let Some(body) = bodies.get_mut(r.body) else { return false };
                if body.is_sleeping() && r.on.is_some_and(|on| !there(colliders, &on) || !colliders[on.0].is_enabled()) {
                    r.on = None;
                    body.wake_up(true);
                }
                true
            });
        }
        // Nothing moves while they look ahead: each can do it by itself.
        let mut met: Vec<[Option<Met>; 2]> = Vec::new();
        if self.rubble.len() > ALONE {
            let (rubble, phys, went) = (&self.rubble, &self.phys, &self.went[..]);
            crate::sharing::together(|| rubble.par_iter().with_min_len(ALONE / 4).map(|r| ahead(phys, went, steps, r.body)).collect_into_vec(&mut met));
        } else {
            met.extend(self.rubble.iter().map(|r| ahead(&self.phys, &self.went, steps, r.body)));
        }
        for (i, met) in met.into_iter().enumerate() {
            let h = self.rubble[i].body;
            let body = &self.phys.bodies[h];
            if body.is_sleeping() { continue; }
            let Some(w) = self.went.get(h.into_raw_parts().0 as usize).filter(|w| w.step == steps) else { continue };
            // The way it went, and the way everything there is pulled: the way its own going changed.
            let (path, pull) = (body.center_of_mass() - w.mid, (body.linvel() - w.vel).normalize_or_zero());
            let from = body.translation() - path;
            // Two at once hold it between them.
            let mut held = matches!(met, [Some(a), Some(b)] if a.0 != b.0);
            for (other, hit) in met.into_iter().flatten() { self.stop(i, other, hit, from, pull, out); }
            // Nothing loose leaves the world, wherever it came to be, and whatever sets it back.
            let body = &mut self.phys.bodies[h];
            let ([lo, hi], to) = (self.floor.edge, body.center_of_mass());
            let back = Vector::new(to.x.clamp(lo.x, hi.x), to.y, to.z.clamp(lo.z, hi.z)) - to;
            if back != Vector::ZERO {
                let (at, v) = (body.translation() + back, body.linvel());
                let stay = |v: f32, back: f32| if v * back < 0. { 0. } else { v };
                body.set_translation(at, false);
                body.set_linvel(Vector::new(stay(v.x, back.x), v.y, stay(v.z, back.z)), false);
                held |= met[0].is_some();
            }
            if held {
                // Between two things it goes no faster than it got on. What the one turns aside the other sends
                // back, and it would be sliding for ever where it lies.
                let (v, got) = (body.linvel(), (body.translation() - from).length() / STEP);
                body.set_linvel(v.clamp_length_max(got), false);
            }
        }
        let mut ready = Vec::new();
        let light = &self.beds.light;
        for r in &mut self.rubble {
            let body = &self.phys.bodies[r.body];
            let long = if light.has(r.body.into_raw_parts().0) { beds::LANDED } else { CALM };
            if !body.is_sleeping() && r.rest.still(body, steps, 1, ASTIR, long) { ready.push((r.body, r.on.filter(|_| r.met + 3 > steps))); }
        }
        if !ready.is_empty() { self.land(ready); }
    }

    /// Where a line that goes into a part at a point, or just by it, comes out on the other side.
    pub(crate) fn out_of(&self, b: Body, at: Vector, way: Vector) -> Option<Vector> {
        const FAR: f32 = 50.;
        let c = self.phys.colliders.get(b.collider)?;
        let body = self.phys.bodies.get(b.body)?.position();
        let pose = c.position_wrt_parent().map_or(*body, |local| *body * *local);
        let back = Ray::new(at + way * FAR, -way);
        c.shape().cast_ray(&pose, &back, FAR + 0.1, true).map(|t| back.point_at(t))
    }

    /// Such a thing as begins no further than that behind a point.
    pub(crate) fn close_behind(&self, at: Vector, way: Vector, far: f32, such: &dyn Fn(ThingId) -> bool) -> Option<ThingId> {
        self.first(at, way, far, &|_, c| thing(c).is_some_and(such)).map(|hit| hit.1)
    }

    /// Something still is in the way of a piece of rubble: `hit` is a point of its face, the way that
    /// face looks, and how far the piece is beyond it. The piece is set back on the face, and its going
    /// into the face ends there as by a knock; a hard one is passed on, to the other and to `out`.
    /// `from` is where the piece began the step, `pull` the way everything there is pulled.
    fn stop(&mut self, i: usize, other: ColliderHandle, (at, n, deep): (Vector, Vector, f32), from: Vector, pull: Vector, out: &mut Vec<Touch>) {
        let h = self.rubble[i].body;
        let Some((c, pose)) = part(&self.phys, h) else { return };
        if deep <= 0. {
            return;
        }
        let (id, friction) = (thing(c), c.friction());
        // What bears it pushes where it touches, and so what stands on a corner tips over and comes to lie flat.
        let arm = if n.dot(pull) < -0.5 { foot(c.shape(), &pose, n, self.phys.bodies[h].center_of_mass()) } else { Vector::ZERO };
        let body = &self.phys.bodies[h];
        let (v, mass) = (body.linvel(), body.mass().max(0.05));
        let (tips, turn) = (arm.cross(n), body.mass_properties().effective_world_inv_inertia);
        let closing = -(v + body.angvel().cross(arm)).dot(n);
        let blow = |give: f32| {
            let take = 1. / (mass.recip() + tips.dot(turn * tips) + give);
            let impulse = (1. + if closing > 1. { BOUNCE } else { 0. }) * closing * take;
            let slide = v - n * v.dot(n);
            let (grip, slip) = (friction.max(BITES) * impulse, slide.length() * take);
            (impulse, n * impulse - slide.normalize_or_zero() * grip.min(slip), slip <= grip)
        };
        let other_body = self.phys.colliders[other].parent();
        // Rubble has no solver contacts to wake what it hits. Try the blow against the still face.
        // A downward impact must also overcome the weight that holds it, unlike a steady load.
        // Restore the moving mass and inertia before sharing the actual blow.
        if let Some(p) = other_body.filter(|&p| closing > LANDS && self.lies(p)) {
            let push = -blow(0.).1;
            if self.stirs(p, push) || push.y < 0. && self.stirs(p, Vector::Y * -push.y) {
                self.up(p);
            }
        }
        let target = other_body.filter(|&p| self.phys.bodies[p].is_dynamic());
        // How readily the other gives way to a push. What is still where everything is pulled one way is
        // held against that pull: that way it does not give. Still, it is taken to go nowhere: what it
        // stirs by is not passed on to the piece, which would come down on it again with that.
        let (give, whole) = target.map_or((0., 0.), |p| {
            let o = &self.phys.bodies[p];
            let axis = (at - o.center_of_mass()).cross(n);
            let held = (-n).dot(pull).max(0.);
            let whole = o.mass().max(0.05).recip() + axis.dot(o.mass_properties().effective_world_inv_inertia * axis);
            (whole * (1. - held * held), whole)
        });
        self.rubble[i].on = Some(bears(&self.phys.colliders, other, at));
        self.rubble[i].met = self.steps;
        // However slowly that begins, it does not lie yet.
        if arm != Vector::ZERO { self.rubble[i].rest.since = self.steps; }
        let body = &mut self.phys.bodies[h];
        // As far as it came in this step it is set back at once; what it lay in already, it is eased out
        // of, a finger's breadth in a step at the most.
        let path = body.translation() - from;
        let (along, came) = (path - n * path.dot(n), (-path.dot(n)).max(0.));
        let mut back = n * (deep.min(came) + (EASED * (deep - came)).clamp(0., SUNK));
        if closing > 0. {
            let (impulse, push, grips) = blow(give);
            if grips {
                // What holds it there holds it in place: it has not slid in this step either.
                back -= along;
            }
            body.set_linvel(v + push / mass, false);
            let keeps = if arm == Vector::ZERO { 0.5 } else { 0.95 };
            body.set_angvel(body.angvel() * keeps + turn * tips * impulse, false);
            if closing > LANDS {
                out.push(Touch { a: id, b: thing(&self.phys.colliders[other]), impulse, closing, share: 1., at: at.into(), dir: (-n).into() });
                if let Some(p) = target {
                    // It goes no faster for that than what hit it. The rest goes through it into what it lies on.
                    let passed = (closing / (impulse * whole)).min(1.);
                    self.phys.bodies[p].apply_impulse_at_point(-push * passed, at, true);
                }
            }
        }
        let body = &mut self.phys.bodies[h];
        body.set_translation(body.translation() + back, false);
    }

    /// What is fixed in place stands so much lower.
    pub(crate) fn lower(&mut self, b: Body, by: f32) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_translation(body.translation() - Vector::Y * by, false);
        }
    }

    /// It stands there, and so, from now on.
    pub(crate) fn put(&mut self, b: Body, pos: [f32; 3], rot: [f32; 4]) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_position(Pose::from_parts(pos.into(), Rotation::from_array(rot)), false);
        }
    }

    pub(crate) fn wake(&mut self, b: Body) {
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.wake_up(true);
        }
    }

    /// Put a thing in: fixed in place while it is held, free to move once it is loose.
    pub fn add(&mut self, th: &Thing) -> Body {
        let pose = Pose::from_parts(
            Vector::new(th.pos[0], th.pos[1], th.pos[2]),
            Rotation::from_xyzw(th.rot[0], th.rot[1], th.rot[2], th.rot[3]),
        );
        let body = if th.free { RigidBodyBuilder::dynamic() } else { RigidBodyBuilder::fixed() }
            .pose(pose)
            .ccd_enabled(th.free && !th.spent && !th.huge() && (!self.beds.crowded || th.mass() > beds::HEFTY))
            .linvel(Vector::new(th.vel[0], th.vel[1], th.vel[2]))
            .linear_damping(0.05)
            .angular_damping(0.3);
        let (shape, off) = if th.free { self.shape_of(th) } else { whole_shape(th) };
        let shape = if th.free || matches!(th.shape, Shape::Hull(_)) && !th.entire() { shape }
                    else { shape.active_hooks(ActiveHooks::empty()) };
        let (body, collider) = self.phys.insert(body, shape.position(Pose::from_translation(off)));
        self.unindexed.push(collider);
        self.cloven(th, collider);
        if th.free {
            self.dynamic.insert(body.into_raw_parts().0);
            self.fit(th, collider);
        }
        Body { body, collider }
    }

    /// It lay still when it was put away: it goes on doing so.
    pub(crate) fn lay(&mut self, b: Body) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) { lay(body); }
    }

    /// It stays where it is, whatever happens, until it may go on: with that speed and spin, or at rest.
    pub(crate) fn hold(&mut self, b: Body) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) { body.set_body_type(rapier3d::prelude::RigidBodyType::Fixed, false); }
    }

    pub(crate) fn go_on(&mut self, b: Body, how: Option<([f32; 3], [f32; 3])>) {
        let Some(body) = self.phys.bodies.get_mut(b.body) else { return };
        body.set_body_type(rapier3d::prelude::RigidBodyType::Dynamic, true);
        if let Some((v, w)) = how { body.set_linvel(v.into(), true); body.set_angvel(w.into(), true); } else { lay(body); }
        // What it lies against is looked for only when a shape is another than before. It would sink into it first.
        for c in body.colliders().to_vec() {
            let c = &mut self.phys.colliders[c];
            c.set_enabled(false);
            c.set_enabled(true);
        }
    }

    /// Whether anything bears it or is in its way.
    pub(crate) fn borne(&self, b: Body) -> bool {
        let Some(body) = self.phys.bodies.get(b.body) else { return false };
        self.went.get(b.body.into_raw_parts().0 as usize).is_some_and(|w| w.step + 1 >= self.steps && w.support > 0.)
            || body.colliders().iter().any(|&c| self.phys.narrow_phase.contact_pairs_with(c).any(|p| p.has_any_active_contact()))
    }

    /// The things that lie against each other, two and two.
    pub(crate) fn leaning(&self) -> impl Iterator<Item = [ThingId; 2]> + '_ {
        let of = |c| self.phys.colliders.get(c).and_then(thing);
        self.phys.narrow_phase.contact_pairs().filter(|p| p.has_any_active_contact()).filter_map(move |p| Some([of(p.collider1)?, of(p.collider2)?]))
    }

    /// Prepare the broad phase in small batches. The same hook rejects
    /// contacts and continuous casts; explicit sweeps skip WAITING too.
    pub(crate) fn stage(&mut self, th: &Thing) -> Body {
        debug_assert!(!th.free);
        let b = self.add(th);
        let c = &mut self.phys.colliders[b.collider];
        c.user_data = WAITING;
        c.set_active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS);
        b
    }

    pub(crate) fn reveal(&mut self, th: &Thing) {
        let c = &mut self.phys.colliders[th.body.unwrap().collider];
        debug_assert_eq!(c.user_data, WAITING);
        c.user_data = tag(th.id, Vector::ZERO);
        c.set_active_hooks(if matches!(th.shape, Shape::Hull(_)) && !th.entire() {
            ActiveHooks::MODIFY_SOLVER_CONTACTS
        } else { ActiveHooks::empty() });
    }

    /// With nothing moving we normally skip the physics pipeline. Let it
    /// index the new fixed walls now, not all at once on the next throw.
    pub(crate) fn index_still(&mut self) {
        if !self.unindexed.is_empty() && !self.phys.bodies.iter().any(|(_, b)| b.is_dynamic()) {
            self.phys.detect_collisions(&self.room, &());
            self.unindexed.clear();
        }
    }

    /// Keep the full shape for these parts. Even the buried side can hit
    /// something else when the part rolls, or is pulled out of its hollow.
    fn fit(&mut self, th: &Thing, collider: ColliderHandle) {
        self.room.fresh.insert(collider);
        if th.piece && Vector::from(th.vel).length_squared() < 0.3 * 0.3 {
            self.room.shards.insert(collider);
        }
        // A piece of what was built into the ground stays in the hole that was dug for the whole: pressed up out of it, it
        // would lift all that stands over it.
        let round = match th.shape {
            _ if th.piece => Vector::from(th.vel).length_squared() < 0.3 * 0.3,
            Shape::Ball { .. } => th.vel == [0.; 3],
            Shape::Rod { .. } => th.up()[1].abs() < STANDS && th.vel == [0.; 3],
            _ => false,
        };
        if round {
            let c = &self.phys.colliders[collider];
            // Both ends must be set into the soil. A log on a bank
            // with one end in the air can still fall about the other.
            let under = lowest_points(c).into_iter().flatten().map(|p| self.depth(p).map_or(0., |d| d.0));
            let depth = if th.piece { under.fold(0., f32::max) } else { under.fold(f32::INFINITY, f32::min) };
            if depth.is_finite() && depth > SUNK {
                self.room.hollow.insert(collider, Hollow { at: c.position().translation, depth });
            }
        }
    }

    /// Put loose things in as one body: from now on they move as one, each keeping its place in the whole.
    /// `vel`: how the whole moves at its middle; `spin`: how it turns. Returns a body for each, in order.
    pub fn add_as_one(&mut self, members: &[&Thing], vel: [f32; 3], spin: [f32; 3]) -> Vec<Body> {
        let weight: f32 = members.iter().map(|th| th.mass().max(0.05)).sum();
        let mut mid = Vector::ZERO;
        for th in members {
            mid += Vector::new(th.pos[0], th.pos[1], th.pos[2]) * (th.mass().max(0.05) / weight);
        }
        let body = RigidBodyBuilder::dynamic()
            .ccd_enabled(!members.iter().any(|th| th.huge()))
            .translation(mid)
            .linvel(Vector::new(vel[0], vel[1], vel[2]))
            .angvel(Vector::new(spin[0], spin[1], spin[2]))
            .linear_damping(0.05)
            .angular_damping(0.3);
        let body = self.phys.insert_body(body);
        self.dynamic.insert(body.into_raw_parts().0);
        members
            .iter()
            .map(|th| {
                let place = Pose::from_parts(
                    Vector::new(th.pos[0], th.pos[1], th.pos[2]) - mid,
                    Rotation::from_xyzw(th.rot[0], th.rot[1], th.rot[2], th.rot[3]),
                );
                let (shape, off) = self.shape_of(th);
                let collider = self.phys.insert_collider(shape.position(place * Pose::from_translation(off)), Some(body));
                self.unindexed.push(collider);
                // A whole assembly has one footing. Do not give each of its
                // wheels or legs a separate hollow in the ground.
                self.room.fresh.insert(collider);
                self.cloven(th, collider);
                Body { body, collider }
            })
            .collect()
    }

    fn cloven(&mut self, th: &Thing, part: ColliderHandle) {
        let mut fresh: Vec<Cleft> = th.clefts.iter().filter(|c| c.until > self.steps).copied().collect();
        fresh.sort_by_key(|c| c.cut);
        if !fresh.is_empty() {
            self.room.cloven.insert(part, fresh);
        }
    }

    /// A loose thing's shape and weight, as the physics library takes them, and where the middle of that
    /// shape lies from the thing's own, along the thing's own axes. What a thing that stands upright has
    /// in the ground (a post set in the soil, a wall plank let into it) is left out of the shape: only
    /// what is over the ground moves and hits. So nothing squeezes it out of the ground against what is
    /// still over it when it comes loose, and it falls over about its foot at the ground.
    fn shape_of(&self, th: &Thing) -> (ColliderBuilder, Vector) {
        if th.cells.is_some() { return whole_shape(th); }
        let (axis, half) = match th.shape {
            Shape::Box { half } => {
                let lean = |i: usize| {
                    let mut along = [0.0; 3];
                    along[i] = 1.0;
                    crate::things::rotate(th.rot, along)[1].abs()
                };
                let axis = if lean(0) >= lean(1) && lean(0) >= lean(2) { 0 } else if lean(1) >= lean(2) { 1 } else { 2 };
                (axis, half)
            }
            Shape::Rod { r, half } => (1, [r, half, r]),
            Shape::Hull(ref hull) if th.entire() => return self.over_ground(th, hull),
            Shape::Ball { .. } | Shape::Hull(_) => return whole_shape(th),
        };
        let mut along = [0.0; 3];
        along[axis] = 1.0;
        let up = crate::things::rotate(th.rot, along);
        // The way along that axis that points down, and the middle of the face at that end.
        let down = if up[1] > 0.0 { -1.0 } else { 1.0 };
        let foot = Vector::new(th.pos[0], th.pos[1], th.pos[2]) + Vector::new(up[0], up[1], up[2]) * (down * half[axis]);
        let under = self.depth(foot).map_or(0.0, |d| d.0 / d.1.y.max(0.1));
        if up[1].abs() < STANDS || under <= SUNK {
            return whole_shape(th);
        }
        let cut = (under / up[1].abs()).min(2.0 * half[axis] * (1.0 - STUMP));
        let mut left = half;
        left[axis] -= 0.5 * cut;
        let mut off = Vector::ZERO;
        off[axis] = -down * 0.5 * cut;
        let shape = match th.shape {
            Shape::Rod { r, .. } => ColliderBuilder::cylinder(left[1], r),
            _ => ColliderBuilder::cuboid(left[0], left[1], left[2]),
        };
        (shape.mass(th.mass().max(0.05)).friction(0.7).restitution(0.05).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).user_data(tag(th.id, off)), off)
    }

    /// The same for a convex block: cut off level with the ground under its middle.
    fn over_ground(&self, th: &Thing, hull: &crate::hull::Hull) -> (ColliderBuilder, Vector) {
        let up = Vector::from(th.turned_back([0., 1., 0.]));
        let low = hull.along(Vector::ZERO, up).map_or(0., |(from, _)| from);
        let under = self.depth(Vector::from(th.pos) + Vector::Y * low).map_or(0., |d| d.0 / d.1.y.max(0.1));
        if under <= SUNK { return whole_shape(th); }
        let level = (low + under).min(th.crest() - th.pos[1] - STUMP * (th.crest() - th.base()));
        match hull.split(up, level).filter(|_| under > SUNK) {
            Some(crate::hull::Split { halves: [_, (left, off)], .. }) => (solid(&Shape::Hull(Arc::new(left))).mass(th.mass().max(0.05)).friction(0.7).restitution(0.05).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).user_data(tag(th.id, off)), off),
            None => whole_shape(th),
        }
    }

    /// A thing has ceased to be: the room it had in others is nobody's any more.
    pub fn forget(&mut self, id: ThingId) {
        self.room.gone.push(id);
        if let Some(kin) = self.room.kin.get_mut(id as usize) { *kin = 0; }
        self.room.feet.remove(id);
    }

    /// Take a thing out. What it moved as one with goes on without it.
    pub fn remove(&mut self, b: Body) {
        self.leans.remove(&b.body);
        self.resting.remove(&b.body);
        self.rocking.remove(&b.body);
        self.balance.remove(&b.body);
        self.varying.remove(&b.collider);
        self.hefts.get_mut().remove(&b.body);
        self.reweigh.push(b.body);
        self.parted = true;
        self.room.fresh.remove(&b.collider);
        self.room.shards.remove(&b.collider);
        self.room.hollow.remove(&b.collider);
        self.room.forget_cuts(b.collider);
        self.phys.remove_collider(b.collider);
        if self.phys.bodies.get(b.body).is_some_and(|body| body.colliders().is_empty()) {
            self.dynamic.remove(b.body.into_raw_parts().0);
            self.beds.forget(b.body);
            self.beds.light.remove(b.body.into_raw_parts().0);
            self.phys.remove_body_with_colliders(b.body, true);
        }
    }

    /// Every thing that moves as one with this one, itself among them.
    pub fn members(&self, b: Body) -> Vec<ThingId> {
        let mut ids = Vec::new();
        self.members_into(b, &mut ids);
        ids
    }

    pub(crate) fn members_into(&self, b: Body, ids: &mut Vec<ThingId>) {
        ids.clear();
        let Some(body) = self.phys.bodies.get(b.body) else { return };
        let colliders = &self.phys.colliders;
        ids.extend(body.colliders().iter().filter_map(|&c| thing(colliders.get(c)?)));
    }

    pub(crate) fn alone(&self, b: Body) -> bool {
        self.phys.bodies.get(b.body).is_some_and(|body| body.colliders() == [b.collider])
    }

    /// Pin two bodies together at a point in the world. A hinge turns about its axis, a ball any way. `stiff`: newton metres
    /// it takes to bend what is left of a hold, and it stays as it was bent.
    pub(crate) fn couple(&mut self, a: Body, b: Body, at: Vector, axis: Option<Vector>, stiff: Option<f32>) -> Option<Joint> {
        if a.with(&b) || !at.is_finite() {
            return None;
        }
        self.up(a.body);
        self.up(b.body);
        let (locked, turn) = match axis {
            Some(n) => (JointAxesMask::LOCKED_REVOLUTE_AXES, Rotation::from_rotation_arc(Vector::X, n.try_normalize()?)),
            None => (JointAxesMask::LOCKED_SPHERICAL_AXES, Rotation::IDENTITY),
        };
        // Use the same frame on both sides, relative to each whole, even when its part is turned.
        let frame = Pose::from_parts(at, turn);
        let mut joint = GenericJointBuilder::new(locked)
            .local_frame1(self.phys.bodies.get(a.body)?.position().inverse() * frame)
            .local_frame2(self.phys.bodies.get(b.body)?.position().inverse() * frame)
            .contacts_enabled(false);
        if let Some(most) = stiff {
            let ways: &[JointAxis] = if axis.is_some() { &[JointAxis::AngX] } else { &[JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] };
            for &way in ways {
                joint = joint.motor_model(way, MotorModel::ForceBased).motor_velocity(way, 0., most / BENDS).motor_max_force(way, most);
            }
            joint = joint.user_data(SOFT);
        }
        Some(self.phys.insert_impulse_joint(a.body, b.body, joint))
    }

    /// Two parts of a body hang together: where the joint sits in each of them, in its own frame, and how far it turns about
    /// each axis from how the two lie at rest (radians). One axis: a hinge about x. `tone`: newton metres that slow it.
    pub(crate) fn limb(&mut self, a: Body, b: Body, on: [Vector; 2], turns: &[[f32; 2]], tone: f32) -> Option<Joint> {
        let locked = if turns.len() == 1 { JointAxesMask::LOCKED_REVOLUTE_AXES } else { JointAxesMask::LOCKED_SPHERICAL_AXES };
        let mut joint = GenericJointBuilder::new(locked)
            .local_frame1(Pose::from_translation(on[0]))
            .local_frame2(Pose::from_translation(on[1]))
            .contacts_enabled(false)
            .user_data(LIMB);
        for (&way, &turn) in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ].iter().zip(turns) {
            joint = joint.limits(way, turn).motor_model(way, MotorModel::ForceBased).motor_velocity(way, 0., tone / 4.).motor_max_force(way, tone);
        }
        (!a.with(&b)).then(|| self.phys.insert_impulse_joint(a.body, b.body, joint))
    }

    /// This thing is a part of that body from now on (`Room::kin`). `foot`: a part of a leg.
    pub(crate) fn belongs(&mut self, b: Body, id: ThingId, kin: u32, foot: bool) {
        if self.room.kin.len() <= id as usize { self.room.kin.resize(id as usize + 1, 0); }
        self.room.kin[id as usize] = kin;
        if foot { self.room.feet.insert(id); } else { self.room.feet.remove(id); }
        if let Some(c) = self.phys.colliders.get_mut(b.collider) {
            c.set_active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS | ActiveHooks::FILTER_CONTACT_PAIRS);
        }
    }

    /// Whether it is on its feet.
    pub(crate) fn stand(&mut self, kin: u32, up: bool) {
        if up { self.room.stands.insert(kin) } else { self.room.stands.remove(kin) }
    }

    fn on_feet(&self, b: &RigidBody) -> bool {
        self.room.stands.has(self.kin_of(b))
    }

    fn kin_of(&self, b: &RigidBody) -> u32 {
        self.room.kin(b.colliders().first().and_then(|&c| thing(&self.phys.colliders[c])))
    }

    /// Middle, going, turn and turning of a body, and what it weighs.
    pub(crate) fn state(&self, b: Body) -> Option<(Vector, Vector, Rotation, Vector, f32)> {
        self.phys.bodies.get(b.body).map(|rb| (rb.center_of_mass(), rb.linvel(), *rb.rotation(), rb.angvel(), rb.mass().max(0.05)))
    }

    /// It goes so much faster, and turns so much faster.
    pub(crate) fn drive(&mut self, b: Body, more: Vector, turn: Vector) {
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_linvel(body.linvel() + more, true);
            body.set_angvel(body.angvel() + turn, true);
        }
    }

    /// The first such thing along a line.
    pub(crate) fn meets(&self, from: Vector, dir: Vector, far: f32, such: &dyn Fn(ThingId) -> bool) -> Option<(f32, ThingId)> {
        self.first(from, dir, far, &|_, c| c.is_enabled() && thing(c).is_some_and(such))
    }

    /// So many newton metres are left that keep what hangs on by a soft join from bending on.
    pub(crate) fn slacken(&mut self, j: Joint, most: f32) {
        let Some(link) = self.phys.impulse_joints.get_mut(j, false) else { return };
        for way in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] {
            if link.data.motor(way).is_some() { link.data.set_motor_velocity(way, 0., most / BENDS).set_motor_max_force(way, most); }
        }
    }

    /// Two lengths of what bends hold on to each other at a place, and turn back to where they lay with so many newton metres
    /// for each radian, and for each radian a second. `lies`: that place and those ways as either end has them now.
    pub(crate) fn flex(&mut self, a: Body, b: Body, lies: [(Vector, Rotation); 2], stiff: f32, damp: f32) -> Option<Joint> {
        if a.with(&b) || !lies[0].0.is_finite() { return None; }
        self.up(a.body);
        self.up(b.body);
        self.chained(a);
        self.chained(b);
        let [one, two] = lies.map(|(at, turn)| Pose::from_parts(at, turn));
        let mut joint = GenericJointBuilder::new(JointAxesMask::LOCKED_SPHERICAL_AXES)
            .local_frame1(self.phys.bodies.get(a.body)?.position().inverse() * one)
            .local_frame2(self.phys.bodies.get(b.body)?.position().inverse() * two)
            .contacts_enabled(false);
        for way in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] {
            joint = joint.motor_model(way, MotorModel::ForceBased).motor_position(way, 0., stiff, damp);
        }
        Some(self.phys.insert_impulse_joint(a.body, b.body, joint))
    }

    /// It hangs in a chain of joins, a heavy thing maybe at the end of light ones: that takes more rounds to work out.
    pub(crate) fn chained(&mut self, b: Body) {
        if let Some(body) = self.phys.bodies.get_mut(b.body) { body.set_additional_solver_iterations(CHAINED); }
    }

    /// In how many rounds what two bodies do to each other is worked out.
    fn rounds(&self, j: &ImpulseJoint) -> f32 {
        let more = [j.body1(), j.body2()].map(|b| self.phys.bodies.get(b).map_or(0, |b| b.additional_solver_iterations()));
        (self.phys.integration_parameters.num_solver_iterations + more[0].max(more[1])) as f32
    }

    /// The parts of one that bends do not push each other. 0: like anything else. What is `soft` lets ropes through.
    pub(crate) fn kin(&mut self, b: Body, number: u32, soft: bool) {
        let own = if number == 0 { Group::NONE } else { Group::from_bits_truncate(1 << number) };
        let all = match soft {
            true if number == 0 => InteractionGroups::new(YIELDS, Group::ALL, InteractionTestMode::And),
            true => InteractionGroups::new(YIELDS, Group::ALL & !own & !YIELDS, InteractionTestMode::And),
            false if number == 0 => InteractionGroups::all(),
            false => InteractionGroups::new(own, Group::ALL & !own, InteractionTestMode::And),
        };
        self.pushes(b, all);
    }

    /// A length of rope: it goes through what is soft.
    pub(crate) fn thin(&mut self, b: Body) {
        self.pushes(b, InteractionGroups::new(Group::ALL, Group::ALL & !YIELDS, InteractionTestMode::And));
    }

    fn pushes(&mut self, b: Body, all: InteractionGroups) {
        if self.phys.colliders.get(b.collider).is_some_and(|c| c.collision_groups() != all) {
            self.phys.colliders[b.collider].set_collision_groups(all);
        }
    }

    pub(crate) fn unlink(&mut self, j: Joint) {
        self.phys.remove_impulse_joint(j);
    }

    /// Newton-seconds. Rapier keeps the last substep's impulse. Estimate the step at that load.
    pub(crate) fn load(&self, j: Joint) -> Option<f32> {
        let link = self.phys.impulse_joints.get(j)?;
        let p = link.impulses;
        Some(Vector::new(p[0], p[1], p[2]).length() * self.rounds(link))
    }

    /// Force on the first end. The solver writes the impulse in the joint frame.
    pub(crate) fn reaction(&self, j: Joint) -> Option<Vector> {
        let link = self.phys.impulse_joints.get(j)?;
        let turn = self.phys.bodies.get(link.body1())?.rotation() * link.data.local_frame1.rotation;
        let p = link.impulses;
        Some(turn * Vector::new(p[0], p[1], p[2]) * (self.rounds(link) / STEP))
    }

    /// It hangs on a rope or a hinge. What only hangs on by a hold that gave moves and comes to rest like anything else.
    fn pinned(&self, h: RigidBodyHandle) -> bool {
        !self.phys.impulse_joints.is_empty() && self.phys.impulse_joints_with(h).any(|(_, _, _, j)| j.data.user_data == 0)
    }

    fn hangs(&self, h: RigidBodyHandle) -> bool {
        !self.phys.impulse_joints.is_empty() && self.phys.impulse_joints_with(h).any(|(_, _, _, j)| j.data.user_data != 0)
    }

    pub(crate) fn joined(&self, b: Body) -> bool {
        self.pinned(b.body)
    }

    pub(crate) fn launch(&mut self, b: Body, vel: Vector) {
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_linvel(vel, true);
        }
    }

    /// How all that moves as one with it is going.
    pub(crate) fn centre(&self, b: Body) -> Vector {
        self.phys.bodies.get(b.body).map_or(Vector::ZERO, |rb| rb.center_of_mass())
    }

    pub(crate) fn going(&self, b: Body) -> Vector {
        self.phys.bodies.get(b.body).map_or(Vector::ZERO, |body| body.linvel())
    }

    /// All that moves as one with it goes on another way; `back`: and spins back the way it spun.
    pub(crate) fn turn(&mut self, b: Body, vel: Vector, back: bool) {
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.set_linvel(vel, true);
            if back {
                body.set_angvel(-body.angvel(), true);
            }
        }
    }

    /// One reading per body, before contacts, including its spin. Kilojoules, with what its weight and the fields add
    /// in the step: a clump that a field drags along is in touch all the time, and gains speed all the same.
    pub(crate) fn arrival(&self, b: Body) -> ([f32; 3], [f32; 3], f32) {
        let Some(w) = self.went.get(b.body.into_raw_parts().0 as usize).filter(|w| w.step == self.steps) else {
            return ([0.; 3], [0.; 3], 0.);
        };
        let more = self.phys.bodies.get(b.body).map_or(0., |rb| rb.mass() * (w.vel.dot(w.pull) + 0.5 * w.pull.length_squared()));
        (w.vel.into(), w.spin.into(), (w.energy + more).max(0.) * 0.001)
    }

    /// Metres per second that what it touched took from its going in the last step, or gave it.
    pub(crate) fn checked(&self, b: Body) -> Vector {
        let i = b.body.into_raw_parts().0 as usize;
        let Some((w, rb)) = self.went.get(i).filter(|w| w.step == self.steps).zip(self.phys.bodies.get(b.body)) else { return Vector::ZERO };
        rb.linvel() - w.vel - w.pull
    }

    /// How it would go on from the last step had it touched nothing.
    pub(crate) fn untouched(&self, b: Body) -> Option<Unhindered> {
        let w = self.went.get(b.body.into_raw_parts().0 as usize).filter(|w| w.step == self.steps)?;
        let now = self.phys.bodies.get(b.body)?;
        Some(Unhindered {
            centre: now.center_of_mass(),
            back: w.pose.rotation * now.rotation().inverse(),
            velocity: w.vel + w.pull,
            spin: w.spin,
        })
    }

    pub(crate) fn kinetic(&self, b: Body) -> f32 {
        self.phys.bodies.get(b.body).map_or(0., |rb| rb.kinetic_energy() * 0.001)
    }

    pub(crate) fn slow(&mut self, b: Body, fraction: f32) {
        if let Some(rb) = self.phys.bodies.get_mut(b.body) {
            rb.set_linvel(rb.linvel() * fraction, true);
            rb.set_angvel(rb.angvel() * fraction, true);
        }
    }

    /// Crushing can use up forward motion. If the solver already stopped
    /// the weight, do not subtract it again and send the weight backwards.
    pub(crate) fn brake(&mut self, b: Body, dir: [f32; 3], loss: f32) {
        let Some(rb) = self.phys.bodies.get_mut(b.body) else { return };
        let n = Vector::from(dir);
        let along = rb.linvel().dot(n);
        if along > 0. {
            rb.set_linvel(rb.linvel() - n * along.min(loss), true);
        }
    }

    /// Kilograms of all that moves as one with this thing.
    pub fn heft(&self, b: Body) -> f32 {
        let Some(body) = self.phys.bodies.get(b.body) else { return 0.0 };
        let sum = || body.colliders().iter().map(|&h| self.part_mass(h)).sum();
        if body.colliders().len() < 8 { return sum(); }
        *self.hefts.borrow_mut().entry(b.body).or_insert_with(sum)
    }

    /// How heavy all that moves as one with a thing is to a knock at a place along `dir`, kilograms: its whole weight
    /// when the knock goes through the middle of the whole, less when the knock turns it instead.
    pub(crate) fn heft_at(&self, b: Body, at: Vector, dir: Vector) -> f32 {
        let Some(body) = self.phys.bodies.get(b.body).filter(|body| self.loose(b.body, body)) else { return 0. };
        let (p, arm) = (body.mass_properties(), (at - body.center_of_mass()).cross(dir));
        if !body.is_dynamic() {
            // It lies, and will get up for that.
            let own = &p.local_mprops;
            return 1. / (own.inv_mass + arm.dot(own.world_inv_inertia(body.rotation()) * arm)).max(1e-9);
        }
        1. / (dir.dot(p.effective_inv_mass * dir) + arm.dot(p.effective_world_inv_inertia * arm)).max(1e-9)
    }

    /// How fast a place on what a thing is part of goes, as that moves and turns.
    pub(crate) fn going_at(&self, b: Body, at: Vector) -> Vector {
        self.phys.bodies.get(b.body).map_or(Vector::ZERO, |body| body.velocity_at_point(at))
    }

    /// Centre of mass and angular velocity of the whole, both in world space.
    pub(crate) fn rotation(&self, b: Body) -> (Vector, Vector) {
        let Some(body) = self.phys.bodies.get(b.body) else { return (Vector::ZERO, Vector::ZERO) };
        (body.center_of_mass(), body.angvel())
    }

    pub(crate) fn angular_acceleration(&self, b: Body, torque: Vector) -> Vector {
        self.phys.bodies.get(b.body).map_or(Vector::ZERO, |body| body.mass_properties().effective_world_inv_inertia * torque)
    }

    /// How the body a thing is part of turns, radians a second about each axis of the world.
    pub fn spin(&self, b: Body) -> [f32; 3] {
        self.phys.bodies.get(b.body).map_or([0.0; 3], |body| {
            let w = body.angvel();
            [w.x, w.y, w.z]
        })
    }

    /// Set it turning about its own middle: that goes on as fast as it went. What it weighs may lie off
    /// its middle, and the library counts its going there. A thing put back in every step with the one
    /// speed taken for the other gains what its turning makes of the difference, every step.
    pub(crate) fn set_spin(&mut self, b: Body, spin: [f32; 3]) {
        self.up(b.body);
        let Some(at) = self.middle(b) else { return };
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            let (v, off) = (body.velocity_at_point(at.translation), body.center_of_mass() - at.translation);
            let spin = Vector::from(spin);
            body.set_angvel(spin, true);
            body.set_linvel(v + spin.cross(off), true);
        }
    }

    /// Where a thing's middle is now, whatever body carries it.
    fn middle(&self, b: Body) -> Option<Pose> {
        let (body, c) = (self.phys.bodies.get(b.body)?, self.phys.colliders.get(b.collider)?);
        let shape = match c.position_wrt_parent() {
            Some(place) => *body.position() * *place,
            None => *c.position(),
        };
        Some(shape * Pose::from_translation(-offset(c)))
    }

    fn part_mass(&self, h: ColliderHandle) -> f32 {
        self.varying.get(&h).map_or_else(|| self.phys.colliders[h].mass(), |p| p.mass())
    }

    /// A burning beam gets lighter without its faces moving. Editing a collider wakes
    /// every body near it, so transfer its weight to the body on the first change.
    /// Fixed shapes carry no inertia. Their weight is taken afresh when released.
    pub fn set_mass(&mut self, b: Body, mass: f32) {
        if !self.moves(b) { return; }
        let p = self.varying.entry(b.collider).or_insert_with(|| {
            let c = &mut self.phys.colliders[b.collider];
            let props = c.mass_properties();
            c.set_mass(0.0);
            props
        });
        p.set_mass(mass.max(0.05), true);
        self.hefts.get_mut().remove(&b.body);
        self.reweigh.push(b.body);
    }

    /// What gained or lost weight, or a part, is weighed anew before it moves on: a lamp left of a whole
    /// storey goes on with the motion of a lamp.
    fn reweigh(&mut self) {
        self.parted = false;
        self.reweigh.sort_unstable_by_key(|h| h.into_raw_parts());
        self.reweigh.dedup();
        let mut shifted = Vec::new();
        for h in self.reweigh.drain(..) {
            let Some(body) = self.phys.bodies.get_mut(h) else { continue };
            let mut sum = MassProperties::default();
            for part in body.colliders() {
                if let Some(p) = self.varying.get(part) {
                    sum += p.transform_by(self.phys.colliders[*part].position_wrt_parent().unwrap());
                }
            }
            let (before, mid) = (body.local_center_of_mass(), body.center_of_mass());
            body.set_additional_mass_properties(sum, false);
            body.recompute_mass_properties_from_colliders(&self.phys.colliders);
            // Its middle lies elsewhere now, and that place went its own way as the whole turned.
            let vel = body.linvel() + body.angvel().cross(body.center_of_mass() - mid);
            if vel != body.linvel() { body.set_linvel(vel, false); }
            if body.colliders().len() <= 1 { continue; }
            // A beam can tip as one end absorbs water. Compare centres in
            // its own frame, so moving the beam cannot count as a shift.
            let centre = body.local_center_of_mass();
            let was = self.balance.entry(h).or_insert(before);
            let shift = body.rotation() * (centre - *was);
            if shift.with_y(0.).length_squared() > SUNK * SUNK {
                *was = centre;
                body.wake_up(true);
                shifted.push(h);
                // A cached contact still uses the old lever arm. Recompute
                // the contacts of a body whose balance changes.
                for &part in body.colliders() {
                    self.phys.colliders[part].set_active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
                }
            }
        }
        for h in shifted { self.up(h); }
    }

    /// What came off something bigger is weighed before anything pushes at it. Else a field turns it about the
    /// middle of what it was part of, metres off.
    pub(crate) fn weighed(&mut self) {
        if self.parted { self.reweigh(); }
    }

    /// A sudden push at a place, newton-seconds. It turns what the thing is part of as well as moving it.
    pub(crate) fn strike(&mut self, b: Body, push: Vector, at: Vector) {
        self.weighed();
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.apply_impulse_at_point(push, at, true);
        }
    }

    /// The same at the thing's middle.
    pub fn push(&mut self, b: Body, impulse: [f32; 3]) {
        let Some(at) = self.middle(b) else { return };
        self.strike(b, impulse.into(), at.translation);
    }

    /// A sudden turn, newton metre seconds.
    pub(crate) fn twist(&mut self, b: Body, turn: Vector) {
        self.weighed();
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.apply_torque_impulse(turn, true);
        }
    }

    /// A sudden push on all that moves as one with a thing, at the middle of the whole, newton-seconds: it
    /// moves on, and turns no differently.
    pub fn throw(&mut self, b: Body, impulse: [f32; 3]) {
        self.weighed();
        self.up(b.body);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            body.apply_impulse(Vector::new(impulse[0], impulse[1], impulse[2]), true);
        }
    }

    /// The step so many steps of motion from now. None pass while everything lies still.
    pub(crate) fn after(&self, steps: u64) -> u64 {
        self.steps + steps
    }

    /// A block that was cut out of the ground slides on the cut and past the sides of its hole.
    pub(crate) fn hew(&mut self, b: Body, face: Vector, until: u64) {
        self.room.hewn.insert(b.collider, (face, until));
        let c = &mut self.phys.colliders[b.collider];
        c.set_active_hooks(c.active_hooks() | ActiveHooks::FILTER_CONTACT_PAIRS);
    }

    /// All that moves as one with a piece that just broke out of something flies off.
    pub(crate) fn fling(&mut self, b: Body, vel: Vector, until: u64) {
        self.launch(b, vel);
        self.room.flung.insert(b.collider, until);
    }

    /// Who are giants on their way in the coming step, and the friction that is left to them.
    pub(crate) fn giants(&mut self, all: impl Iterator<Item = Body>, glides: f32) {
        self.room.giants.clear();
        for b in all {
            self.friction(b, glides, None);
            self.room.giants.insert(b.collider);
        }
    }

    /// Something pushes steadily at a thing's middle in the coming step, newtons. True if the body is free to go with it:
    /// what lies still is not, until `give_way` finds that it cannot stand that.
    fn lean(&mut self, b: Body, force: Vector) -> bool {
        self.weighed();
        let (Some(at), Some(body)) = (self.middle(b), self.phys.bodies.get(b.body)) else { return false };
        if force != Vector::ZERO || self.leans.get(&b.body).is_some_and(|l| l.now.push != Vector::ZERO) {
            let l = self.leans.entry(b.body).or_insert(Leaning { step: u64::MAX, ..Default::default() });
            if l.step != self.steps {
                (l.step, l.now) = (self.steps, Lean::default());
                self.leaning.push(b.body);
            }
            let push = force / body.mass().max(0.05);
            l.now.push += push;
            l.now.turn += (at.translation - body.center_of_mass()).cross(push);
        }
        body.is_dynamic() && !body.is_sleeping()
    }

    /// The wind on a thing and what bears it up, newtons, for the coming step.
    pub(crate) fn bear(&mut self, b: Body, force: Vector) {
        if self.lean(b, force) && force != Vector::ZERO { self.force(b, force.into(), false); }
    }

    /// What lies still goes when what pushes at it by now would make it slide, tip or roll. What it has stood where it is
    /// it stands again: only less than the least of that, or more than the most, puts it to the test anew.
    pub(crate) fn give_way(&mut self) {
        for h in std::mem::take(&mut self.leaning) {
            let (Some(body), Some(&(mut l))) = (self.phys.bodies.get(h), self.leans.get(&h)) else { continue };
            let (push, mid) = (l.now.push, body.center_of_mass());
            if body.is_sleeping() || self.lies(h) {
                let change = (push - push.clamp(l.least, l.most)).length();
                let moves = |l: Lean| {
                    let strain = self.strain(h, l);
                    strain > 1. && change * strain > ANEW * l.push.length()
                };
                if change <= FAINT || !moves(l.now) && !moves(l.stood) { continue; }
                self.up(h);
                self.phys.bodies[h].wake_up(true);
            } else if l.at.distance_squared(mid) > SUNK * SUNK {
                if push == Vector::ZERO {
                    self.leans.remove(&h);
                    continue;
                }
                (l.at, l.least, l.most) = (mid, push, push);
            }
            (l.stood, l.least, l.most) = (l.now, l.least.min(push), l.most.max(push));
            self.leans.insert(h, l);
        }
    }

    /// How near a steady push comes to moving what lies still. At one it slides, or tips about the edge of what it stands
    /// on, or rolls. What is borne up by nearly all of its weight anything can move.
    fn strain(&self, h: RigidBodyHandle, l: Lean) -> f32 {
        if l.push == Vector::ZERO {
            return 0.;
        }
        let body = &self.phys.bodies[h];
        let weight = 9.81 - l.push.y;
        if weight < LEANS * 9.81 {
            return f32::INFINITY;
        }
        let parts = || body.colliders().iter().filter_map(|&c| self.phys.colliders.get(c));
        let furthest = |way: Vector| parts().map(|c| furthest(c.shape(), c.position(), way)).max_by(|a, b| a.dot(way).total_cmp(&b.dot(way)));
        let mid = body.center_of_mass();
        let Some(low) = furthest(-Vector::Y) else { return 0. };
        let high = mid.y - low.y;
        // Where all of it comes down on what it stands on, from right under its middle.
        let off = Vector::new(high * l.push.x - l.turn.z, 0., high * l.push.z + l.turn.x) / weight;
        let way = off.normalize_or_zero();
        let edge = furthest(way * LEANS - Vector::Y).map_or(0., |p| (p - mid).dot(way)).max(LEANS * high);
        let grip = parts().map(|c| c.friction()).fold(GRIP, f32::min);
        (off.length() / edge.max(1e-4)).max(l.push.with_y(0.).length() / (grip * weight).max(1e-4))
    }

    /// Nothing that broke loose stands quite upright. On too narrow a foot it goes over, the way that takes least, as if
    /// it leaned already; what stands broader stays as it is. `push`: what else than its weight pushes at it all the
    /// time, for each kilogram.
    pub(crate) fn topple(&mut self, b: Body, push: Vector) {
        let Some(body) = self.phys.bodies.get(b.body).filter(|_| push.y < 9.) else { return };
        let poses = || body.colliders().iter().filter_map(|&c| self.phys.colliders.get(c)).map(|c| (c.shape(), c.position_wrt_parent().map_or(*body.position(), |at| *body.position() * *at)));
        let furthest = |way: Vector| poses().map(|(s, at)| (furthest(s, &at, way), at)).max_by(|a, b| a.0.dot(way).total_cmp(&b.0.dot(way)));
        let mid = body.center_of_mass();
        let Some((low, foot)) = furthest(-Vector::Y) else { return };
        let high = mid.y - low.y;
        let mut ways: Vec<Vector> = [Vector::X, Vector::Y, Vector::Z].iter().map(|&a| (foot.rotation * a).with_y(0.)).filter(|a| a.length() > 0.5).flat_map(|a| [a.normalize(), -a.normalize()]).collect();
        // What is as narrow every way goes one way here and another there.
        let first = ((mid.x + mid.z).abs() * 7.) as usize % ways.len().max(1);
        ways.rotate_left(first);
        let off = push * (high / (9.81 - push.y));
        let reach = |way: Vector| furthest(way * LEANS - Vector::Y).map_or(0., |(p, _)| (p - mid - off).dot(way));
        let Some((reach, way)) = ways.into_iter().map(|w| (reach(w), w)).min_by(|a, b| a.0.total_cmp(&b.0)) else { return };
        if high > 0. && reach < 0.9 * LEANS * high {
            let turns = LEANS * (9.81 / high).sqrt();
            self.up(b.body);
            let body = &mut self.phys.bodies[b.body];
            body.set_linvel(way * (turns * high), true);
            body.set_angvel(Vector::Y.cross(way) * turns, true);
        }
    }

    /// A steady force at a thing's middle for the coming step only, newtons. `wake`: strong enough to stir
    /// it if it sleeps.
    pub fn force(&mut self, b: Body, force: [f32; 3], wake: bool) {
        self.weighed();
        if wake { self.up(b.body); }
        let Some(at) = self.middle(b) else { return };
        if let Some(body) = self.phys.bodies.get_mut(b.body).filter(|body| body.is_dynamic()) {
            if wake || !body.is_sleeping() {
                body.add_force_at_point(Vector::new(force[0], force[1], force[2]), at.translation, wake);
                self.forced.push(b.body);
            }
        }
    }

    /// The force of a field on a part, including the twist left by uneven loading.
    pub(crate) fn field(&mut self, b: Body, force: Vector, moment: Vector) {
        if force == Vector::ZERO && moment == Vector::ZERO { return; }
        self.weighed();
        self.up(b.body);
        let Some(at) = self.middle(b) else { return };
        let Some(body) = self.phys.bodies.get_mut(b.body) else { return };
        let torque = moment + (at.translation - body.center_of_mass()).cross(force);
        let power = force.dot(body.linvel()) + torque.dot(body.angvel());
        self.fields.push((b.body, force, torque, power));
        body.add_force(force, true);
        body.add_torque(torque, true);
        self.forced.push(b.body);
    }

    pub(crate) fn field_work(&mut self, work: &mut crate::Work) {
        for (h, f, t, before) in self.fields.drain(..) {
            if let Some(body) = self.phys.bodies.get(h) {
                work.record(before, f.dot(body.linvel()) + t.dot(body.angvel()));
                let Some(w) = self.went.get_mut(h.into_raw_parts().0 as usize).filter(|w| w.step == self.steps) else { continue };
                if w.held == Vector::ZERO {
                    w.held = w.vel - body.linvel() - Vector::Y * (9.81 * STEP);
                }
                w.held += f * (STEP / body.mass().max(0.05));
            }
        }
    }

    /// What everything but its weight and the fields took from a body's speed in the last step. Nothing where no
    /// field pulls at it.
    pub(crate) fn held_back(&self, b: Body) -> Vector {
        self.went.get(b.body.into_raw_parts().0 as usize).filter(|w| w.step == self.steps).map_or(Vector::ZERO, |w| w.held)
    }

    /// What a thing lies in (water, mud) slows it, and takes it along. Each step it loses `level` of its
    /// speed over the ground against that, which runs at `with` metres per second along x and z, and
    /// `upright` of its rise, fall and turning. Part of a bigger body, it slows the whole by its share of
    /// the weight. Returns the newton-seconds along x and z that went from it into what it lies in.
    pub fn drag(&mut self, b: Body, level: f32, upright: f32, with: [f32; 2]) -> [f32; 2] {
        let heft = self.heft(b).max(1e-6);
        let part = (self.part_mass(b.collider) / heft).min(1.0);
        let goes = self.lean(b, Vector::new(with[0], 0., with[1]) * (level * part * heft / STEP));
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            if goes {
                let (level, upright) = (1.0 - level * part, 1.0 - upright * part);
                let v = body.linvel();
                let v = Vector::new(with[0] + (v.x - with[0]) * level, v.y * upright, with[1] + (v.z - with[1]) * level);
                let w = body.angvel() * upright;
                let lost = (body.linvel() - v) * heft;
                body.set_linvel(v, false);
                body.set_angvel(w, false);
                return [lost.x, lost.z];
            }
        }
        [0.; 2]
    }

    /// One step of motion. Fills `out` with everything that pressed on something else during it.
    ///
    /// Nothing comes out of a step with more motion in it than it went in with, but for what its own
    /// weight and what pushes it steadily add, and for what the things it touched spent on it: their
    /// push times how fast they themselves came on there. And neither its going nor its turning has
    /// more in it than going as fast as the fastest of them came on, or as it could already. Where the
    /// library leaves a thing with more (a light thing caught between a great weight and what does not
    /// give, two things built into each other and now loose), it is slowed to that. What nothing
    /// accounts for moves at `EASE` at the most. So a lever still throws what lies on it, and nothing
    /// is shot out of a heap.
    ///
    /// And nothing comes back from what it ran into, but for a small bounce and for what was spent on
    /// it: a thing wedged between two others does not rattle between them.
    ///
    /// What is deep in something else when it comes loose, or comes to be, keeps that room in it: the
    /// two are not pushed apart, and press on each other only where they go deeper.
    pub fn step(&mut self, ground: &Ground, out: &mut Vec<Touch>) {
        self.reweigh();
        self.unindexed.clear();
        self.rouse();
        self.thin_out();
        self.steps += 1;
        let steps = self.steps;
        if !self.room.gone.is_empty() {
            let gone: HashSet<ThingId> = self.room.gone.drain(..).collect();
            self.room.of.retain(|k, _| !gone.contains(&k.0) && !gone.contains(&k.1));
        }
        for (h, body) in dynamic_bodies(&self.phys.bodies, &self.dynamic) {
            if body.is_dynamic() {
                let i = h.into_raw_parts().0 as usize;
                if self.went.len() <= i {
                    self.went.resize(i + 1, Went::still(0));
                }
                if body.is_sleeping() {
                    self.went[i].pose = *body.position();
                    continue;
                }
                let steady = body.user_force() / body.mass().max(0.05);
                let mut gain = (9.81 + steady.length()) * STEP;
                // Opposite pulls can turn a beam with zero net force. A push off centre can turn
                // a pinned body in place. Count that angular impulse as speed of equal energy.
                if !self.fields.is_empty() || self.pinned(h) {
                    let j = body.user_torque() * STEP;
                    let turn = j.dot(body.mass_properties().effective_world_inv_inertia * j) + 2. * j.dot(body.angvel());
                    let was = body.linvel().length();
                    let old = gain;
                    gain = (crate::math::square(was + gain) + turn.max(0.) / body.mass().max(0.05)).sqrt() - was;
                    if crate::trace::debug(crate::trace::Moving) && gain > old + 10. { crate::trace::said!(Moving, "gains {gain:.1} instead of {old:.1}: {:?} {:.1} kg, torque {:?} force {:?} spin {:?}", body.colliders().first().and_then(|&c| thing(&self.phys.colliders[c])), body.mass(), body.user_torque(), body.user_force(), body.angvel()); }
                }
                self.went[i] = Went { step: steps, pose: *body.position(), vel: body.linvel(), spin: body.angvel(), mid: body.center_of_mass(), energy: body.kinetic_energy(), gain, pull: (steady - Vector::Y * 9.81) * STEP, work: 0.0, fast: 0.0, support: 0.0, held: Vector::ZERO };
            }
        }
        let began = std::time::Instant::now();
        let size = self.awake() + out.len();
        let (phys, room, went) = (&mut self.phys, &self.room, &self.went[..]);
        let mut met: Vec<Contact> = Vec::new();
        self.sharing.go(steps, size, || {
            phys.step_with_events(room, &());
            let phys = &*phys;
            let pairs = phys.narrow_phase.contact_graph().raw_graph().raw_edges();
            met = pairs.par_iter().with_min_len(ALONE).filter_map(|e| contact(phys, room, went, steps, &e.weight)).collect();
        });
        let took = began.elapsed().as_secs_f64() * 1000.0;
        if !self.room.shards.is_empty() {
            self.room.shards.clear();
            let tight = self.room.tight.get_mut().unwrap();
            tight.sort_unstable_by_key(|e| e.0);
            for faces in tight.chunk_by(|a, b| a.0 == b.0) {
                for &(part, wall, n, d) in faces {
                    if faces.iter().any(|&(_, other, m, _)| wall != other && n.dot(m) < -0.95) {
                        let key = (part.min(wall), part.max(wall));
                        let room = self.room.of.entry(key).or_default();
                        *room = room.max(d);
                    }
                }
            }
            tight.clear();
        }
        if let Ok(mut found) = self.room.found.lock() {
            for (key, deep) in found.drain(..) {
                let room = self.room.of.entry(key).or_insert(0.0);
                *room = room.max(deep);
                if crate::trace::debug(crate::trace::Moving) {
                    crate::trace::said!(Moving, "room: #{} and #{} are {deep:.2} m in each other", key.0, key.1);
                }
            }
        }
        // A notch needs the hook. Convex shards need exact tests too: a
        // narrow rim can leave a cached patch before the next refresh.
        // Reuse ordinary contacts in a resting pile.
        if !self.room.fresh.is_empty() {
            let notched: HashSet<_> = self.room.of.keys().flat_map(|&(a, b)| [a, b]).collect();
            // Mutating a collider queues it for the next step. Queue in handle order.
            let mut fresh: Vec<_> = self.room.fresh.drain().collect();
            fresh.sort_unstable_by_key(|h| h.into_raw_parts());
            for h in fresh {
                let Some(c) = self.phys.colliders.get_mut(h) else { continue };
                if self.room.kin(thing(c)) == 0 && !self.room.hollow.contains_key(&h) && !self.room.hewn.contains_key(&h) && !self.room.flung.contains_key(&h) && c.shape().as_shape::<Faceted>().is_none() && !thing(c).is_some_and(|id| notched.contains(&id)) {
                    c.set_active_hooks(ActiveHooks::empty());
                }
            }
        }
        if crate::trace::debug(crate::trace::Moving) && steps % 600 == 0 {
            for h in self.phys.islands.active_bodies() {
                let b = &self.phys.bodies[h];
                let id = b.colliders().first().and_then(|&h| thing(&self.phys.colliders[h]));
                let island = self.phys.islands.persistent_island_of(&self.phys.bodies, h);
                crate::trace::said!(Moving, "island: {} #{} t {:.2} v {:.3} w {:.3} kg {:.2} f {:.1}", island.unwrap_or_default(), id.unwrap_or_default(), b.activation().time_since_can_sleep, b.linvel().length(), b.angvel().length(), b.mass(), b.user_force().length());
            }
        }
        if crate::trace::debug(crate::trace::Moving) && (took > 6.0 || steps % 60 == 0) {
            let awake = self.phys.bodies.iter().filter(|(_, b)| b.is_dynamic() && !b.is_sleeping()).count();
            let parts: usize = self.phys.bodies.iter().filter(|(_, b)| b.is_dynamic() && !b.is_sleeping()).map(|(_, b)| b.colliders().len()).sum();
            let pairs = self.phys.narrow_phase.contact_pairs().filter(|p| p.has_any_active_contact()).count();
            crate::trace::said!(Moving, "{}: the library took {took:.1} ms with {awake} bodies awake of {} ({parts} parts), {pairs} pairs touching of {}", if took > 6.0 { "slow" } else { "awake" }, self.phys.bodies.len(), self.phys.narrow_phase.contact_pairs().count());
        }
        for h in self.forced.drain(..) {
            if let Some(body) = self.phys.bodies.get_mut(h) {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }
        out.clear();
        self.beds.press(out);
        let (went, passed) = (&mut self.went, &mut self.passed);
        passed.clear();
        let bodies = &self.phys.bodies;
        let mut links: Vec<Link> = Vec::with_capacity(met.len());
        let mut pushed: Vec<(RigidBodyHandle, Vector)> = Vec::new();
        for m in met {
            let end = |h: Option<RigidBodyHandle>| h.map_or(FIRM, |h| h.into_raw_parts().0 as usize);
            for side in 0..2 {
                let push = Vector::from(m.touch.dir) * m.touch.impulse * if side == 1 { 1. } else { -1. };
                if let (Some(h), Some(_)) = (m.firm[side], m.loose[1 - side]) { if self.beds.has(h) { pushed.push((h, push)); } }
            }
            let mut link = Link { ends: m.loose.map(end), way: m.touch.dir.into(), push: m.touch.impulse, given: [0.; 2], came: [0.; 2], high: m.touch.at[1], touch: FIRM };
            for side in 0..2 {
                let Some(me) = m.loose[1 - side] else { continue };
                let i = me.into_raw_parts().0 as usize;
                if went.len() <= i {
                    went.resize(i + 1, Went::still(0));
                }
                if went[i].step != steps {
                    // It slept, and this woke it.
                    went[i] = Went { pose: went[i].pose, ..Went::still(steps) };
                }
                let up = if side == 0 { link.way.y } else { -link.way.y };
                went[i].support += m.touch.impulse * up.max(0.0);
                link.came[side] = m.came[side];
                went[i].fast = went[i].fast.max(m.came[side]);
                if m.goes[side] > m.came[side] {
                    passed.push(Transfer { to: me, from: m.loose[side].unwrap(), link: links.len(), faster: m.goes[side] - m.came[side], speed: m.goes[side] });
                }
            }
            if !m.cut {
                link.touch = out.len();
                out.push(m.touch);
            }
            links.push(link);
        }
        // What the solver puts between two things to part them where they are in each other is no force of theirs.
        // Nothing presses harder than its weight, the fields and its own way have it press, and what presses on
        // it: a lump caught between a floor and a ceiling weighs on the floor and does not lift the ceiling.
        let mut down: Vec<usize> = (0..links.len()).collect();
        down.sort_unstable_by(|&a, &b| links[b].high.total_cmp(&links[a].high));
        let own = |i: usize, way: Vector| {
            let mass = bodies.get_unknown_gen(i as u32).map_or(0.05, |(b, _)| b.mass().max(0.05));
            mass * went[i].behind(mass, way)
        };
        let drive: Vec<[f32; 2]> = links.iter().map(|l| [(l.ends[0], l.way), (l.ends[1], -l.way)].map(|(i, way)| if i == FIRM { 0. } else { own(i, way) })).collect();
        let mut into = vec![0f32; went.len()];
        for sweep in 0..SWEEPS {
            let mut more = 0f32;
            let last = down.len().saturating_sub(1);
            for k in 0..down.len() {
                let k = down[if sweep % 2 == 0 { k } else { last - k }];
                let link = &mut links[k];
                for side in 0..2 {
                    let (from, to) = (link.ends[side], link.ends[1 - side]);
                    if from == FIRM { continue; }
                    let gives = link.push.min(drive[k][side] + into[from] - link.given[1 - side]);
                    let grown = gives - link.given[side];
                    if grown > 0. {
                        link.given[side] = gives;
                        if to != FIRM { into[to] += grown; }
                        more = more.max(grown / link.push);
                    }
                }
            }
            if more < 0.05 { break; }
        }
        for link in &mut links {
            let most = link.given[0] + link.given[1];
            if link.push > OWNS * most {
                link.push = most;
                if link.touch != FIRM { out[link.touch].impulse = most; }
            }
            // What each spent on the other: its push times how fast it came on.
            for side in 0..2 {
                if link.ends[1 - side] != FIRM { went[link.ends[1 - side]].work += link.push * link.came[side]; }
            }
        }
        // A knock passed on is worth how fast the thing that passed it on goes now, if that thing's own
        // motion is accounted for by how things came into the step: so the far end of a lever throws at
        // once, and things shot out of a heap do not throw each other.
        if !passed.is_empty() {
            let sound: Vec<bool> = passed
                .iter()
                .map(|transfer| {
                    let other = transfer.from;
                    let w = went.get(other.into_raw_parts().0 as usize).filter(|w| w.step == steps);
                    w.zip(bodies.get(other)).is_some_and(|(w, body)| w.sound(body))
                })
                .collect();
            for (transfer, _) in passed.iter().zip(sound).filter(|(_, sound)| *sound) {
                let w = &mut went[transfer.to.into_raw_parts().0 as usize];
                w.work += links[transfer.link].push * transfer.faster;
                w.fast = w.fast.max(transfer.speed);
            }
        }
        let mut kinds: HashMap<u32, (f32, f32)> = HashMap::new();
        for h in self.phys.islands.active_bodies() {
            let body = &mut self.phys.bodies[h];
            if !body.is_dynamic() || body.is_sleeping() {
                continue;
            }
            // What was woken in this step by nothing that touched it went into it with nothing.
            let w = went.get(h.into_raw_parts().0 as usize).filter(|w| w.step == steps).copied().unwrap_or(Went::still(steps));
            let (mass, was) = (body.mass().max(0.05), w.vel.length());
            if was > REBOUND {
                let way = w.vel / was;
                let along = body.linvel().dot(way);
                let back = BOUNCE * was + REBOUND + w.gain + (2.0 * w.work / mass).sqrt();
                if along < -back {
                    body.set_linvel(body.linvel() - way * (along + back), false);
                }
            }
            let (whole, part) = w.may(mass);
            let has = body.kinetic_energy();
            // The parts of a body pull each other along: what one may have the others may have of it.
            let kin = self.room.kin(body.colliders().first().and_then(|&c| thing(&self.phys.colliders[c])));
            if kin != 0 {
                let all = kinds.entry(kin).or_insert((0f32, 0f32));
                *all = (all.0 + has, all.1 + whole);
                continue;
            }
            if has > whole {
                let share = (whole / has).sqrt();
                if crate::trace::debug(crate::trace::Moving) && (1.0 - share) * body.linvel().length() > 5.0 {
                    crate::trace::said!(Moving, "slowed: {mass:.0} kg going {:.1?} with {has:.0} J, may have {whole:.0} ({:.0} it had, {:.0} spent on it)", body.linvel(), w.energy, w.work);
                }
                body.set_linvel(body.linvel() * share, false);
                body.set_angvel(body.angvel() * share, false);
            }
            // Its going and its turning, each no more than going as fast as the fastest that pushed it.
            let going = 0.5 * mass * body.linvel().length_squared();
            let turning = body.kinetic_energy() - going;
            if going > part {
                if crate::trace::debug(crate::trace::Moving) && (1.0 - (part / going).sqrt()) * body.linvel().length() > 5.0 {
                    crate::trace::said!(Moving, "slowed: {mass:.0} kg going {:.1?}, no faster than {:.1} m/s: what pushed it came on at {:.1}", body.linvel(), (2.0 * part / mass).sqrt(), w.fast);
                }
                body.set_linvel(body.linvel() * (part / going).sqrt(), false);
            }
            if turning > part {
                body.set_angvel(body.angvel() * (part / turning).sqrt(), false);
            }
            if let (true, &[one]) = (w.support > 0., body.colliders()) {
                let shape = self.phys.colliders[one].shape();
                if let Some(r) = shape.as_ball().map(|b| b.radius).or(shape.as_cylinder().map(|c| c.radius)) {
                    let fast = body.linvel().length().max(body.angvel().length() * r);
                    let left = (1. - ROLLS * w.support / (mass * fast).max(1e-6)).max(0.);
                    body.set_linvel(body.linvel() * left, false);
                    body.set_angvel(body.angvel() * left, false);
                }
            }
            if crate::trace::debug(crate::trace::Moving) && body.linvel().length() > was + 8. {
                let me = h.into_raw_parts().0 as usize;
                for &c in body.colliders() { let c = &self.phys.colliders[c]; crate::trace::said!(Moving, "it is {:?} {:?} half {:?} at {:?}, middle {:?}, inertia {:?}, gain {:.2} pull {:?} may {:?} support {:.1} now {:.0} J", thing(c), c.shape().shape_type(), c.shape().compute_local_aabb().half_extents(), c.position().translation, body.center_of_mass(), body.mass_properties().effective_world_inv_inertia, w.gain, w.pull, w.may(mass), w.support, body.kinetic_energy()); }
                crate::trace::said!(Moving, "flung: {mass:.1} kg going {:.1?} after {was:.1} m/s, {:.0} J it had, {:.0} spent on it, the fastest at {:.1} m/s", body.linvel(), w.energy, w.work, w.fast);
                for l in links.iter().filter(|l| l.ends.contains(&me)) {
                    let other = l.ends[if l.ends[0] == me { 1 } else { 0 }];
                    let o = went.get(other).copied().filter(|_| other != FIRM);
                    crate::trace::said!(Moving, "by body {other}: pushed {:.0} N s along {:.2?}, they have {:.0?} to give; it came with {:?} at {:?} turning {:?}", l.push, l.way, l.given, o.map(|o| o.energy), o.map(|o| o.vel), o.map(|o| o.spin));
                }
                for t in passed.iter().filter(|t| t.to == h) {
                    crate::trace::said!(Moving, "passed on by {}: {:.0} J, goes {:.1}", t.from.into_raw_parts().0, links[t.link].push * t.faster, t.speed);
                }
            }
        }
        if kinds.values().any(|k| k.0 > k.1) {
            for h in self.phys.islands.active_bodies() {
                let body = &mut self.phys.bodies[h];
                let kin = self.room.kin(body.colliders().first().and_then(|&c| thing(&self.phys.colliders[c])));
                let Some(&(has, may)) = kinds.get(&kin).filter(|k| kin != 0 && k.0 > k.1) else { continue };
                let share = (may / has).sqrt();
                body.set_linvel(body.linvel() * share, false);
                body.set_angvel(body.angvel() * share, false);
            }
        }
        let (began, had) = (std::time::Instant::now(), out.len());
        self.drift(out);
        let drifted = began.elapsed().as_secs_f64() * 1000.0;
        self.keep_out(ground, out);
        if crate::trace::debug(crate::trace::Moving) && began.elapsed().as_secs_f64() > 0.004 {
            crate::trace::said!(Moving, "drift: {} adrift met {} in {drifted:.1} ms, then the ground {:.1} ms, {} touches in all", self.rubble.len(), out.len() - had, began.elapsed().as_secs_f64() * 1000.0 - drifted, out.len());
        }
        let now = self.steps;
        self.room.hewn.retain(|_, c| c.1 > now);
        self.room.flung.retain(|_, until| *until > now);
        self.room.cloven.retain(|_, c| {
            c.retain(|c| c.until > now);
            !c.is_empty()
        });
        if !self.room.hollow.is_empty() {
            let mut hollows = std::mem::take(&mut self.room.hollow);
            hollows.retain(|&h, hollow| {
                let c = &self.phys.colliders[h];
                if c.parent().is_some_and(|h| self.phys.bodies[h].is_sleeping()) { return true; }
                hollow.floor(c.position().translation).0 > 0. &&
                    lowest_points(c).into_iter().flatten().any(|p| self.depth(p).is_some_and(|d| d.0 > 0.))
            });
            self.room.hollow = hollows;
        }
        for h in self.phys.islands.active_bodies() {
            let b = &mut self.phys.bodies[h];
            if b.activation().normalized_linear_threshold == LAID && quick(b) >= CREEPS * CREEPS { stir(b); }
        }
        // What a field pulls at comes to rest by the library's own measure, if it does.
        let pulled: HashSet<RigidBodyHandle> = self.fields.iter().map(|f| f.0).collect();
        self.rest(&pulled);
        if steps % 6 == 0 {
            self.rest_together(&pulled);
        }
        for (h, push) in pushed { if self.stirs(h, push) { self.up(h); } }
        self.bed(&pulled, out);
    }

    /// Static friction can hold a supported load after two seconds below 5 cm/s.
    /// Reject slow sliding and tipping too: even the far end must have stayed
    /// within 2 cm. A support removed or struck wakes the body as usual.
    fn rest(&mut self, pulled: &HashSet<RigidBodyHandle>) {
        let now = self.steps;
        for h in self.phys.islands.active_bodies() {
            let b = &self.phys.bodies[h];
            if pulled.contains(&h) || !b.is_dynamic() || b.is_sleeping() || b.linvel().length_squared() >= EASE * EASE || self.pinned(h) {
                continue;
            }
            let Some(w) = self.went.get(h.into_raw_parts().0 as usize) else { continue };
            if w.step != now || w.support < 0.1 * b.mass() * 9.81 * STEP { continue; }
            // A wedge switching corners can repeatedly turn the solver's
            // clearance into a bounce. Allow a slow support to lift it,
            // plus the usual restitution, but no fresh upwards kick.
            if w.vel.y <= 0. && b.linvel().y > 0. && w.fast < EASE && w.energy < 0.5 * b.mass() * EASE * EASE {
                let top = w.fast + BOUNCE * (w.gain - w.vel.y);
                if b.linvel().y > top {
                    let v = b.linvel().with_y(top);
                    self.phys.bodies[h].set_linvel(v, false);
                }
            }
            // Friction takes energy out of rocking too. A tile balanced
            // on a corner can rock in place without ever meeting the sleep
            // threshold. Require half a second inside the skin and
            // a reversal; leave rolling, sliding and falling alone.
            let b = &mut self.phys.bodies[h];
            if b.colliders().len() == 1 && w.fast < EASE && w.spin.dot(b.angvel()) < 0.
                && self.rocking.get(&h).is_some_and(|r| r.last + 6 >= now && (now - r.since) as f32 * STEP >= 0.5)
            {
                b.set_linvel(b.linvel().with_y(b.linvel().y * BOUNCE), false);
                b.set_angvel(b.angvel() * BOUNCE, false);
            }
            let b = &self.phys.bodies[h];
            if b.linvel().length_squared() >= 0.05 * 0.05 { continue; }
            let pose = *b.position();
            let r = self.resting.entry(h).or_insert(Rest { since: now, last: now, pose, quick: 0., slow: now, fast: now });
            if r.still(b, now, 1, SUNK, 2.) {
                // Leave removal from the active set to the island solver.
                // A still body in a moving pile must continue to carry its load.
                let b = &mut self.phys.bodies[h];
                b.set_linvel(Vector::ZERO, false);
                b.set_angvel(Vector::ZERO, false);
            }
        }
    }

    /// A block wedged on a rough face can keep switching corners, resetting
    /// the sleep timer on a whole heap. Check the excursion of every end, ten
    /// times a second. Never park just one part of a moving contact island.
    fn rest_together(&mut self, pulled: &HashSet<RigidBodyHandle>) {
        let now = self.steps;
        // How many there are in each island, whether one of them gets anywhere, whether one is awake, and for how many
        // steps none has been fast.
        let mut islands: HashMap<_, (usize, bool, bool, u64)> = HashMap::new();
        for h in self.phys.islands.active_bodies() {
            if let Some(i) = self.phys.islands.persistent_island_of(&self.phys.bodies, h) { islands.entry(i).or_insert((0, false, false, u64::MAX)).0 += 1; }
        }
        let mut creep = Vec::new();
        for h in self.phys.islands.active_bodies() {
            let b = &self.phys.bodies[h];
            let Some(island) = self.phys.islands.persistent_island_of(&self.phys.bodies, h) else { continue };
            let Some((many, goes, awake, calm)) = islands.get_mut(&island) else { continue };
            if self.pinned(h) || !b.is_dynamic() || pulled.contains(&h) || self.on_feet(b) {
                *goes = true;
                continue;
            }
            // Laid, and yet awake: it was stirred.
            if b.activation().normalized_linear_threshold == LAID { stir(&mut self.phys.bodies[h]); }
            let hangs = self.hangs(h);
            let b = &self.phys.bodies[h];
            let pose = *b.position();
            let r = self.rocking.entry(h).or_insert(Rest { since: now, last: now, pose, quick: 0., slow: now, fast: now });
            let heap = *many >= HEAP;
            let steady = if heap { r.still(b, now, 6, RATTLES, SETTLES) } else { r.still(b, now, 6, SUNK, 2.) };
            // What stays within so little is at rest, however it trembles there.
            let (a, speed2) = (b.activation(), b.linvel().length_squared());
            if quick(b) >= CREEPS * CREEPS { r.slow = now; }
            if quick(b) >= EASE * EASE { r.fast = now; }
            *calm = (*calm).min(now - r.fast);
            // In a heap the solver shifts them out of each other. They never all fit, and it goes round for minutes: one
            // rattles where it is, tonnes climb by themselves with no speed at all. What gets nowhere there, or goes no
            // faster than that, is at rest.
            let steady = steady || heap && (now - r.slow) as f32 * STEP >= SETTLES;
            let borne = self.went.get(h.into_raw_parts().0 as usize)
                .is_some_and(|w| w.step == now && w.support > 0.1 * b.mass() * 9.81 * STEP);
            if a.time_since_can_sleep >= a.time_until_sleep && speed2 < 0.05 * 0.05 { continue; }
            *awake = true;
            // One alone may float, or hang from a hand: it has to lie on something. In a heap friction holds some.
            *goes |= !(steady && (borne || heap || hangs));
            // In a heap it grinds on its neighbours. What gathers speed is falling, sliding or tipping, and goes on.
            if borne && !steady && speed2 < EASE * EASE {
                if quick(b) <= 1.1 * r.quick { creep.push((h, island)); }
                r.quick = quick(b);
            } else {
                r.quick = 0.;
            }
        }
        for (h, island) in creep {
            let (many, _, _, calm) = islands[&island];
            if many < HEAP { continue; }
            // The longer nothing in it has been fast, the less it leaves: every heap comes to an end.
            let left = GRINDS * (2. - calm as f32 * STEP / HALTS).clamp(0., 1.);
            let b = &mut self.phys.bodies[h];
            b.set_linvel(b.linvel() * left, false);
            b.set_angvel(b.angvel() * left, false);
        }
        islands.retain(|_, (_, goes, awake, _)| *awake && !*goes);
        if !islands.is_empty() {
            for h in self.phys.islands.active_bodies() {
                let Some(i) = self.phys.islands.persistent_island_of(&self.phys.bodies, h) else { continue };
                if islands.contains_key(&i) { lay(&mut self.phys.bodies[h]); }
            }
        }
    }

    /// How deep a point is in the ground, square to the ground's face there, and which way that face
    /// looks: as the library has it. Negative over the ground. Beyond the edge of the world the ground
    /// goes on as it is there: a corner may hang over it.
    fn depth(&self, p: Vector) -> Option<(f32, Vector)> {
        if let Some(under) = self.floor.caves.under(p) { return Some((under, Vector::Y)); }
        let [lo, hi] = self.floor.edge;
        let within = |v: f32, lo: f32, hi: f32| v.max(lo + 1e-3).min(hi - 1e-3);
        let p = Vector::new(within(p.x, lo.x, hi.x), p.y, within(p.z, lo.z, hi.z));
        let ray = Ray::new(Vector::new(p.x, p.y + 100.0, p.z), Vector::new(0.0, -1.0, 0.0));
        let floor = self.phys.colliders.get(self.floor.below(p)?)?;
        let hit = floor.shape().cast_ray_and_get_normal(floor.position(), &ray, 200.0, true)?;
        let up = if hit.normal.y < 0.0 { -hit.normal } else { hit.normal };
        Some(((100.0 - hit.time_of_impact) * up.y, up))
    }

    /// How deep a thing's lowest point is in the ground, square to the ground's face there, and which way
    /// that face looks, when it is deeper in than `SUNK`. The ground can come up about a thing between
    /// two steps: a rim thrown up beside it, earth run in under it.
    pub(crate) fn sunk(&self, ground: &Ground, b: Body) -> Option<(f32, Vector)> {
        let c = self.phys.colliders.get(b.collider)?;
        let (p, under) = lowest_points(c).into_iter().flatten().map(|p| (p, self.floor.caves.under(p).map_or_else(|| ground.height_at(p.x, p.z) - p.y, |u| if u > STEPS { u } else { 0. }))).max_by(|a, b| a.1.total_cmp(&b.1))?;
        if under <= SUNK {
            return None;
        }
        self.depth(p).filter(|d| d.0 > SUNK)
    }

    /// Nothing loose goes into the ground. The library lets a slender thing that lands on an edge sink in,
    /// a hand deep and more, before it finds the ground under it; so after each step whatever is deeper
    /// in than `SUNK` is brought back. What is landing is set on the ground at once, and stopped there as
    /// by a knock from below, which is added to `out`. What lies there and sinks slowly is eased back, so
    /// that this push and the library's own settle against each other and do not take turns.
    fn keep_out(&mut self, ground: &Ground, out: &mut Vec<Touch>) {
        // The point of every body awake that is deepest in, by the ground's height as the cells give it.
        let mut low: Vec<(RigidBodyHandle, ColliderHandle, Vector)> = Vec::new();
        for (handle, body) in dynamic_bodies(&self.phys.bodies, &self.dynamic) {
            if body.is_sleeping() {
                continue;
            }
            let mut worst: Option<(ColliderHandle, Vector, f32)> = None;
            for &part in body.colliders() {
                let Some(c) = self.phys.colliders.get(part) else { continue };
                if self.room.strides(thing(c)) { continue; }
                let hollow = self.room.hollow.get(&part).map_or(0., |h| h.floor(c.position().translation).0);
                for p in lowest_points(c).into_iter().flatten() {
                    // The floor of a hollow is one step a column here, and smooth for what touches it.
                    let under = match self.floor.caves.under(p) {
                        Some(u) => if u > STEPS || !c.is_enabled() { u } else { 0. },
                        None => ground.height_at(p.x, p.z) - p.y - hollow,
                    };
                    if under > 0.0 && worst.map_or(true, |w| under > w.2) {
                        worst = Some((part, p, under));
                    }
                }
            }
            if let Some((part, p, _)) = worst {
                low.push((handle, part, p));
            }
        }
        for (handle, part, p) in low {
            // Under the ground by that count: ask the library for the face it really has there. How deep
            // in is measured square to the face, so that what leans on a cliff is not taken for something
            // deep under its top.
            let Some((depth, face)) = self.depth(p).filter(|d| !self.room.beside(part, d.1)) else { continue };
            let depth = depth - self.room.hollow.get(&part).map_or(0., |h| h.floor(self.phys.colliders[part].position().translation).0);
            let sunk = if self.room.hollow.contains_key(&part) { 0.001 } else { SUNK };
            if depth <= sunk {
                continue;
            }
            let Some(body) = self.phys.bodies.get_mut(handle) else { continue };
            let closing = -body.velocity_at_point(p).dot(face);
            let rise = face * if closing > LANDS { depth } else { EASED * (depth - sunk) };
            body.set_translation(body.translation() + rise, false);
            if closing <= 0.0 {
                continue;
            }
            // The push at that point that stops it there: tried with one newton-second, then made up.
            let at = p + rise;
            body.apply_impulse_at_point(face, at, false);
            let gave = closing + body.velocity_at_point(at).dot(face);
            let impulse = closing / gave.max(1e-6);
            body.apply_impulse_at_point(face * (impulse - 1.0), at, false);
            if !self.phys.colliders[part].is_enabled() {
                // Nobody else holds rubble back along the ground.
                let v = body.linvel();
                let slide = v - face * v.dot(face);
                body.set_linvel(v - slide.normalize_or_zero() * (BITES * closing).min(slide.length()), false);
                body.set_angvel(body.angvel() * 0.5, false);
            }
            // What sets it back up comes out of its own motion. Else a bar that turns on its ends is lifted at every
            // turn, and never lies still.
            let pull = self.went.get(handle.into_raw_parts().0 as usize).filter(|w| w.step == self.steps).map_or(Vector::Y * (-9.81 * STEP), |w| w.pull);
            let (has, owes) = (body.kinetic_energy(), -pull.dot(rise) / STEP * body.mass());
            if owes > 0. && has > 0. && !self.room.hollow.contains_key(&part) {
                let left = (1. - owes / has).max(0.).sqrt();
                body.set_linvel(body.linvel() * left, false);
                body.set_angvel(body.angvel() * left, false);
            }
            let id = self.phys.colliders.get(part).and_then(thing);
            out.push(Touch { a: id, b: None, impulse, closing, share: (impulse / (body.mass().max(0.05) * closing)).min(1.).sqrt(), at: at.into(), dir: [-face.x, -face.y, -face.z] });
        }
    }

    /// A small hard part at rest between nearly parallel faces sticks to
    /// the fixed one. At a large mass ratio the iterative solver can turn
    /// it in place and sink the load through both faces in a single step.
    /// Keep its last seat. Sample the load's underside above that seat.
    pub(crate) fn backed(&mut self, th: &Thing, heavy: Body, up: Vector) -> Option<Vector> {
        let light = th.body?;
        let fixed = Pose::from_parts(th.pos.into(), Rotation::from_array(th.rot));
        let c = &self.phys.colliders[light.collider];
        let pose = fixed * *c.position_wrt_parent()?;
        let height = (c.shape().as_support_map()?.support_point(&pose, up) - pose.translation).dot(up);
        let high = pose.translation + up * height;
        let weight = &self.phys.bodies[heavy.body];
        let c = &self.phys.colliders[heavy.collider];
        let id = thing(c)?;
        let room = self.room.of.get(&(th.id.min(id), th.id.max(id))).copied().unwrap_or_default();
        // Limit the correction to what could have moved into the seat.
        let w = self.went.get(heavy.body.into_raw_parts().0 as usize).filter(|w| w.step == self.steps)?;
        let came = w.vel + w.spin.cross(high - w.mid);
        let reach = (-came.dot(up) + w.gain).max(0.) * STEP + 0.005;
        let ray = Ray::new(high - up * (reach + room + 0.1), up);
        let pose = *weight.position() * *c.position_wrt_parent()?;
        let depth = (reach + 0.1 - c.shape().cast_ray(&pose, &ray, reach + 0.105, false)?).min(reach);
        let part = &mut self.phys.bodies[light.body];
        part.set_position(fixed, false);
        part.set_linvel(Vector::ZERO, false);
        part.set_angvel(Vector::ZERO, false);
        if depth > 0.0005 {
            let load = &mut self.phys.bodies[heavy.body];
            load.set_translation(load.translation() + up * (depth - 0.0005), false);
        }
        Some(high)
    }

    /// Stop the load at the centre of the seats that took its weight.
    /// A support off to one side turns it. The impulse only removes energy.
    pub(crate) fn rest_on(&mut self, heavy: Body, at: Vector, up: Vector, seat: Option<[f32; 4]>) -> f32 {
        let load = &mut self.phys.bodies[heavy.body];
        let arm = (at - load.center_of_mass()).cross(up);
        if arm.length() < 0.02 && load.angvel().length() < 0.03 {
            // Just as for the wedged part, keep a broad, level seat from
            // rocking by the solver's residual angle each time it presses.
            if let Some(q) = seat {
                let local = self.phys.colliders[heavy.collider].position_wrt_parent().unwrap();
                load.set_rotation(Rotation::from_array(q) * local.rotation.inverse(), false);
            }
            let v = load.linvel();
            let slowed = (-v.dot(up)).max(0.);
            let slip = v - up * v.dot(up);
            let drag = slip.clamp_length_max(0.7 * slowed);
            load.set_angvel(Vector::ZERO, false);
            load.set_linvel(v + up * slowed - drag, false);
            return slowed * load.mass();
        }
        let closing = -load.velocity_at_point(at).dot(up);
        if closing <= 0. { return 0.; }
        let impulse = closing / (load.mass().recip() + arm.dot(load.mass_properties().effective_world_inv_inertia * arm));
        load.apply_impulse_at_point(up * impulse, at, false);
        impulse
    }

    /// What lies on something and is soft sags there: it loses this share of its turning, and does not
    /// roll on. Part of a bigger body, it slows the whole by its share of the weight.
    pub fn sag(&mut self, b: Body, share: f32) {
        let part = (self.part_mass(b.collider) / self.heft(b).max(1e-6)).min(1.0);
        if let Some(body) = self.phys.bodies.get_mut(b.body) {
            if !body.is_sleeping() {
                let w = body.angvel() * (1.0 - share * part);
                body.set_angvel(w, false);
            }
        }
    }

    /// Where a thing is now: position, rotation, velocity, and whether it is at rest.
    pub fn pose(&self, b: Body) -> Option<([f32; 3], [f32; 4], [f32; 3], bool)> {
        let body = self.phys.bodies.get(b.body)?;
        let at = self.middle(b)?;
        let (p, r, v) = (at.translation, at.rotation, body.velocity_at_point(at.translation));
        Some(([p.x, p.y, p.z], [r.x, r.y, r.z, r.w], [v.x, v.y, v.z], body.is_sleeping() || body.is_fixed()))
    }

    /// True when a thing's body can move (it is not fixed in place).
    pub fn moves(&self, b: Body) -> bool {
        self.phys.bodies.get(b.body).is_some_and(|body| self.loose(b.body, body))
    }

    /// Gather loose targets once for all fast bodies in this step. Some are still
    /// asleep here but may be thrown into another flight by the first impact.
    pub(crate) fn flights(&mut self) {
        self.mobile.at.values_mut().for_each(Vec::clear);
        self.mobile.broad.clear();
        for (_, b) in dynamic_bodies(&self.phys.bodies, &self.dynamic) {
            for &h in b.colliders() {
                let c = &self.phys.colliders[h];
                if c.is_enabled() {
                    let ball = c.shape().compute_local_bounding_sphere();
                    let (wide, at) = (ball.radius + ball.center.length(), c.position().translation);
                    let list = if wide > BROAD { &mut self.mobile.broad } else {
                        self.mobile.at.entry([at.x, at.z].map(|x| (x / SQUARE).floor() as i32)).or_default()
                    };
                    list.push((h, wide));
                }
            }
        }
    }

    /// First contact along a moving solid's path, in seconds. A wall may have just been
    /// cut into pieces: the library's spatial index won't know them until the next step.
    /// Loose things it comes on to slower than `closing` do not count: they go along with it.
    pub(crate) fn sweep(&self, b: Body, from: Vector, vel: Vector, dt: f32, skip: &[ThingId], closing: f32) -> Option<(f32, Option<ThingId>, Vector)> {
        use rapier3d::parry::{bounding_volume::Aabb, query::{cast_shapes, ShapeCastOptions}};
        let moving = self.phys.colliders.get(b.collider)?;
        let mut start = *moving.position();
        start.translation = from + start.rotation * offset(moving);
        let bounds = moving.shape().compute_aabb(&start);
        let (low, high) = (bounds.mins - from, bounds.maxs - from);
        let mut first = None;
        let mut options = ShapeCastOptions { max_time_of_impact: dt, stop_at_penetration: false, ..Default::default() };
        // The building's fixed walls are already indexed. Include everything
        // loose and anything that appeared or changed since that index was made.
        let end = from + vel * dt;
        let path = Aabb::new(from.min(end) + low, from.max(end) + high);
        let query = self.phys.query_pipeline();
        let reach = 0.5 * (high - low).length();
        let middle = from + 0.5 * (low + high);
        let mut candidates: Vec<_> = self.mobile.near(middle, reach + vel.length() * dt).filter(|&&(h, wide)| {
            // Too far off to come together in this step, however the two go.
            let Some(c) = self.phys.colliders.get(h) else { return false };
            let Some(body) = c.parent().and_then(|p| self.phys.bodies.get(p)) else { return true };
            let at = c.position_wrt_parent().map_or(body.translation(), |local| *body.position() * local.translation);
            let gap = reach + wide + ((vel - body.linvel()).length() + body.angvel().length() * (at - body.center_of_mass()).length()) * dt;
            at.distance_squared(middle) <= gap * gap
        }).map(|&(h, _)| h).collect();
        candidates.extend(query.intersect_aabb_conservative(path).map(|(h, _)| h));
        candidates.extend_from_slice(&self.unindexed);
        candidates.sort_unstable_by_key(|h| h.into_raw_parts());
        candidates.dedup();
        for handle in candidates {
            let Some(c) = self.phys.colliders.get(handle) else { continue };
            let id = thing(c);
            if c.user_data == WAITING || c.parent() == Some(b.body) || !c.is_enabled() || id.is_some_and(|id| skip.contains(&id)) {
                continue;
            }
            let body = c.parent().and_then(|h| self.phys.bodies.get(h));
            let pose = match (body, c.position_wrt_parent()) {
                (Some(body), Some(local)) => *body.position() * *local,
                _ => *c.position(),
            };
            let other = body.map_or(Vector::ZERO, |body| body.velocity_at_point(pose.translation));
            if closing > 0. && c.parent().zip(body).is_some_and(|(h, b)| self.loose(h, b)) && (vel - other).length_squared() < closing * closing {
                continue;
            }
            // Reject distant parts in their own moving frame before the exact cast.
            let end = from + (vel - other) * options.max_time_of_impact;
            let (lo, hi) = (from.min(end) + low, from.max(end) + high);
            let bounds = c.shape().compute_aabb(&pose);
            if lo.cmpgt(bounds.maxs).any() || hi.cmplt(bounds.mins).any() {
                continue;
            }
            let mut try_shape = |shape: &dyn rapier3d::parry::shape::Shape| {
                if let Ok(Some(hit)) = cast_shapes(&start, vel, moving.shape(), &pose, other, shape, options) {
                    let at = hit.time_of_impact;
                    if at >= 0. && at <= options.max_time_of_impact {
                        options.max_time_of_impact = at;
                        first = Some((at, id, pose.rotation * hit.normal2));
                    }
                }
            };
            // Parry's heightfield cast stops at the starting cells for level flight.
            // On a hillside, a horizontal path can still run straight into the ground.
            if let Some(ground) = c.shape().as_heightfield().filter(|_| vel.y == 0.) {
                let local = Aabb::new(lo - pose.translation, hi - pose.translation);
                ground.map_elements_in_local_aabb(&local, &mut |_, tri| try_shape(tri));
            } else {
                try_shape(c.shape());
            }
        }
        first
    }

    /// The first thing a ray meets: how far along it, and which thing. The ground is left out.
    pub fn ray(&self, from: [f32; 3], dir: [f32; 3], far: f32) -> Option<(f32, ThingId)> {
        self.first(from.into(), dir.into(), far, &|_, c| thing(c).is_some())
    }

    /// So much is new since the last step that a ray has to try all of it one by one.
    pub(crate) fn unsorted(&self) -> bool {
        self.unindexed.len() > 16
    }

    /// The first thing between two points, `who` aside.
    pub(crate) fn between(&self, from: Vector, dir: Vector, far: f32, who: Option<ThingId>) -> Option<ThingId> {
        self.first(from, dir, far, &|_, c| thing(c).is_some_and(|id| Some(id) != who)).map(|hit| hit.1)
    }

    /// The same of such things as stand.
    pub(crate) fn stands(&self, from: Vector, dir: Vector, far: f32, such: &dyn Fn(ThingId) -> bool) -> Option<(f32, ThingId)> {
        let moves = |c: &Collider| c.parent().and_then(|h| Some((h, self.phys.bodies.get(h)?))).is_some_and(|(h, b)| self.loose(h, b));
        self.first(from, dir, far, &|_, c| thing(c).is_some_and(such) && !moves(c))
    }

    fn first(&self, from: Vector, dir: Vector, far: f32, which: &dyn Fn(ColliderHandle, &Collider) -> bool) -> Option<(f32, ThingId)> {
        let ray = Ray::new(from, dir);
        let mut hit = self.phys.cast_ray(&ray, far, true, QueryFilter::default().predicate(&which))
            .and_then(|(h, t)| Some((t, thing(self.phys.colliders.get(h)?)?)));
        // A scene with nothing loose skips motion altogether. Newly added and
        // freshly cut parts still have to be reachable by the hand.
        for &h in &self.unindexed {
            let Some(c) = self.phys.colliders.get(h).filter(|c| which(h, c)) else { continue };
            let Some(id) = thing(c) else { continue };
            let limit = hit.map_or(far, |(t, _)| t);
            if let Some(t) = c.shape().cast_ray(c.position(), &ray, limit, true) {
                hit = Some((t, id));
            }
        }
        hit
    }
}

/// Metres the end of a body that got farthest can be at most from where it was.
fn strays(was: &Pose, is: &Pose, b: &RigidBody) -> f32 {
    let chord = 2. * (1. - crate::math::square(was.rotation.dot(is.rotation))).max(0.).sqrt();
    was.translation.distance(is.translation) + chord * b.mass_properties().max_extent()
}

/// Metres per second squared of the end of a body that may go fastest.
fn quick(b: &RigidBody) -> f32 {
    b.linvel().length_squared() + b.angvel().length_squared() * crate::math::square(b.mass_properties().max_extent())
}

/// How one pair touched in this step.
struct Contact {
    /// As it is told of: one push for all that passed between the two, for where they touch in several places, pushes
    /// against each other cancel.
    touch: Touch,
    /// The bodies of the two, if they move, and if they do not.
    loose: [Option<RigidBodyHandle>; 2],
    firm: [Option<RigidBodyHandle>; 2],
    /// How fast each came on at the other there, and how fast it goes there now. A knock passed on through it in this
    /// same step (the far end of a lever) has made it faster than it came.
    came: [f32; 2],
    goes: [f32; 2],
    /// The two sides of a cut bear on each other with all of it. The solver needs a few points for that, and what it puts
    /// there is no load of the parts it happens to be.
    cut: bool,
}

/// Where two parts meet, `one` being the first of the pair: each point by what it carried, and the one that carried the most.
fn place(one: &Collider, pair: &ContactPair) -> Option<(Vector, Vector)> {
    let (mut centre, mut weight) = (Vector::ZERO, 0.);
    let mut most: Option<(f32, Vector)> = None;
    for m in pair.solver_manifolds() {
        for pt in &m.points {
            let local = m.subshape_pos1().map_or(pt.local_p1, |pos| *pos * pt.local_p1);
            let point = *one.position() * local;
            centre += point * pt.data.impulse;
            weight += pt.data.impulse;
            if most.is_none_or(|(i, _)| pt.data.impulse > i) { most = Some((pt.data.impulse, point)); }
        }
    }
    let (_, at) = most?;
    Some((if weight > 0. { centre / weight } else { at }, at))
}

/// None if nothing passed between them. `went`: how every body went into the step.
fn contact(phys: &PhysicsWorld, room: &Room, went: &[Went], steps: u64, pair: &ContactPair) -> Option<Contact> {
    if !pair.has_any_active_contact() { return None; }
    let push = pair.total_impulse();
    let impulse = push.length();
    if impulse <= 1e-4 { return None; }
    let (n, bodies) = (push / impulse, &phys.bodies);
    let (c1, c2) = (phys.colliders.get(pair.collider1)?, phys.colliders.get(pair.collider2)?);
    // How fast a body went at a point before this step: not at all, if it stood or slept.
    let before = |h: Option<RigidBodyHandle>, p: Vector| {
        let w = h.and_then(|h| went.get(h.into_raw_parts().0 as usize)).filter(|w| w.step == steps);
        w.map_or(Vector::ZERO, |w| w.vel + w.spin.cross(p - w.mid))
    };
    let moves = |h: RigidBodyHandle| bodies.get(h).filter(|b| b.is_dynamic());
    // Where a point of a body was before this step, and where one of before it is now. A light one can be metres
    // off by now, and there the other never was.
    let both = |h: RigidBodyHandle| Some((went.get(h.into_raw_parts().0 as usize)?.pose, *moves(h)?.position()));
    let earlier = |h: Option<RigidBodyHandle>, p: Vector| h.and_then(both).map_or(p, |(then, now)| then * (now.inverse() * p));
    let later = |h: RigidBodyHandle, p: Vector| both(h).map_or(p, |(then, now)| now * (then.inverse() * p));
    // What each spent on the other where they met: its push times how fast it came on, and along the face as much as
    // rubbing can pass on.
    let (place, at) = place(c1, pair)?;
    let (met, point) = (earlier(c1.parent(), place), earlier(c1.parent(), at));
    let closing = (before(c1.parent(), met) - before(c2.parent(), met)).dot(n);
    // A rotating end is faster but carries less inertia. A unit
    // impulse there changes the normal speed by 1/m + r×n · I⁻¹(r×n).
    let mut share = 1.;
    if closing > 0.3 {
        let (mut shift, mut turn) = (0., 0.);
        for body in [c1.parent(), c2.parent()].into_iter().flatten().filter_map(moves) {
            let axis = (place - body.center_of_mass()).cross(n);
            shift += body.mass().max(0.05).recip();
            turn += axis.dot(body.mass_properties().effective_world_inv_inertia * axis);
        }
        if shift > 0. { share = (shift / (shift + turn.max(0.))).sqrt(); }
    }
    let loose = [c1.parent(), c2.parent()].map(|h| h.filter(|&h| moves(h).is_some()));
    let firm = [c1.parent(), c2.parent()].map(|h| h.filter(|&h| moves(h).is_none()));
    let (mut came, mut goes) = ([0.; 2], [0.; 2]);
    for (side, way) in [(0, n), (1, -n)] {
        if loose[1 - side].is_none() { continue; }
        let along = |v: Vector| { let on = v.dot(way); on.max(0.) + (v - way * on).length() };
        came[side] = along(before([c1.parent(), c2.parent()][side], point));
        goes[side] = loose[side].and_then(|h| Some(along(moves(h)?.velocity_at_point(later(h, point))))).unwrap_or(0.);
    }
    let cut = room.cut(&phys.colliders, pair.collider1, pair.collider2).is_some_and(|[m, ..]| n.dot(m) > 0.9);
    Some(Contact { touch: Touch { a: thing(c1), b: thing(c2), impulse, closing, share, at: place.into(), dir: n.into() }, loose, firm, came, goes, cut })
}

/// What stops rubble: a part of a thing that stands or lies still. Not the ground, which is `Bodies::keep_out`'s, nor the
/// walls about the world, which `Bodies::drift` keeps it within.
fn still(phys: &PhysicsWorld) -> impl Fn(ColliderHandle, &Collider) -> bool + '_ {
    move |_, c| {
        c.is_enabled()
            && thing(c).is_some()
            && c.parent().and_then(|p| phys.bodies.get(p)).is_none_or(|b| !b.is_dynamic() || b.is_sleeping() || b.linvel().length_squared() < EASE * EASE)
    }
}

/// The one part of a body, and where its shape stands now: the library moves the part's own record only as it steps.
fn part(phys: &PhysicsWorld, h: RigidBodyHandle) -> Option<(&Collider, Pose)> {
    let body = phys.bodies.get(h)?;
    let c = phys.colliders.get(*body.colliders().first()?)?;
    Some((c, c.position_wrt_parent().map_or(*body.position(), |local| *body.position() * *local)))
}

/// What a piece of rubble comes to in this step: the way it goes, and the way it is pulled if that is another. Of each
/// the first still thing in the way of its middle, no further off than the piece reaches: the part, the point of its
/// face, the way that face looks, and how far the piece is beyond it. What its middle is inside of does not count: it
/// came to be in there, and leaves it as it goes.
fn ahead(phys: &PhysicsWorld, went: &[Went], steps: u64, h: RigidBodyHandle) -> [Option<Met>; 2] {
    let mut met = [None; 2];
    let body = &phys.bodies[h];
    if body.is_sleeping() { return met; }
    let Some(w) = went.get(h.into_raw_parts().0 as usize).filter(|w| w.step == steps) else { return met };
    // The furthest it reaches along a way.
    let end = |way: Vector| {
        let ends = body.colliders().iter().filter_map(|c| {
            let c = phys.colliders.get(*c)?;
            Some(nearest(c, &c.position_wrt_parent().map_or(*body.position(), |local| *body.position() * *local), -way).dot(way))
        });
        ends.fold(f32::NEG_INFINITY, f32::max)
    };
    let to = body.center_of_mass();
    let path = to - w.mid;
    let pull = (body.linvel() - w.vel).normalize_or_zero();
    let goes = path.length();
    let way = if goes > GETS_ON { path / goes } else { pull };
    let still = still(phys);
    let look = |way: Vector, from: Vector, far: f32| -> Option<Met> {
        let far = far + (end(way) - to.dot(way)).max(0.);
        let mut first: Option<(f32, ColliderHandle, Vector)> = None;
        for (other, _, hit) in phys.intersect_ray(Ray::new(from, way), far, true, QueryFilter::default().predicate(&still)) {
            if hit.time_of_impact > 1e-4 && first.is_none_or(|f| hit.time_of_impact < f.0) { first = Some((hit.time_of_impact, other, hit.normal)); }
        }
        let (t, other, n) = first?;
        let at = from + way * t;
        let deep = at.dot(n) + end(-n);
        (deep > 0.).then_some((other, (at, n, deep)))
    };
    if way != Vector::ZERO { met[0] = look(way, w.mid, goes); }
    if pull != Vector::ZERO && way.dot(pull) < 0.9 { met[1] = look(pull, to, 0.); }
    met
}

/// What a thing's collider is marked with: its id plus one, and where the middle of its shape lies from
/// the thing's own (see `shape_of`).
/// Let the library put a body away, together with all it touches, as soon as it can. `sleep()` would only flag
/// it: a group that has lost a contact is not put away until the library has looked whether it still hangs
/// together, a second later at times, and all that while what is flagged is pulled on and touches nothing any
/// more. It falls through the ground.
fn lay(body: &mut RigidBody) {
    body.set_linvel(Vector::ZERO, false);
    body.set_angvel(Vector::ZERO, false);
    let rest = body.activation_mut();
    rest.normalized_linear_threshold = LAID;
    rest.angular_threshold = RigidBodyActivation::default_angular_threshold();
    rest.time_since_can_sleep = rest.time_until_sleep;
}

/// It is on its way again, and goes to sleep only when it is as slow as anything else has to be.
fn stir(body: &mut RigidBody) {
    body.activation_mut().normalized_linear_threshold = RigidBodyActivation::default_normalized_linear_threshold();
}

fn tag(id: ThingId, off: Vector) -> u128 {
    (id as u128 + 1) | (off.x.to_bits() as u128) << 32 | (off.y.to_bits() as u128) << 64 | (off.z.to_bits() as u128) << 96
}

/// The thing a collider is the shape of. None for the ground and its walls.
fn thing(c: &Collider) -> Option<ThingId> {
    (c.user_data as u32).checked_sub(1)
}

/// The point of a collider's shape, standing at `pose`, that lies nearest a face looking along `n`.
fn nearest(c: &Collider, pose: &Pose, n: Vector) -> Vector {
    furthest(c.shape(), pose, -n)
}

/// The point of a shape, standing at `pose`, that lies furthest along a way.
fn furthest(shape: &dyn rapier3d::geometry::Shape, pose: &Pose, way: Vector) -> Vector {
    if let Some(s) = shape.as_support_map() {
        return s.support_point(pose, way);
    }
    let parts = shape.as_compound().into_iter().flat_map(|c| c.shapes()).map(|(at, s)| furthest(&**s, &(*pose * *at), way));
    parts.max_by(|a, b| a.dot(way).total_cmp(&b.dot(way))).unwrap_or(pose.translation)
}

/// Where a face that looks along `n` pushes on a shape that stands on it, from `mid`: of all it touches the face with, the
/// point nearest to under its middle. Zero if its middle is over that: there it stands.
fn foot(shape: &dyn rapier3d::geometry::Shape, pose: &Pose, n: Vector, mid: Vector) -> Vector {
    const TOUCHES: f32 = 0.01;
    let mut feet = Vec::new();
    corners(shape, pose, n, &mut feet);
    let low = feet.iter().map(|p| p.dot(n)).fold(f32::INFINITY, f32::min);
    feet.retain(|p| p.dot(n) < low + TOUCHES);
    for p in &mut feet { *p -= mid + n * (*p - mid).dot(n); }
    let mut near = Vector::INFINITY;
    for (i, &a) in feet.iter().enumerate() {
        for &b in &feet[i..] {
            let side = b - a;
            let p = a + side * (-a.dot(side) / side.length_squared().max(1e-9)).clamp(0., 1.);
            if p.length_squared() < near.length_squared() { near = p; }
        }
    }
    // Nearest it is only if nothing of the others lies on this side of it: else the middle is between them.
    let far = near.length_squared();
    if !far.is_finite() || far < 1e-6 || feet.iter().any(|p| p.dot(near) < far * 0.99) { return Vector::ZERO; }
    near + n * (low - mid.dot(n))
}

/// The points of a shape, standing at `pose`, that can touch a face looking along `n`.
fn corners(shape: &dyn rapier3d::geometry::Shape, pose: &Pose, n: Vector, out: &mut Vec<Vector>) {
    if let Some(b) = shape.as_cuboid() {
        let sign = |i: usize, bit: usize| if i & bit == 0 { -1. } else { 1. };
        out.extend((0..8).map(|i| *pose * (b.half_extents * Vector::new(sign(i, 1), sign(i, 2), sign(i, 4)))));
    } else if let Some(rod) = shape.as_cylinder() {
        // Round each end: down along its face, up, and to the sides.
        let axis = pose.rotation * Vector::Y;
        let down = (axis * axis.dot(n) - n).try_normalize().unwrap_or(pose.rotation * Vector::X);
        for end in [-rod.half_height, rod.half_height] {
            out.extend([down, -down, down.cross(axis), axis.cross(down)].map(|way| pose.translation + axis * end + way * rod.radius));
        }
    } else if let Some(hull) = shape.as_shape::<Faceted>() {
        out.extend(hull.points().iter().map(|&p| *pose * p));
    } else if let Some(all) = shape.as_compound() {
        for (at, s) in all.shapes() { corners(&**s, &(*pose * *at), n, out); }
    }
}

/// Where the middle of a thing's collider lies from the thing's own middle, along the thing's own axes.
fn offset(c: &Collider) -> Vector {
    let part = |shift: u32| f32::from_bits((c.user_data >> shift) as u32);
    if thing(c).is_some() {
        Vector::new(part(32), part(64), part(96))
    } else {
        Vector::ZERO
    }
}

/// The points of a part that can be lowest: the corners of a box, the low side of each end of a rod, the
/// underside of a ball.
fn lowest_points(c: &Collider) -> [Option<Vector>; 8] {
    let (pose, shape) = (c.position(), c.shape());
    let at = |local: Vector| pose.rotation * local + pose.translation;
    let mut out = [None; 8];
    if let Some(b) = shape.as_cuboid() {
        let h = b.half_extents;
        for (i, slot) in out.iter_mut().enumerate() {
            let sign = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
            *slot = Some(at(Vector::new(sign(1) * h.x, sign(2) * h.y, sign(4) * h.z)));
        }
    } else if let Some(cyl) = shape.as_cylinder() {
        // Down along each end's face, as far as the rim.
        let axis = pose.rotation * Vector::Y;
        let down = -Vector::Y + axis * axis.y;
        let rim = if down.length() > 1e-4 { down.normalize() * cyl.radius } else { Vector::ZERO };
        for (slot, end) in out.iter_mut().zip([-cyl.half_height, cyl.half_height]) {
            *slot = Some(at(Vector::new(0.0, end, 0.0)) + rim);
        }
    } else if let Some(hull) = shape.as_shape::<Faceted>() {
        out[0] = hull.points().iter().map(|&v| at(v)).min_by(|a,b| a.y.total_cmp(&b.y));
    } else if let Some(ball) = shape.as_ball() {
        out[0] = Some(pose.translation - Vector::Y * ball.radius);
    } else if let Some(blocks) = shape.as_compound() {
        // What has holes in it: the lowest corner of each block of it, and of those the lowest.
        let mut low: Vec<Vector> = blocks.shapes().iter().map(|(at, s)| furthest(&**s, &(*pose * *at), -Vector::Y)).collect();
        low.sort_by(|a, b| a.y.total_cmp(&b.y));
        for (slot, p) in out.iter_mut().zip(low) { *slot = Some(p); }
    } else if !c.is_enabled() {
        // What drifts has no contacts to find the ground with: its lowest reach, under its middle.
        let bounds = shape.compute_aabb(pose);
        out[0] = Some(Vector::new(pose.translation.x, bounds.mins.y, pose.translation.z));
    }
    out
}

/// A convex part of a collider in its own local axes.
fn solid(shape: &Shape) -> ColliderBuilder {
    match *shape {
        Shape::Box { half } => ColliderBuilder::cuboid(half[0], half[1], half[2]),
        Shape::Ball { r } => ColliderBuilder::ball(r),
        // A paper-thin shaving can be below the library's tolerance. It still has mass and must fall before becoming
        // litter.
        Shape::Hull(ref h) => ColliderBuilder::new(h.solid().unwrap_or_else(|| SharedShape::ball(crate::math::cbrt(0.2387 * h.volume)))),
        Shape::Rod { r, half } => ColliderBuilder::cylinder(half, r),
    }
}

// Cache the compound across regroupings. All the blocks belong to one
// collider, so the solver still sees one part with a single mass.
pub(crate) fn compound(blocks: &[(Shape, Vector)]) -> SharedShape {
    SharedShape::compound(blocks.iter().map(|(s, p)| {
        (Pose::from_translation(*p), solid(s).build().shared_shape().clone())
    }).collect())
}

fn whole_shape(th: &Thing) -> (ColliderBuilder, Vector) {
    let shape = match th.cells.as_ref().and_then(|g| g.collider.clone()) {
        Some(c) => ColliderBuilder::new(c),
        None => solid(&th.shape),
    };
    (dressed(shape, th), Vector::ZERO)
}

fn dressed(shape: ColliderBuilder, th: &Thing) -> ColliderBuilder {
    shape.mass(th.mass().max(0.05)).friction(0.7).restitution(0.05).active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS).user_data(tag(th.id, Vector::ZERO))
}

/// Keep sleepers: a body may wake during this step and need its old pose.
/// Re-resolve each occupied slot so the handle has the current generation.
fn dynamic_bodies<'a>(bodies: &'a RigidBodySet, dynamic: &'a Slots) -> impl Iterator<Item = (RigidBodyHandle, &'a RigidBody)> + 'a {
    dynamic.ids().map(|id| {
        let (body, handle) = bodies.get_unknown_gen(id).unwrap();
        (handle, body)
    })
}

#[cfg(test)]
const UPRIGHT: [f32; 4] = [0., 0., 0., 1.];

/// A flat, still yard. Keep the handles so tests can step just the bodies.
#[cfg(test)]
fn blocks(parts: &[(&str, Shape, [f32; 3], [f32; 4], bool)]) -> (crate::World, Vec<Body>) {
    use crate::sky::Pin;
    let mut world = crate::World::new(20, 20, 0.5, 1);
    for pin in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
        world.sky.pin(pin, Some(0.));
    }
    let ids: Vec<_> = parts.iter().map(|&(stuff, ref shape, pos, rot, held)| world.add(crate::things::Spec {
        stuff: world.table.id(stuff), shape: shape.clone(), pos, rot, held,
        vessel: 0., water: 0., assembly: 0, cast: Default::default(),
    })).collect();
    world.begin();
    let bodies = ids.into_iter().map(|id| world.thing(id).unwrap().body.unwrap()).collect();
    (world, bodies)
}

#[test]
fn a_piece_made_loose_before_begin_moves_on_the_first_step() {
    let mut w = crate::World::new(20, 20, 0.5, 1);
    let id = w.add(crate::things::Spec {
        stuff: w.table.id("iron"), shape: Shape::Box { half: [0.2; 3] }, pos: [3., 5., 3.],
        rot: UPRIGHT, held: true, vessel: 0., water: 0., assembly: 0, cast: Default::default(),
    });
    w.things.get_mut(id).unwrap().free = true;
    w.begin();
    w.step(STEP);
    assert!(w.thing(id).unwrap().pos[1] < 5.);
}

#[test]
fn moving_slots_follow_release_and_reuse() {
    let shape = Shape::Box { half: [0.1; 3] };
    let all: Vec<_> = (0..130).map(|i| ("wood", shape.clone(),
        [1.0 + (i % 13) as f32 * 0.5, 0.1, 1.0 + (i / 13) as f32 * 0.5], UPRIGHT, true)).collect();
    let (mut w, _) = blocks(&all);
    for i in [129, 64, 0, 63] { w.let_go(i, [0., 1., 0.]); }
    w.step(STEP);
    w.end(64);
    assert_eq!(w.things.len(), 129);
    assert!(w.things.remove(64).is_none());
    w.things.recycle(&[64]);
    for _ in 0..crate::things::RESTS { w.things.pass(); }
    let replacement = w.add(crate::things::Spec { stuff: w.table.id("wood"), shape, pos: [8., 0.1, 8.],
        rot: UPRIGHT, held: true, vessel: 0., water: 0., assembly: 0, cast: Default::default() });
    assert_eq!(replacement, 64);
    assert_eq!(w.things.len(), w.things.iter().count());
    assert!(w.things.moving_mut().map(|t| t.id).eq([0, 63, 129]));
    w.step(STEP);
    w.let_go(replacement, [1., 0., 0.]);
    w.step(STEP);
    assert!(w.things.moving().map(|t| t.id).eq([0, 63, 64, 129]));
}

/// A stone past holding together comes down on a light board that lies on two blocks. The board goes no faster
/// for it than the stone came.
#[test]
fn rubble_passes_on_no_more_than_its_own_speed() {
    let block = |half| Shape::Box { half };
    let (mut w, b) = blocks(&[
        ("stone", block([0.1, 0.5, 0.3]), [4.6, 0.5, 5.], UPRIGHT, true),
        ("stone", block([0.1, 0.5, 0.3]), [5.4, 0.5, 5.], UPRIGHT, true),
        ("wood", block([0.5, 0.01, 0.3]), [5., 1.01, 5.], UPRIGHT, false),
        ("stone", block([0.2; 3]), [5., 2.3, 5.], UPRIGHT, false),
    ]);
    w.bodies.crumble(b[3]);
    let (mut board, mut stone, mut out) = (0f32, 0f32, Vec::new());
    for _ in 0..90 {
        w.bodies.step(&w.ground, &mut out);
        board = board.max(w.bodies.going(b[2]).length());
        stone = stone.max(w.bodies.going(b[3]).length());
    }
    println!("the stone came at {stone:.2} m/s, the board went {board:.2} at the most");
    assert!(stone > 4. && board > 0.5 && board < stone * 1.1);
}

/// An early hit on a moving board and a late one after it has lain down both pass the blow on.
/// A chip too light to stir it still makes contact but leaves it in its bed.
#[test]
fn rubble_stirs_a_board_only_if_it_hits_hard_enough() {
    let block = |half| Shape::Box { half };
    for (half, start, wakes) in [(0.2, -5., true), (0.2, 0., true), (0.01, 0., false)] {
        let (mut w, b) = blocks(&[
            ("stone", block([0.1, 0.5, 0.3]), [4.6, 0.5, 5.], UPRIGHT, true),
            ("stone", block([0.1, 0.5, 0.3]), [5.4, 0.5, 5.], UPRIGHT, true),
            ("wood", block([0.5, 0.01, 0.3]), [5., 1.01, 5.], UPRIGHT, false),
            ("stone", block([half; 3]), [5., 2.3, 5.], UPRIGHT, false),
        ]);
        if start != 0. { w.bodies.launch(b[3], Vector::Y * start); }
        w.bodies.crumble(b[3]);
        let (mut out, mut hit) = (Vec::new(), false);
        for _ in 0..90 {
            let lay = w.bodies.lies(b[2].body);
            w.bodies.step(&w.ground, &mut out);
            if let Some(t) = out.iter().find(|t| t.a == Some(3) && t.b == Some(2)) {
                assert_eq!(lay, start == 0.);
                assert_eq!(w.bodies.lies(b[2].body), !wakes);
                let speed = w.bodies.going(b[2]).length();
                assert_eq!(speed > 0.5, wakes);
                assert!(speed <= t.closing * 1.001);
                assert!(!w.bodies.phys.bodies[b[0].body].is_dynamic());
                hit = true;
                break;
            }
        }
        assert!(hit);
    }
}

#[test]
fn a_stone_laid_gently_on_a_board_leaves_it_asleep() {
    let (mut w, b) = blocks(&[
        ("stone", Shape::Box { half: [0.1, 0.5, 0.3] }, [4.6, 0.5, 5.], UPRIGHT, true),
        ("stone", Shape::Box { half: [0.1, 0.5, 0.3] }, [5.4, 0.5, 5.], UPRIGHT, true),
        ("wood", Shape::Box { half: [0.5, 0.01, 0.3] }, [5., 1.01, 5.], UPRIGHT, false),
    ]);
    let mut out = Vec::new();
    for _ in 0..60 { w.bodies.step(&w.ground, &mut out); }
    assert!(w.bodies.lies(b[2].body));
    let top = w.bodies.pose(b[2]).unwrap().0[1] + 0.01;
    let id = w.add(crate::things::Spec {
        stuff: w.table.id("stone"), shape: Shape::Box { half: [0.1; 3] },
        pos: [5., top + 0.104, 5.], rot: UPRIGHT, held: false,
        vessel: 0., water: 0., assembly: 0, cast: Default::default(),
    });
    let stone = w.thing(id).unwrap().body.unwrap();
    w.bodies.crumble(stone);
    for _ in 0..60 {
        w.bodies.step(&w.ground, &mut out);
        assert!(w.bodies.lies(b[2].body));
    }
    let bottom = w.bodies.pose(stone).unwrap().0[1] - 0.1;
    assert!((bottom - top).abs() < 0.005);
}

/// What sets a piece back at the edge of the world does not set it out of the world: under a leaning stone, or
/// wedged above one, it lies there still, and is put away.
#[test]
fn rubble_wedged_at_the_edge_lies_still() {
    for (lean, x) in [(0.2, 0.75), (-0.2, 0.9)] {
        let (mut w, b) = blocks(&[
            ("stone", Shape::Box { half: [0.3, 2., 0.6] }, [x, 1.5, 5.], Rotation::from_axis_angle(Vector::Z, lean).to_array(), true),
            ("tile", Shape::Box { half: [0.25, 0.05, 0.16] }, [0.3, 3., 5.], UPRIGHT, false),
        ]);
        w.bodies.crumble(b[1]);
        let mut out = Vec::new();
        for _ in 0..360 { w.bodies.step(&w.ground, &mut out); }
        let (at, going, rests) = (w.bodies.pose(b[1]).unwrap().0, w.bodies.going(b[1]).length(), w.bodies.pose(b[1]).unwrap().3);
        println!("lean {lean}: six seconds on it lies at {at:.3?}, goes {going:.3} m/s and {}", if rests { "is put away" } else { "is still reckoned with" });
        assert!(at[0] > 0. && going < 0.01 && rests);
    }
}

/// Whatever rests is out of the library's hands: what it goes on moving while it is said to sleep touches
/// nothing any more, and falls through the ground. Blocks thrown on a heap lose and find each other all the time.
#[test]
fn what_sleeps_is_not_moved() {
    let tumbled = |i: usize| Rotation::from_axis_angle(Vector::new(1., (i % 3) as f32, (i % 5) as f32).normalize(), i as f32).to_array();
    let heap: Vec<_> = (0..60).map(|i| {
        let half = [0.12 + 0.02 * (i % 4) as f32, 0.08, 0.1 + 0.03 * (i % 5) as f32];
        ("wood", Shape::Box { half }, [4.5 + 0.25 * (i % 4) as f32, 0.3 + 0.3 * (i / 4) as f32, 5. + 0.2 * (i % 3) as f32], tumbled(i), false)
    }).collect();
    let (mut w, b) = blocks(&heap);
    let (mut out, mut moved, mut low) = (Vec::new(), 0, 0f32);
    for step in 0..1200 {
        // One is taken off the heap now and then: what it touched has to be looked at anew.
        if step > 200 && step % 40 == 0 { w.bodies.push(b[step / 40 * 7 % 60], [0., 25., 6.]); }
        w.bodies.step(&w.ground, &mut out);
        moved += w.bodies.phys.islands.active_bodies().filter(|&h| w.bodies.phys.bodies[h].is_sleeping()).count();
        low = b.iter().map(|&b| w.bodies.pose(b).unwrap().0[1]).fold(low, f32::min);
    }
    let still = b.iter().filter(|&&b| w.bodies.pose(b).unwrap().3).count();
    println!("{moved} times something asleep was moved; the lowest came to {low:.2} m; {still} of 60 rest in the end");
    assert!(moved == 0 && low > -0.05);
}

/// A bar that turns on its ends as it lands on rough ground is set up on it at every turn. That is paid for by
/// its turning, and rolling costs it something too: so it comes to lie.
#[test]
fn a_bar_that_lands_spinning_comes_to_lie() {
    let mut up = Vec::new();
    for n in 0..24 {
        let (mut w, b) = blocks(&[("iron", Shape::Rod { r: 0.015, half: 0.267 }, [5., 0.6, 5.], UPRIGHT, false)]);
        for (i, h) in w.ground.height.iter_mut().enumerate() { *h = if n < 12 { 0. } else { 0.3 * crate::math::sin(i as f32 * 2.4) }; }
        w.bodies.set_ground(&w.ground);
        let a = n as f32 * 0.5;
        w.bodies.launch(b[0], Vector::new(0.4, -0.5, 0.2));
        w.bodies.set_spin(b[0], [25. * crate::math::cos(a), 2. * n as f32, 25. * crate::math::sin(a)]);
        let mut out = Vec::new();
        for _ in 0..600 { w.bodies.step(&w.ground, &mut out); }
        if !w.bodies.pose(b[0]).unwrap().3 { up.push((n, Vector::from(w.bodies.spin(b[0])).length())); }
    }
    println!("still going after ten seconds: {up:.1?}");
    assert!(up.is_empty());
}

/// Whatever way a bar comes down on its end, no step leaves it with more than it had, its height counted in.
#[test]
fn the_ground_gives_a_landing_bar_nothing() {
    let (mut worst, mut more) = (0f32, 0);
    for n in 0..300 {
        let turn = |k: f32| crate::math::sin(n as f32 * k + k) ;
        let rot = Rotation::from_scaled_axis(Vector::new(turn(1.3), turn(2.1), turn(3.7)) * 1.5);
        let low = (rot * Vector::Y).y.abs() * 0.267;
        let (mut w, b) = blocks(&[("iron", Shape::Rod { r: 0.015, half: 0.267 }, [5., low + 0.03, 5.], rot.to_array(), false)]);
        w.bodies.launch(b[0], Vector::new(turn(0.7), -1.5 * turn(1.9).abs(), turn(2.9)));
        w.bodies.set_spin(b[0], (Vector::new(turn(4.1), turn(5.3), turn(6.7)) * 30.).to_array());
        let has = |w: &crate::World| {
            let body = &w.bodies.phys.bodies[b[0].body];
            body.kinetic_energy() + body.mass() * 9.81 * body.center_of_mass().y
        };
        let (mut was, mut out) = (has(&w), Vec::new());
        for _ in 0..12 {
            w.bodies.step(&w.ground, &mut out);
            let now = has(&w);
            if now > was + 0.05 { more += 1; }
            worst = worst.max(now - was);
            was = now;
        }
    }
    println!("in 3600 steps {more} gave more than 0.05 J, the most {worst:.2} J");
    assert!(more == 0);
}

/// Measure the empty paths separately. A busy step's timer also counts the
/// cost of following a changed floor and impacts that actually took place.
#[test]
fn unused_rules_and_slow_bodies() {
    use std::hint::black_box;
    use std::time::Instant;
    use crate::World;

    fn median(n: u32, mut run: impl FnMut()) -> f64 {
        let mut samples = [0.; 11];
        for t in &mut samples {
            let start = Instant::now();
            for _ in 0..n { run(); }
            *t = start.elapsed().as_secs_f64() * 1e3 / f64::from(n);
        }
        samples.sort_by(f64::total_cmp);
        samples[5]
    }

    let mut w = World::new(192, 128, 0.5, 1);
    w.begin();
    let rules = [
        ("field", World::update_fields as fn(&mut World)),
        ("charge", World::conduct), ("magnets", World::magnetic_forces),
        ("ground", World::terrain), ("spray", World::fly), ("ice", World::footing),
    ];
    for (name, rule) in rules {
        let ms = median(50000, || black_box(rule)(black_box(&mut w)));
        println!("unused {name}: {ms:.8} ms/call, 192 x 128");
    }

    // Same slow motion, no crossings. Compare the switch itself, with all
    // the other motion work present in both arms.
    let mut p = PhysicsWorld::new();
    p.gravity = Vector::ZERO;
    for x in 0..24 {
        let b = RigidBodyBuilder::dynamic().translation(Vector::X * x as f32)
            .linvel(Vector::Z * 0.3).can_sleep(false);
        p.insert(b, ColliderBuilder::ball(0.1));
    }
    let mut z = 0.;
    for ccd in [false, true, true, false] {
        for (_, b) in p.bodies.iter_mut() { b.enable_ccd(ccd); }
        let ms = median(60, || p.step());
        let now = p.bodies.iter().next().unwrap().1.translation().z;
        println!("24 moving at 0.3 m/s, CCD {ccd}: {ms:.5} ms/step, travelled {:.3} m", now - z);
        assert!((now - z - 3.3).abs() < 0.01);
        z = now;
    }
}

#[test]
fn free_rotation_uses_a_lever_arm_at_one_instant() {
    // After a half turn a point formerly at +X is at -X. Carry the body
    // across the map as well. Translation must not lengthen that arm.
    for centre in [Vector::ZERO, Vector::new(832., 17., -419.)] {
        let incoming = Unhindered {
            centre, back: Rotation::from_xyzw(0., 0., 1., 0.),
            velocity: Vector::new(12., -7., 1.), spin: Vector::Z * 8.,
        };
        assert_eq!(incoming.at(centre), incoming.velocity);
        assert_eq!(incoming.at(centre - Vector::X * 2.), incoming.velocity + Vector::Y * 16.);
        assert_eq!(incoming.at(centre + Vector::X * 2.), incoming.velocity - Vector::Y * 16.);
    }
}
