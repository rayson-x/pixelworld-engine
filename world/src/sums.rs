//! Rule 6 at rest, the reckoning: from what pulls at the bodies of a block to what every tie between them carries, and how
//! near what is large in it is to breaking through.
//!
//! It takes nothing from the world but what it is given. So what is too much for one step is worked out beside the world,
//! which goes on meanwhile. The step from which on the answer counts follows from the size of the sum alone and not from how
//! soon it is done: every machine comes to the same world.

use std::sync::OnceLock;
use std::thread::JoinHandle;

use rapier3d::math::Vector as V;

use crate::bends::{bent, Crack, Pull, Solid};
use crate::statics::{dot, times, Frame, Tie, GROUND, M3, V3, V6};
use crate::things::{rotate, ThingId};

/// How long things take, in products of two blocks of a frame, some fifty beats of the machine each: to go through one tie,
/// and through one part of what is large.
pub(crate) const TIE: i64 = 50;
const LARGE: i64 = 370;
/// So many of them are given half a step of the world to be done beside it: a third of what one good core can do. A slower one,
/// or one that has other things to do, must be ready in time too, or the world waits for it.
const RATE: i64 = 250_000;

/// All it takes to work out one block, and what came of it.
#[derive(Clone, Default)]
pub(crate) struct Sum {
    pub bodies: Vec<Body>,
    pub ties: Vec<Held>,
    pub frame: Option<Frame>,
    /// How many products it took to work the frame through: of a new one, what it took for the block it came out of.
    pub products: i64,
    /// What pulls at each body, kN and kN m about its middle; and how far that moves and turns it.
    pub load: Vec<V6>,
    pub moved: Vec<V6>,
    pub large: Vec<Large>,
    /// Of each tie how much it carries, as shares of what it stands (`Joint::ratio`).
    pub ratios: Vec<[f32; 2]>,
    /// Of each body all that passes through its holds and pulls at it, kN; and what its faces are pressed with, along its own
    /// three ways, from the one side and from the other.
    pub through: Vec<f64>,
    pub sides: Vec<(V, V)>,
}

/// What is stiff in itself: a thing, or all that is left in one piece of a thing something broke out of (`Hold::one`).
#[derive(Clone)]
pub(crate) struct Body {
    /// Its parts, from which to which of the block's.
    pub from: u32,
    pub to: u32,
    pub mid: V,
    /// How it is turned: all of its parts alike.
    pub rot: [f32; 4],
}

impl Body {
    pub fn of<'a>(&self, parts: &'a [ThingId]) -> &'a [ThingId] {
        &parts[self.from as usize..self.to as usize]
    }
}

/// One of the bodies that are large, as it is now.
#[derive(Clone)]
pub(crate) struct Large {
    pub body: u32,
    pub solid: Solid,
    /// Its own weight and what lies on it, by where that pulls.
    pub pulls: Vec<Pull>,
    /// Nothing is told of it unless it is nearer to breaking through than this.
    pub least: f32,
    pub crack: Option<Crack>,
}

/// All that two bodies hold each other by, as their block feels it.
#[derive(Clone)]
pub(crate) struct Held {
    /// The hold, and the others if there are more.
    pub hold: usize,
    pub with: Vec<usize>,
    /// How much of it is the one pressed squarely on the other (`Hold::face`).
    pub square: f32,
    pub joint: Joint,
}

impl Held {
    pub fn holds(&self) -> impl Iterator<Item = usize> + '_ {
        std::iter::once(self.hold).chain(self.with.iter().copied())
    }
}

/// A place where forces pass from one side to the other: a hold, or a section right through a body.
#[derive(Clone)]
pub(crate) struct Joint {
    pub tie: Tie,
    pub stands: Stands,
    pub spread: M3,
}

/// Kilonewtons a hold stands pulled or sheared, and pressed; the share of what presses it that rubs; and
/// which end is crushed first.
#[derive(Clone, Copy)]
pub(crate) struct Stands {
    pub pull: f64,
    pub press: f64,
    pub rough: f64,
    pub weak: Option<ThingId>,
}

pub(crate) fn wide(v: V) -> V3 {
    v.to_array().map(f64::from)
}

fn len(v: V3) -> f64 {
    dot(v, v).sqrt()
}

impl Joint {
    /// What it carries, as a share of what it stands: pressed together; and slid, torn apart and pried open.
    pub fn ratio(&self, push: V3, turn: V3) -> [f64; 2] {
        let t = &self.tie;
        let normal = dot(push, t.face);
        let twist = dot(turn, t.face);
        let across = len(std::array::from_fn(|i| push[i] - normal * t.face[i]));
        let pry: V3 = std::array::from_fn(|i| turn[i] - twist * t.face[i]);
        let (pressed, pulled) = (normal.max(0.), (-normal).max(0.));
        // How far out it can push back against being pried open, and against being twisted round.
        let bend = dot(pry, pry);
        let out = (3. * dot(pry, times(&t.turn, pry)) / (bend * t.press).max(1e-30)).sqrt();
        let round = (dot(t.face, times(&t.turn, t.face)) / t.slide).sqrt();
        let pull = self.stands.pull.max(1e-9);
        let slid = across.hypot(twist / round) / (pull + self.stands.rough * pressed);
        let pried = bend.sqrt() / ((pull + pressed) * out).max(1e-9);
        [pressed / self.stands.press.max(1e-9), slid.hypot(pulled / pull + pried)]
    }
}

impl Sum {
    /// How long it takes, in products.
    pub fn cost(&self) -> i64 {
        let n = self.bodies.len() as i64;
        let frame = if self.frame.is_some() { 0 } else { self.products + n * n / 28 };
        frame + TIE * self.ties.len() as i64 + LARGE * self.large.iter().map(|l| l.solid.parts.len() as i64).sum::<i64>()
    }

    pub fn work_out(&mut self) {
        let Sum { bodies, ties, frame, products, load, moved, large, ratios, through, sides } = self;
        let frame = frame.get_or_insert_with(|| {
            let mut frame = Frame::new(bodies.len(), &ties.iter().map(|h| h.joint.tie).collect::<Vec<_>>());
            frame.work();
            *products = frame.cost();
            frame
        });
        moved.clone_from(load);
        frame.settle(moved);
        *through = load.iter().map(|l| len([l[0], l[1], l[2]])).collect();
        *sides = vec![(V::ZERO, V::ZERO); bodies.len()];
        ratios.clear();
        for joint in ties.iter().map(|h| &h.joint) {
            let Joint { tie, stands, spread } = joint;
            let (push, turn) = tie.carries(moved);
            ratios.push(joint.ratio(push, turn).map(|r| r.min(1e6) as f32));
            for (i, at, side) in [(tie.a, tie.from_a, -1.), (tie.b, tie.from_b, 1.)] {
                if let Ok(l) = large.binary_search_by_key(&i, |l| l.body) {
                    let lap = Some(if tie.b == GROUND { 0. } else { stands.pull });
                    large[l].pulls.push(Pull { at, push: push.map(|x| side * x), turn: turn.map(|x| side * x), spread: *spread, lap });
                }
            }
            let normal = dot(push, tie.face).max(0.);
            let by = V::from(tie.face.map(|x| (x * normal) as f32));
            for (i, by) in [(tie.a, -by), (tie.b, by)] {
                if i != GROUND {
                    through[i as usize] += len(push);
                    squeeze(&mut sides[i as usize], bodies[i as usize].rot, by);
                }
            }
        }
        for l in large {
            l.crack = bent(&l.solid, bodies[l.body as usize].mid, &l.pulls, l.least);
        }
    }
}

/// Count in what presses on the faces of something turned that way.
pub(crate) fn squeeze((plus, minus): &mut (V, V), rot: [f32; 4], by: V) {
    let own = V::from(rotate([-rot[0], -rot[1], -rot[2], rot[3]], by.into()));
    *plus += own.max(V::ZERO);
    *minus += (-own).max(V::ZERO);
}

/// A block to be worked out beside the world: which it is, its parts, the sum, and how many steps of the world that takes, one
/// at the least.
pub(crate) struct Task {
    pub stamp: u64,
    pub parts: Vec<ThingId>,
    pub sum: Sum,
    pub steps: f32,
}

/// Where sums are worked out beside the world, one lot after another.
#[derive(Default)]
pub(crate) struct Desk {
    lot: Vec<Task>,
    cost: i64,
    away: Option<Away>,
}

/// A copy is made only of what stands still (`Opening`): nothing is being worked out for it.
impl Clone for Desk {
    fn clone(&self) -> Desk {
        assert!(self.lot.is_empty() && self.away.is_none());
        Desk::default()
    }
}

struct Away {
    /// The beat (`World::beat`) from which on the answers count.
    due: u64,
    work: Option<JoinHandle<Vec<Task>>>,
}

/// What a thread does first that works for the world, if whoever runs it has something to say about that.
pub(crate) static FIRST: OnceLock<fn()> = OnceLock::new();

impl Desk {
    /// Nothing lies on it, and nothing is away.
    pub fn idle(&self) -> bool {
        self.lot.is_empty() && self.away.is_none()
    }

    /// Whether another sum can be laid on it.
    pub fn open(&self) -> bool {
        self.away.is_none() && self.cost < RATE
    }

    pub fn lay(&mut self, task: Task) {
        self.cost += task.sum.cost();
        self.lot.push(task);
    }

    /// Have what lies on it worked out.
    pub fn send(&mut self, beat: u64) {
        if self.lot.is_empty() {
            return;
        }
        let mut lot = std::mem::take(&mut self.lot);
        let beats = (std::mem::take(&mut self.cost) as u64).div_ceil(RATE as u64).max(1);
        let work = std::thread::Builder::new().name("weighing".into()).spawn(move || {
            if let Some(first) = FIRST.get() { first(); }
            for t in &mut lot {
                t.sum.work_out();
                t.steps = (0.5 * beats as f32).max(1.);
            }
            lot
        });
        self.away = Some(Away { due: beat + beats, work: Some(work.expect("a thread")) });
    }

    pub fn due(&self, beat: u64) -> bool {
        self.away.as_ref().is_some_and(|a| a.due <= beat)
    }

    /// The answers, if they count by now.
    pub fn answers(&mut self, beat: u64) -> Vec<Task> {
        if !self.due(beat) {
            return Vec::new();
        }
        self.away.take().and_then(|mut a| a.work.take()).map_or(Vec::new(), |w| w.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
    }
}

impl Drop for Away {
    /// Nothing goes on once the world is gone.
    fn drop(&mut self) {
        if let Some(w) = self.work.take() { let _ = w.join(); }
    }
}
