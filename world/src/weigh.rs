//! Rule 6 at rest: what every hold carries, and which of them give.
//!
//! What holds together without the ground is a block: a house, a fence, a tree. All of a block takes part
//! in carrying what pulls at any of it. It is worked out as one stiff frame (`sums`, `statics`), so what loses its
//! support leans, pries at what still holds it, and comes down when that gives; and what is taken away
//! that carried little is hardly missed. The most loaded holds give first, and the rest is worked out again.
//!
//! What has no way left down to the ground is found at once, however large the block. What the rest of it carries is worked
//! out within the step if that is soon done; else beside the world, and it gives some steps later.

use std::collections::{HashMap, HashSet, VecDeque};

use rapier3d::math::Vector as V;

use crate::bends::{boxed, Crack, Pull, Solid};
use crate::fields::Fields;
use crate::ground::Ground;
use crate::holds::{other_end, Hold, Holds, Reserve, Stood, BUILT};
use crate::jolt::SWINGS;
use crate::statics::{Tie, GROUND, V6};
use crate::stuff::Table;
use crate::sums::{squeeze, wide, Body, Desk, Held, Joint, Large, Stands, Sum, Task, TIE};
use crate::things::{rotate, Thing, ThingId, Things};
use crate::ways::Ways;

/// A thing more times taller than its least width than this cannot stand on its foot alone: it stands
/// while something steadies it, and comes down when that goes. And a hold is a foot, and steadies
/// nothing, when more than this share of it is the thing sitting on the other end: less, and the thing
/// is set into it.
const SLENDER: f32 = 16.0;
const FOOT: f32 = 0.7;
/// Of two holds of one thing past their limit, the less loaded gives with the other only when it is this
/// near to it: it may well stand once the other has let go. And so for any two of a block, less strictly; and less still
/// where it takes several steps to find out what gives next: as much gives then as would have in each of them.
const TOGETHER: f32 = 0.9;
const AT_ONCE: f32 = 0.5;
/// A block is worked out again when a load on it, or the strength of a hold, has changed by this share.
const LOADS: f64 = 0.01;
const SHIFTS: f64 = 0.2;
/// And at once when a load has changed by this share, or by less the nearer something in the block is to giving. A
/// smaller change waits for the block's turn, which comes every so many ticks.
const HASTE: f64 = 0.1;
const TURN: u64 = 10;
/// What comes on a hold at once pulls at it so many times as hard as what lies on it.
const SUDDEN: f32 = 2.;
/// What heat has softened gives slowly long before it tears: under a load so many times less.
const CREEPS: f32 = 2.;
/// Metres round its middle over which what lies on something large presses on it.
const LIES: f32 = 0.3;
/// What is one piece of material is one body, unless it is narrower somewhere than this share of what it is on either side:
/// what hangs on by a neck may break off there.
const NECK: f32 = 0.3;
/// So many large things break through in one go, of all that were found to beside the world, those that have it hardest first;
/// and how long one takes, in products (`Sum::cost`).
const CRACKS: usize = 32;
const CRACK: i64 = 2_000;
/// The most metres what stands is seen to give, the most of its own width, and what it takes for that: so much more of its
/// strength in use than when it was built, and as little more as every wind brings is not seen at all.
const DROOP: f32 = 0.35;
const LEANS: f32 = 0.1;
const STRAINED: f32 = 0.15;
const EASY: f32 = 0.03;
/// What this share of its weight gives at the most is what all of it is measured by.
const MOSTLY: f32 = 0.85;
/// Metres it is seen to give when it gives as much again as it did the day it was built: a wet roof weighs a little more
/// and is not seen to sag, a floor without its post is.
const AS_MUCH: f32 = 0.25;
/// Metres by which a join is seen to open in that at the most.
const OPENS: f32 = 0.04;
const G: f32 = 9.81 / 1000.0;
const NOWHERE: u32 = u32::MAX;

/// What gave in one pass.
#[derive(Default, Debug)]
pub struct Gave {
    /// The holds that were carrying more than they could.
    pub snapped: Vec<usize>,
    /// Held things with no way left down to the ground.
    pub loose: Vec<ThingId>,
    /// Of those, what came down because nothing steadied it any more, and the way it tips: away from
    /// what steadied it, along x and z.
    pub tipped: Vec<(ThingId, [f32; 2])>,
    /// What is large and could not carry its load across to what holds it, by its parts, and where it breaks.
    pub(crate) cracked: Vec<(Vec<ThingId>, Crack)>,
}

impl Blocks {
    /// Two things are joined no longer. What moves is in no block.
    pub(crate) fn parted(&mut self, a: ThingId, b: Option<ThingId>) {
        let Blocks { home, changed, .. } = self;
        changed.extend(std::iter::once(a).chain(b).filter(|&id| home.get(id as usize).is_some_and(|&at| at != NOWHERE)));
    }
}

impl Blocks {
    /// Which body of its block a thing is of.
    pub(crate) fn body_of(&self, id: ThingId) -> usize {
        self.samples[id as usize].body as usize
    }

    /// Nothing is being worked out beside the world, and nothing that was is still to be taken in.
    pub(crate) fn idle(&self) -> bool {
        self.desk.idle() && self.cracks.is_empty()
    }

    /// The holds have other numbers now; what is gone is told by false.
    pub(crate) fn renumber(&mut self, moved: impl Fn(&mut usize) -> bool) {
        for block in &mut self.all {
            let mut whole = true;
            for tie in &mut block.sum.ties {
                tie.with.retain_mut(|k| moved(k));
                if !moved(&mut tie.hold) {
                    match tie.with.pop() { Some(k) => tie.hold = k, None => whole = false }
                }
            }
            // It is made out anew, as it would have been anyway.
            if !whole {
                (block.sum, block.now, block.redo) = (Sum { products: block.sum.products, ..Sum::default() }, Vec::new(), true);
                self.changed.extend(block.parts.first());
            }
        }
    }

    pub(crate) fn ground_changed(&self, ground: &Ground) -> bool {
        self.all.iter().any(|block| block.soil_changed(ground))
    }

    /// Take over what stands in a scene that was made ready apart from this one, where the numbers of things begin at
    /// `first` and those of holds at `offset`. Within a block nothing else is numbered so.
    pub(crate) fn append_opening(&mut self, mut other: Self, first: usize, offset: usize) {
        debug_assert!(other.changed.is_empty() && other.urgent.is_empty() && other.later.is_empty() && other.pulled.is_empty());
        let base = first as ThingId;
        let group = self.all.len() as u32;
        for block in &mut other.all {
            self.stamps += 1;
            block.stamp = self.stamps;
            for id in &mut block.parts { *id += base; }
            for tie in &mut block.sum.ties {
                tie.hold += offset;
                for k in &mut tie.with { *k += offset; }
                if let Some(id) = &mut tie.joint.stands.weak { *id += base; }
            }
        }
        for own in &mut other.home { if *own != NOWHERE { *own += group; } }
        self.home.resize(first, NOWHERE);
        self.samples.resize(first, Sample::default());
        self.home.append(&mut other.home);
        self.samples.append(&mut other.samples);
        self.all.append(&mut other.all);
    }
}

impl Gave {
    pub(crate) fn nothing(&self) -> bool {
        self.snapped.is_empty() && self.loose.is_empty() && self.cracked.is_empty()
    }
}

/// What stands now, block by block.
#[derive(Clone, Default)]
pub struct Blocks {
    pub(crate) all: Vec<Block>,
    /// Which block each thing is in.
    home: Vec<u32>,
    /// Things that came by a hold or lost one since the last weighing.
    pub(crate) changed: Vec<ThingId>,
    /// What something else pulls at than it did: `sift` finds out whether that matters.
    pulled: Vec<ThingId>,
    /// Changes to process before the next motion, and slower ones, which wait for their block's turn.
    urgent: Vec<ThingId>,
    later: Vec<ThingId>,
    samples: Vec<Sample>,
    /// Where what is too much for a step is worked out, and which block is the next to be.
    desk: Desk,
    next: usize,
    /// What was found there to break through and has not yet. Until it has, nothing more is worked out there.
    cracks: VecDeque<(Vec<ThingId>, Crack)>,
    /// How many blocks there have been.
    stamps: u64,
    /// Which part or body of a block each of its things is while the block is made out.
    slot: Vec<u32>,
}

/// Things that hold together without the ground.
#[derive(Clone, Default)]
pub(crate) struct Block {
    pub parts: Vec<ThingId>,
    /// Which it is of all there have been.
    stamp: u64,
    redo: bool,
    /// It is to be worked out again when its turn comes.
    waits: bool,
    /// It, or what it was part of, is being worked out beside the world. Nothing is begun with it until that is done.
    out: bool,
    in_field: bool,
    feet: Vec<Foot>,
    /// Without bodies until it is made out.
    pub sum: Sum,
    /// What pulls at each body now, kN and kN m about its middle.
    now: Vec<V6>,
    /// How near anything in it is to giving: 1 gives.
    peak: f32,
}

/// All there is to look at while blocks are weighed.
#[derive(Clone, Copy)]
pub(crate) struct Scene<'a> {
    pub things: &'a Things,
    pub ground: &'a Ground,
    pub table: &'a Table,
    /// What loose things lying on a held thing press on it with, by thing: kilonewtons, and the same times the x and the z
    /// of where they lie.
    pub pressed: &'a [[f32; 3]],
    pub fields: &'a Fields,
    /// The scene has just been built and is taken as it stands. Nothing snaps; what carries more
    /// than a builder would let it is from now on as much stronger as it takes.
    pub fresh: bool,
    /// See `World::beat`.
    pub beat: u64,
}

impl Scene<'_> {
    fn on(&self, id: ThingId) -> [f32; 3] {
        self.pressed.get(id as usize).copied().unwrap_or_default()
    }

    fn held(&self, id: ThingId) -> Option<&Thing> {
        self.things.get(id).filter(|th| !th.free)
    }
}

/// What a lasting squeeze can break: the rest only gives way.
fn crushes(th: &Thing, t: &Table) -> bool {
    t.get(th.place.stuff).tough > 0. && !th.spent
}

/// What has just come back stands so many times what it then has to carry, if it did not stand as much before.
const AGAIN: f32 = 1.03;

/// Cubic metres. A single part smaller than this is taken to carry its load better than its holds do: what bends in it is
/// not worked out.
const STIFF: f32 = 2.;

/// What can break through under its load before its holds let go: what is large, whatever something broke out of, and what
/// heat has made so soft that it may not carry itself and what lies on it from one hold to the next.
fn large(parts: &[ThingId], things: &Things, t: &Table) -> bool {
    let th = things.get(parts[0]).unwrap();
    crushes(th, t) && (parts.len() > 1 || (th.place.mass + th.place.ash) >= STIFF * t.get(th.place.stuff).density)
        || parts.iter().any(|&id| limp(things.get(id).unwrap(), t))
}

/// Whether heat has softened what folds rather than breaks.
fn limp(th: &Thing, t: &Table) -> bool {
    let s = t.get(th.place.stuff);
    th.firm < 1. && s.tough <= 0. && s.hangs > 0. && !th.spent && th.cells.is_none()
}

impl Held {
    /// `ks`: all the holds between two bodies. `slot`: which body each thing is of.
    fn new(ks: &[usize], slot: &[u32], bodies: &[Body], s: Scene, holds: &Holds) -> Held {
        let list = |k: usize| &holds.list[k];
        let first = list(ks[0]);
        let (a, b) = (slot[first.a as usize], first.b.map_or(GROUND, |b| slot[b as usize]));
        let area = ks.iter().map(|&k| list(k).area).sum::<f32>().max(1e-9);
        let share = |h: &Hold| if ks.len() == 1 { 1. } else { h.area / area };
        let turned = |h: &Hold, v: V| V::from(rotate(s.things.get(h.a).unwrap().rot, v.into()));
        let (mut at, mut face, mut spread) = (V::ZERO, V::ZERO, [[0.; 3]; 3]);
        for h in ks.iter().map(|&k| list(k)) {
            at += V::from(h.at) * share(h);
            face += turned(h, h.face.into()) * if slot[h.a as usize] == a { share(h) } else { -share(h) };
        }
        for h in ks.iter().map(|&k| list(k)) {
            // The three ways of the surface, turned from a's own frame to the world's: the columns, then across them.
            let half = h.spread.map(|c| turned(h, c.into()));
            let (own, off) = ([0, 1, 2].map(|i| turned(h, V::new(half[0][i], half[1][i], half[2][i]))), V::from(h.at) - at);
            for i in 0..3 {
                for j in 0..3 { spread[i][j] += f64::from((own[i][j] + off[i] * off[j]) * share(h)); }
            }
        }
        for i in 0..3 {
            spread[i][i] += 1e-4;
        }
        let square = if ks.len() == 1 { V::from(first.face).length() } else { face.length() };
        let stands = Held::stands(ks.iter().copied(), square, s, holds);
        let tie = Tie::new(
            a,
            b,
            wide(at - bodies[a as usize].mid),
            if b == GROUND { [0.; 3] } else { wide(at - bodies[b as usize].mid) },
            wide(face.try_normalize().unwrap_or(-V::Y)),
            stands.press.max(1e-3),
            stands.pull.max(1e-3),
            &spread,
        );
        Held { hold: ks[0], with: ks[1..].to_vec(), square, joint: Joint { tie, stands, spread } }
    }

    fn stands(ks: impl Iterator<Item = usize>, square: f32, s: Scene, holds: &Holds) -> Stands {
        let (mut all, mut most) = (Stands { pull: 0., press: 0., rough: 0., weak: None }, -1.);
        for k in ks {
            let (firm, area) = (holds.firm(k, s.things, s.ground, s.table), holds.list[k].area);
            all.pull += f64::from(firm.at(0.) * area);
            all.press += f64::from(firm.at(square) * area);
            all.rough = all.rough.max(f64::from(holds.rough(k, s.things, s.ground, s.table)));
            if area > most { (most, all.weak) = (area, firm.weak); }
        }
        all
    }
}

/// Changes are routed here by part number.
pub(crate) enum Change<'a> {
    /// It was looked at: what it weighs and what lies on it, how sound it is, the soil under its block.
    Weight(&'a Thing, &'a Ground, &'a [[f32; 3]]),
    /// Something else pulls at this one part: a contact, a rope, a stream, a magnet.
    Pull,
    /// Fields came or went; and what holds it up, or whom it holds, is another. Seen to before the next motion.
    Field,
    Support,
    Connection,
}

/// What a part was the last time it was counted: which body of its block it is of, what pulled at it, and what
/// that and its strength came from. Heat changes that only where it makes it soft (`Place::firm`).
#[derive(Clone, Copy, Default)]
struct Sample {
    body: u32,
    pull: V6,
    mass: f32,
    pressed: [f32; 3],
    solid: [f32; 3],
    firm: f32,
    stuff: crate::stuff::StuffId,
}

impl Sample {
    #[inline]
    fn as_sound(&self, th: &Thing) -> bool {
        let p = &th.place;
        p.stuff == self.stuff && [p.mass, p.full, p.ash] == self.solid && th.firm == self.firm
    }
}

/// Take out of a list what is about any of these things.
fn leave_out<T>(list: &mut Vec<T>, ids: &[ThingId], of: impl Fn(&T) -> ThingId) {
    if !list.is_empty() {
        let ids: HashSet<ThingId> = ids.iter().copied().collect();
        list.retain(|one| !ids.contains(&of(one)));
    }
}

/// By what share of itself a load has changed.
fn strays(was: &V6, now: &V6) -> f64 {
    let size = was.iter().map(|x| x * x).sum::<f64>().sqrt();
    was.iter().zip(now).map(|(a, b)| (a - b).abs()).fold(0., f64::max) / size.max(1e-12)
}

/// Even when the post is perfectly still the soil holding it can get wet.
#[derive(Clone)]
struct Foot {
    cell: usize,
    stuff: crate::stuff::StuffId,
    water: f32,
    tolerance: f32,
    cold: bool,
}

impl Block {
    /// It was worked out as it is now.
    pub(crate) fn ready_now(&self) -> bool {
        !self.out && !self.redo && self.sum.frame.is_some() && self.now.len() == self.sum.bodies.len()
    }

    fn in_range(&self, things: &Things, fields: &Fields) -> bool {
        fields.active() && self.parts.iter().filter_map(|&id| things.get(id)).any(|th| {
            fields.all().any(|f| {
                let far = f.radius + th.shape.reach();
                V::from(th.pos).distance_squared(f.at.into()) <= far * far
            })
        })
    }

    fn soil_changed(&self, ground: &Ground) -> bool {
        self.feet.iter().any(|f| {
            let p = &ground.soil[f.cell];
            p.stuff != f.stuff || (p.temp < 0.) != f.cold || (p.water - f.water).abs() > f.tolerance
        })
    }

    fn record(&mut self, holds: &Holds, ground: &Ground, table: &Table) {
        self.peak = self.parts.iter().map(|&id| holds.strain[id as usize].max(holds.pressure[id as usize])).fold(0f32, f32::max);
        let room = (0.25 * (1. - self.peak)).clamp(0., LOADS as f32);
        self.feet.clear();
        for h in &self.sum.ties {
            if h.joint.tie.b != GROUND { continue; }
            for k in h.holds() {
                let foot = holds.list[k];
                if let Some(cell) = ground.at(foot.at[0], foot.at[2]) {
                    let p = &ground.soil[cell];
                    // Never skip a change that could require rebuilding stiffness.
                    let joint = &h.joint;
                    let spare = |now: f64, then: f64| SHIFTS - (now - then).abs() / then;
                    let left = spare(joint.stands.pull, joint.tie.slide).min(spare(joint.stands.press, joint.tie.press));
                    let margin = room.min(left.max(0.) as f32) * 0.25;
                    self.feet.push(Foot { cell, stuff: p.stuff, water: p.water, tolerance: p.water_room(table) * margin, cold: p.temp < 0. });
                }
            }
        }
    }
}

impl Holds {
    /// Which block a thing is in.
    pub(crate) fn home(&self, id: ThingId) -> Option<usize> {
        self.blocks.home.get(id as usize).filter(|&&at| at != NOWHERE).map(|&at| at as usize)
    }

    /// Blocks sorted out anew outside a weighing are weighed in the next tick.
    pub(crate) fn weigh_soon(&mut self) {
        let Blocks { all, urgent, .. } = &mut self.blocks;
        urgent.extend(all.iter().filter(|b| b.redo).filter_map(|b| b.parts.first()));
    }

    pub(crate) fn pending(&self) -> bool {
        !self.blocks.urgent.is_empty() || !self.blocks.changed.is_empty()
    }

    /// Whether something that was worked out beside the world counts from now on, or not all of it has been seen to.
    pub(crate) fn answered(&self, beat: u64) -> bool {
        self.blocks.desk.due(beat) || !self.blocks.cracks.is_empty()
    }

    /// Count what pulls at the parts something else pulls at now. What `carry` would take for the same load is left at
    /// that, however long a chain goes on swaying from a tower: small changes add up in the body's load until they
    /// matter.
    pub(crate) fn sift(&mut self, things: &Things, t: &Table, pressed: &[[f32; 3]], fields: &Fields) {
        let Blocks { all, pulled, urgent, later, samples, home, .. } = &mut self.blocks;
        for id in pulled.drain(..) {
            let ix = id as usize;
            let (Some(th), Some(block)) = (things.get(id), home.get(ix).and_then(|&at| all.get_mut(at as usize))) else { continue };
            let last = &mut samples[ix];
            let body = last.body as usize;
            // What has not been counted yet will be.
            if block.now.is_empty() { continue; }
            let on = pressed.get(ix).copied().unwrap_or_default();
            let pull = Holds::burden(th, t, on, fields, block.sum.bodies[body].mid);
            for (sum, (new, old)) in block.now[body].iter_mut().zip(pull.iter().zip(&last.pull)) { *sum += new - old; }
            (last.pull, last.mass, last.pressed) = (pull, th.mass(), on);
            let by = strays(&block.sum.load[body], &block.now[body]);
            if by <= LOADS { continue; }
            if by > HASTE * (1. - f64::from(block.peak)) {
                urgent.push(id);
            } else if !std::mem::replace(&mut block.waits, true) {
                later.push(id);
            }
        }
    }

    /// Whether anything is to be worked out in this tick.
    pub(crate) fn due(&mut self, tick: u64, beat: u64) -> bool {
        let state = &mut self.blocks;
        let turn = |at: usize| (tick + at as u64) % TURN == 0;
        let Blocks { all: blocks, home, urgent, later, .. } = state;
        later.retain(|&id| {
            let at = home[id as usize] as usize;
            let Some(block) = blocks.get(at).filter(|b| b.waits) else { return false };
            let now = turn(at);
            if now { urgent.extend(block.parts.first()); }
            !now
        });
        if turn(0) { urgent.extend(self.compressed.iter().map(|p| p.0)); }
        self.pending() || self.answered(beat)
    }

    #[inline]
    pub(crate) fn notify(&mut self, id: ThingId, change: Change<'_>) {
        let state = &mut self.blocks;
        let ix = id as usize;
        match change {
            Change::Weight(th, ground, pressed) => {
                let Some(&home) = state.home.get(ix) else { return };
                let Some(block) = state.all.get_mut(home as usize) else { return };
                if block.redo { return; }
                let last = &state.samples[ix];
                if th.mass() != last.mass || last.pressed != pressed.get(ix).copied().unwrap_or_default() { state.pulled.push(id); }
                if !block.waits && (!last.as_sound(th) || block.parts[0] == id && block.soil_changed(ground)) {
                    block.waits = true;
                    state.later.push(id);
                }
            }
            Change::Pull => if state.home.get(ix).is_some_and(|&home| home != NOWHERE) { state.pulled.push(id) },
            Change::Field | Change::Support | Change::Connection => state.urgent.push(id),
        }
    }

    pub(crate) fn forces_changed<T: PartialEq + Default>(&mut self, old: &[T], new: &[T]) {
        let zero = T::default();
        for i in 0..old.len().max(new.len()) {
            if old.get(i).unwrap_or(&zero) != new.get(i).unwrap_or(&zero) {
                self.notify(i as ThingId, Change::Pull);
            }
        }
    }

    pub(crate) fn pressure_changed(&mut self, pressed: &[[f32; 3]]) {
        for (i, p) in pressed.iter().enumerate() {
            if self.blocks.samples.get(i).is_some_and(|s| s.pressed != *p) {
                self.notify(i as ThingId, Change::Pull);
            }
        }
    }

    /// The old footprint matters when a field moves, expires or is removed.
    pub(crate) fn fields_changed(&mut self, things: &Things, fields: &Fields) {
        for index in 0..self.blocks.all.len() {
            let block = &mut self.blocks.all[index];
            let inside = block.in_range(things, fields);
            let changed = block.in_field || inside;
            block.in_field = inside;
            if changed {
                if let Some(&id) = block.parts.first() { self.notify(id, Change::Field); }
            }
        }
    }
}

impl Holds {
    /// Find what lost its supports, and the holds that give under what they carry (`Scene`).
    pub fn weigh(&mut self, things: &Things, ground: &Ground, t: &Table, pressed: &[[f32; 3]], fresh: bool) -> Gave {
        // Callers of this low-level entry can edit the places without stepping
        // a World, so they do not have the normal weight notifications.
        let state = &mut self.blocks;
        for block in &state.all {
            let changed = block.parts.iter().any(|&id| {
                let i = id as usize;
                let last = &state.samples[i];
                things.get(id).is_none_or(|th| th.free || !last.as_sound(th) || th.mass() != last.mass)
                    || last.pressed != pressed.get(i).copied().unwrap_or_default()
            });
            if changed || block.soil_changed(ground) { state.urgent.extend(block.parts.first()); }
        }
        if things.span() != state.home.len() || self.due(0, 0) {
            let scene = Scene { things, ground, table: t, pressed, fields: &Fields::default(), fresh, beat: 0 };
            self.weigh_fields(scene, &mut { i64::MAX })
        } else { Gave::default() }
    }

    /// `effort`: how much may be worked out in this step (`Sum::cost`). What takes more is worked out beside the world.
    pub(crate) fn weigh_fields(&mut self, s: Scene, effort: &mut i64) -> Gave {
        let _work = crate::trace::work(crate::trace::Weighing, "weigh", 0);
        let n = s.things.span();
        let mut gave = Gave::default();
        self.reserve.resize(n, Reserve::default());
        self.blocks.samples.resize(n, Sample::default());
        self.pressure.resize(n, 0.);
        self.strain.resize(n, 0.);
        self.load.resize(n, 0.);
        self.shaken.retain(|&id| s.held(id).is_some());
        self.compressed.retain(|p| s.held(p.0).is_some());
        self.answers(s, effort, &mut gave);
        if !gave.nothing() {
            return gave;
        }
        let Blocks { all, home, urgent, .. } = &mut self.blocks;
        let mut again = |id: ThingId, even_out: bool| {
            if let Some(block) = home.get(id as usize).and_then(|&at| all.get_mut(at as usize)) { block.redo |= even_out || !block.out; }
        };
        urgent.drain(..).for_each(|id| again(id, true));
        self.shaken.iter().for_each(|&id| again(id, false));
        self.sort_out(s, &mut gave);

        let mut all = std::mem::take(&mut self.blocks.all);
        // What is too much for this step, and whether it is ready to be worked out.
        let mut much = Vec::new();
        for (i, block) in all.iter_mut().enumerate() {
            // What a clean cut left lying as it was carries what it did (`bedding`).
            if !block.redo || block.out || block.parts.iter().any(|&id| self.seated(id)) {
                continue;
            }
            if TIE.saturating_mul(block.parts.len() as i64) > *effort {
                much.push((i, false));
            } else if self.ready(block, s, &mut gave) {
                let cost = block.sum.cost();
                if cost > *effort {
                    much.push((i, true));
                    continue;
                }
                *effort -= cost;
                block.sum.work_out();
                (block.redo, block.waits) = (false, false);
                let calm = self.take_in(&block.parts, &block.sum, AT_ONCE, s, &mut gave);
                self.droops(&block.parts, &block.sum, s);
                self.close(block, calm, s);
            }
        }
        // One after the other gets its turn beside the world.
        let from = much.partition_point(|&(i, _)| i < self.blocks.next);
        much.rotate_left(from);
        for (i, ready) in much {
            if !self.blocks.desk.open() || !self.blocks.cracks.is_empty() {
                break;
            }
            let block = &mut all[i];
            if ready || self.ready(block, s, &mut gave) {
                let Sum { bodies, load, products, .. } = &block.sum;
                let here = Sum { bodies: bodies.clone(), load: load.clone(), products: *products, ..Sum::default() };
                let sum = std::mem::replace(&mut block.sum, here);
                self.blocks.desk.lay(Task { stamp: block.stamp, parts: block.parts.clone(), sum, steps: 1. });
                (block.out, block.redo, block.waits) = (true, false, false);
                self.blocks.next = i + 1;
            }
        }
        self.blocks.desk.send(s.beat);
        self.blocks.all = all;
        gave
    }

    /// Take in what was worked out beside the world, if it counts by now. What it was worked out for may have changed since:
    /// it holds for what is left of that.
    fn answers(&mut self, s: Scene, effort: &mut i64, gave: &mut Gave) {
        if self.blocks.cracks.is_empty() {
            let tasks = self.blocks.desk.answers(s.beat);
            if tasks.is_empty() {
                return;
            }
            let mut all = std::mem::take(&mut self.blocks.all);
            for Task { stamp, parts, sum, steps } in tasks {
                let calm = self.take_in(&parts, &sum, AT_ONCE / steps, s, gave);
                self.droops(&parts, &sum, s);
                if let Some(block) = all.iter_mut().find(|b| b.stamp == stamp) {
                    block.sum = sum;
                    self.close(block, calm, s);
                }
            }
            self.blocks.all = all;
            gave.cracked.sort_by(|a, b| b.1.share.total_cmp(&a.1.share));
            self.blocks.cracks.extend(gave.cracked.drain(..));
        }
        let Blocks { cracks, all, .. } = &mut self.blocks;
        if *effort > 0 {
            let some = cracks.len().min(CRACKS);
            *effort -= some as i64 * CRACK;
            gave.cracked.extend(cracks.drain(..some).filter(|(parts, _)| parts.iter().all(|&id| s.held(id).is_some())));
        }
        if cracks.is_empty() {
            all.iter_mut().for_each(|b| b.out = false);
        }
    }

    /// What stands gives a little under its load, and what lost a support gives there: how far off the way it was built each
    /// thing is to be seen from now on. Which way, the frame says (`Sum::moved`); how far, how much harder it has it than when
    /// it was built. All of a block gives by the same measure, or it would come apart to the eye.
    fn droops(&mut self, parts: &[ThingId], sum: &Sum, s: Scene) {
        let mut now = Vec::new();
        let mut harder = 0f32;
        let (mut low, mut high) = (V::INFINITY, V::NEG_INFINITY);
        for (body, moved) in sum.bodies.iter().zip(&sum.moved) {
            let [x, y, z, a, b, c] = moved.map(|v| v as f32);
            let (shift, turn) = (V::new(x, y, z), V::new(a, b, c));
            if !shift.is_finite() || !turn.is_finite() { return; }
            for &id in body.of(parts) {
                let Some(th) = s.held(id) else { continue };
                let (at, strain) = (V::from(th.pos), self.strain[id as usize]);
                let off = shift + turn.cross(at - body.mid);
                let stood = &mut self.reserve[id as usize].stood;
                if s.fresh || stood.is_none() { *stood = Some(Stood { off, turn, strain }); }
                let was = stood.unwrap();
                harder = harder.max(strain - was.strain);
                (low, high) = (low.min(at), high.max(at));
                now.push((id, off - was.off, turn - was.turn, th.mass()));
            }
        }
        // What hangs off it on a thin arm gives far more than all the rest, and would have that seem to stand still.
        now.sort_by(|a, b| a.1.length_squared().total_cmp(&b.1.length_squared()).then(a.0.cmp(&b.0)));
        let kg = now.iter().map(|n| n.3).sum::<f32>();
        let mostly = |gives: &[(f32, f32)]| {
            let mut under = 0.;
            gives.iter().find(|n| { under += n.1; under >= MOSTLY * kg }).map_or(0., |n| n.0)
        };
        let far = mostly(&now.iter().map(|n| (n.1.length(), n.3)).collect::<Vec<_>>());
        // The same of it as it was built: no more is made of what came since than what it gave then shows.
        let mut first: Vec<_> = now.iter().map(|n| (self.reserve[n.0 as usize].stood.map_or(0., |s| s.off.length()), n.3)).collect();
        first.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let first = mostly(&first);
        let most = DROOP.min(LEANS * (high - low).length()) * ((harder - EASY) / STRAINED).clamp(0., 1.);
        let by = (most / far.max(1e-6)).min(AS_MUCH / first.max(1e-6));
        let mut seen: HashMap<ThingId, [V; 2]> = now.iter().map(|&(id, off, turn, _)| {
            let by = by.min(most / off.length().max(1e-6));
            (id, [off * by, turn * by])
        }).collect();
        if seen.values().any(|s| s[0].length() > OPENS) { self.keep_joined(parts, &mut seen, s); }
        self.droop.extend(now.into_iter().map(|n| (n.0, seen[&n.0][0], seen[&n.0][1])));
    }

    /// So much is made of what a frame gives that its joins would come apart to the eye, which only gave a little. From the
    /// ground on each thing keeps to those before it that it is joined to.
    fn keep_joined(&self, parts: &[ThingId], seen: &mut HashMap<ThingId, [V; 2]>, s: Scene) {
        let joins = |id: ThingId| self.of(id).iter().map(|&k| &self.list[k]).filter(|h| !h.broken).map(move |h| (V::from(h.at), other_end(h, id)));
        let goes = |[off, turn]: [V; 2], id: ThingId, at: V| s.held(id).map_or(off, |th| off + turn.cross(at - V::from(th.pos)));
        let mut next: VecDeque<ThingId> = parts.iter().copied().filter(|&id| seen.contains_key(&id) && joins(id).any(|j| j.1.is_none())).collect();
        let (mut met, mut done): (HashSet<ThingId>, HashSet<ThingId>) = (next.iter().copied().collect(), HashSet::new());
        while let Some(id) = next.pop_front() {
            let own = seen[&id];
            // Where it is joined to them, and how far off it they are seen to be there.
            let gaps: Vec<(V, V)> = joins(id).filter_map(|(at, o)| Some((at, match o {
                None => V::ZERO,
                Some(o) => goes(*seen.get(&o).filter(|_| done.contains(&o))?, o, at),
            } - goes(own, id, at)))).collect();
            let worst = gaps.iter().map(|g| g.1.length()).fold(0., f32::max);
            let n = gaps.len() as f32;
            let (at, by) = (gaps.iter().map(|g| g.0).sum::<V>() / n, gaps.iter().map(|g| g.1).sum::<V>() / n);
            let (mut here, mut turn) = (goes(own, id, at), own[1]);
            if worst > OPENS {
                let wide = gaps.iter().map(|g| (g.0 - at).length_squared()).sum::<f32>();
                let tips = if wide > 0.02 { gaps.iter().map(|g| (g.0 - at).cross(g.1 - by)).sum::<V>() / wide } else { V::ZERO };
                let share = 1. - OPENS / worst;
                (here, turn) = (here + by * share, turn + tips * share);
            }
            // Nothing is seen farther off its place than `SWINGS`: what would be, or would take there what is joined to it, turns less.
            let mid = s.held(id).map_or(at, |th| V::from(th.pos));
            let less = joins(id).map(|j| j.0).chain([mid]).map(|p| turn.cross(p - at)).filter(|more| (here + *more).length() > SWINGS)
                .map(|more| ((SWINGS - here.length()) / more.length().max(1e-6)).clamp(0., 1.)).fold(1., f32::min);
            turn *= less;
            seen.insert(id, [here + turn.cross(mid - at), turn]);
            done.insert(id);
            next.extend(joins(id).filter_map(|j| j.1).filter(|o| seen.contains_key(o) && met.insert(*o)));
        }
    }

    /// A block has been worked out: is that all?
    fn close(&mut self, block: &mut Block, calm: bool, s: Scene) {
        if crate::trace::debug(crate::trace::Weighing) {
            crate::trace::said!(Weighing, "block: {} parts, {} bodies, {} holds, {} products", block.parts.len(), block.sum.bodies.len(), block.sum.ties.len(), block.sum.products);
        }
        block.redo |= !calm;
        if calm {
            block.record(self, s.ground, s.table);
            if !self.hush.is_empty() || !self.shaken.is_empty() {
                block.waits = true;
                self.blocks.later.extend(block.parts.first());
            }
            // Its ends have stood what came on them at once.
            leave_out(&mut self.shaken, &block.parts, |&id| id);
        }
    }

    /// Bring the blocks in line with what is held, and by what, and find what has no way left down to the ground.
    pub(crate) fn sort_out(&mut self, s: Scene, gave: &mut Gave) {
        let n = s.things.span();
        let held = |id: ThingId| s.held(id).is_some();
        let mut blocks = std::mem::take(&mut self.blocks);
        blocks.home.resize(n, NOWHERE);
        for (i, &home) in blocks.home.iter().enumerate() {
            if held(i as ThingId) != (home != NOWHERE) {
                blocks.changed.push(i as ThingId);
            }
        }
        if blocks.changed.is_empty() {
            self.blocks = blocks;
            return;
        }
        // Everything that stood together with what changed is sorted out anew.
        let mut from = std::mem::take(&mut blocks.changed);
        // What each thing was part of: how long that took to work out, and whether it is still being worked out.
        let (mut was, mut gone) = (vec![NOWHERE; n], Vec::new());
        for i in 0..from.len() {
            let home = blocks.home[from[i] as usize];
            if home != NOWHERE {
                let block = std::mem::take(&mut blocks.all[home as usize]);
                for &id in &block.parts {
                    (blocks.home[id as usize], was[id as usize]) = (NOWHERE, gone.len() as u32);
                }
                from.extend(block.parts);
                gone.push((block.sum.products, block.out));
            }
        }
        let mut at = 0;
        for first in from {
            if !held(first) || blocks.home[first as usize] != NOWHERE {
                continue;
            }
            while blocks.all.get(at).is_some_and(|b| !b.parts.is_empty()) { at += 1; }
            let (mut parts, mut next, mut stands) = (vec![first], 0, false);
            let (mut products, mut out) = (0, false);
            blocks.home[first as usize] = at as u32;
            while let Some(&id) = parts.get(next) {
                next += 1;
                if let Some(&(took, is_out)) = gone.get(was[id as usize] as usize) { (products, out) = (products.max(took), out | is_out); }
                for h in self.of(id).iter().map(|&k| &self.list[k]).filter(|h| !h.broken) {
                    let Some(other) = other_end(h, id) else {
                        stands = true;
                        continue;
                    };
                    if held(other) && blocks.home[other as usize] == NOWHERE {
                        blocks.home[other as usize] = at as u32;
                        parts.push(other);
                    }
                }
            }
            if !stands {
                gave.loose.extend(parts);
                continue;
            }
            blocks.stamps += 1;
            let block = Block { parts, stamp: blocks.stamps, redo: true, out, sum: Sum { products, ..Sum::default() }, ..Block::default() };
            if at < blocks.all.len() { blocks.all[at] = block; } else { blocks.all.push(block); }
        }
        for &id in &gave.loose { blocks.home[id as usize] = NOWHERE; }
        self.blocks = blocks;
    }

    /// Bring a block up to what it is now, so that it can be worked out. False if something in it tips: that lets go first,
    /// and what is left of it is seen to on the next pass.
    fn ready(&mut self, block: &mut Block, s: Scene, gave: &mut Gave) -> bool {
        // As long as its holds stand about what they did, its frame serves.
        let same = !block.sum.bodies.is_empty() && block.sum.ties.iter_mut().all(|tie| {
            let stands = Held::stands(tie.holds(), tie.square, s, self);
            let near = |now: f64, then: f64| (now - then).abs() <= SHIFTS * then;
            tie.joint.stands = stands;
            near(stands.pull.max(1e-3), tie.joint.tie.slide) && near(stands.press.max(1e-3), tie.joint.tie.press)
        });
        if !same && !self.make_out(block, s, gave) {
            for id in std::mem::take(block).parts {
                self.blocks.home[id as usize] = NOWHERE;
            }
            return false;
        }
        self.load_up(block, s);
        true
    }

    /// What a block consists of: its bodies, and what ties them to each other and to the ground. False if something tips.
    fn make_out(&mut self, block: &mut Block, s: Scene, gave: &mut Gave) -> bool {
        let mut ties = Vec::new();
        for &id in &block.parts {
            ties.extend(self.of(id).iter().copied().filter(|&k| {
                let h = &self.list[k];
                h.a == id && !h.broken && h.b.is_none_or(|b| s.held(b).is_some())
            }));
        }
        let mut slot = std::mem::take(&mut self.blocks.slot);
        slot.resize(s.things.span(), NOWHERE);
        for (i, &id) in block.parts.iter().enumerate() {
            slot[id as usize] = i as u32;
        }
        if self.tips(&block.parts, &ties, &slot, s.things, s.fresh, gave) {
            self.blocks.slot = slot;
            return false;
        }
        let bodies = self.bodies(&mut block.parts, &mut ties, &mut slot, s.things, s.table);
        let ties: Vec<Held> = ties.chunk_by(|&j, &k| self.pair(j, &slot) == self.pair(k, &slot)).map(|ks| Held::new(ks, &slot, &bodies, s, self)).collect();
        self.blocks.slot = slot;
        // Of one never seen before it is a guess.
        let products = if block.sum.products > 0 { block.sum.products } else { 8 * ties.len() as i64 };
        block.now = vec![[0.; 6]; bodies.len()];
        block.sum = Sum { load: block.now.clone(), bodies, ties, products, ..Sum::default() };
        block.in_field = block.in_range(s.things, s.fields);
        true
    }

    /// Count what pulls at each of its bodies.
    pub(crate) fn load_up(&mut self, block: &mut Block, s: Scene) {
        let Block { parts, now, sum, .. } = block;
        sum.large.clear();
        for (i, body) in sum.bodies.iter().enumerate() {
            let (ids, now, last) = (body.of(parts), &mut now[i], &mut sum.load[i]);
            *now = [0.; 6];
            for &id in ids {
                let (th, on) = (s.things.get(id).unwrap(), s.on(id));
                let (p, pull) = (&th.place, Holds::burden(th, s.table, on, s.fields, body.mid));
                self.blocks.samples[id as usize] = Sample { body: i as u32, pull, mass: th.mass(), pressed: on, solid: [p.mass, p.full, p.ash], firm: th.firm, stuff: p.stuff };
                for (sum, one) in now.iter_mut().zip(pull) { *sum += one; }
            }
            if strays(last, now) > LOADS {
                *last = *now;
            }
            if large(ids, s.things, s.table) {
                let all = || ids.iter().map(|&id| s.things.get(id).unwrap());
                let stuff = s.table.get(all().next().unwrap().place.stuff);
                sum.large.push(Large {
                    body: i as u32,
                    solid: Solid::of(all(), body.rot, body.mid, stuff),
                    pulls: Holds::weights(all().map(|th| (th, s.on(th.id))), body.mid, s.table, s.fields),
                    least: BUILT * self.reserve[ids[0] as usize].bent,
                    crack: None,
                });
            }
        }
    }

    /// Which bodies a hold is between.
    fn pair(&self, k: usize, slot: &[u32]) -> [u32; 2] {
        let h = &self.list[k];
        let (a, b) = (slot[h.a as usize], h.b.map_or(GROUND, |b| slot[b as usize]));
        [a.min(b), a.max(b)]
    }

    /// Whether what is one piece of material is as good as whole where this hold is.
    fn broad(&self, k: usize, things: &Things, t: &Table) -> bool {
        let h = &self.list[k];
        let (Some(b), Some(face)) = (h.b.filter(|_| h.one), V::from(rotate(things.get(h.a).unwrap().rot, h.face)).try_normalize()) else { return false };
        let mean = |id: ThingId| {
            let th = things.get(id).unwrap();
            (th.place.mass + th.place.ash) / t.get(th.place.stuff).density / (2. * V::from(th.turned_back(face.into())).abs().dot(th.shape.half().into())).max(1e-3)
        };
        h.area > NECK * mean(h.a).min(mean(b))
    }

    /// The bodies these things are, `slot` telling from now on which each is of. The parts of one come to lie next to each
    /// other, and so do the holds between the same two; those inside of one go.
    fn bodies(&self, parts: &mut [ThingId], ties: &mut Vec<usize>, slot: &mut [u32], things: &Things, t: &Table) -> Vec<Body> {
        let mid = |id: ThingId| V::from(things.get(id).unwrap().pos);
        let rot = |id: ThingId| things.get(id).unwrap().rot;
        let mut lead: Vec<u32> = (0..parts.len() as u32).collect();
        fn top(lead: &[u32], mut i: u32) -> u32 {
            while lead[i as usize] != i { i = lead[i as usize]; }
            i
        }
        let mut joined = false;
        for &k in ties.iter().filter(|&&k| self.broad(k, things, t)) {
            let [a, b] = self.pair(k, slot).map(|i| top(&lead, i));
            lead[a.max(b) as usize] = a.min(b);
            joined = true;
        }
        if !joined {
            return parts.iter().enumerate().map(|(i, &id)| Body { from: i as u32, to: i as u32 + 1, mid: mid(id), rot: rot(id) }).collect();
        }
        parts.sort_by_key(|&id| top(&lead, slot[id as usize]));
        let mut bodies: Vec<Body> = Vec::new();
        let mut last = NOWHERE;
        for (i, &id) in parts.iter().enumerate() {
            let of = top(&lead, slot[id as usize]);
            if of != last { bodies.push(Body { from: i as u32, to: 0, mid: V::ZERO, rot: rot(id) }); }
            bodies.last_mut().unwrap().to = i as u32 + 1;
            last = of;
        }
        for (i, b) in bodies.iter_mut().enumerate() {
            let mut kg = 0.;
            for &id in b.of(parts) {
                let mass = things.get(id).unwrap().mass();
                b.mid += mid(id) * mass;
                kg += mass;
                slot[id as usize] = i as u32;
            }
            b.mid = if b.to - b.from == 1 { mid(parts[b.from as usize]) } else { b.mid / kg };
        }
        ties.retain(|&k| { let [a, b] = self.pair(k, slot); a != b });
        ties.sort_by_key(|&k| self.pair(k, slot));
        bodies
    }

    /// What is tall and thin stands while something steadies it: it is set into the ground or into another
    /// thing, or joined to something that stands without it. With only its foot left it comes down, and all
    /// that stood on it or hung from it with it. `slot`: which of the parts each thing is.
    fn tips(&mut self, parts: &[ThingId], ties: &[usize], slot: &[u32], things: &Things, fresh: bool, gave: &mut Gave) -> bool {
        self.steadied.resize(things.span(), false);
        let thin = |holds: &Holds, id: ThingId| holds.steadied[id as usize] && !holds.seated(id) && things.get(id).unwrap().slender() > SLENDER;
        if !fresh && !parts.iter().any(|&id| thin(self, id)) {
            return false;
        }
        let held = |id: ThingId| things.get(id).is_some_and(|th| !th.free);
        let index = |id: ThingId| slot[id as usize] as usize;
        let ways = Ways::walk(self, ties, parts.len(), &held, index);
        let stands_without = |other: ThingId, id: ThingId| ways.stands_without(index(other), index(id));
        let steady = |holds: &Holds, id: ThingId| {
            holds.of(id).iter().map(|&k| &holds.list[k]).any(|h| {
                !h.broken
                    && match other_end(h, id) {
                        None => h.seat(id) < FOOT,
                        Some(o) => held(o) && stands_without(o, id) && !(h.sits(id) && h.seat(id) > FOOT),
                    }
            })
        };
        if fresh {
            for &id in parts {
                self.steadied[id as usize] = steady(self, id);
            }
            return false;
        }
        let falls: Vec<ThingId> = parts.iter().copied().filter(|&id| thin(self, id) && !steady(self, id)).collect();
        for &id in &falls {
            // Where it was joined to anything but its foot: it tips away from there.
            let pos = things.get(id).map_or([0.0; 3], |th| th.pos);
            let (mut from, mut joins) = ([0.0f32; 2], 0.0f32);
            for h in self.of(id).iter().map(|&k| &self.list[k]) {
                if other_end(h, id).is_some() && !(h.sits(id) && h.seat(id) > FOOT) {
                    from = [from[0] + h.at[0], from[1] + h.at[2]];
                    joins += 1.0;
                }
            }
            let way = [pos[0] - from[0] / joins.max(1.0), pos[2] - from[1] / joins.max(1.0)];
            let far = crate::math::hypot(way[0], way[1]);
            gave.tipped.push((id, if joins > 0.0 && far > 1e-3 { [way[0] / far, way[1] / far] } else { [1.0, 0.0] }));
            self.steadied[id as usize] = false;
            gave.loose.push(id);
            gave.loose.extend(parts.iter().filter(|&&o| o != id && !stands_without(o, id)));
        }
        gave.loose.sort_unstable();
        gave.loose.dedup();
        !falls.is_empty()
    }

    /// What pulls at a part from outside, round the middle of its body: its weight, what lies on it, fields, and what leans
    /// on it.
    fn burden(th: &Thing, t: &Table, on: [f32; 3], fields: &Fields, mid: V) -> V6 {
        let (f, m) = fields.on(th, t.get(th.place.stuff).magnetic, V::ZERO);
        // The stream it stands in pushes on what is under.
        let stream = V::from(th.pushed) * 0.001;
        let low = if stream == V::ZERO { V::ZERO } else { V::Y * (th.tall() * (th.sunk - 1.)) };
        // Air presses on the part above the surface. The lever is
        // measured from the part's centre, just as for the stream.
        let air = th.wind_force(V::ZERO) * 0.001;
        let high = if air == V::ZERO || th.sunk == 0. { V::ZERO } else { V::Y * (th.tall() * th.sunk) };
        let push = f * 0.001 + stream + air - V::Y * (th.mass() * G + on[0]);
        let turn = m * 0.001 + low.cross(stream) + high.cross(air) + V::new(on[2] - on[0] * th.pos[2], 0., on[0] * th.pos[0] - on[1]) + (V::from(th.pos) - mid).cross(push);
        let ([a, b, c], [d, e, f]) = (wide(push), wide(turn));
        [a, b, c, d, e, f]
    }

    /// The same for what is large, by where it pulls.
    fn weights<'a>(parts: impl Iterator<Item = (&'a Thing, [f32; 3])>, mid: V, t: &Table, fields: &Fields) -> Vec<Pull> {
        let mut out = Vec::new();
        for (th, on) in parts {
            let ([x, y, z, a, b, c], at) = (Holds::burden(th, t, [0.; 3], fields, th.pos.into()), V::from(th.pos) - mid);
            let half = V::from(th.shape.sides());
            let axes = [V::X * half.x, V::Y * half.y, V::Z * half.z].map(|v| V::from(rotate(th.rot, v.into())));
            out.push(Pull { at: wide(at), push: [x, y, z], turn: [a, b, c], spread: boxed(axes), lap: None });
            if on[0] > 0. {
                let at = V::new(on[1] / on[0] - mid.x, at.y, on[2] / on[0] - mid.z);
                out.push(Pull { at: wide(at), push: [0., -f64::from(on[0]), 0.], turn: [0.; 3], spread: boxed([V::X, V::Y, V::Z].map(|v| v * LIES)), lap: None });
            }
        }
        out
    }

    /// What came of a sum: what gives under what it carries, and how hard everything else has it. True if nothing gives.
    /// `once`: what is not at least so near to what has it hardest waits for the next time.
    pub(crate) fn take_in(&mut self, parts: &[ThingId], sum: &Sum, once: f32, s: Scene, gave: &mut Gave) -> bool {
        let Scene { things, table: t, fresh, .. } = s;
        let of = |i: u32| sum.bodies[i as usize].of(parts);
        // While it was being worked out something may have come of a body.
        let there: Vec<bool> = sum.bodies.iter().map(|b| b.of(parts).iter().all(|&id| s.held(id).is_some())).collect();
        let ends = |tie: &Tie| [tie.a, tie.b].into_iter().filter(|&i| i != GROUND);
        if fresh {
            // What has no strength at all is not built, it lies there.
            for (h, &[pressed, torn]) in sum.ties.iter().map(|h| &h.joint).zip(&sum.ratios).filter(|(h, _)| h.stands.press > 0.) {
                for &id in ends(&h.tie).flat_map(of) {
                    let seat = &mut self.reserve[id as usize].seat;
                    *seat = seat.max(pressed.max(torn) / BUILT);
                }
            }
        }
        for (h, &[pressed, torn]) in sum.ties.iter().map(|h| &h.joint).zip(&sum.ratios).filter(|(h, _)| h.stands.press > 0.) {
            if !ends(&h.tie).any(|i| self.back(of(i))) { continue; }
            for &id in ends(&h.tie).flat_map(of) {
                let seat = &mut self.reserve[id as usize].seat;
                *seat = seat.max(pressed.max(torn) * AGAIN);
            }
        }
        leave_out(&mut self.compressed, parts, |p| p.0);
        let jolted: HashSet<ThingId> = self.shaken.iter().copied().collect();
        let shaken = |i: u32| !jolted.is_empty() && i != GROUND && of(i).iter().any(|id| jolted.contains(id));
        let mut most = vec![0f32; there.len()];
        let mut over = Vec::new();
        for (h, ratio) in sum.ties.iter().zip(&sum.ratios) {
            let Joint { tie, stands, .. } = &h.joint;
            let seat = |i: u32| if i == GROUND { f32::MAX } else { self.reserve[of(i)[0] as usize].seat };
            let [pressed, mut torn] = ratio.map(|r| r / seat(tie.a).min(seat(tie.b)));
            if shaken(tie.a) || shaken(tie.b) {
                torn *= SUDDEN;
            }
            let ratio = pressed.max(torn);
            if h.holds().all(|k| self.list[k].broken) { continue; }
            for i in ends(tie) {
                most[i as usize] = most[i as usize].max(ratio);
            }
            if ratio <= 1. || h.holds().any(|k| self.hushed(self.list[k].at) || self.firm.binary_search(&k).is_ok()) {
                continue;
            }
            // Pressed too hard and no more, a hold does not come undone: the weaker of the two is crushed.
            // With no strength left at all there is nothing to crush.
            match stands.weak.filter(|&id| torn <= 1. && stands.press > 0. && things.get(id).is_some_and(|th| crushes(th, t))) {
                Some(id) => self.compressed.push((id, ratio)),
                None => over.push((h, ratio)),
            }
        }
        for (i, body) in sum.bodies.iter().enumerate().filter(|b| there[b.0]) {
            let ids = body.of(parts);
            let kg: f32 = ids.iter().map(|&id| things.get(id).unwrap().mass()).sum();
            let mut sides = sum.sides[i];
            for &id in ids {
                let (ix, th) = (id as usize, things.get(id).unwrap());
                let share = if ids.len() == 1 { 1. } else { th.mass() / kg };
                self.strain[ix] = most[i].min(9.);
                self.load[ix] = (0.5 * sum.through[i]) as f32 * share;
                self.pressure[ix] = 0.;
                squeeze(&mut sides, body.rot, -V::Y * s.on(id)[0]);
            }
            // Squeezed from two sides, a thing has to stand it across its own middle.
            let &[id] = ids else { continue };
            let (th, ix) = (things.get(id).unwrap(), id as usize);
            let ratio = th.pinched(t, sides.0.min(sides.1));
            if fresh {
                self.reserve[ix].section = self.reserve[ix].section.max(ratio / BUILT);
            } else if self.again.has(id) {
                self.reserve[ix].section = self.reserve[ix].section.max(ratio * AGAIN);
            }
            let share = ratio / self.reserve[ix].section;
            if share > 1. && crushes(th, t) && !self.hushed(th.pos) {
                self.compressed.push((id, share));
            }
            self.pressure[ix] = share;
        }
        // What is large bridges a gap by its own strength.
        let mut cracks: Vec<(u32, Crack)> = Vec::new();
        for l in sum.large.iter().filter(|l| there[l.body as usize]) {
            let ids = of(l.body);
            let back = self.back(ids);
            let reserve = &mut self.reserve[ids[0] as usize].bent;
            let share = l.crack.map_or(0., |c| c.share);
            if fresh {
                *reserve = reserve.max(share / BUILT);
            } else if back {
                *reserve = reserve.max(share * AGAIN);
            }
            let soft = ids.iter().any(|&id| limp(things.get(id).unwrap(), t));
            let near = share / *reserve * if shaken(l.body) { SUDDEN } else if soft { CREEPS } else { 1. };
            for &id in ids {
                self.strain[id as usize] = self.strain[id as usize].max(near.min(9.));
            }
            if let Some(c) = l.crack.filter(|c| near > 1. && !self.hushed(c.at.into())) {
                cracks.push((l.body, Crack { share: near, ..c }));
            }
        }
        // Where the load comes in first gives first: what is behind it may well stand once it has let go.
        let mut worst = vec![0f32; there.len()];
        let first = over.iter().map(|o| o.1).chain(cracks.iter().map(|c| c.1.share)).fold(0f32, f32::max);
        for (i, c) in &cracks {
            worst[*i as usize] = c.share;
        }
        for &(h, ratio) in &over {
            for i in ends(&h.joint.tie) {
                worst[i as usize] = worst[i as usize].max(ratio);
            }
        }
        let name = |i: u32| if i == GROUND { "the ground".into() } else { format!("#{} {}", of(i)[0], things.get(of(i)[0]).map_or("gone", |th| &t.get(th.place.stuff).name)) };
        let before = (gave.snapped.len(), gave.cracked.len());
        for (h, ratio) in over {
            if ratio >= once * first && ends(&h.joint.tie).all(|i| ratio >= TOGETHER * worst[i as usize]) {
                if crate::trace::debug(crate::trace::Weighing) {
                    crate::trace::said!(Weighing, "gives: {} on {}, {ratio:.2} of what it stands, {:.3} m2 at {:.2?}", name(h.joint.tie.a), name(h.joint.tie.b), h.holds().map(|k| self.list[k].area).sum::<f32>(), self.list[h.hold].at);
                    for i in ends(&h.joint.tie) {
                        let on = of(i).iter().map(|&id| s.on(id)[0]).sum::<f32>();
                        crate::trace::said!(Weighing, "  pulled at with {:.1?} kN and kNm, {on:.1} of it lies on it; it weighs {:.1}", sum.load[i as usize], of(i).iter().filter_map(|&id| things.get(id)).map(|th| th.mass() * G).sum::<f32>());
                    }
                }
                for k in h.holds() {
                    if self.undo(k) {
                        self.list[k].gave = true;
                        gave.snapped.push(k);
                    }
                }
            }
        }
        for (i, c) in cracks {
            if c.share >= once * first && c.share >= TOGETHER * worst[i as usize] {
                if crate::trace::debug(crate::trace::Weighing) {
                    crate::trace::said!(Weighing, "breaks through: {}, {:.2} of what it stands, at {:.2?}", name(i), c.share, c.at);
                }
                gave.cracked.push((of(i).to_vec(), c));
            }
        }
        self.overloads += (gave.snapped.len() - before.0) as u64;
        before == (gave.snapped.len(), gave.cracked.len())
    }
}
