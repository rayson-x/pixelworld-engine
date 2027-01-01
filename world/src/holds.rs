//! Rule 6: what holds what, and when it gives.
//!
//! A hold is a place where a thing is joined to another thing or to the ground. It has an area, and from
//! the stuffs on both sides a strength. What stands rests, through holds, on the ground in the end. When
//! the weight a hold carries is more than it can stand, the weakest gives first; whatever then has no way
//! left down to the ground is loose, and falls: as one, as far as its holds still join it together.

mod start;

use std::collections::HashSet;

use rapier3d::math::Vector as V;

use crate::ground::Ground;
use crate::stuff::{Table, PRESS};
use crate::things::{rotate, Thing, ThingId, Things};
use crate::weigh::Blocks;
pub(crate) use crate::weigh::Change;

/// Two things this close (metres) are touching.
pub const MARGIN: f32 = 0.03;
/// Wet through, soil holds this share less.
pub(crate) const MUD: f32 = 0.6;
/// Points tried along each side of a face when measuring how much of it touches; and along the ground, where a pit can be
/// anywhere under it, at least one in so many metres, up to so many.
const SAMPLES: usize = 6;
const APART: f32 = 0.5;
const FINEST: usize = 48;
/// Metres the ground may differ under a convex part and count as level.
const EVEN: f32 = 0.01;
/// One end of a hold sits on the other when this much more of the hold is it pressing down than being
/// pressed down on. Low enough for the steep joints of an arch.
const SITS: f32 = 0.03;
/// What is built stands: no hold of a freshly built scene carries more than this share of what it can.
pub(crate) const BUILT: f32 = 0.5;
/// Of no lot (`Holds::slot`), or not reached.
const OUT: u32 = u32::MAX;
/// So few holds that have let go are left in the list.
const SOME: usize = 512;

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Hold {
    pub a: ThingId,
    /// `None`: the ground.
    pub b: Option<ThingId>,
    /// Square metres of touching surface.
    pub area: f32,
    /// The middle of the touching surface, as the scene was built.
    pub at: [f32; 3],
    /// The same in `a`'s own frame: where the hold is once `a` has moved.
    pub on_a: [f32; 3],
    /// The way `a` presses on `b` there, in `a`'s own frame: out of `a`, into `b`. Its length is 1 where
    /// the touching surface is one flat face, less the more ways it faces.
    pub face: [f32; 3],
    /// Square metres through which `a` presses down on `b` (or on the ground): touching surface counted by
    /// how squarely it faces down. A flat seat counts in full, a sloping one in part, an upright face not.
    pub a_on_b: f32,
    /// The same the other way round: where `b` sits on `a`.
    pub b_on_a: f32,
    /// How far out the touching surface lies from its middle, in `a`'s own frame: the mean of each two of
    /// the three ways multiplied, square metres, by columns. What keeps the hold from being pried open.
    pub spread: [[f32; 3]; 3],
    pub broken: bool,
    /// It gave way under more than it stands: what is tough hangs on by it (`World::hang`).
    pub gave: bool,
    /// Its two ends are one piece of material, only reckoned apart: something broke out of it beside them, or it is
    /// hollow and was opened, but no crack runs through here.
    pub one: bool,
    /// A blade went through it: up to this step of motion the two still hang together. 0: nothing did.
    pub until: u64,
    /// The tick up to which the two have passed heat and water to each other.
    pub(crate) met: u64,
}

impl Hold {
    /// The same hold where only these places of `all` still touch, points of the world.
    pub(crate) fn over(&self, at: &[V], all: usize, a: &Thing) -> Hold {
        let share = at.len() as f32 / all.max(1) as f32;
        let mid = at.iter().copied().sum::<V>() / at.len().max(1) as f32;
        let mut spread = self.spread.map(|c| c.map(|x| x * share * share));
        if at.len() > 3 {
            let mut s = [V::ZERO; 3];
            for &p in at {
                let d = V::from(a.turned_back((p - mid).into()));
                for (i, c) in s.iter_mut().enumerate() { *c += d * (d[i] / at.len() as f32); }
            }
            spread = s.map(|c| c.into());
        }
        Hold { area: self.area * share, a_on_b: self.a_on_b * share, b_on_a: self.b_on_a * share, at: mid.into(), on_a: a.to_local(mid.into()), spread, ..*self }
    }

    /// How much of this hold is `upper` sitting on the other end, 0..1.
    pub(crate) fn seat(&self, upper: ThingId) -> f32 {
        let on = if self.a == upper { self.a_on_b } else { self.b_on_a };
        (on / self.area.max(1e-6)).min(1.0)
    }

    /// True when `upper` sits on the other end: clearly more of the hold is it pressing down on the other
    /// than the other pressing down on it.
    pub(crate) fn sits(&self, upper: ThingId) -> bool {
        let (on, under) = if self.a == upper { (self.a_on_b, self.b_on_a) } else { (self.b_on_a, self.a_on_b) };
        on - under > SITS * self.area
    }
}

/// A hold that gave to a knock.
#[derive(Clone, Copy, Debug)]
pub struct Parted {
    pub hold: usize,
    /// The end of it away from where the knock landed.
    pub far: ThingId,
    /// Kilonewtons it stood before it gave.
    pub stood: f32,
}

/// Multipliers per unit area. A smaller section still carries less force.
/// A cut does not remove the reinforcement from what remains.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Reserve {
    pub seat: f32,
    pub section: f32,
    pub contact: f32,
    pub bent: f32,
    /// How it bore its load as it was built. What it gives beyond that is seen (`Holds::droops`).
    pub stood: Option<Stood>,
}

/// How far a thing gave, and turned, under its load, in the measure of the frame (`Sum::moved`), and how hard it had it.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stood {
    pub off: V,
    pub turn: V,
    pub strain: f32,
}

impl Default for Reserve {
    fn default() -> Self { Self { seat: 1., section: 1., contact: 1., bent: 1., stood: None } }
}

/// What a square metre of a hold stands, in kilonewtons.
pub(crate) struct Firm {
    pub pulled: f32,
    pub pressed: f32,
    /// The share of `pulled` that wet ground leaves.
    grip: f32,
    /// Which end is crushed first when it is pressed too hard. `None`: the ground.
    pub weak: Option<ThingId>,
}

impl Firm {
    /// `square`: the share of it that is one end pressed squarely on the other, 0..1.
    pub(crate) fn at(&self, square: f32) -> f32 {
        self.pulled * self.grip + (self.pressed - self.pulled).max(0.) * square
    }
}

#[derive(Clone, Default)]
pub struct Holds {
    pub list: Vec<Hold>,
    pub(crate) blocks: Blocks,
    /// Joins broken by weighing, including pressure on loose assemblies.
    /// The sounds of blows and pieces tipping are counted separately.
    pub overloads: u64,
    /// All that have ever let go.
    pub snapped: u64,
    of: Vec<Vec<usize>>,
    /// For every thing, how near its most loaded hold is to giving: load over strength, 1 = at the limit.
    pub strain: Vec<f32>,
    /// For every thing, the kilonewtons that pass through it: its own weight and all that stands on it.
    pub load: Vec<f32>,
    pub(crate) reserve: Vec<Reserve>,
    pub(crate) rest: Vec<u32>,
    /// Where a cut has yet to let go: its middle and how far it reaches. Nothing there gives under its load.
    pub(crate) hush: Vec<(V, f32)>,
    /// The seats a blow that is being worked out does not knock anything off, in order.
    pub(crate) firm: Vec<usize>,
    pub(crate) pressure: Vec<f32>,
    pub(crate) compressed: Vec<(ThingId, f32)>,
    /// The two ends of what has just broken through: all it carried comes on their holds at once.
    pub(crate) shaken: Vec<ThingId>,
    /// How far each thing that was weighed since is to be seen off the way it was built (`Holds::droops`).
    pub(crate) droop: Vec<(ThingId, V, V)>,
    /// What the knocks of this step took along by holds too few for its own weight.
    pub(crate) jolted: HashSet<ThingId>,
    /// Which of a lot each thing is while it is gone through; none between times.
    slot: Vec<u32>,
    /// For every thing, whether something steadied it when the scene was new: it was set into something,
    /// or joined to something that stood without it. What was built to stand on its foot alone is left
    /// to (a spike on a post): whoever built it made it stand.
    pub(crate) steadied: Vec<bool>,
    /// What was put away and has just come back (`stow`): it stood, so it is taken as it stands.
    pub(crate) again: crate::things::Slots,
}

impl Holds {
    /// One of these has just come back.
    pub(crate) fn back(&self, ids: &[ThingId]) -> bool {
        ids.iter().any(|&id| self.again.has(id))
    }

    /// What stands on the ground itself.
    pub(crate) fn feet(&self) -> impl Iterator<Item = ThingId> + '_ {
        self.list.iter().filter(|h| h.b.is_none() && !h.broken).map(|h| h.a)
    }

    /// The hold a thing has on the ground itself.
    pub(crate) fn foot(&self, id: ThingId) -> Option<usize> {
        self.of(id).iter().copied().find(|&k| self.list[k].b.is_none() && !self.list[k].broken)
    }

    /// A thing stands so much lower, with all it is joined to.
    pub(crate) fn lower(&mut self, id: ThingId, by: f32) {
        for &k in self.of.get(id as usize).into_iter().flatten() {
            if self.list[k].a == id {
                self.list[k].at[1] -= by;
            }
        }
    }

    /// A thing went, with all it is joined to: every point of it is now where `to` says.
    pub(crate) fn shift(&mut self, id: ThingId, to: &dyn Fn([f32; 3]) -> [f32; 3]) {
        for &k in self.of.get(id as usize).into_iter().flatten() {
            if self.list[k].a == id { self.list[k].at = to(self.list[k].at); }
        }
    }

    /// A changed surface can cut a foot off, but filling a hole does not glue a broken foot back on.
    pub(crate) fn refit_foot(&mut self, th: &Thing, ground: &Ground) {
        let Some(k) = self.foot(th.id) else { return };
        match ground_hold(th, ground) {
            // It is still the same join: what a cut has it wait for, and whether it is one piece, stay.
            Some(new) => { let old = self.list[k]; self.list[k] = Hold { until: old.until, one: old.one, met: old.met, ..new }; }
            None => { self.undo(k); }
        }
        self.notify(th.id, Change::Support);
    }

    /// The holds of one thing, as indices into `list`.
    pub fn of(&self, id: ThingId) -> &[usize] {
        self.of.get(id as usize).map_or(&[], |v| v.as_slice())
    }

    /// Those that have let go stay in the list, until there are more of them than of the others: then these move up. Not
    /// while something is being worked out that goes by their numbers.
    pub(crate) fn tidy(&mut self) {
        let gone = self.list.iter().filter(|h| h.broken).count();
        if gone < SOME || 2 * gone < self.list.len() || self.pending() || !self.blocks.idle() {
            return;
        }
        let mut to = Vec::with_capacity(self.list.len());
        let mut n = 0;
        for h in &self.list {
            to.push(if h.broken { usize::MAX } else { n });
            n += usize::from(!h.broken);
        }
        self.list.retain(|h| !h.broken);
        let moved = |k: &mut usize| { *k = to[*k]; *k != usize::MAX };
        for of in &mut self.of { of.retain_mut(moved); }
        self.blocks.renumber(moved);
    }

    /// A hold lets go. False if it had already.
    pub(crate) fn undo(&mut self, k: usize) -> bool {
        let h = &mut self.list[k];
        if std::mem::replace(&mut h.broken, true) { return false; }
        self.snapped += 1;
        self.blocks.parted(h.a, h.b);
        true
    }

    pub(crate) fn sever(&mut self, k: usize, fraction: f32) {
        self.notify(self.list[k].a, Change::Connection);
        if fraction >= 1. { self.undo(k); }
        let h = &mut self.list[k];
        h.area *= 1. - fraction;
        h.a_on_b *= 1. - fraction;
        h.b_on_a *= 1. - fraction;
    }

    /// A detached cluster keeps the same local frame, so only the endpoint moves.
    pub(crate) fn transfer(&mut self, k: usize, from: ThingId, to: ThingId) {
        let h = &mut self.list[k];
        if h.a == from { h.a = to; } else { h.b = Some(to); }
        self.of[from as usize].retain(|&j| j != k);
        if self.of.len() <= to as usize { self.of.resize(to as usize + 1, Vec::new()); }
        self.of[to as usize].push(k);
        self.blocks.changed.extend([from, to]);
        self.notify(to, Change::Connection);
    }

    pub(crate) fn link(&mut self, hold: Hold) {
        let k = self.list.len();
        let mut ends = vec![hold.a];
        ends.extend(hold.b);
        for id in ends {
            if self.of.len() <= id as usize {
                self.of.resize(id as usize + 1, Vec::new());
            }
            self.of[id as usize].push(k);
            self.blocks.changed.push(id);
        }
        self.list.push(hold);
        self.notify(hold.a, Change::Connection);
    }

    /// The hold two things have on each other, or one has on the ground.
    fn between(&self, a: ThingId, b: Option<ThingId>) -> Option<usize> {
        self.of(a).iter().copied().find(|&k| !self.list[k].broken && other_end(&self.list[k], a) == b)
    }

    /// What is left of a join is as much one piece as the join was, and lets go when that would have.
    pub(crate) fn like(&mut self, a: ThingId, b: Option<ThingId>, old: &Hold) {
        if let Some(k) = self.between(a, b) {
            let h = &mut self.list[k];
            h.one = old.one;
            if old.until > 0 { h.until = old.until; }
        }
    }

    /// Two parts of one piece of material.
    pub(crate) fn fuse(&mut self, a: ThingId, b: ThingId) {
        if let Some(k) = self.between(a, Some(b)) { self.list[k].one = true; }
    }

    pub(crate) fn hushed(&self, at: [f32; 3]) -> bool {
        self.hush.iter().any(|&(mid, far)| (V::from(at) - mid).length_squared() < far * far)
    }

    pub(crate) fn seated(&self, id: ThingId) -> bool {
        self.rest.get(id as usize).is_some_and(|&i| i != 0)
    }

    pub(crate) fn inherit(&mut self, id: ThingId, reserve: Reserve) {
        if self.reserve.len() <= id as usize {
            self.reserve.resize(id as usize + 1, Reserve::default());
        }
        self.reserve[id as usize] = Reserve { contact: reserve.contact.max(reserve.section), ..reserve };
    }

    /// After a cut, only the neighbours that shared a hold may share what remains of it.
    pub(crate) fn rejoin(&mut self, a: &Thing, b: Option<&Thing>, ground: &Ground) -> bool {
        let other = b.map(|th| th.id);
        if self.between(a.id, other).is_some() {
            return true;
        }
        let hold = match b {
            Some(b) if parted(a, b) => None,
            Some(b) => thing_hold(a, b),
            None => ground_hold(a, ground),
        };
        let Some(h) = hold else { return false };
        self.link(h);
        true
    }

    /// Join a held thing to the ground and to every held thing it touches, where it is not joined already.
    /// A part of an assembly joins the other parts of that assembly and nothing else.
    pub fn join(&mut self, id: ThingId, things: &Things, ground: &Ground) {
        let Some(a) = things.get(id) else { return };
        if a.free {
            return;
        }
        self.notify(id, Change::Connection);
        if a.assembly == 0 && !self.of(id).iter().any(|&k| !self.list[k].broken && self.list[k].b.is_none()) {
            if let Some(h) = ground_hold(a, ground) {
                self.link(h);
            }
        }
        let reach = a.shape.reach() + MARGIN;
        for b in things.iter() {
            if b.id == id || b.free || b.assembly != a.assembly {
                continue;
            }
            let far = reach + b.shape.reach();
            let d = [a.pos[0] - b.pos[0], a.pos[1] - b.pos[1], a.pos[2] - b.pos[2]];
            if d[0] * d[0] + d[1] * d[1] + d[2] * d[2] > far * far {
                continue;
            }
            if self.between(id, Some(b.id)).is_some() {
                continue;
            }
            if let Some(h) = thing_hold(a, b) {
                self.link(h);
            }
        }
    }

    /// Break every hold of a thing (it has come loose, shattered or burnt away). Returns the broken ones.
    pub fn drop(&mut self, id: ThingId) -> Vec<usize> {
        let mut out = Vec::new();
        for &k in self.of(id).to_vec().iter() {
            if self.undo(k) { out.push(k); }
        }
        if !out.is_empty() {
            self.notify(id, Change::Connection);
        }
        if let Some(s) = self.steadied.get_mut(id as usize) {
            *s = false;
        }
        out
    }

    /// Coming loose is not a change in material. Only removal frees the slot. What it was joined to remembers where: that
    /// tells which way it tips.
    pub(crate) fn forget(&mut self, id: ThingId) {
        if let Some(limit) = self.reserve.get_mut(id as usize) {
            *limit = Reserve::default();
        }
        if let Some(of) = self.of.get_mut(id as usize) { of.clear(); }
        for of in [&mut self.pressure, &mut self.strain, &mut self.load] {
            if let Some(x) = of.get_mut(id as usize) { *x = 0.; }
        }
        if let Some(i) = self.rest.get_mut(id as usize) { *i = 0; }
    }

    /// Kilonewtons per square metre the weaker side of a hold stands, the same where the two are pressed
    /// together, and how much is left for pulling and shearing when the ground it is in is wet (1 for a
    /// hold between two things).
    /// Rule 4: what is burnt holds less; soaked soil lets go more easily, though it bears as before.
    /// Soil has soil all round it and nowhere to go: it bears far more than a clod of it stands.
    pub(crate) fn firm(&self, k: usize, things: &Things, ground: &Ground, t: &Table) -> Firm {
        let h = &self.list[k];
        let of = |id: ThingId| things.get(id).map_or((0., 0.), |th| {
            let (s, sound) = (t.get(th.place.stuff), th.sound());
            (s.strong * sound, s.press * sound)
        });
        let (a, pressed) = of(h.a);
        match h.b {
            Some(b) => {
                let (strong, under) = of(b);
                Firm { pulled: a.min(strong), pressed: pressed.min(under), grip: 1., weak: Some(if pressed <= under { h.a } else { b }) }
            }
            None => match ground.at(h.at[0], h.at[2]) {
                Some(i) => {
                    let on = ground.under_foot(t, i, h.at[1]);
                    let strong = ground.sets_in(t, i, t.get(on.stuff).strong);
                    let bears = strong * PRESS;
                    Firm { pulled: a.min(strong), pressed: pressed.min(bears), grip: on.grip(t, ground, i), weak: (pressed <= bears).then_some(h.a) }
                }
                None => Firm { pulled: 0., pressed: 0., grip: 1., weak: None },
            },
        }
    }

    /// How much of what presses its two ends together a hold stands by rubbing alone.
    pub(crate) fn rough(&self, k: usize, things: &Things, ground: &Ground, t: &Table) -> f32 {
        let h = &self.list[k];
        let of = |id: ThingId| things.get(id).map_or(0., |th| t.get(th.place.stuff).friction);
        of(h.a).min(match h.b {
            Some(b) => of(b),
            None => ground.at(h.at[0], h.at[2]).map_or(0., |i| ground.under_foot(t, i, h.at[1]).rubs(t)),
        })
    }

    /// Kilonewtons a hold stands when pulled apart or sheared.
    pub fn strength(&self, k: usize, things: &Things, ground: &Ground, t: &Table) -> f32 {
        self.firm(k, things, ground, t).at(0.) * self.list[k].area
    }

    /// Kilonewtons a hold stands under the weight of `upper`: where it sits squarely on the other end the
    /// hold is pressed together, and that carries far more.
    pub fn stand(&self, k: usize, upper: ThingId, things: &Things, ground: &Ground, t: &Table) -> f32 {
        let h = &self.list[k];
        h.area * self.firm(k, things, ground, t).at(h.seat(upper))
    }

    /// All a thing's holds together, in kilonewtons, against a sudden knock along `dir`.
    pub fn grip(&self, id: ThingId, dir: [f32; 3], things: &Things, ground: &Ground, t: &Table) -> f32 {
        let mut sum = 0.0;
        for &k in self.of(id) {
            let h = &self.list[k];
            if h.broken {
                continue;
            }
            // A knock that drives it down onto what it sits on, or up into what sits on it, is taken in
            // pressing.
            sum += match other_end(h, id) {
                _ if dir[1] < -0.7 => self.stand(k, id, things, ground, t),
                Some(other) if dir[1] > 0.7 => self.stand(k, other, things, ground, t),
                _ => self.strength(k, things, ground, t),
            };
        }
        sum
    }

    /// A knock on things that move as one. `lot`: all of them; `hit`: those the knock landed on; `dir`: the
    /// way it pushed them; `quick`: metres per second per second it sped the whole up by while it lasted.
    /// To go along, every thing has to be pushed or pulled through the holds between it and where the
    /// knock landed: the same weighing as at rest, with the knock in the place of the pull of the earth.
    /// The holds nearest the knock feel it first. One that cannot pass it on breaks and is returned, and all
    /// that lies beyond is jolted no harder than that hold could. What still hangs together after some of its holds gave
    /// has to pass all of the knock on by those it has left, until it stands that or is in two.
    pub fn jar(&mut self, lot: &[ThingId], hit: &[ThingId], dir: [f32; 3], quick: f32, things: &Things, ground: &Ground, t: &Table) -> Vec<Parted> {
        let mut slot = std::mem::take(&mut self.slot);
        slot.resize(things.span(), OUT);
        for (i, &id) in lot.iter().enumerate() { slot[id as usize] = i as u32; }
        let mut out = Vec::new();
        while self.jar_once(lot, hit, dir, quick, &slot, things, ground, t, &mut out) {}
        for &id in lot { slot[id as usize] = OUT; }
        self.slot = slot;
        out
    }

    /// One round of it: whether something gave and more of it may. `slot`: which of the lot each thing is.
    #[allow(clippy::too_many_arguments)]
    fn jar_once(&mut self, lot: &[ThingId], hit: &[ThingId], dir: [f32; 3], quick: f32, slot: &[u32], things: &Things, ground: &Ground, t: &Table, out: &mut Vec<Parted>) -> bool {
        let n = lot.len();
        let at = |id: ThingId| slot.get(id as usize).filter(|&&i| i != OUT).map(|&i| i as usize);
        // Steps from where the knock landed.
        let mut steps = vec![OUT; n];
        let mut order: Vec<usize> = Vec::with_capacity(n);
        for i in hit.iter().filter_map(|&id| at(id)) {
            if std::mem::replace(&mut steps[i], 0) == OUT { order.push(i); }
        }
        let mut next = 0;
        while next < order.len() {
            let i = order[next];
            next += 1;
            for other in self.joined(lot[i]).filter_map(at) {
                if steps[other] == OUT {
                    steps[other] = steps[i] + 1;
                    order.push(other);
                }
            }
        }
        if !out.is_empty() && order.len() < n { return false; }

        // From the far end inward: what each thing has to be moved with, its own weight and all that hangs on
        // it, handed to the holds nearer the knock; and the kilonewtons that takes at the full knock, where what
        // lies beyond a hold asks no more of it than it stands. No levers here: a knock is over before a thing
        // can tip, and what is made to be carried about is joined better than its touching surface tells.
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let (mut carried, mut asked) = (vec![0.0f32; n], vec![0.0f32; n]);
        // The holds of each thing towards the knock, with what they stand; and where in the list they are.
        let mut near: Vec<(usize, usize, f32)> = Vec::new();
        let mut ways: Vec<(usize, usize, f32)> = Vec::with_capacity(order.len());
        for &i in order.iter().rev() {
            let id = lot[i];
            let (Some(th), true) = (things.get(id), steps[i] > 0) else { continue };
            carried[i] += th.mass().max(0.05);
            asked[i] += th.mass().max(0.05) * quick / 1000.0;
            let from = near.len();
            for &k in self.of(id) {
                let h = &self.list[k];
                let (Some(end), Some(a)) = (other_end(h, id), things.get(h.a)) else { continue };
                let Some(other) = at(end).filter(|&o| !h.broken && steps[o] < steps[i]) else { continue };
                // The part of the knock that presses the two ends together is carried by their faces, and
                // faces carry far more; the part across them, or pulling them apart, by the join alone.
                let face = rotate(a.rot, h.face);
                let flat = dot(face, face).sqrt().max(1e-6);
                let along = dot(face, dir) / flat * if end == h.a { 1.0 } else { -1.0 };
                let across = (1.0 - along * along).max(0.0).sqrt();
                let firm = self.firm(k, things, ground, t);
                let least = (firm.pulled / firm.pressed.max(1e-6)).min(1.);
                near.push((k, other, firm.at(0.) * h.area / across.max(along * least).max(least).max(1e-6)));
            }
            let total: f32 = near[from..].iter().map(|u| u.2).sum();
            for &(_, other, stands) in &near[from..] {
                let share = if total > 0.0 { stands / total } else { 1.0 / (near.len() - from) as f32 };
                carried[other] += carried[i] * share;
                asked[other] += asked[i].min(total) * share;
            }
            ways.push((i, from, total));
        }
        // And back out from the knock, with how fast it really speeds each thing up.
        let mut speeds = vec![quick; n];
        let (before, mut to) = (out.len(), near.len());
        for &(i, from, total) in ways.iter().rev() {
            let id = lot[i];
            let holds = &near[from..to];
            to = from;
            let along: f32 = holds.iter().map(|u| speeds[u.1] * if total > 0.0 { u.2 / total } else { 1.0 / holds.len() as f32 }).sum();
            let stands = asked[i].min(carried[i] * along / 1000.0) <= total;
            speeds[i] = if stands { along } else { total * 1000.0 / carried[i] };
            // It takes its own weight along by where it is held, and what is held in few places breaks there.
            let area: f32 = holds.iter().map(|u| self.list[u.0].area).sum();
            if things.get(id).is_some_and(|th| th.mass() * speeds[i] / 1000.0 > area * t.get(th.place.stuff).strong * th.sound()) {
                self.jolted.insert(id);
            }
            if stands { continue; }
            for &(k, _, stood) in holds {
                self.undo(k);
                out.push(Parted { hold: k, far: id, stood });
            }
        }
        out.len() > before
    }

    /// The things a thing is still joined to.
    pub fn joined(&self, id: ThingId) -> impl Iterator<Item = ThingId> + '_ {
        self.of(id).iter().filter(|&&k| !self.list[k].broken).filter_map(move |&k| other_end(&self.list[k], id))
    }

    /// The way from a held thing down to the ground through holds that have not given: the things it
    /// rests on or hangs from in turn, by the fewest steps, the last of them joined to the ground itself.
    /// Empty for what is joined to the ground itself, for what is loose and for what has no way down.
    pub fn way_down(&self, things: &Things, id: ThingId) -> Vec<ThingId> {
        let held = |id: ThingId| things.get(id).is_some_and(|th| !th.free);
        let grounded = |id: ThingId| self.of(id).iter().any(|&k| !self.list[k].broken && self.list[k].b.is_none() && self.list[k].a == id);
        if !held(id) || grounded(id) {
            return Vec::new();
        }
        let mut from = vec![ThingId::MAX; things.span()];
        from[id as usize] = id;
        let mut queue = std::collections::VecDeque::from([id]);
        while let Some(at) = queue.pop_front() {
            for other in self.joined(at) {
                if !held(other) || from[other as usize] != ThingId::MAX {
                    continue;
                }
                from[other as usize] = at;
                if grounded(other) {
                    let mut way = vec![other];
                    while from[*way.last().unwrap() as usize] != id {
                        way.push(from[*way.last().unwrap() as usize]);
                    }
                    way.reverse();
                    return way;
                }
                queue.push_back(other);
            }
        }
        Vec::new()
    }
}

/// The other end of a hold, seen from one end. `None`: the ground.
pub(crate) fn other_end(h: &Hold, id: ThingId) -> Option<ThingId> {
    if h.a == id {
        h.b
    } else {
        Some(h.a)
    }
}

/// The part of a thing's surface that touches something.
#[derive(Clone, Copy, Default)]
struct Touching {
    /// Square metres.
    area: f32,
    /// Its middle.
    mid: [f32; 3],
    /// Square metres of it, counted by how squarely they face down, and up.
    down: f32,
    up: f32,
    /// Square metres of it times the way each bit of it faces, out of the thing.
    out: [f32; 3],
    /// How far out it lies from its middle, in the thing's own frame (`Hold::spread`).
    spread: [V; 3],
}

/// By columns: `v` times itself turned on its side, times `by`.
fn squared(to: &mut [V; 3], v: V, by: f32) {
    for (col, x) in to.iter_mut().zip(v.to_array()) {
        *col += v * (x * by);
    }
}

/// From sums over the surface to what it is about its own middle.
fn about(sum: [V; 3], area: f32, mid: V) -> [V; 3] {
    let mut out = sum.map(|c| c / area);
    squared(&mut out, mid, -1.);
    out
}

/// How far out one flat face lies from its middle (`Hold::spread`), in the frame its corners are given in.
pub(crate) fn spread(face: &[V]) -> [[f32; 3]; 3] {
    let (mut area, mut centre, mut sum) = (0., V::ZERO, [V::ZERO; 3]);
    corners(face, |v, [p, q, r]| {
        area += v.length();
        centre += triangle(&mut sum, v.length(), [p, q, r]);
    });
    about(sum, area.max(1e-9), centre / area.max(1e-9)).map(|c| c.into())
}

/// A face as triangles: half the cross product of two sides, and the corners.
fn corners(face: &[V], mut each: impl FnMut(V, [V; 3])) {
    for edge in face[1..].windows(2) {
        each((edge[0] - face[0]).cross(edge[1] - face[0]) * 0.5, [face[0], edge[0], edge[1]]);
    }
}

/// Count a triangle in; returns its middle times its area.
fn triangle(sum: &mut [V; 3], area: f32, of: [V; 3]) -> V {
    let all = of[0] + of[1] + of[2];
    for q in [of[0], of[1], of[2], all] {
        squared(sum, q, area / 12.);
    }
    all * (area / 3.)
}

/// Points to try along a side that long that lies on the ground.
fn tries(side: f32) -> usize {
    ((side / APART).ceil() as usize).clamp(SAMPLES, FINEST)
}

/// A run of fully covered sample grids. Two identical prefixes have
/// exactly the same rounded moments. Save them only during construction.
type Grids = std::collections::HashMap<[u32; 7], (u32, V, [V; 3])>;

/// How much of the box that just holds `a` has its surface `inside`.
/// `bounds`: a box in `a`'s own frame outside which nothing can be inside, to look only where it matters.
fn surface_in(a: &Thing, bounds: Option<([f32; 3], [f32; 3])>, inside: impl Fn([f32; 3]) -> bool,
              well_inside: impl Fn([f32; 3]) -> bool, mut grids: Option<&mut Grids>) -> Touching {
    let mut prefix = 0u32;
    let half = a.shape.half();
    let mut out = Touching::default();
    let mut centre = V::ZERO;
    for k in 0..3 {
        let (u, v) = ((k + 1) % 3, (k + 2) % 3);
        for side in [-1.0f32, 1.0] {
            let face = side * half[k];
            let (mut u0, mut u1, mut v0, mut v1) = (-half[u], half[u], -half[v], half[v]);
            if let Some((lo, hi)) = bounds {
                if face < lo[k] || face > hi[k] {
                    continue;
                }
                u0 = u0.max(lo[u]);
                u1 = u1.min(hi[u]);
                v0 = v0.max(lo[v]);
                v1 = v1.min(hi[v]);
            }
            if u1 <= u0 || v1 <= v0 {
                continue;
            }
            let mut count = 0;
            let upright = |i: usize| rotate(a.rot, [0, 1, 2].map(|k| f32::from(u8::from(k == i))))[1].abs() > 0.7;
            let [nu, nv] = [(u, u1 - u0), (v, v1 - v0)].map(|(i, side)| if bounds.is_some() || upright(i) { SAMPLES } else { tries(side) });
            let mut bit = V::ZERO;
            (bit[u], bit[v]) = ((u1 - u0) / nu as f32, (v1 - v0) / nv as f32);
            let cell = bit[u] * bit[v];
            let point = |iu: usize, iv: usize| {
                let mut p = [0.0; 3];
                p[k] = face;
                p[u] = u0 + (iu as f32 + 0.5) * bit[u];
                p[v] = v0 + (iv as f32 + 0.5) * bit[v];
                p
            };
            // A rectangle is inside a convex box if all its corners are. Keep
            // counting the samples in order: their rounded moments matter.
            let all = [(0, 0), (0, nv - 1), (nu - 1, 0), (nu - 1, nv - 1)]
                .into_iter().all(|(u, v)| well_inside(a.to_world(point(u, v))));
            let mut vacant = None;
            if let (true, Some(cache)) = (all, grids.as_deref_mut()) {
                let key = [prefix, k as u32, face.to_bits(), u0.to_bits(), v0.to_bits(), bit[u].to_bits(), bit[v].to_bits()];
                let fresh = cache.len() as u32 + 1;
                match cache.entry(key) {
                    std::collections::hash_map::Entry::Occupied(e) => {
                        (prefix, centre, out.spread) = *e.get();
                        count = nu * nv;
                    }
                    std::collections::hash_map::Entry::Vacant(e) => { vacant = Some((fresh, e)); }
                }
            }
            if count == 0 {
                for iu in 0..nu {
                    for iv in 0..nv {
                        let p = point(iu, iv);
                        if all || inside(a.to_world(p)) {
                            count += 1;
                            centre += V::from(p) * cell;
                            squared(&mut out.spread, p.into(), cell);
                            for i in [u, v] {
                                out.spread[i][i] += cell * bit[i] * bit[i] / 12.;
                            }
                        }
                    }
                }
                if let Some((fresh, e)) = vacant {
                    prefix = fresh;
                    e.insert((prefix, centre, out.spread));
                } else if count > 0 {
                    grids = None;
                }
            }
            let area = cell * count as f32;
            // Which way this face looks, in the world.
            let mut normal = [0.0; 3];
            normal[k] = side;
            let normal = rotate(a.rot, normal);
            let y = normal[1];
            out.area += area;
            for i in 0..3 {
                out.out[i] += area * normal[i];
            }
            if y < 0.0 {
                out.down += area * y * y;
            } else {
                out.up += area * y * y;
            }
        }
    }
    if out.area > 0. {
        centre /= out.area;
        out.mid = a.to_world(centre.into());
        out.spread = about(out.spread, out.area, centre);
    }
    out
}

/// The box, in `a`'s own frame, that holds all of `b` and a margin around it.
fn bounds_in(a: &Thing, b: &Thing) -> ([f32; 3], [f32; 3]) {
    let h = b.shape.half();
    if a.rot[..3] == [0.; 3] && b.rot[..3] == [0.; 3] {
        return (std::array::from_fn(|i| (b.pos[i] - h[i]) - a.pos[i] - MARGIN),
                std::array::from_fn(|i| (b.pos[i] + h[i]) - a.pos[i] + MARGIN));
    }
    let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for c in 0..8 {
        let corner = [
            if c & 1 == 0 { -h[0] } else { h[0] },
            if c & 2 == 0 { -h[1] } else { h[1] },
            if c & 4 == 0 { -h[2] } else { h[2] },
        ];
        let p = a.to_local(b.to_world(corner));
        for i in 0..3 {
            lo[i] = lo[i].min(p[i] - MARGIN);
            hi[i] = hi[i].max(p[i] + MARGIN);
        }
    }
    (lo, hi)
}

fn within(th: &Thing, p: [f32; 3], margin: f32) -> bool {
    let (l, h) = (th.to_local(p), th.shape.half());
    l[0].abs() <= h[0] + margin && l[1].abs() <= h[1] + margin && l[2].abs() <= h[2] + margin
}

// Enough room for a sample to travel to world coordinates and back.
// Non-unit rotations can stretch a box: leave those to the full test.
fn guard(th: &Thing) -> f32 {
    let norm = th.rot.iter().map(|v| v * v).sum::<f32>();
    if (norm - 1.).abs() > 1e-5 { return f32::INFINITY; }
    (V::from(th.pos).abs().max_element() + 1.) * (32. * f32::EPSILON) + th.shape.reach() * 1e-4
}

/// The planes round all that is near enough to a convex part to touch it, in world coordinates.
fn planes(th: &Thing, hull: &crate::hull::Hull) -> Vec<(V, f32)> {
    let tips = if matches!(th.shape, crate::things::Shape::Hull(_)) { hull.tips() } else { &[] };
    hull.planes.iter().chain(tips).filter(|p| p.0 != V::ZERO).map(|&(n, d)| {
        let n = V::from(rotate(th.rot, n.to_array()));
        (n, n.dot(th.pos.into()) + d + MARGIN)
    }).collect()
}

/// Clip every face to the inside of the other part. Work in the part's own frame
/// so the centre and area of a narrow sliver stay accurate far from the origin.
fn clipped(th: &Thing, hull: &crate::hull::Hull, inside: &[(V, f32)]) -> Touching {
    let pos = V::from(th.pos);
    let mut local = Vec::new();
    let half = V::from(hull.half);
    // Allow for the rounding of a vertex on every previous cut. Never
    // change the order of the cuts that do reach the box.
    let pad = crate::hull::EPS + (half.max_element() + 1.) * (16. * f32::EPSILON) * (inside.len() + 1) as f32;
    for &(n, d) in inside {
        let d = d - n.dot(pos);
        let n = V::from(th.turned_back(n.to_array()));
        let end = n.abs().dot(half) + pad;
        if d < -end { return Touching::default(); }
        if d < end { local.push((n, d)); }
    }
    let mut bits = Bits::default();
    let (mut cut, mut spare) = (Vec::new(), Vec::new());
    'faces: for face in &hull.faces {
        // Most faces stay whole or disappear entirely. Only crossing an edge
        // needs a new polygon; reuse the last two loops for every face.
        if face.len() < 3 { continue; }
        let mut whole = true;
        for &(n, d) in &local {
            let poly = if whole { face } else { &cut };
            let outside = |p: &V| n.dot(*p) - d > crate::hull::EPS;
            if outside(&poly[0]) {
                if poly[1..].iter().all(outside) { continue 'faces; }
            } else if !poly[1..].iter().any(outside) { continue; }
            crate::hull::clip_into(poly, n, d, &mut spare, |_| {});
            if spare.len() < 3 { continue 'faces; }
            std::mem::swap(&mut cut, &mut spare);
            whole = false;
        }
        corners(if whole { face } else { &cut }, |v, of| bits.add(th, v, of));
    }
    bits.sum(th)
}

/// The same of what the ground covers, which goes no higher than `top` there: each face in small triangles, whole ones
/// only.
fn sampled(th: &Thing, hull: &crate::hull::Hull, top: f32, inside: impl Fn([f32; 3]) -> bool) -> Touching {
    let up = V::from(th.turned_back([0., 1., 0.]));
    let limit = top + MARGIN + guard(th) - th.pos[1];
    let mut bits = Bits::default();
    for face in &hull.faces {
        if face.iter().all(|p| th.to_world(p.to_array())[1] > top + MARGIN) { continue; }
        corners(face, |v, [p, q, r]| {
            let many = tries((q - p).length().max((r - p).length()).max((r - q).length()));
            let n = many as f32;
            let (u, w) = ((q - p) / n, (r - p) / n);
            for i in 0..many {
                let start = p + u * i as f32;
                let low = up.dot(start).min(up.dot(start + u));
                if low + (up.dot(w) * (many - i) as f32).min(0.) > limit { continue; }
                for j in 0..many - i {
                    let at = start + w * j as f32;
                    // Two to a square, but for the last of a row.
                    for of in [Some([at, at + u, at + w]), (i + j + 1 < many).then_some([at + u, at + u + w, at + w])].into_iter().flatten() {
                        let mid = (of[0] + of[1] + of[2]) / 3.;
                        if up.dot(mid) <= limit && inside(th.to_world(mid.to_array())) { bits.add(th, v / (n * n), of); }
                    }
                }
            }
        });
    }
    bits.sum(th)
}

/// Flat bits of a thing's surface, in its own frame, as they are counted in.
#[derive(Default)]
struct Bits {
    out: Touching,
    centre: V,
    outward: V,
}

impl Bits {
    /// `v`: the way it faces, as long as it is big.
    fn add(&mut self, th: &Thing, v: V, of: [V; 3]) {
        let (area, out) = (v.length(), &mut self.out);
        if area <= 1e-10 {
            return;
        }
        out.area += area;
        self.centre += triangle(&mut out.spread, area, of);
        self.outward += v;
        let y = rotate(th.rot, v.to_array())[1];
        if y < 0. {
            out.down += y * y / area;
        } else {
            out.up += y * y / area;
        }
    }

    fn sum(self, th: &Thing) -> Touching {
        let mut out = self.out;
        if out.area > 0. {
            let centre = self.centre / out.area;
            out.mid = th.to_world(centre.to_array());
            out.out = rotate(th.rot, self.outward.to_array());
            out.spread = about(out.spread, out.area, centre);
        }
        out
    }
}

/// The share of a face that bears where one of the two is hollow: what lies over its walls. What is narrower
/// than twice a wall stands on all of it, and a wide one on a rim round it as broad as the wall.
fn walled(wall: f32, area: f32, spread: &[V; 3]) -> f32 {
    if wall <= 0. {
        return 1.;
    }
    // Half the way round, as if the face were a rectangle: of its sides a and b the spread is a²/12 and b²/12.
    let trace = spread[0].x + spread[1].y + spread[2].z;
    let pairs = spread[0].x * spread[1].y - spread[1].x * spread[0].y + spread[1].y * spread[2].z - spread[2].y * spread[1].z + spread[0].x * spread[2].z - spread[2].x * spread[0].z;
    let sides = (12. * (trace + 2. * pairs.max(0.).sqrt())).max(0.).sqrt();
    (2. * sides * wall / area.max(1e-6)).min(1.)
}

/// The thinner wall of two things, of those that are hollow; nothing, if both are solid.
fn thinner(a: &Thing, b: &Thing) -> f32 {
    match (a.wall, b.wall) {
        (a, 0.) => a,
        (0., b) => b,
        (a, b) => a.min(b),
    }
}

/// Whether one blade went between them: they lie on either side of the same cut. Two parts set into each other lie
/// against that face from both sides, and hold together there no more than the halves of one of them do.
fn parted(a: &Thing, b: &Thing) -> bool {
    a.clefts.iter().flat_map(|p| b.clefts.iter().filter(move |q| p.cut == q.cut).map(move |q| (p, q))).any(|(p, q)| {
        let (n, m) = (V::from(rotate(a.rot, p.n.into())), V::from(rotate(b.rot, q.n.into())));
        n.dot(m) < -0.9 && (n.dot(a.pos.into()) + p.d + m.dot(b.pos.into()) + q.d).abs() < MARGIN
    })
}

pub(crate) fn thing_hold(a: &Thing, b: &Thing) -> Option<Hold> {
    use crate::hull::Hull;
    use crate::things::Shape;
    use std::borrow::Cow;

    fn hull(shape: &Shape) -> Cow<'_, Hull> {
        match shape {
            Shape::Hull(h) => Cow::Borrowed(h.as_ref()),
            _ => Cow::Owned(Hull::of(shape)),
        }
    }
    let (ta, tb, round) = if matches!(a.shape, Shape::Hull(_)) || matches!(b.shape, Shape::Hull(_)) {
        let (ha, hb) = (hull(&a.shape), hull(&b.shape));
        (clipped(a, &ha, &planes(b, &hb)), clipped(b, &hb, &planes(a, &ha)), 1.)
    } else {
        return boxes(a, b, None);
    };
    together(a, b, ta, tb, round)
}

fn boxes(a: &Thing, b: &Thing, mut grids: Option<&mut Grids>) -> Option<Hold> {
    let margin = MARGIN - guard(a) - guard(b);
    let ta = surface_in(a, Some(bounds_in(a, b)), |p| within(b, p, MARGIN), |p| within(b, p, margin), grids.as_deref_mut());
    let tb = surface_in(b, Some(bounds_in(b, a)), |p| within(a, p, MARGIN), |p| within(a, p, margin), grids);
    // A round thing touches with less than the box that just holds it.
    together(a, b, ta, tb, a.shape.round().min(b.shape.round()))
}

fn together(a: &Thing, b: &Thing, ta: Touching, tb: Touching, round: f32) -> Option<Hold> {
    let (area, at) = if ta.area >= tb.area { (ta.area * round, ta.mid) } else { (tb.area * round, tb.mid) };
    if area < 1e-4 {
        return None;
    }
    let spread = if ta.area >= tb.area {
        ta.spread
    } else {
        // From b's own frame into a's: first the columns, then across them.
        let turned = |c: [V; 3]| c.map(|v| V::from(a.turned_back(rotate(b.rot, v.into()))));
        let half = turned(tb.spread);
        turned([0, 1, 2].map(|i| V::new(half[0][i], half[1][i], half[2][i])))
    };
    let spread = spread.map(|c| c * round);
    let over = walled(thinner(a, b), area, &spread);
    let (area, round) = (area * over, round * over);
    // `a` sits on `b` where a face of `a` looks down onto `b`, or a face of `b` looks up into `a`.
    let a_on_b = (ta.down.max(tb.up) * round).min(area);
    let b_on_a = (ta.up.max(tb.down) * round).min(area);
    // `a` presses on `b` out of its own touching faces and into those of `b`.
    let all = (ta.area + tb.area).max(1e-6);
    let face = [0, 1, 2].map(|i| (ta.out[i] - tb.out[i]) / all);
    Some(Hold { a: a.id, b: Some(b.id), area, at, on_a: a.to_local(at), face: a.turned_back(face), a_on_b, b_on_a, spread: spread.map(|c| c.into()), broken: false, gave: false, one: false, until: 0, met: 0 })
}

fn ground_hold(a: &Thing, ground: &Ground) -> Option<Hold> {
    let caved = ground.hollow_near(a.pos[0], a.pos[2]);
    let under = |p: [f32; 3]| ground.at(p[0], p[2]).is_some() && if caved { ground.inside([p[0], p[1] - MARGIN, p[2]]) } else { p[1] <= ground.height_at(p[0], p[2]) + MARGIN };
    let t = if let (true, crate::things::Shape::Hull(hull)) = (caved, &a.shape) {
        sampled(a, hull, f32::INFINITY, under)
    } else if let crate::things::Shape::Hull(hull) = &a.shape {
        // As good as level under all of it, it is cut there. Else its faces are looked at bit by bit.
        let extent = a.extent();
        let (low, top) = ground.between(a.pos, extent)?;
        if a.pos[1] - extent[1] > top + MARGIN + guard(a) { return None; }
        if top - low < EVEN { clipped(a, hull, &[(V::Y, 0.5 * (low + top) + MARGIN)]) } else { sampled(a, hull, top, under) }
    } else {
        let extent = a.extent();
        let pad = guard(a);
        let (low, top) = if pad.is_finite() && !caved {
            ground.between(a.pos, extent.map(|v| v + pad))
        } else { None }.unwrap_or((f32::NEG_INFINITY, f32::INFINITY));
        if a.pos[1] - extent[1] > top + MARGIN + pad { return None; }
        let enclosed = |[x, y, z]: [f32; 3]| y < low + MARGIN - pad && x > pad && z > pad
            && x < ground.w as f32 * ground.cell - pad && z < ground.h as f32 * ground.cell - pad;
        surface_in(a, None, under, enclosed, None)
    };
    let round = a.shape.round();
    let over = walled(a.wall, t.area * round, &t.spread);
    let area = t.area * round * over;
    if area < 1e-4 {
        return None;
    }
    let face = t.out.map(|v| v / t.area.max(1e-6));
    Some(Hold { a: a.id, b: None, area, at: t.mid, on_a: a.to_local(t.mid), face: a.turned_back(face), a_on_b: t.down * round * over, b_on_a: 0.0, spread: t.spread.map(|c| (c * round).into()), broken: false, gave: false, one: false, until: 0, met: 0 })
}

impl Holds {
    pub(crate) fn append_opening(&mut self, mut plan: Self, first: usize, tick: u64) {
        let offset = self.list.len();
        for h in &mut plan.list {
            h.met = tick;
            h.a += first as u32;
            if let Some(id) = &mut h.b { *id += first as u32; }
        }
        for k in plan.of.iter_mut().flatten() { *k += offset; }
        self.list.append(&mut plan.list);
        self.of.resize_with(first, Vec::new);
        self.of.append(&mut plan.of);
        self.strain.resize(first, 0.);
        self.strain.append(&mut plan.strain);
        self.load.resize(first, 0.);
        self.load.append(&mut plan.load);
        self.pressure.resize(first, 0.);
        self.pressure.append(&mut plan.pressure);
        self.reserve.resize(first, Reserve::default());
        self.reserve.append(&mut plan.reserve);
        self.steadied.resize(first, false);
        self.steadied.append(&mut plan.steadied);
        self.blocks.append_opening(plan.blocks, first, offset);
    }
}
