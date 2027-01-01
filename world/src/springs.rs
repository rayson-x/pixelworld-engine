//! What is long and thin and of one grain bends before it breaks, and gives back what bent it: a tree that is pulled, by a
//! hand, by a rope, by the wind. From then on it is reckoned in lengths, each joined to the next by a spring as stiff as
//! that much of its stuff is so thick; all that sits on a length goes with it, and its foot stands as it stood. Let go, it
//! springs back, swings out, and stands again as if nothing had been. Bent further than its fibres stretch it breaks there,
//! and what was above hangs on by its splinters.
use std::collections::{BTreeMap, BinaryHeap, HashMap, HashSet, VecDeque};

use rapier3d::math::{Rotation, Vector as V};

use crate::bites::{all_of, halve};
use crate::holds::{other_end, Hold};
use crate::things::{rotate, Thing, ThingId};
use crate::weigh::Change;
use crate::{Event, What, World};

/// So much longer are the fibres on its outside when it bears as much as its stuff does; and so much when they part: by then
/// it has bent a good deal further than anyone would think.
const STRETCH: f32 = 0.045;
const PARTS_AT: f32 = 0.26;
/// A length is so many times as long as it is thick, no shorter than so many metres, and no part goes into more of them.
const LENGTH: f32 = 2.2;
const SHORT: f32 = 0.42;
const LENGTHS: usize = 7;
/// A part is long enough to bend when it is so many times as long as it is thick, and so must all of it be that bends.
const SLENDER: f32 = 2.5;
const REACHES: f32 = 5.;
/// Of one grain: across it stands so many times what its joins do, and turns so far before it is off, radians.
const GRAIN: f32 = 5.;
const TOUGH: f32 = 0.5;
/// So many things at the most go with it, so many are looked at for the way down, and so many can be bent at once.
const PARTS: usize = 160;
const LOOKS: usize = 600;
const STEMS: usize = 24;
/// It has grown to carry itself so many times over.
const CARRIES: f32 = 2.5;
/// How fast its swing dies away, as a share of what would stop it at once.
const DIES: f32 = 0.09;
/// It stands again when it is off by no more than so much in all, radians, and goes no faster than so much, for so long.
const OFF: f32 = 0.05;
const SLOW: f32 = 0.12;
const CALM: u32 = 24;
/// A pull at what stands is worth it from so many newtons on, and from such a share of what breaks it; and it is asked
/// again after so many steps.
const TUG: f32 = 60.;
const WORTH: f32 = 0.04;
const AGAIN: u64 = 90;
/// What bears less than so many kilonewtons a square metre tears off where it is pulled; the hand closes on what is stouter
/// so many metres around, or the nearest that is so much of that.
const SOFT: f32 = 50.;
const NEAR: f32 = 2.;
const STOUT: f32 = 0.6;
/// Metres per second of wind from which on what stands is seen to lean, the most it leans, and how often it is looked at
/// what there is that does.
const BLOWS: f32 = 3.5;
const LEANS: f32 = 0.45;
const LOOKED: u64 = 180;

/// One that is bent now, from its foot, which stands, to where it is pulled.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stem {
    number: u32,
    nodes: Vec<(ThingId, u32)>,
    /// The join under each node but the first.
    ties: Vec<u32>,
    seats: Vec<Seat>,
    /// What was taken apart for it, as it was.
    cut: Vec<Hold>,
    calm: u32,
}

/// Something that goes with a node, and where it stood.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
struct Seat {
    id: ThingId,
    generation: u32,
    pos: [f32; 3],
    rot: [f32; 4],
    node: usize,
}

/// One that stands and leans in the wind: only to look at, nothing rests on it.
pub(crate) struct Mast {
    foot: ThingId,
    parts: Vec<(ThingId, u32, f32)>,
    tall: f32,
    /// Radians its top leans by, along x and z, for the wind it was looked at in; how far it leans now, and how fast.
    due: [f32; 2],
    lean: [f32; 2],
    going: [f32; 2],
    quick: f32,
}

/// Along which of its ways it is long; how long; how wide and how thick across that.
struct Bar {
    axis: usize,
    long: f32,
    wide: f32,
    thick: f32,
}

fn bar(th: &Thing) -> Bar {
    let s = th.shape.sides().map(|x| 2. * x);
    let axis = (0..3).fold(0, |m, i| if s[i] > s[m] { i } else { m });
    let (a, b) = (s[(axis + 1) % 3], s[(axis + 2) % 3]);
    Bar { axis, long: s[axis], wide: a.max(b), thick: a.min(b) }
}

fn way_of(th: &Thing, axis: usize) -> V {
    let mut v = [0.; 3];
    v[axis] = 1.;
    rotate(th.rot, v).into()
}

impl World {
    fn mark(&self, id: ThingId) -> (ThingId, u32) { (id, self.things.generation(id)) }

    fn same(&self, m: (ThingId, u32)) -> Option<&Thing> {
        self.thing(m.0).filter(|_| self.things.generation(m.0) == m.1)
    }

    /// Of one grain, and long and thin, or a length of what was.
    fn limber(&self, id: ThingId) -> bool {
        let Some(th) = self.thing(id) else { return false };
        let s = self.table.get(th.place.stuff);
        if s.hangs < TOUGH || s.bend < GRAIN * s.strong || th.wall > 0. || th.vessel > 0. || th.turns != 0. || th.spent || th.earth() { return false; }
        if self.limbs.contains(&self.mark(id)) { return true; }
        let b = bar(th);
        b.long > SLENDER * b.wide
    }

    fn rooted(&self, id: ThingId) -> bool {
        self.holds.of(id).iter().any(|&k| { let h = &self.holds.list[k]; !h.broken && h.b.is_none() && h.a == id })
    }

    fn hold_of(&self, a: ThingId, b: Option<ThingId>) -> Option<Hold> {
        self.holds.of(a).iter().map(|&k| self.holds.list[k]).find(|h| !h.broken && other_end(h, a) == b)
    }

    /// The way from what stands down to the ground, by what bends as far as there is such a way.
    fn way_by_grain(&self, id: ThingId) -> Option<Vec<ThingId>> {
        let mut from: HashMap<ThingId, (u32, ThingId)> = HashMap::from([(id, (0, id))]);
        let mut next = BinaryHeap::from([std::cmp::Reverse((0u32, id))]);
        let mut looked = 0;
        while let Some(std::cmp::Reverse((far, at))) = next.pop() {
            if from[&at].0 < far { continue; }
            if self.rooted(at) {
                let mut way = vec![at];
                while *way.last().unwrap() != id { way.push(from[way.last().unwrap()].1); }
                way.reverse();
                return Some(way);
            }
            looked += 1;
            if looked > LOOKS { return None; }
            for o in self.holds.joined(at) {
                if self.thing(o).is_none_or(|th| th.free) { continue; }
                let on = far + if self.limber(o) { 1 } else { 40 };
                if from.get(&o).is_none_or(|f| on < f.0) {
                    from.insert(o, (on, at));
                    next.push(std::cmp::Reverse((on, o)));
                }
            }
        }
        None
    }

    /// Take hold of what stands. What carries it bends from now on, if it is of a kind that does and stands by nothing
    /// else. Returns what to pull at: the thing itself, or the length of it that is there.
    pub fn take_hold(&mut self, id: ThingId, at: [f32; 3]) -> Option<ThingId> {
        if self.thing(id)?.free { return Some(id); }
        if self.stems.len() >= STEMS { return None; }
        let at = V::from(at);
        let id = self.firm(id, at);
        if self.thing(id)?.free { return Some(id); }
        let way = self.way_by_grain(id)?;
        let first = way.iter().position(|&i| self.limber(i))?;
        let last = way[first..].iter().position(|&i| !self.limber(i)).map_or(way.len(), |n| first + n);
        let (run, support) = (way[first..last].to_vec(), way.get(last).copied());
        let base = *run.last().unwrap();
        let footed = |w: &World, i: ThingId| w.rooted(i) || support.is_some_and(|s| w.holds.joined(i).any(|o| o == s));
        // All that hangs together with it: does it stand by anything else?
        let mut roots = HashSet::from([base]);
        let mut next = vec![base];
        while let Some(i) = next.pop() {
            for &k in self.holds.of(i) {
                let h = &self.holds.list[k];
                let Some(o) = other_end(h, i).filter(|_| !h.broken && h.one) else { continue };
                if footed(self, o) && roots.insert(o) { next.push(o); }
            }
        }
        let (mut all, mut seen, mut k) = (vec![base], HashSet::from([base]), 0);
        while k < all.len() {
            for o in self.holds.joined(all[k]).collect::<Vec<_>>() {
                if Some(o) != support && seen.insert(o) { all.push(o); }
            }
            if all.len() > PARTS { return None; }
            k += 1;
        }
        if all.iter().any(|&i| !roots.contains(&i) && footed(self, i)) { return None; }
        let (long, wide) = run.iter().map(|&i| bar(self.thing(i).unwrap())).fold((0f32, 0f32), |s, b| (s.0 + b.long, s.1.max(b.wide)));
        if long < REACHES * wide && !run.iter().any(|&i| self.limbs.contains(&self.mark(i))) { return None; }
        // Where the way comes into each part of it, and where it leaves it.
        let meets = |w: &World, a: ThingId, b: Option<ThingId>| w.hold_of(a, b).map(|h| V::from(h.at));
        let mut spots = vec![if first == 0 { at } else { meets(self, way[first - 1], Some(run[0])).unwrap_or(at) }];
        for pair in run.windows(2) { spots.push(meets(self, pair[0], Some(pair[1])).unwrap_or_else(|| self.thing(pair[1]).unwrap().pos.into())); }
        spots.push(match support {
            Some(s) => meets(self, base, Some(s)),
            None => meets(self, base, None),
        }.unwrap_or_else(|| V::from(self.thing(base).unwrap().low())));
        let mut nodes = Vec::new();
        for (k, &part) in run.iter().enumerate() {
            let th = self.thing(part).unwrap();
            let along = way_of(th, bar(th).axis);
            let mut all: Vec<(f32, ThingId)> = self.lengths(part).into_iter().map(|i| (V::from(self.thing(i).unwrap().pos).dot(along), i)).collect();
            all.sort_by(|a, b| a.0.total_cmp(&b.0));
            let near = |p: V| (0..all.len()).min_by(|&i, &j| (all[i].0 - p.dot(along)).abs().total_cmp(&(all[j].0 - p.dot(along)).abs())).unwrap();
            let (from, to) = (near(spots[k]), near(spots[k + 1]));
            if from <= to { nodes.extend(all[from..=to].iter().map(|l| l.1)); } else { nodes.extend(all[to..=from].iter().rev().map(|l| l.1)); }
        }
        let foot = nodes.iter().position(|&i| footed(self, i)).unwrap_or(nodes.len() - 1);
        nodes.truncate(foot + 1);
        nodes.reverse();
        if nodes.len() < 2 { return None; }
        let held = if first == 0 { *nodes.last().unwrap() } else { id };
        self.take_apart(nodes, support);
        Some(held)
    }

    /// All that bends now, or sits on what does.
    pub(crate) fn bent(&self) -> HashSet<ThingId> { self.stems.iter().flat_map(|s| s.seats.iter().map(|t| t.id)).collect() }

    /// All that moves of what this is a length of, or sits on, kilograms.
    pub(crate) fn stem_kg(&self, id: ThingId) -> f32 {
        let all = self.stems.iter().find(|s| s.seats.iter().any(|t| t.id == id)).map(|s| &s.seats);
        all.into_iter().flatten().filter_map(|t| self.thing(t.id)).map(|th| th.mass()).sum()
    }

    /// It and what it hangs together with, the nearest first, if that is not too much.
    fn hangs_with(&self, id: ThingId) -> Vec<ThingId> {
        let (mut all, mut seen, mut k) = (vec![id], HashSet::from([id]), 0);
        while k < all.len() && all.len() < PARTS {
            for o in self.holds.joined(all[k]) { if seen.insert(o) { all.push(o); } }
            k += 1;
        }
        all
    }

    fn soft(&self, id: ThingId) -> bool { self.thing(id).is_none_or(|th| self.table.get(th.place.stuff).strong < SOFT) }

    /// Whom it does not push: the others of the same number, and ropes, if it is soft.
    fn parted(&mut self, id: ThingId, number: u32) {
        let soft = self.soft(id);
        if let Some(b) = self.thing(id).and_then(|th| th.body) { self.bodies.kin(b, number, soft); }
    }

    /// Where a hand closes on something, or a rope goes round it: not what would tear off there, but the stoutest near by
    /// that carries it.
    pub(crate) fn firm(&self, id: ThingId, at: V) -> ThingId {
        if !self.soft(id) { return id; }
        let way = self.way_by_grain(id).unwrap_or_else(|| {
            // Loose: whatever it hangs together with.
            self.hangs_with(id)
        });
        let far = |i: ThingId| V::from(self.thing(i).unwrap().nearest(at.into())).distance(at);
        let firm: Vec<ThingId> = way.into_iter().filter(|&i| !self.soft(i)).collect();
        let Some(&first) = firm.first() else { return id };
        let reach = far(first).max(NEAR);
        let thick = |i: ThingId| bar(self.thing(i).unwrap()).thick;
        let most = firm.iter().filter(|&&i| far(i) <= reach).map(|&i| thick(i)).fold(0., f32::max);
        firm.into_iter().find(|&i| far(i) <= reach && thick(i) >= STOUT * most).unwrap_or(first)
    }

    /// Tie two things together where they are pointed at, by a rope so many times as long as they are apart. `slips`: round
    /// the second it is only a loop, that comes off as soon as the thing runs ahead of the rope.
    pub fn tie_up(&mut self, ends: [(ThingId, [f32; 3]); 2], slack: f32, radius: f32, stuff: crate::stuff::StuffId, slips: bool) -> Vec<ThingId> {
        if ends.iter().any(|e| self.thing(e.0).is_none()) { return Vec::new(); }
        let ends = ends.map(|(id, at)| { let id = self.firm(id, at.into()); (id, self.thing(id).unwrap().nearest(at)) });
        let apart = V::from(ends[0].1).distance(V::from(ends[1].1));
        let long = apart * slack.max(1.) + 0.01;
        let rope = self.rope(ends[0].0, ends[1].0, ends[0].1, ends[1].1, long, radius, stuff);
        if let (true, Some(&last)) = (slips, rope.last()) { self.loops(last, ends[1].0, long); }
        // It goes through the leaves round what it is tied to.
        for (id, _) in ends { for i in self.hangs_with(id) { self.parted(i, 0); } }
        rope
    }

    /// A part in lengths, as it stood, each a part of its own from now on.
    fn lengths(&mut self, id: ThingId) -> Vec<ThingId> {
        if self.limbs.contains(&self.mark(id)) { return vec![id]; }
        let th = self.thing(id).unwrap();
        let b = bar(th);
        let n = ((b.long / (LENGTH * b.thick).max(SHORT)).round() as usize).clamp(1, LENGTHS);
        let whole = all_of(th);
        let low = whole.0.low[b.axis];
        let mut across = V::ZERO;
        across[b.axis] = 1.;
        let mut parts = vec![whole];
        for k in 1..n {
            let s = low + b.long * k as f32 / n as f32;
            parts = parts.into_iter().flat_map(|p| match halve(&p, across, s) { Some([x, y]) => vec![x, y], None => vec![p] }).collect();
        }
        let out = if parts.len() < 2 { vec![id] } else { self.divide_down_to(0., id, parts, 0, None) };
        for &i in &out { let m = self.mark(i); self.limbs.insert(m); }
        out
    }

    /// These are joined by springs from now on, the first of them stands, and what sits on them goes along.
    fn take_apart(&mut self, nodes: Vec<ThingId>, support: Option<ThingId>) {
        let mut of: BTreeMap<ThingId, usize> = nodes.iter().enumerate().map(|(i, &n)| (n, i)).collect();
        let mut next: VecDeque<ThingId> = nodes.iter().copied().collect();
        while let Some(i) = next.pop_front() {
            let c = of[&i];
            for o in self.holds.joined(i).collect::<Vec<_>>() {
                if Some(o) == support || of.contains_key(&o) { continue; }
                of.insert(o, c);
                next.push_back(o);
            }
        }
        let still: Vec<ThingId> = of.keys().copied().filter(|&i| self.rooted(i)).collect();
        for i in still { of.insert(i, 0); }
        let mut cut = Vec::new();
        for (&id, &c) in &of {
            for &k in self.holds.of(id) {
                let h = &self.holds.list[k];
                if !h.broken && h.a == id && h.b.and_then(|b| of.get(&b)).is_some_and(|&d| d != c) { cut.push(k); }
            }
        }
        let holds: Vec<Hold> = cut.iter().map(|&k| self.holds.list[k]).collect();
        for k in cut { self.holds.sever(k, 1.); }
        let spots: Vec<V> = nodes.windows(2).map(|p| {
            let one = |h: &&Hold| h.a == p[0] && h.b == Some(p[1]) || h.a == p[1] && h.b == Some(p[0]);
            holds.iter().find(one).map_or_else(|| (V::from(self.thing(p[0]).unwrap().pos) + V::from(self.thing(p[1]).unwrap().pos)) * 0.5, |h| h.at.into())
        }).collect();
        let seats: Vec<Seat> = of.iter().filter(|s| *s.1 > 0).map(|(&id, &node)| {
            let th = self.thing(id).unwrap();
            Seat { id, generation: self.things.generation(id), pos: th.pos, rot: th.rot, node }
        }).collect();
        for s in &seats {
            let Some(th) = self.things.track_motion(s.id) else { continue };
            // It is not falling: nothing is to tip it over.
            (th.free, th.vel) = (true, [0., -1e-5, 0.]);
        }
        let ids: Vec<ThingId> = seats.iter().map(|s| s.id).collect();
        self.regroup(&ids);
        for &id in ids.iter().chain(&nodes[..1]) { self.holds.notify(id, Change::Connection); }
        // How heavy all is that a join carries, and how high over it that lies.
        let n = nodes.len() - 1;
        let mut stiff = vec![0f32; n];
        let mut far = vec![0f32; n];
        let mut arm = vec![0f32; n];
        let tip = V::from(self.thing(nodes[n]).unwrap().pos);
        for i in 0..n {
            let (a, b) = (self.thing(nodes[i]).unwrap(), self.thing(nodes[i + 1]).unwrap());
            let (one, two) = (bar(a), bar(b));
            let thin = if one.thick < two.thick { (a, &one) } else { (b, &two) };
            let s = self.table.get(thin.0.place.stuff);
            // Round or not, by how much of its box it fills.
            let full = (thin.0.shape.volume() / (thin.1.long * thin.1.wide * thin.1.thick)).min(1.);
            let across = thin.1.wide * crate::math::square(thin.1.thick) * thin.1.thick / 12. * full * full;
            let apart = if i + 1 < n { spots[i].distance(spots[i + 1]) } else { spots[i].distance(tip) * 1.5 }.max(0.1);
            let bends = 1000. * s.bend * thin.0.sound() / STRETCH * across / apart;
            let (kg, high) = seats.iter().filter(|s| s.node > i).filter_map(|s| self.thing(s.id)).fold((0., 0.), |(m, h), th| (m + th.mass(), h + th.mass() * (th.pos[1] - spots[i].y)));
            let load = 9.81 * high.max(0.);
            stiff[i] = bends.max(CARRIES * n as f32 * load);
            far[i] = 2. * PARTS_AT * apart / thin.1.thick;
            arm[i] = (tip - spots[i]).length().max(0.2);
            if crate::trace::debug(crate::trace::Breaking) { crate::trace::said!(Breaking, "stem: join {i} of {n}: {bends:.0} Nm per radian, load {load:.0}, {kg:.0} kg above, breaks at {:.2}", far[i]); }
        }
        // As quick as it swings all together.
        let gives: f32 = (0..n).map(|i| arm[i] * arm[i] / stiff[i]).sum();
        let kg: f32 = seats.iter().filter_map(|s| self.thing(s.id)).map(|th| th.mass() * crate::math::square(((V::from(th.pos) - spots[0]).length() / arm[0]).min(1.5))).sum();
        let quick = (1. / (gives * kg.max(1.))).sqrt();
        let ties = (0..n).map(|i| self.tie_flex([nodes[i], nodes[i + 1]], spots[i], stiff[i], 2. * DIES * stiff[i] / quick, far[i])).collect();
        let number = (1..32).find(|k| self.stems.iter().all(|s| s.number != *k)).unwrap_or(31);
        let nodes = nodes.into_iter().map(|id| self.mark(id)).collect();
        self.stems.push(Stem { number, nodes, ties, seats, cut: holds, calm: 0 });
        self.shaded = false;
    }

    /// All that bends, after a step of motion: whether it holds, and whether it stands again.
    pub(crate) fn run_stems(&mut self) {
        self.slip_loops();
        for (id, at, force) in std::mem::take(&mut self.tugs) { self.tugged(id, at, force); }
        let mut k = 0;
        while k < self.stems.len() {
            let mut s = self.stems.remove(k);
            if self.flexes(&mut s) {
                self.stems.insert(k, s);
                k += 1;
            }
        }
    }

    /// Something pulls at what stands: a rope with a weight on it.
    fn tugged(&mut self, id: ThingId, at: V, force: V) {
        if force.length() < TUG || self.stems.len() >= STEMS || self.thing(id).is_none_or(|th| th.free) { return; }
        let m = self.mark(id);
        if self.tried.get(&m).is_some_and(|&step| self.steps < step + AGAIN) { return; }
        let Some(b) = self.thing(id).filter(|_| self.limber(id)).map(bar) else { return };
        let s = self.table.get(self.thing(id).unwrap().place.stuff);
        let stands = 1000. * s.bend * b.wide * b.thick * b.thick / 6.;
        let high = self.ground.at(at.x, at.z).map_or(1., |_| at.y - self.ground.height_at(at.x, at.z)).max(0.3);
        if force.length() * high < WORTH * stands { return; }
        if self.tried.len() > 500 { self.tried.clear(); }
        self.tried.insert(m, self.steps);
        self.take_hold(id, at.into());
    }

    /// False if nothing of it is bent any more.
    fn flexes(&mut self, s: &mut Stem) -> bool {
        // What burnt through, was cut or came off takes all above it along.
        for i in 1..s.nodes.len() {
            let there = self.same(s.nodes[i]).is_some_and(|th| th.free) && self.flex(s.ties[i - 1]).is_some();
            if !there || i == 1 && self.same(s.nodes[0]).is_none_or(|th| th.free) {
                self.comes_off(s, i, false);
                break;
            }
        }
        let mut off = 0.;
        let mut worst = (1., 0);
        for i in 1..s.nodes.len() {
            let Some(f) = self.flex(s.ties[i - 1]) else { continue };
            let [a, b] = [s.nodes[i - 1].0, s.nodes[i].0].map(|id| Rotation::from_array(self.thing(id).unwrap().rot));
            let bent = f.bent(a, b);
            off += bent;
            if bent / f.far > worst.0 { worst = (bent / f.far, i); }
        }
        if worst.1 > 0 {
            self.comes_off(s, worst.1, true);
            off = OFF + 1.;
        }
        if s.nodes.len() < 2 { self.stands_again(s); return false; }
        let mine = |id: ThingId| s.seats.iter().any(|t| t.id == id);
        let pulled = self.pulled.is_some_and(|p| mine(p.0));
        let fast = s.nodes[1..].iter().filter_map(|n| self.thing(n.0)).map(|th| V::from(th.vel).length()).fold(0., f32::max);
        s.calm = if pulled || off > OFF || fast > SLOW { 0 } else { s.calm + 1 };
        if s.calm > CALM {
            if !self.tugs_at(TUG, mine) { self.stands_again(s); return false; }
            s.calm = 0;
        }
        for t in &s.seats { if self.same((t.id, t.generation)).is_some_and(|th| th.free) { self.parted(t.id, s.number); } }
        true
    }

    /// All from this node on is off: it goes on as one, bent as it is. `torn`: its fibres parted, and some still hold it.
    fn comes_off(&mut self, s: &mut Stem, i: usize, torn: bool) {
        for tie in s.ties.drain(i - 1..) { self.unhook(tie); }
        if crate::trace::debug(crate::trace::Breaking) { crate::trace::said!(Breaking, "stem: off from {i} of {}, torn {torn}", s.nodes.len()); }
        let (up, down): (Vec<Seat>, Vec<Seat>) = s.seats.iter().copied().partition(|t| t.node >= i);
        s.seats = down;
        let up: Vec<ThingId> = up.into_iter().filter(|t| self.same((t.id, t.generation)).is_some_and(|th| th.free)).map(|t| t.id).collect();
        let (mut last, mut keep) = (None, Vec::new());
        for h in s.cut.drain(..) {
            let ends = [Some(h.a), h.b].map(|e| e.is_some_and(|e| up.contains(&e)));
            match ends {
                [true, true] => self.holds.link(h),
                [false, false] => keep.push(h),
                _ => if h.b.is_some_and(|b| [h.a, b].iter().all(|&e| s.nodes.get(i - 1).is_some_and(|n| n.0 == e) || s.nodes.get(i).is_some_and(|n| n.0 == e))) { last = Some(h); },
            }
        }
        s.cut = keep;
        for &id in &up { self.parted(id, 0); }
        self.regroup(&up);
        let two = [s.nodes[i - 1], s.nodes[i]];
        s.nodes.truncate(i);
        if !torn { return; }
        let (Some(h), true) = (last, two.iter().all(|&m| self.same(m).is_some())) else { return };
        let at = V::from(self.thing(h.a).unwrap().to_world(h.on_a));
        let stuff = self.thing(two[1].0).unwrap().place.stuff;
        self.events.push(Event { what: What::Snap, at: at.into(), size: (1000. * h.area * self.table.get(stuff).strong / crate::breaks::SNAP).clamp(1., 40.), stuff });
        self.hang_by(h);
        for m in two { self.frays(m.0, at); }
    }

    /// Its fibres part there: that end of it is ragged from now on.
    fn frays(&mut self, id: ThingId, at: V) {
        let Some(th) = self.thing(id).filter(|th| !th.spent) else { return };
        let (thick, l) = (bar(th).wide, V::from(th.to_local(at.into())));
        let grid = self.lattice(id);
        let all: Vec<usize> = (0..grid.cells.len()).filter(|&i| grid.cells[i].left > 0).collect();
        let gone: Vec<usize> = all.iter().copied().filter(|&i| (grid.centre(i) - l).length() < 1.3 * thick * grid.own(i, 5)).collect();
        if gone.is_empty() || 2 * gone.len() > all.len() { return; }
        self.break_off(id, grid, &gone, 0.4 * thick);
    }

    /// It is as good as still: it stands as it stood.
    fn stands_again(&mut self, s: &mut Stem) {
        for tie in s.ties.drain(..) { self.unhook(tie); }
        let body = |w: &World, id: ThingId| w.thing(id).filter(|th| th.free).and_then(|th| th.body);
        let nodes: Vec<_> = s.nodes.iter().map(|&n| self.same(n).and_then(|_| body(self, n.0))).collect();
        let back: Vec<Seat> = s.seats.drain(..).filter(|t| {
            let own = self.same((t.id, t.generation)).and_then(|_| body(self, t.id));
            own.is_some_and(|b| nodes.get(t.node).copied().flatten().is_some_and(|n| n.with(&b)))
        }).collect();
        for t in &back {
            let th = self.things.get_mut(t.id).unwrap();
            if let Some(b) = th.body.take() { self.bodies.remove(b); }
            (th.free, th.pos, th.rot, th.vel, th.was, th.moved) = (false, t.pos, t.rot, [0.; 3], [0.; 3], true);
            self.things.motion.remove(t.id);
            self.embody(t.id);
            if self.soft(t.id) { self.parted(t.id, 0); }
            self.bearing.forget(t.id);
        }
        for h in s.cut.drain(..) {
            let there = |id: ThingId| self.thing(id).is_some_and(|th| !th.free && !th.spent);
            if there(h.a) && h.b.is_none_or(there) { self.holds.link(h); }
        }
        for t in &back {
            self.holds.notify(t.id, Change::Connection);
            self.nearby.moved(t.id);
        }
        self.shaded = false;
    }

    // ── in the wind ──

    /// What stands thin and tall leans with the wind, and swings as it comes and goes.
    pub(crate) fn lean(&mut self) {
        let (x, z) = self.air.breeze(0);
        let wind = (x * x + z * z).sqrt();
        if wind > BLOWS && self.steps % LOOKED == 1 || self.masts.is_empty() && wind > BLOWS && self.steps % 20 == 1 { self.look_for_masts(); }
        if self.masts.is_empty() { return; }
        let t = self.steps as f32 * crate::bodies::STEP;
        let mut masts = std::mem::take(&mut self.masts);
        for (k, m) in masts.iter_mut().enumerate() {
            let gust = if wind > BLOWS { 1. + 0.3 * (0.55 * m.quick * t + 2.1 * k as f32).sin() } else { 0. };
            for a in 0..2 {
                m.going[a] += ((m.due[a] * gust - m.lean[a]) * m.quick * m.quick - 2. * 0.12 * m.quick * m.going[a]) * crate::bodies::STEP;
                m.lean[a] += m.going[a] * crate::bodies::STEP;
            }
        }
        masts.retain(|m| wind > BLOWS || m.lean.iter().chain(&m.going).any(|v| v.abs() > 0.002));
        self.masts = masts;
    }

    fn look_for_masts(&mut self) {
        let old = std::mem::take(&mut self.masts);
        let (mut masts, mut seen) = (Vec::new(), HashSet::<ThingId>::new());
        let bases: Vec<ThingId> = self.things.iter().filter(|th| !th.free && th.shape.sides()[1] > 0.4).map(|th| th.id).collect();
        for id in bases {
            if seen.contains(&id) || !self.limber(id) || !self.rooted(id) { continue; }
            let base = self.thing(id).unwrap();
            let b = bar(base);
            if way_of(base, b.axis).y.abs() < 0.8 { continue; }
            let (mut all, mut k) = (vec![id], 0);
            let mut own = HashSet::from([id]);
            while k < all.len() && all.len() <= 60 {
                for o in self.holds.joined(all[k]).collect::<Vec<_>>() { if own.insert(o) { all.push(o); } }
                k += 1;
            }
            seen.extend(&all);
            if all.len() > 60 { continue; }
            // By one foot only: the lengths of it that are in the ground lie over each other.
            let foot = V::from(base.pos);
            if all.iter().any(|&i| self.rooted(i) && { let p = V::from(self.thing(i).unwrap().pos) - foot; p.x.hypot(p.z) > b.wide }) { continue; }
            let ground = self.ground.height_at(foot.x, foot.z);
            let parts: Vec<_> = all.iter().map(|&i| (i, self.things.generation(i), (self.thing(i).unwrap().pos[1] - ground).max(0.))).collect();
            let tall = parts.iter().map(|p| p.2).fold(0., f32::max);
            if tall < REACHES * b.thick { continue; }
            let Some(i) = self.ground.at(foot.x, foot.z) else { continue };
            let (x, z) = self.air.breeze(i);
            let wind = V::new(x, 0., z);
            let (mut turn, mut kg) = (V::ZERO, 0.);
            for &(i, _, high) in &parts {
                let th = self.thing(i).unwrap();
                turn += th.air_load(wind, 1., 0.) * high;
                kg += th.mass() * crate::math::square(high / tall);
            }
            let s = self.table.get(base.place.stuff);
            let full = (base.shape.volume() / (b.long * b.wide * b.thick)).min(1.);
            let across = b.wide * crate::math::square(b.thick) * b.thick / 12. * full * full * 0.6;
            let stiff = 1000. * s.bend * base.sound() / STRETCH * across;
            let load: f32 = parts.iter().map(|p| self.thing(p.0).unwrap().mass() * 9.81 * p.2).sum();
            let quick = ((3. * stiff / (tall * tall * tall)).max(CARRIES * load / (tall * tall)) / kg.max(1.)).sqrt().clamp(0.8, 9.);
            let lean = turn * (tall / stiff);
            let lean = lean.clamp_length_max(LEANS);
            let was = old.iter().find(|m| m.foot == id);
            masts.push(Mast { foot: id, parts, tall, due: [lean.x, lean.z], lean: was.map_or([0.; 2], |m| m.lean), going: was.map_or([0.; 2], |m| m.going), quick });
        }
        self.masts = masts;
    }

    /// How far each part of what leans is off its place, and how it is turned.
    pub(crate) fn leaning(&self) -> impl Iterator<Item = (ThingId, V, V)> + '_ {
        self.masts.iter().filter(|m| m.lean[0].hypot(m.lean[1]) > 0.003).flat_map(|m| {
            let lean = V::new(m.lean[0], 0., m.lean[1]).clamp_length_max(1.4 * LEANS);
            m.parts.iter().filter(|p| self.same((p.0, p.1)).is_some_and(|th| !th.free)).map(move |&(id, _, high)| {
                let u = high / m.tall;
                (id, lean * (m.tall * u * u * (3. - u) / 3.), V::Y.cross(lean) * (u * (2. - u)))
            })
        })
    }
}

// ── put away and back ──

impl World {
    /// What is bent and stands on one of these, and which of these are lengths of something.
    pub(crate) fn stems_among(&self, has: &dyn Fn(ThingId) -> bool) -> (Vec<Stem>, Vec<ThingId>) {
        (self.stems.iter().filter(|s| has(s.nodes[0].0)).cloned().collect(), self.limbs.iter().filter(|m| has(m.0) && self.same(**m).is_some()).map(|m| m.0).collect())
    }

    pub(crate) fn stems_lifted(&mut self, has: &dyn Fn(ThingId) -> bool) {
        self.stems.retain(|s| !has(s.nodes[0].0));
    }

    /// They are back, under the numbers that `to` and `tie` know.
    pub(crate) fn stems_back(&mut self, (stems, limbs): (Vec<Stem>, Vec<ThingId>), to: &dyn Fn(ThingId) -> Option<ThingId>, tie: &dyn Fn(u32) -> Option<u32>) {
        for id in limbs.into_iter().filter_map(to) { let m = self.mark(id); self.limbs.insert(m); }
        for mut s in stems {
            for n in &mut s.nodes { *n = to(n.0).map_or((ThingId::MAX, 0), |id| self.mark(id)); }
            for t in &mut s.ties { *t = tie(*t).unwrap_or(0); }
            s.seats.retain_mut(|t| { let id = to(t.id); if let Some(id) = id { (t.id, t.generation) = self.mark(id); } id.is_some() });
            s.cut.retain_mut(|h| {
                let (Some(a), b) = (to(h.a), h.b.and_then(to)) else { return false };
                let there = h.b.is_none() || b.is_some();
                (h.a, h.b) = (a, b);
                there
            });
            s.number = (1..32).find(|k| self.stems.iter().all(|o| o.number != *k)).unwrap_or(31);
            self.stems.push(s);
        }
    }
}
