//! A blow on what stands runs through all of it. The part that was struck hands it on to what holds it, and the whole
//! frame gives way a little: how hard that tries each hold follows from how heavy the frame is where it gives and how stiff
//! (Rayleigh). So a hammer against a tower is felt nowhere else, and a boulder against the upper floor breaks the posts
//! under it. The weakest ring lets go first and takes its price; what comes loose goes along with what is left, and that
//! runs on through what still stands: a ring in a step.
//!
//! What still stands swings with what the blow has left, about where it is, and comes to rest: that is for whoever looks at
//! it (`World::swaying`); nothing in the world rests on it.
//!
//! And what gives is not off at once. Two ends of tough stuff hang on by what holds them, bend there, and part when they
//! are bent too far or too much hangs on them. What is brittle leans a few degrees about where it broke before it falls.

use std::collections::HashSet;

use rapier3d::math::{Rotation, Vector as V};

use crate::bends::Pull;
use crate::bodies::{Body, STEP};
use crate::breaks::KNOCK;
use crate::holds::{other_end, Holds};
use crate::statics::{cross, dot, V6};
use crate::stuff::StuffId;
use crate::sums::wide;
use crate::things::{rotate, ThingId};
use crate::weigh::{Gave, Scene};
use crate::World;

/// How far a hold gives before it lets go, as a share of a metre: that is what the ties of a frame are reckoned in.
const GIVES: f64 = 0.005;
/// What sits on something is rubbed to a stop there with such a share of its weight.
const RUBS: f64 = 0.5;
/// Tough stuff is drawn out before it parts, and takes so many times as much for it.
const DRAWN: f64 = 3.;
/// So far, metres, a hold goes on pulling at what is torn off it.
pub(crate) const DRAWS: f32 = (GIVES * DRAWN) as f32;
/// Newton-seconds. A lighter blow is not followed any farther than what it hit.
const LEAST: f32 = 200.;
/// So much may be worked out for blows in one step (`Sum::cost`), one block at the least; the rest waits its turn, but no
/// longer than so many steps.
const EFFORT: i64 = 60_000;
const WAITS: u64 = 20;
/// Joins that hang on, in the whole world and of one lot, and how far apart those of one lot are, metres.
const THREADS: usize = 160;
const KNOTS: usize = 4;
const APART: f32 = 0.4;
/// What bears less than this share of what would hang on it is off at once.
const SPARE: f32 = 0.3;
/// Hit with no more than so many times what it stands, a thing hangs on by the last of its holds.
const RIPS: f32 = 2.;

/// How much of its swing a frame loses, as a share of what would stop it at once. No more than so far, metres, it is seen to
/// swing; and what swings less than so far, or so many metres a second, is at rest.
const LOSES: f32 = 0.12;
pub(crate) const SWINGS: f32 = 0.5;
/// What droops does so as slowly as this, and by less than so many metres it is not seen.
const GIVING: f32 = 5.;
const SEEN: f32 = 0.006;
const STILL: f32 = 0.001;

/// How a thing that stands swings about its place: how far it is off it, shifted and turned, how fast that goes, and how
/// quickly its frame swings, per second. `rest`: how far off it comes to rest, since it lost what held it up there.
#[derive(Clone, Copy)]
pub(crate) struct Sway {
    id: ThingId,
    generation: u32,
    off: [V; 2],
    going: [V; 2],
    rest: [V; 2],
    quick: f32,
}

/// Newton-seconds that something which stands took, and where; and what it was joined to then, with the share each takes.
#[derive(Clone)]
pub(crate) struct Jolt {
    id: ThingId,
    generation: u32,
    at: V,
    push: V,
    near: Vec<(ThingId, u32, V, f32)>,
    since: u64,
}

/// What a blow did to a block.
pub(crate) struct Shaken {
    gave: Gave,
    /// The share of it that is left for what still stands.
    left: f32,
    /// How fast it sets each part going, and turning; and how quickly the whole swings.
    going: Vec<(ThingId, V, V)>,
    quick: f32,
    cost: i64,
}

/// A join that gave and hangs on: two ends, where, how much of what stuff, how it lies, and the kilonewtons it bears.
#[derive(Clone, Copy)]
pub(crate) struct Thread {
    pub ends: [ThingId; 2],
    pub at: V,
    pub axis: Option<V>,
    /// The way the first end presses on the second. Pressed together they bear far more.
    pub face: V,
    pub stuff: StuffId,
    pub area: f32,
    pub stands: f32,
    /// Newton metres it goes on resisting with when it is bent, and how far that goes.
    pub moment: f32,
    pub far: f32,
}

impl World {
    /// What stands took so many newton-seconds there, and hands them on to all it stands with.
    pub(crate) fn passes(&mut self, id: ThingId, at: V, push: V) {
        if self.ticks <= crate::breaks::SETTLED || push.length_squared() < LEAST * LEAST || !push.is_finite() {
            return;
        }
        let generation = self.things.generation(id);
        if let Some(j) = self.jolts.iter_mut().find(|j| (j.id, j.generation) == (id, generation)) {
            let (a, b) = (j.push.length(), push.length());
            j.at = (j.at * a + at * b) / (a + b);
            j.push += push;
            return;
        }
        let holds = self.holds.of(id).iter().filter(|&&k| !self.holds.list[k].broken);
        let mut near: Vec<_> = holds.map(|&k| (k, self.holds.strength(k, &self.things, &self.ground, &self.table).max(1e-6))).collect();
        let all: f32 = near.iter().map(|n| n.1).sum();
        let near = near.drain(..).filter_map(|(k, stands)| {
            let h = &self.holds.list[k];
            other_end(h, id).map(|o| (o, self.things.generation(o), V::from(h.at), stands / all))
        });
        self.jolts.push(Jolt { id, generation, at, push, near: near.collect(), since: self.steps });
    }

    /// Every blow of this step, block by block.
    pub(crate) fn run_jolts(&mut self) {
        self.swing_on();
        self.ride_on();
        if self.jolts.is_empty() {
            return;
        }
        let began = std::time::Instant::now();
        // What broke since is seen to first: the rest takes the blow without it.
        if self.holds.pending() { self.settle(); }
        let mut jolts = std::mem::take(&mut self.jolts);
        // Whom each still reaches: the part itself while it stands, else what it was joined to.
        let stands = |id: ThingId, generation: u32| self.things.generation(id) == generation && self.thing(id).is_some_and(|th| !th.free);
        let mut lots: Vec<(usize, Vec<(ThingId, V, V)>, Vec<usize>)> = Vec::new();
        for (i, j) in jolts.iter().enumerate().filter(|(_, j)| self.steps - j.since <= WAITS) {
            let on: Vec<(ThingId, V, V)> = if stands(j.id, j.generation) {
                vec![(j.id, j.at, j.push)]
            } else {
                j.near.iter().filter(|n| stands(n.0, n.1)).map(|&(id, _, at, share)| (id, at, j.push * share)).collect()
            };
            for one in on {
                let Some(home) = self.holds.home(one.0) else { continue };
                match lots.iter_mut().find(|l| l.0 == home) {
                    Some(l) => { l.1.push(one); l.2.push(i); }
                    None => lots.push((home, vec![one], vec![i])),
                }
            }
        }
        // The hardest first.
        let hard = |l: &(usize, Vec<(ThingId, V, V)>, Vec<usize>)| l.1.iter().map(|b| b.2.length()).sum::<f32>();
        lots.sort_by(|a, b| hard(b).total_cmp(&hard(a)).then(a.0.cmp(&b.0)));
        let mut left = vec![0f32; jolts.len()];
        let mut effort = EFFORT;
        let mut done = Vec::new();
        for (home, blow, from) in lots {
            let scene = Scene { things: &self.things, ground: &self.ground, table: &self.table, pressed: &self.pressed, fields: &self.fields, fresh: false, beat: self.beat };
            let got = if effort > 0 { self.holds.shake(home, &blow, scene) } else { None };
            match got {
                // It is being worked out for something else, or there was no time for it.
                None => from.iter().for_each(|&i| left[i] = 1.),
                Some(s) => {
                    effort -= s.cost;
                    from.iter().for_each(|&i| left[i] = left[i].max(s.left));
                    done.push(s);
                }
            }
        }
        for s in done {
            let loose: HashSet<ThingId> = s.gave.loose.iter().copied().collect();
            for &(id, v, _) in s.going.iter().filter(|g| loose.contains(&g.0)) {
                if let Some(th) = self.things.get_mut(id).filter(|th| !th.free) { th.vel = v.into(); }
            }
            self.swings(s.going.iter().filter(|g| !loose.contains(&g.0)), s.quick);
            self.gave_way(s.gave);
        }
        let mut share = left.into_iter();
        jolts.retain_mut(|j| {
            let left = share.next().unwrap();
            j.push *= left;
            j.push.length_squared() >= LEAST * LEAST
        });
        jolts.append(&mut self.jolts);
        self.jolts = jolts;
        self.spent.breaking += began.elapsed().as_secs_f64();
    }

    /// These are set swinging so fast, on top of how they swing already. All of a frame swings as one.
    fn swings<'a>(&mut self, going: impl Iterator<Item = &'a (ThingId, V, V)>, quick: f32) {
        let mut new: Vec<Sway> = going.map(|&(id, v, w)| Sway { id, generation: self.things.generation(id), off: [V::ZERO; 2], going: [v, w], rest: [V::ZERO; 2], quick }).collect();
        new.sort_unstable_by_key(|s| s.id);
        let old = std::mem::take(&mut self.sways);
        let hard = |s: &Sway| s.going[0].length_squared() + (s.quick * s.off[0]).length_squared();
        let mine = |s: &Sway| new.binary_search_by_key(&s.id, |n| n.id).ok();
        let (was, now): (f32, f32) = (old.iter().filter(|s| mine(s).is_some()).map(hard).sum(), new.iter().map(hard).sum());
        let mean = old.iter().find(|s| mine(s).is_some()).map_or(quick, |s| (s.quick * was + quick * now) / (was + now).max(1e-9));
        for s in &mut new { s.quick = mean; }
        for s in old {
            match new.binary_search_by_key(&s.id, |n| n.id) {
                Ok(i) => {
                    (new[i].off, new[i].rest) = (s.off, s.rest);
                    for k in 0..2 { new[i].going[k] += s.going[k]; }
                }
                Err(_) => self.sways.push(s),
            }
        }
        self.sways.append(&mut new);
        self.sways.sort_unstable_by_key(|s| s.id);
    }

    /// What swings goes on doing so for one step, until it is as good as still.
    fn swing_on(&mut self) {
        if self.sways.is_empty() { return; }
        let mut sways = std::mem::take(&mut self.sways);
        sways.retain_mut(|s| {
            for k in 0..2 {
                s.going[k] -= ((s.off[k] - s.rest[k]) * s.quick + s.going[k] * (2. * LOSES)) * (s.quick * STEP);
                s.off[k] += s.going[k] * STEP;
            }
            let far = (s.off[0] - s.rest[0]).length().max(s.going[0].length() / s.quick);
            if far <= STILL { (s.off, s.going) = (s.rest, [V::ZERO; 2]); }
            (far > STILL || s.rest != [V::ZERO; 2]) && self.things.generation(s.id) == s.generation && self.thing(s.id).is_some_and(|th| !th.free)
        });
        self.sways = sways;
    }

    /// What is loose and lies on something that is seen off its place is seen to go with that, and what lies on it in turn.
    fn ride_on(&mut self) {
        /// The share of what it is behind by that it makes up for in a step, and how much is not seen.
        const CATCHES: f32 = 0.15;
        const CLOSE: f32 = 0.01;
        if self.sways.is_empty() && self.rides.is_empty() { return; }
        let seen = |id: ThingId| match self.sways.binary_search_by_key(&id, |s| s.id) {
            Ok(i) => Some(self.sways[i].off.map(|v| v * (SWINGS / self.sways[i].off[0].length().max(1e-6)).min(1.))),
            Err(_) => self.rides.get(&id).copied(),
        };
        let mut now: std::collections::BTreeMap<ThingId, [V; 2]> = self.rides.keys().map(|&id| (id, [V::ZERO; 2])).collect();
        for (id, on, share) in self.bodies.borne_by() {
            let (Some([off, turn]), Some(a), Some(b)) = (seen(on), self.thing(id), self.thing(on)) else { continue };
            let goal = now.entry(id).or_default();
            goal[0] += (off + turn.cross(V::from(a.pos) - V::from(b.pos))) * share;
            goal[1] += turn * share;
        }
        now.retain(|id, goal| {
            let was = self.rides.get(id).copied().unwrap_or_default();
            if was[0].distance(goal[0]) > CLOSE { for k in 0..2 { goal[k] = was[k] + (goal[k] - was[k]) * CATCHES; } }
            goal[0].length() > STILL && self.thing(*id).is_some_and(|th| th.free)
        });
        self.rides = now;
    }

    /// What was weighed again gives where it lost something that held it, and no longer where it has it back.
    pub(crate) fn droop_on(&mut self) {
        if self.holds.droop.is_empty() { return; }
        let mut droop = std::mem::take(&mut self.holds.droop);
        // The last word on each counts.
        droop.reverse();
        droop.sort_by_key(|d| d.0);
        droop.dedup_by_key(|d| d.0);
        let mut new = Vec::new();
        for (id, off, turn) in droop {
            let seen = off.length() > SEEN;
            let rest = if seen { [off, turn] } else { [V::ZERO; 2] };
            match self.sways.binary_search_by_key(&id, |s| s.id) {
                Ok(i) => self.sways[i].rest = rest,
                Err(_) if seen => new.push(Sway { id, generation: self.things.generation(id), off: [V::ZERO; 2], going: [V::ZERO; 2], rest, quick: GIVING }),
                Err(_) => {}
            }
        }
        if new.is_empty() { return; }
        self.sways.append(&mut new);
        self.sways.sort_unstable_by_key(|s| s.id);
    }

    /// What comes loose goes on from where it was seen to be, as fast as it went there.
    pub(crate) fn from_droop(&mut self, id: ThingId) {
        let Ok(i) = self.sways.binary_search_by_key(&id, |s| s.id) else { return };
        let s = self.sways.remove(i);
        if self.things.generation(id) != s.generation { return; }
        let Some(th) = self.things.track_motion(id).filter(|th| !th.free) else { return };
        let less = (SWINGS / s.off[0].length().max(1e-6)).min(1.);
        th.pos = (V::from(th.pos) + s.off[0] * less).into();
        th.rot = (Rotation::from_scaled_axis(s.off[1] * less) * Rotation::from_array(th.rot)).normalize().to_array();
        th.moved = true;
    }

    /// What stands and swings now with a blow it took, or leans in the wind: how far it is seen to be off its place, and
    /// turned. By their numbers.
    pub fn swaying(&self) -> impl Iterator<Item = (ThingId, [f32; 3], [f32; 3])> + '_ {
        let mut all: std::collections::BTreeMap<ThingId, (V, V)> = self.sways.iter().map(|s| {
            let less = (SWINGS / s.off[0].length().max(1e-6)).min(1.);
            (s.id, (s.off[0] * less, s.off[1] * less))
        }).collect();
        for (id, off, turn) in self.leaning() {
            let one = all.entry(id).or_insert((V::ZERO, V::ZERO));
            *one = (one.0 + off, one.1 + turn);
        }
        all.extend(self.rides.iter().map(|(&id, r)| (id, (r[0], r[1]))));
        all.into_iter().map(|(id, (off, turn))| (id, off.into(), turn.into()))
    }

    /// The tough ones of these joins that gave: what each goes on hanging by.
    fn thread(&self, k: usize) -> Option<Thread> {
        let h = &self.holds.list[k];
        let ends = [h.a, h.b?];
        let [a, b] = ends.map(|id| self.thing(id).filter(|th| !th.spent));
        let (a, b) = (a?, b?);
        let [one, two] = [a, b].map(|th| (self.table.get(th.place.stuff), th.sound()));
        let weak = if one.0.strong * one.1 <= two.0.strong * two.1 { one } else { two };
        let far = one.0.hangs.min(two.0.hangs);
        let stands = weak.0.strong * weak.1 * h.area;
        // What is brittle leans about the crack, and next to nothing keeps it from that.
        let ties = crate::math::square(far.min(1.));
        if far <= 0. || stands <= 0. {
            return None;
        }
        // Where it is long and narrow it turns about its length, else any way. Its surface pushes back as far out as it goes.
        let wide = [0, 1, 2].map(|i| h.spread[i][i].max(0.));
        let long = (1..3).fold(0, |m, i| if wide[i] > wide[m] { i } else { m });
        let rest = wide.iter().sum::<f32>() - wide[long];
        let mut axis = V::ZERO;
        axis[long] = 1.;
        let axis = (wide[long] > 4. * rest).then(|| V::from(rotate(a.rot, axis.into())));
        let reach = if axis.is_some() { 3. * rest } else { 1.5 * (rest + wide[long]) }.sqrt();
        let at = V::from(if a.free { a.to_world(h.on_a) } else { h.at });
        let face = V::from(rotate(a.rot, h.face)).normalize_or_zero();
        Some(Thread { ends, at, axis, face, stuff: weak.0.id, area: h.area, stands, moment: 1000. * stands * reach * ties, far })
    }

    /// What these still hang by if they come loose now: the joins that gave under a load, to what goes on standing and to
    /// each other.
    pub(crate) fn threads(&self, loose: &[ThingId]) -> Vec<Thread> {
        let _work = crate::trace::work(crate::trace::Breaking, "threads", loose.len());
        let going: HashSet<ThingId> = loose.iter().copied().collect();
        let mut out = Vec::new();
        for &id in loose {
            for &k in self.holds.of(id) {
                let h = &self.holds.list[k];
                let stays = other_end(h, id).is_some_and(|o| if going.contains(&o) { h.a == id } else { self.thing(o).is_some_and(|o| !o.free) });
                if h.broken && h.gave && stays { out.extend(self.thread(k)); }
            }
        }
        out
    }

    /// The last hold of a thing that is about to be knocked off, if it was not hit so hard that this tears too.
    pub(crate) fn last_thread(&self, id: ThingId, hard: f32) -> Option<Thread> {
        if hard > RIPS { return None; }
        let whole = self.holds.of(id).iter().filter(|&&k| !self.holds.list[k].broken);
        whole.filter_map(|&k| self.thread(k)).max_by(|a, b| a.stands.total_cmp(&b.stands))
    }

    /// Tough stuff that broke across hangs together by its splinters: what is left of either side, where they still touch.
    pub(crate) fn splinters(&mut self, stuff: StuffId, out: &[ThingId]) {
        if self.table.get(stuff).hangs <= 0. { return; }
        let mut threads = Vec::new();
        for (i, &a) in out.iter().enumerate() {
            for &b in &out[..i] {
                let (Some(one), Some(two)) = (self.thing(a), self.thing(b)) else { continue };
                if one.spent || two.spent { continue; }
                let Some(h) = crate::holds::thing_hold(one, two) else { continue };
                let k = self.holds.list.len();
                self.holds.link(crate::holds::Hold { broken: true, gave: true, ..h });
                threads.extend(self.thread(k));
            }
        }
        self.hang(threads);
    }

    /// Two go on hanging together by what is left of this hold.
    pub(crate) fn hang_by(&mut self, h: crate::holds::Hold) {
        let k = self.holds.list.len();
        self.holds.link(crate::holds::Hold { broken: true, gave: true, ..h });
        let thread = self.thread(k);
        self.hang(thread.into_iter().collect());
    }

    /// The joins of a loose lot that a knock broke.
    pub(crate) fn torn_threads(&self, parted: &[crate::holds::Parted]) -> Vec<Thread> {
        parted.iter().filter_map(|p| self.thread(p.hold)).collect()
    }

    /// Have what came loose hang on by these. Of each lot a few stand for all, some way apart, each for the ones about it.
    pub(crate) fn hang(&mut self, mut threads: Vec<Thread>) {
        if threads.is_empty() { return; }
        threads.sort_by(|a, b| b.stands.total_cmp(&a.stands).then(a.ends.cmp(&b.ends)));
        // By who hangs on whom; all that stands is one and the same to what hangs on it.
        let mut lots: Vec<([Option<Body>; 2], Vec<Thread>)> = Vec::new();
        for t in threads {
            let [Some(a), Some(b)] = t.ends.map(|id| self.thing(id)) else { continue };
            let (Some(one), Some(two)) = (a.body, b.body) else { continue };
            if one.with(&two) || !a.free && !b.free { continue; }
            let who = [a.free.then_some(one), b.free.then_some(two)];
            let is = |x: &Option<Body>, y: &Option<Body>| match (x, y) { (Some(x), Some(y)) => x.with(y), (None, None) => true, _ => false };
            let same = |l: &([Option<Body>; 2], Vec<Thread>)| is(&l.0[0], &who[0]) && is(&l.0[1], &who[1]) || is(&l.0[0], &who[1]) && is(&l.0[1], &who[0]);
            match lots.iter_mut().find(|l| same(l)) {
                Some(l) => l.1.push(t),
                None => lots.push((who, vec![t])),
            }
        }
        for (who, all) in lots {
            // Of two that hang on each other the lighter one does.
            let kg = who.iter().flatten().map(|b| self.bodies.heft(*b)).fold(f32::INFINITY, f32::min);
            if all.iter().map(|t| t.stands).sum::<f32>() <= SPARE * kg * 0.00981 { continue; }
            let mut knots: Vec<Thread> = vec![all[0]];
            while knots.len() < KNOTS {
                // The strong ones first, and of those as strong the farthest from the others.
                let off = |t: &Thread| knots.iter().map(|k| k.at.distance(t.at)).fold(f32::INFINITY, f32::min);
                let Some(next) = all.iter().filter(|t| off(t) > APART).max_by(|a, b| (off(a) * a.stands).total_cmp(&(off(b) * b.stands))) else { break };
                knots.push(*next);
            }
            let first: Vec<V> = knots.iter().map(|k| k.at).collect();
            let near = |p: V| (1..first.len()).fold(0, |m, i| if first[i].distance_squared(p) < first[m].distance_squared(p) { i } else { m });
            for t in &all {
                let i = near(t.at);
                let k = &mut knots[i];
                if t.at == first[i] && t.ends == k.ends { continue; }
                // Of another stuff it counts for as much of this one as bears the same.
                k.area *= 1. + t.stands / k.stands;
                k.stands += t.stands;
                k.moment += t.moment;
            }
            for t in knots {
                if self.joints.soft() >= THREADS { return; }
                self.tie_soft(&t);
            }
        }
    }
}

impl Holds {
    /// What these newton-seconds do to a block: where, on whom. None: it cannot be told yet.
    pub(crate) fn shake(&mut self, home: usize, blow: &[(ThingId, V, V)], s: Scene) -> Option<Shaken> {
        let mut all = std::mem::take(&mut self.blocks.all);
        let shaken = all.get_mut(home).and_then(|block| self.shake_block(block, blow, s));
        self.blocks.all = all;
        let mut shaken = shaken?;
        if !shaken.gave.snapped.is_empty() {
            self.sort_out(s, &mut shaken.gave);
            // What is left of it has to carry it all from now on.
            self.weigh_soon();
        }
        Some(shaken)
    }

    fn shake_block(&mut self, block: &mut crate::weigh::Block, blow: &[(ThingId, V, V)], s: Scene) -> Option<Shaken> {
        if !block.ready_now() || block.parts.iter().any(|&id| s.things.get(id).is_none_or(|th| th.free)) { return None; }
        let nothing = Shaken { gave: Gave::default(), left: 0., going: Vec::new(), quick: 1., cost: 1000 };
        // What a clean cut left lying as it was gives way as the cut has it.
        if block.parts.iter().any(|&id| self.seated(id)) { return Some(nothing); }
        self.load_up(block, s);
        let (parts, sum) = (&block.parts, &mut block.sum);
        let mut push: Vec<V6> = vec![[0.; 6]; sum.bodies.len()];
        for &(id, at, j) in blow {
            let i = self.blocks.body_of(id);
            let (f, m) = (wide(j * 0.001), wide((at - sum.bodies[i].mid).cross(j * 0.001)));
            for k in 0..3 {
                push[i][k] += f[k];
                push[i][k + 3] += m[k];
            }
        }
        let mut way = push.clone();
        sum.frame.as_ref()?.settle(&mut way);
        let through: f64 = push.iter().flatten().zip(way.iter().flatten()).map(|(a, b)| a * b).sum();
        let mids: Vec<V> = sum.bodies.iter().map(|b| b.mid).collect();
        let along = |i: usize, p: V| {
            let ([x, y, z, a, b, c], off) = (way[i], wide(p - mids[i]));
            let t = cross([a, b, c], off);
            [x + t[0], y + t[1], z + t[2]]
        };
        let mut heavy = 0.;
        for (i, body) in sum.bodies.iter().enumerate() {
            for th in body.of(parts).iter().filter_map(|&id| s.things.get(id)) {
                let (v, w) = (along(i, th.pos.into()), [way[i][3], way[i][4], way[i][5]]);
                let round = f64::from(V::from(th.shape.half()).length_squared()) * 2. / 9.;
                heavy += f64::from(th.mass()) * 0.001 * (dot(v, v) + round * dot(w, w));
            }
        }
        if !(through > 0. && heavy > 0.) { return Some(nothing); }
        let quick = (through / (GIVES * heavy)).sqrt().min(1. / f64::from(KNOCK));
        let has = 0.5 * through * through / heavy;
        // What sits on something slides on it before it is stopped. It stays on unless that is half as far as the seat is wide.
        let mut firm: Vec<usize> = sum.ties.iter().flat_map(|h| h.holds()).filter(|&k| {
            let h = &self.list[k];
            let Some(upper) = [Some(h.a), h.b].into_iter().flatten().find(|&id| h.sits(id)) else { return false };
            let (i, seat) = (self.blocks.body_of(upper), f64::from(h.a_on_b.max(h.b_on_a)));
            let fast = [V::from(h.at), mids[i]].map(|p| along(i, p)).iter().map(|v| dot(*v, *v)).fold(0., f64::max) * (through / heavy).powi(2);
            fast < RUBS * 9.81 * seat.sqrt()
        }).collect();
        firm.sort_unstable();

        // The frame is tried by that on top of what it carries, for once: what it carried and how near it was to giving stay.
        let was: Vec<_> = parts.iter().map(|&id| id as usize).map(|i| (self.strain[i], self.load[i], self.pressure[i])).collect();
        let crushed = self.compressed.clone();
        for (l, p) in sum.load.iter_mut().zip(&push) { for k in 0..6 { l[k] += p[k] * quick; } }
        for &(id, at, j) in blow {
            let i = self.blocks.body_of(id);
            let Ok(l) = sum.large.binary_search_by_key(&(i as u32), |l| l.body) else { continue };
            let f = wide(j * 0.001 * quick as f32);
            let small = std::array::from_fn(|a| std::array::from_fn(|b| if a == b { 0.03 } else { 0. }));
            sum.large[l].pulls.push(Pull { at: wide(at - sum.bodies[i].mid), push: f, turn: [0.; 3], spread: small, lap: None });
        }
        sum.work_out();
        let mut gave = Gave::default();
        self.firm = firm;
        let calm = self.take_in(parts, sum, 0.5, s, &mut gave);
        self.firm.clear();
        for (l, p) in sum.load.iter_mut().zip(&push) { for k in 0..6 { l[k] -= p[k] * quick; } }
        for (&id, w) in parts.iter().zip(was) {
            (self.strain[id as usize], self.load[id as usize], self.pressure[id as usize]) = w;
        }
        self.compressed = crushed;
        let cost = 2 * sum.cost();
        if crate::trace::debug(crate::trace::Breaking) {
            let all: V = blow.iter().map(|b| b.2).sum();
            crate::trace::said!(Breaking, "jolt: {:.0} N s on {} parts of {}, {has:.1} kJ, {quick:.1} per second, most {:.2} of what stands; {} holds gave, {} broke through",
                all.length(), blow.len(), parts.len(), sum.ratios.iter().flatten().fold(0f32, |m, r| m.max(*r)), gave.snapped.len(), gave.cracked.len());
        }
        let paid: f64 = gave.snapped.iter().map(|&k| {
            let h = &self.list[k];
            let tough = [Some(h.a), h.b].into_iter().flatten().filter_map(|id| s.things.get(id)).map(|th| s.table.get(th.place.stuff).hangs).fold(1., f32::min);
            GIVES * f64::from(self.strength(k, s.things, s.ground, s.table)) * (1. + (DRAWN - 1.) * f64::from(tough))
        }).sum();
        let left = (1. - paid / has).max(0.).sqrt();
        let fast = through / heavy * left;
        let going = sum.bodies.iter().enumerate().flat_map(|(i, body)| body.of(parts).iter().map(move |&id| (i, id))).filter_map(|(i, id)| {
            let v = V::from(along(i, s.things.get(id)?.pos.into()).map(|x| (x * fast) as f32));
            Some((id, v, V::from([way[i][3], way[i][4], way[i][5]].map(|x| (x * fast) as f32))))
        }).collect();
        // What it stands is spent: it swings. What gave hands on the rest.
        Some(Shaken { gave, left: if calm { 0. } else { left as f32 }, going, quick: quick as f32, cost })
    }
}

/// How a join that hangs on is bent: how its second end was turned to the first when it gave, how far from that it may
/// turn, and the newton metres it resists with.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Soft {
    /// The way the first end presses on the second, in its own frame.
    pub face: [f32; 3],
    pub turned: Rotation,
    pub far: f32,
    pub moment: f32,
}

impl Soft {
    /// How much of what it stands being bent it is by now.
    pub fn bent(&self, a: Rotation, b: Rotation) -> f32 {
        (a.inverse() * b).angle_between(self.turned) / self.far.max(1e-3)
    }
}
