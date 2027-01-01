//! What a blow does to what it lands on: how much it breaks out there (`voxels`), and what of it goes on as a push. The
//! rest stands as it stood, with that much less to stand on. One rule for the small and the large.
use crate::breaks::{Back, Knock, KNOCK};
use crate::cells::{path, Channel, PITCH};
use crate::cuts::Part;
use crate::hull::Hull;
use crate::things::{Shape, Thing, ThingId};
use crate::{Event, Impact, What, World};
use rapier3d::math::Vector as V;
use std::f32::consts::PI;

/// Cubic metres. The least that comes out, unless it is so much of the whole: a weaker blow is only heard.
pub(crate) const CHIP: f32 = 0.03;
const MUCH: f32 = 0.3;
/// Cubic metres of what stays that would not be worth a part of its own. It goes with the chunk.
pub(crate) const SLIVER: f32 = 0.04;
/// Something fast goes in until it has pushed aside so many times its own weight, whatever it is into.
pub(crate) const STOPS: f32 = 2.;
/// If it is through before that, the hole is at least so much larger than itself, and at most so many times as wide.
const SNUG: f32 = 1.5;
const WIDE: f32 = 1.6;
/// Hit with less than so many times what it holds together with, what is in the way is only driven out; with more, it
/// tears open what is round it.
const BURSTS: f32 = 100.;
/// The part of a fast one's work that goes into the chunk. What is left is heat and the air it drives off.
const BREAKS: f32 = 0.5;
/// What fills the same place breaks there as well, unless it is so many times as strong.
pub(crate) const STRONGER: f32 = 1.5;
/// Metres in front of a face within which it is still not hidden.
const HIDES: f32 = 0.3;
/// How far a crack is from square, as metres for a metre.
pub(crate) const ASKEW: f32 = 0.2;
/// Past so many cells only the part of it round a hole gets a lattice, so many metres to each side of the hole.
const CELLS: f32 = 4000.;
const ROUND: f32 = 0.5;
/// Cubic metres of a piece at the least, as long as there are no more than `PIECES`.
const LUMP: f32 = 1.5;
const PIECES: usize = 12;
/// So many times as many on their way as there is room for, and what does not break through keeps its corners.
const CROWDED: f32 = 1.3;

/// What something does that runs into another thing: whether it comes out on the far side, the newton-seconds it gives up
/// for that and those of them that push what stays, the kilojoules neither of the two keeps as motion, and the cubic
/// metres it breaks.
pub(crate) struct Blow {
    pub through: bool,
    pub impulse: f32,
    pub shoves: f32,
    pub work: f32,
    pub volume: f32,
}

pub(crate) fn halve((h, at, cells): &Part, n: V, d: f32) -> Option<[Part; 2]> {
    let cut = h.split(n, d - n.dot(*at))?;
    let [(a, x), (b, y)] = cut.halves;
    let [c, e] = match cells {
        Some(g) => {
            let mid = cut.section.iter().copied().sum::<V>() / cut.section.len() as f32;
            g.divide(&Shape::Hull(h.clone().into()), n, mid, [x, y]).map(Some)
        }
        None => [None, None],
    };
    Some([(a, *at + x, c), (b, *at + y, e)])
}

pub(crate) fn all_of(th: &Thing) -> Part {
    (Hull::of(&th.shape), V::ZERO, th.cells.as_deref().cloned())
}

impl World {
    /// Cubic metres of solid in it.
    pub(crate) fn solid(&self, th: &Thing) -> f32 {
        (th.place.mass + th.place.ash) / self.table.get(th.place.stuff).density
    }

    /// Cubic metres that so many kilojoules break out of a thing: all of it, if they are enough to crack it through.
    /// Where the rest holds it fast all round, a cubic metre takes what the stuff holds together with. The more of the
    /// thing it is the less there is left to hold it, down to what a crack takes that only has to run through.
    pub(crate) fn breaks_out(&self, th: &Thing, kj: f32) -> f32 {
        let (all, fast, limit) = (self.solid(th), self.takes(th), self.cracks(th));
        let has = kj / all.max(1e-6);
        let through = 0.001 * th.mass() / all.max(1e-6) * limit * limit;
        if has >= 0.5 * through { return all; }
        let mut share = 0f32;
        for _ in 0..16 { share = (has / (through + (fast - through).max(0.) * crate::math::square(1. - 2. * share))).min(0.5); }
        share * all
    }

    /// Whether so much broken out of it is worth it.
    fn chips(&self, th: &Thing, volume: f32) -> bool {
        volume >= CHIP.min(MUCH * self.solid(th))
    }

    /// Kilojoules it takes to break a cubic metre of it.
    pub(crate) fn takes(&self, th: &Thing) -> f32 {
        self.table.get(th.place.stuff).strong * th.sound()
    }

    /// Broken, not sawn.
    pub(crate) fn askew(&mut self, n: V, by: f32) -> V {
        let r = V::new(self.rand() - 0.5, self.rand() - 0.5, self.rand() - 0.5);
        (n + (r - n * r.dot(n)) * (2. * by)).normalize()
    }

    /// Cubic metres of the largest hole something so wide makes in what is so thick: what it still has in it after that
    /// goes into a push.
    fn hole(&self, radius: f32, deep: f32) -> f32 {
        crate::math::square(2. * WIDE * radius + 0.3) * deep.max(0.1)
    }

    /// What stands is too large for something that hits it to break more than a hole into it.
    pub(crate) fn dwarfs(&self, th: &Thing, by: ThingId, dir: V) -> bool {
        let Some(b) = self.thing(by).filter(|_| !th.free) else { return false };
        let deep = th.shape.volume() / th.seen(dir).max(1e-3);
        self.hole((b.seen(dir) / PI).sqrt(), deep) < 0.6 * self.solid(th)
    }

    /// Kilonewtons of a sudden knock that what stands takes before it is torn off. It also rubs on what it stands on, with
    /// all that weighs on it.
    pub(crate) fn grips(&self, id: ThingId, dir: [f32; 3]) -> f32 {
        let holds = &self.holds;
        let grip = holds.grip(id, dir, &self.things, &self.ground, &self.table);
        let whole = holds.of(id).iter().filter(|&&k| !holds.list[k].broken);
        let rough = whole.map(|&k| holds.rough(k, &self.things, &self.ground, &self.table)).fold(0., f32::max);
        let across = (1. - dir[1] * dir[1]).max(0.).sqrt();
        grip + holds.load.get(id as usize).copied().unwrap_or(0.) * (rough * across + dir[1].max(0.))
    }

    /// What something of `m` kilograms does that runs into a thing along `way`, where that is so heavy (`mass`) to a push.
    /// It goes in until it has pushed aside all it can. Stopped there, it breaks out as much as it had the strength for; if
    /// it is through first, it tears a hole, takes along what was in it, and goes on.
    fn blow(&self, id: ThingId, way: &Channel, m: f32, mass: f32, closing: f32) -> Blow {
        let th = self.thing(id).unwrap();
        let takes = self.takes(th);
        let mu = m * mass / (m + mass);
        let available = 0.0005 * mu * closing * closing;
        let own = PI * way.radius * way.radius * way.depth;
        let plug = (own * th.mass() / self.solid(th)).max(1e-3);
        let shear = way.area() * self.rigidity(id);
        let cost = shear.max(SNUG * own * takes);
        if available <= cost || plug > STOPS * m {
            let volume = self.breaks_out(th, available).min(self.hole(way.radius, way.depth));
            return Blow { through: false, impulse: mu * closing, shoves: mu * closing, work: available, volume };
        }
        let rest = (closing * closing - 2000. * cost / mu).max(0.).sqrt();
        let push = 0.5 * rest * m * plug / (m + plug);
        let shoves = 2000. * cost / (closing + rest);
        let impulse = shoves + push;
        let work = 0.001 * (impulse * closing - 0.5 * impulse * impulse / m - 0.5 * push * push / plug);
        // What tears the plug off all round goes on into the rest, and of what drives it out the more the faster it is.
        let hits = crate::math::square(0.0005 * plug / own * closing * closing / takes / BURSTS);
        let volume = self.breaks_out(th, shear + (work - cost).max(0.) * hits / (1. + hits)).min(self.hole(way.radius, way.depth)).max(SNUG * own);
        Blow { through: true, impulse, shoves, work, volume }
    }

    /// A knock on a thing that does not crack it through, where the two met. True if something broke out there.
    pub(crate) fn bitten(&mut self, k: &Knock, limit: f32) -> bool {
        let (Some(at), Some(th)) = (k.at, self.thing(k.id)) else { return false };
        if th.earth() || self.cushioned(th, k.by, k.closing, k.dir, at, k.closing) <= limit {
            return false;
        }
        // Where much breaks at once nobody sees the corner that came off one of them.
        if self.crowd() > CROWDED { return false; }
        let Some(by) = k.by.filter(|&by| !th.free || self.thing(by).is_none_or(|b| b.seen(k.dir.into()) < th.seen(k.dir.into()))) else {
            return self.corner(k);
        };
        // What hit it may have gone to pieces first: it was as heavy as makes the blow so hard.
        let share = crate::math::square(k.speed / k.closing).min(0.999);
        let (m, dir) = (self.heft(th) * share / (1. - share), V::from(k.dir));
        let wide = |b: &Thing| (b.seen(dir) / PI).sqrt();
        let radius = self.thing(by).map_or(crate::math::cbrt(0.24 * m * self.solid(th) / th.mass()), wide);
        let Some(way) = path(th, at.into(), dir, radius) else { return false };
        let b = self.blow(k.id, &way, m, self.heft(th), k.closing);
        if !self.chips(th, b.volume) {
            return false;
        }
        if th.wall > 0. {
            let id = self.wall_at(k.id, at.into());
            self.knocked(Knock { id, ..*k });
            return true;
        }
        let (free, mass, at) = (th.free, th.mass(), V::from(th.to_local(at)));
        let held = if free { f32::INFINITY } else { self.grips(k.id, k.dir) * 1000. * KNOCK };
        self.yields(k.id, at, &way, dir, &b, k.closing, (k.felt.min(b.shoves) - held).max(0.) / mass, None);
        if b.through && !free {
            // It was stopped there as by a wall, and gets back what it has left.
            self.backs.push(Back { to: by, push: (dir * (k.felt - b.impulse).max(0.)).into(), closing: k.closing });
        }
        true
    }

    /// What came down on the ground, or on something wider than itself, loses what lies nearest there.
    fn corner(&mut self, k: &Knock) -> bool {
        let th = self.thing(k.id).unwrap();
        let volume = self.breaks_out(th, 0.0005 * th.mass() * k.speed * k.speed);
        if !self.chips(th, volume) || th.wall > 0. { return false; }
        let (at, dir) = (V::from(th.to_local(k.at.unwrap())), V::from(k.dir));
        let way = Channel { start: at, axis: V::from(th.turned_back(k.dir)), depth: 0., radius: 0., slope: 0. };
        self.yields(k.id, at, &way, dir, &Blow { through: false, impulse: 0., shoves: 0., work: 0., volume }, k.closing, 0., Some(dir));
        true
    }

    /// Something fast meets a thing. None: it makes no more than its own hole, or not even that.
    pub(crate) fn breach(&mut self, id: ThingId, target: ThingId, at: V, time: f32, v: &mut V, radius: f32, skip: &mut Vec<ThingId>) -> Option<Impact> {
        let th = self.thing(target)?;
        let (u, mass) = self.meeting(th, at, *v);
        let rel = *v - u;
        let (dir, closing, limit) = (rel.normalize_or_zero(), rel.length(), self.limit(th));
        if th.spent || limit <= 0. || closing <= limit || th.earth() {
            return None;
        }
        let (stuff, free, m) = (th.place.stuff, th.free, self.thing(id)?.mass());
        let way = path(th, at - u * time, dir, radius)?;
        let b = self.blow(target, &way, m, mass, closing);
        if !self.chips(th, b.volume) {
            return None;
        }
        let held = if free { 0. } else { self.grips(target, dir.into()) * 1000. * KNOCK };
        if !free { self.passes(target, at, dir * b.shoves.min(held)); }
        let joins = self.holds.of(target).iter().filter(|&&k| !self.holds.list[k].broken).count();
        let (down, before) = (-v.y, 0.0005 * m * v.length_squared());
        *v -= dir * (b.impulse / m);
        let after = 0.0005 * m * v.length_squared();
        let torn = BREAKS * b.work;
        let heat = self.burst(at, dir, radius, closing, b.work - torn, stuff);
        self.swept_landing(id, down, v.y, before, after, 0., torn, 0., b.work - torn - heat, heat);
        self.warm(heat, &[id, target], None);
        self.events.push(Event { what: What::Thud, at: at.into(), size: b.impulse / 100., stuff });
        let mut off = (b.shoves - held).max(0.) / mass;
        if free {
            self.shove(&[(target, dir * b.impulse, at)]);
            off = 0.;
        }
        let (pieces, left) = self.yields(target, way.start, &way, dir, &b, closing, off, None);
        let plug = pieces.iter().filter_map(|&p| self.thing(p)).map(|t| t.mass()).sum();
        let snapped = if left.is_empty() || off > 0. { joins } else { 0 };
        let result = Impact {
            id, target, at: at.into(), through: b.through, snapped, plug, split: pieces.len(), hole: None,
            area: PI * radius * radius, before, after, work: b.work, impulse: b.impulse,
        };
        skip.extend(pieces);
        skip.extend(left);
        Some(result)
    }

    /// A wave let loose at `from` breaks out of a thing what is nearest there, with so many kilojoules, unless something
    /// else stands before it. True if it did.
    pub(crate) fn blasted(&mut self, id: ThingId, from: V, kj: f32) -> bool {
        let Some(th) = self.thing(id).filter(|th| !th.spent && !th.earth()) else { return false };
        if self.limit(th) <= 0. {
            // Metal takes it with all of its side, and folds by a part of what comes on it.
            let at = V::from(th.nearest(from.into()));
            return (V::from(th.pos) - from).try_normalize().is_some_and(|dir| self.dented(id, at, dir, 0.3 * kj).is_some());
        }
        let volume = self.breaks_out(th, kj);
        if !self.chips(th, volume) { return false; }
        let at = V::from(th.nearest(from.into()));
        let (Some(dir), far) = ((at - from).try_normalize(), at.distance(from)) else { return false };
        if self.bodies.stands(from, dir, (far - HIDES).max(0.), &|o| o != id).is_some() {
            return false;
        }
        if th.huge() { return false; }
        if th.wall > 0. {
            let wall = self.wall_at(id, at);
            return wall != id && self.blasted(wall, from, kj);
        }
        let way = Channel { start: V::from(th.to_local(at.into())), axis: V::from(th.turned_back(dir.into())), depth: 0., radius: 0., slope: 0. };
        let b = Blow { through: false, impulse: 0., shoves: 0., work: kj, volume };
        self.yields(id, way.start, &way, dir, &b, crate::blast::WIND, 0., None);
        true
    }

    /// Of what is hollow, the wall that was hit.
    fn wall_at(&mut self, id: ThingId, at: V) -> ThingId {
        let from = self.things.born.len();
        self.unfold(id);
        let far = |w: &ThingId| self.thing(*w).map_or(f32::INFINITY, |t| V::from(t.nearest(at.into())).distance(at));
        self.things.born[from..].iter().filter(|b| b.1 == id).map(|b| b.0).min_by(|a, b| far(a).total_cmp(&far(b))).unwrap_or(id)
    }

    /// The part of something large round a hole that is no larger than what made it: a lattice of the whole would be mostly
    /// what the hole is nowhere near. It stands or moves as it did. None if it is small enough as it is.
    pub(crate) fn core(&mut self, id: ThingId, c: &Channel) -> Option<ThingId> {
        let th = self.thing(id)?;
        let mut rest = all_of(th);
        let (first, last) = (rest.0.low, rest.0.high);
        if ((last - first) / PITCH).element_product() <= CELLS {
            return None;
        }
        let (from, to, wide) = (c.start, c.start + c.axis * c.depth, V::splat(c.radius + ROUND));
        let (low, high) = (from.min(to) - wide, from.max(to) + wide);
        let mut parts = Vec::new();
        let mut by = [0, 1, 2];
        by.sort_by(|&a, &b| (last - first)[b].total_cmp(&(last - first)[a]));
        for a in by {
            for (side, edge) in [(-1., -low[a]), (1., high[a])] {
                let mut n = V::ZERO;
                n[a] = side;
                let Some([inner, outer]) = halve(&rest, n, edge).filter(|p| p[1].0.volume >= SLIVER) else { continue };
                rest = inner;
                parts.push(outer);
            }
        }
        if parts.is_empty() {
            return None;
        }
        parts.push(rest);
        self.divide(id, parts, 0, None).pop()
    }

    /// Into how many pieces something so large goes, hit so many times harder than it can take.
    pub(crate) fn many(&self, id: ThingId, over: f32) -> usize {
        let solid = self.solid(self.thing(id).unwrap());
        ((1.5 + over) as usize).clamp(2, 5).max((solid / LUMP) as usize).min(PIECES)
    }
}
