//! What does not break gives by bowing. Metal that is struck, or bears more than it stands, folds where that is and stays
//! as it was folded: what the blow had goes into the fold, and only so much of it as the metal resists with reaches what
//! holds it. Folded too far under a load it gives like anything else.
use crate::bites::halve;
use crate::breaks::KNOCK;
use crate::holds::other_end;
use crate::hull::Hull;
use crate::things::ThingId;
use crate::{Event, What, World};
use rapier3d::math::{Rotation, Vector as V};

/// Kilograms. What is lighter is not worth it.
const LIGHT: f32 = 8.;
/// Only what is so many times as long as it is thick folds, and what is folded by less than so much is not worth it, radians.
const LONG: f32 = 3.;
const LEAST: f32 = 0.03;
/// Radians one blow folds it by at the most, and what a load folds it by before it is looked at again.
const FOLDS: f32 = 1.;
const SAGS: f32 = 0.06;
/// Radians it is folded by in all before it gives under a load; and what blows can fold it by.
const TIRES: f32 = 1.5;
const MOST: f32 = 2.2;
/// The part of what it resists with while it folds that what holds it feels.
const PASSES: f32 = 0.4;
/// So many times as long as it is thick is the stretch that folds.
const STRETCH: f32 = 1.4;
/// Cubic metres of a length of it at the least, and metres.
const BIT: f32 = 0.0003;
const SHORT: f32 = 0.12;
/// So many parts of one piece of material at the most are folded together.
const PARTS: usize = 60;

/// How a long thing lies from now on: at so many places along it, how far each is moved along it and across it, and how
/// far its section there is turned.
struct Line(Vec<(f32, f32, f32, f32)>);

impl Line {
    fn at(&self, s: f32) -> (f32, f32, f32) {
        let l = &self.0;
        let k = l.partition_point(|p| p.0 < s).clamp(1, l.len() - 1);
        let (a, b) = (l[k - 1], l[k]);
        let t = ((s - a.0) / (b.0 - a.0).max(1e-6)).clamp(0., 1.);
        (a.1 + (b.1 - a.1) * t, a.2 + (b.2 - a.2) * t, a.3 + (b.3 - a.3) * t)
    }

    /// Held on both sides of the place it is folded at: its ends stay, and it is pushed out between them.
    fn between(low: f32, high: f32, ends: [f32; 2], at: f32, wide: f32, by: f32) -> Line {
        let (one, two) = ((at - ends[0]).max(0.1), (ends[1] - at).max(0.1));
        let out = by * one * two / (one + two);
        let straight = |s: f32| if s < at { out * (s - ends[0]).max(0.) / one } else { out * (ends[1] - s).max(0.) / two };
        let near = |s: f32| {
            // Round where it was struck, not a corner.
            let t = ((s - at).abs() / wide).min(1.);
            straight(s) - 0.25 * by * wide * (1. - t) * (1. - t)
        };
        let mut all: Vec<f32> = [-1., -0.55, -0.2, 0.2, 0.55, 1.].iter().map(|k| at + k * wide).filter(|s| *s > low + 0.02 && *s < high - 0.02).collect();
        all.extend(ends.iter().filter(|s| **s > low + 0.05 && **s < high - 0.05));
        all.extend([low, high]);
        all.sort_by(f32::total_cmp);
        all.dedup_by(|a, b| (*a - *b).abs() < 0.02);
        let lean = |s: f32| (near((s + 0.02).min(high)) - near((s - 0.02).max(low))) / 0.04;
        Line(all.into_iter().map(|s| (s, 0., near(s), lean(s).atan())).collect())
    }

    /// Held on one side only: from the fold on all of it leans over.
    fn over(low: f32, high: f32, at: f32, up: bool, wide: f32, by: f32) -> Line {
        let way = if up { 1. } else { -1. };
        let mut all = vec![(if up { low } else { high }, 0., 0., 0.), (at, 0., 0., 0.)];
        let (mut along, mut out) = (0., 0.);
        for k in 1..=4 {
            let (turned, next) = (by * (k as f32 - 0.5) / 4., wide / 4.);
            along += way * next * (turned.cos() - 1.);
            out += next * turned.sin();
            all.push((at + way * wide * k as f32 / 4., along, out, way * by * k as f32 / 4.));
        }
        let (last, end) = (all[all.len() - 1], if up { high } else { low });
        let left = (end - last.0).abs();
        all.push((end, along + way * left * (by.cos() - 1.), out + left * by.sin(), way * by));
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        Line(all)
    }
}

impl World {
    /// All that is one piece of material with a thing, itself first.
    fn grown(&self, id: ThingId) -> Vec<ThingId> {
        let mut all = vec![id];
        let mut next = 0;
        while next < all.len() && all.len() < PARTS {
            for &k in self.holds.of(all[next]) {
                let h = &self.holds.list[k];
                if h.broken || !h.one { continue; }
                if let Some(o) = other_end(h, all[next]).filter(|o| !all.contains(o)) { all.push(o); }
            }
            next += 1;
        }
        all
    }

    /// It is struck with so many kilojoules. The length of it that was struck, if it folds.
    pub(crate) fn dented(&mut self, id: ThingId, at: V, dir: V, kj: f32) -> Option<ThingId> {
        let th = self.thing(id)?;
        if th.limb > 0 || self.limit(th) > 0. || self.table.get(th.place.stuff).hangs <= 0. { return None; }
        self.bow(id, at, dir, Some(kj))
    }

    /// It bears more than it stands there. False if it has given as far as it does.
    pub(crate) fn sags(&mut self, id: ThingId, at: V, dir: V) -> bool {
        let Some(th) = self.thing(id) else { return false };
        if self.limit(th) > 0. || self.table.get(th.place.stuff).hangs <= 0. || th.bowed > TIRES { return false; }
        self.bow(id, at, dir, None).is_some()
    }

    fn bow(&mut self, id: ThingId, at: V, dir: V, kj: Option<f32>) -> Option<ThingId> {
        let all = self.grown(id);
        self.fold(&all, at, dir, kj)
    }

    fn fold(&mut self, all: &[ThingId], at: V, dir: V, kj: Option<f32>) -> Option<ThingId> {
        let id = all[0];
        let th = self.thing(id)?;
        let (rot, origin, stuff, bowed) = (th.rot, V::from(th.pos), th.place.stuff, th.bowed);
        let back = Rotation::from_array(rot).inverse();
        let own = |v: V| back * v;
        // All of it in one frame: whatever came of one thing still lies turned as that did.
        let mut parts = Vec::new();
        for &id in all {
            let th = self.thing(id)?;
            if th.cells.is_some() || th.wall > 0. || th.vessel > 0. || th.spent || th.rot != rot { return None; }
            parts.push((id, Hull::of(&th.shape), own(V::from(th.pos) - origin)));
        }
        let (low, high) = parts.iter().fold((V::INFINITY, V::NEG_INFINITY), |(l, h), p| (l.min(p.1.low + p.2), h.max(p.1.high + p.2)));
        let size = high - low;
        let a = (0..3).max_by(|&i, &j| size[i].total_cmp(&size[j]))?;
        let push = own(dir);
        let b = (0..3).filter(|&i| i != a).max_by(|&i, &j| push[i].abs().total_cmp(&push[j].abs()))?;
        let mut axis = V::ZERO;
        axis[a] = 1.;
        let mut across = V::ZERO;
        across[b] = push[b].signum();
        // As thick as it was before it was ever folded: of what is, the thickest part.
        let thick = parts.iter().map(|p| p.1.high[b] - p.1.low[b]).fold(0f32, f32::min).max(if parts.len() == 1 { size[b] } else { 0. });
        let thick = if thick > 0. { thick } else { parts.iter().map(|p| p.1.high[b] - p.1.low[b]).fold(f32::INFINITY, f32::min) };
        let area = parts.iter().map(|p| p.1.volume).sum::<f32>() / size[a];
        if size[a] < LONG * thick || push[b].abs() < 0.2 { return None; }
        // Kilonewton metres it goes on resisting with.
        let row = self.table.get(stuff);
        let moment = row.bend * self.thing(id)?.sound() * area * thick / 4.;
        let kg: f32 = all.iter().filter_map(|&id| self.thing(id)).map(|th| th.mass()).sum();
        // What does not even bear itself is limp: it has no shape to lose.
        if kg < LIGHT || moment < 0.00981 * kg * 0.25 * size[a] { return None; }
        let by = kj.map_or(SAGS, |kj| kj / moment.max(1e-3)).min(FOLDS).min(MOST - bowed);
        if by < LEAST { return None; }
        let spot = own(at - origin)[a].clamp(low[a] + 0.08 * size[a], high[a] - 0.08 * size[a]);
        // Where something holds it.
        let mut ends: Vec<f32> = Vec::new();
        for &id in all {
            for &k in self.holds.of(id) {
                let h = &self.holds.list[k];
                if h.broken || h.one || other_end(h, id).is_some_and(|o| all.contains(&o)) { continue; }
                ends.push(own(V::from(h.at) - origin)[a]);
            }
        }
        let gap = 0.6 * thick;
        let before = ends.iter().copied().filter(|s| *s < spot - gap).fold(f32::INFINITY, f32::min);
        let after = ends.iter().copied().filter(|s| *s > spot + gap).fold(f32::NEG_INFINITY, f32::max);
        let wide = (STRETCH * thick).max(0.12 * size[a].min(3.));
        let loose = self.thing(id)?.free;
        let (line, arm) = match (before.is_finite(), after.is_finite()) {
            (true, false) if !loose => {
                // It folds over what holds it last.
                let foot = ends.iter().copied().filter(|s| *s < spot - gap).fold(low[a], f32::max);
                (Line::over(low[a], high[a], foot.min(high[a] - wide), true, wide, by), spot - foot)
            }
            (false, true) if !loose => {
                let foot = ends.iter().copied().filter(|s| *s > spot + gap).fold(high[a], f32::min);
                (Line::over(low[a], high[a], foot.max(low[a] + wide), false, wide, by), foot - spot)
            }
            _ => {
                let ends = [if before.is_finite() { before.max(low[a]) } else { low[a] }, if after.is_finite() { after.min(high[a]) } else { high[a] }];
                let (one, two) = ((spot - ends[0]).max(0.1), (ends[1] - spot).max(0.1));
                (Line::between(low[a], high[a], ends, spot, wide, by), one * two / (one + two))
            }
        };
        let folded = |p: V| {
            let (along, out, turned) = line.at(p[a]);
            let off = p[b] * across[b];
            // The section turns about its middle.
            let mid = 0.5 * (low[b] + high[b]) * across[b];
            let d = off - mid;
            let mut q = p;
            q[a] = p[a] + along - d * turned.sin();
            q[b] = (mid + out + d * turned.cos()) * across[b];
            q
        };
        // It comes in lengths there, none so short that it would be no more than a splinter; the middle of the fold first.
        let least = SHORT.max(0.5 * thick).max(BIT / area.max(1e-6));
        let mid = if (spot - line.0[0].0).min(line.0[line.0.len() - 1].0 - spot) > 0. { spot } else { 0.5 * (low[a] + high[a]) };
        let mut places: Vec<f32> = line.0[1..line.0.len() - 1].iter().map(|p| p.0).collect();
        places.sort_by(|x, y| (x - mid).abs().total_cmp(&(y - mid).abs()));
        let mut cuts: Vec<f32> = Vec::new();
        for s in places {
            if (s - low[a]).min(high[a] - s) >= least && cuts.iter().all(|c| (c - s).abs() >= least) { cuts.push(s); }
        }
        if cuts.is_empty() { return None; }
        let mut children = Vec::new();
        for (part, hull, shift) in parts {
            let mut bits = vec![(hull, shift, None)];
            for &s in &cuts {
                bits = bits.into_iter().flat_map(|b| {
                    let two = halve(&b, axis, s).filter(|two| two.iter().all(|h| h.0.volume >= BIT));
                    match two { Some([x, y]) => vec![x, y], None => vec![b] }
                }).collect();
            }
            let bits: Vec<_> = bits.into_iter().filter_map(|(h, at, _)| {
                let mut points: Vec<V> = Vec::new();
                for p in h.faces.iter().flatten() {
                    let q = folded(*p + at) - shift;
                    if !points.iter().any(|o| o.distance_squared(q) < 1e-8) { points.push(q); }
                }
                Hull::around(&points).map(|(h, c)| (h, c, None))
            }).collect();
            if bits.is_empty() { continue; }
            children.extend(self.divide_down_to(0., part, bits, 0, None));
        }
        for (i, &a) in children.iter().enumerate() {
            if let Some(th) = self.things.get_mut(a) { th.bowed = bowed + by; }
            for &b in &children[..i] {
                let (Some(one), Some(two)) = (self.things.get(a), self.things.get(b)) else { continue };
                self.holds.rejoin(one, Some(two), &self.ground);
                self.holds.fuse(a, b);
            }
        }
        if loose { self.regroup(&children); }
        self.holds.shaken.extend(&children);
        self.events.push(Event { what: What::Thud, at: at.into(), size: (moment * by).min(40.), stuff });
        let near = |id: &ThingId| self.thing(*id).map_or(f32::INFINITY, |th| V::from(th.pos).distance_squared(at));
        let part = children.iter().copied().min_by(|a, b| near(a).total_cmp(&near(b)))?;
        if !loose && kj.is_some() {
            // The fold resists with so much, and no more than that is felt behind it.
            self.passes(part, at, dir * (PASSES * 1000. * moment / arm.max(0.1) * KNOCK));
        }
        Some(part)
    }
}
