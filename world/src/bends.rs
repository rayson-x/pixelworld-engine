//! Rule 6 inside what is large: by its own strength it carries what weighs on it across to what holds it, and where that
//! is not enough it breaks through. A slab goes in the middle of what it bridges, or at the edge of the pit dug under one
//! end of it; a pillar at the neck that a bite left of it. What is smaller gives at its holds before that.
use crate::bites::{ASKEW, SLIVER};
use crate::breaks::SNAP;
use crate::holds::other_end;
use crate::statics::{cross, dot, times, Tie, GROUND, M3, V3};
use crate::stuff::Stuff;
use crate::things::{rotate, Shape, Thing, ThingId};
use crate::sums::{wide, Joint, Stands};
use crate::{Event, What, World};
use rapier3d::math::Vector as V;

/// It is looked at in so many places along each of its ways, at both ends of whatever holds it, and between any two places
/// where a part of it ends, wherever what lies on either side is so much of its length and no mere sliver, and so many
/// times as long as it is thick there: a stub passes on what comes on it without bending.
const PLACES: usize = 9;
const NEAR: f32 = 0.05;
const LONG: f32 = 1.5;
/// Where a body is narrower than this share of what it is on either side something broke out of it, and cracks run on from
/// there: pulled apart it stands so much less.
const BROKEN: f32 = 0.8;
const NOTCHED: f32 = 0.5;

/// What pulls at a body: a push and a couple, round a place so far from its middle. The push is spread over a stretch of
/// the body as long as `spread` says (`Hold::spread`, here along the ways of the world), evenly but for the couple.
#[derive(Clone)]
pub(crate) struct Pull {
    pub at: V3,
    pub push: V3,
    pub turn: V3,
    pub spread: M3,
    /// Of a hold, the kilonewtons it stands pulled, if that is on another body: across a section that lies along that one
    /// the two carry together, as far as the hold passes on on either side of it.
    pub lap: Option<f64>,
}

/// Where a body comes nearest to breaking through: how near, 1 at the limit, a point of the world, and which way the crack
/// looks.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Crack {
    pub share: f32,
    pub at: V,
    pub way: V,
}

/// A body as far as its own strength goes, as it is now: a copy, so that it can be looked at while the world goes on.
#[derive(Clone)]
pub(crate) struct Solid {
    /// It is of one stuff all through, and all of its parts are turned alike.
    pub parts: Vec<Part>,
    rot: [f32; 4],
    /// Of that stuff (`Stuff`).
    bend: f32,
    press: f32,
    friction: f32,
}

#[derive(Clone)]
pub(crate) struct Part {
    shape: Shape,
    /// Where it lies from the middle of the body, along its own ways.
    off: V,
    /// As much of its outside as it fills, and how much of that is sound.
    full: f32,
    sound: f32,
}

impl Solid {
    pub fn of<'a>(parts: impl Iterator<Item = &'a Thing>, rot: [f32; 4], mid: V, stuff: &Stuff) -> Solid {
        let parts = parts.map(|th| Part {
            shape: th.shape.clone(),
            off: th.turned_back((V::from(th.pos) - mid).into()).into(),
            full: (th.place.mass + th.place.ash) / (stuff.density * th.shape.volume()),
            sound: th.sound(),
        }).collect();
        Solid { parts, rot, bend: stuff.bend, press: stuff.press, friction: stuff.friction }
    }
}

/// The mean of each two of the three ways of the world multiplied, all over a box with these axes, each as long as half
/// of it.
pub(crate) fn boxed(axes: [V; 3]) -> M3 {
    std::array::from_fn(|i| wide(axes.iter().map(|&a| a * a[i]).sum::<V>() / 3.))
}

impl Pull {
    /// How far along that way its middle lies, and how far it goes on from there.
    fn along(&self, axis: V3) -> (f64, f64) {
        (dot(self.at, axis), (3. * dot(axis, times(&self.spread, axis))).max(1e-4).sqrt())
    }

    /// What of it lies further than `s` along `axis`: its push, its couple round that place, and which part of it that is.
    fn past(&self, axis: V3, s: f64) -> (V3, V3, f64) {
        let (along, reach) = self.along(axis);
        let from = (s - along).clamp(-reach, reach);
        // The push is as much everywhere, the couple the more push one way the further out.
        let (r2, r3) = (reach * reach, reach * reach * reach);
        let part = (reach - from) / (2. * reach);
        let more = 0.75 * (r2 - from * from) / r3;
        let lever = (along - s) * part + 0.25 * (r2 - from * from) / reach;
        let couple = (along - s) * more + 0.5 * (r3 - from * from * from) / r3;
        let twist = dot(self.turn, axis);
        let pry = cross(self.turn, axis);
        let push: V3 = std::array::from_fn(|i| self.push[i] * part + pry[i] * more);
        let arm: V3 = std::array::from_fn(|i| self.at[i] - along * axis[i]);
        let (a, b) = (cross(arm, push), cross(axis, std::array::from_fn(|i| self.push[i] * lever + pry[i] * couple)));
        (push, std::array::from_fn(|i| a[i] + b[i] + axis[i] * twist * part), part)
    }
}

/// Square metres of a flat figure, and those times where they lie: once, and twice.
#[derive(Clone, Copy, Default)]
struct Flat {
    area: f32,
    first: [f32; 2],
    second: [f32; 3],
}

impl Flat {
    /// What a thing is where it is cut at `s` along its own way `a`, by its other two ways from that place `off` it.
    fn cut(shape: &Shape, a: usize, s: f32, off: V) -> Flat {
        let (b, c, mut sum) = ((a + 1) % 3, (a + 2) % 3, Flat::default());
        let Shape::Hull(h) = shape else {
            let half = shape.half();
            let ([x, y], [u, v]) = ([off[b], off[c]], [half[b], half[c]]);
            let area = if s.abs() < half[a] { shape.volume() / (2. * half[a]) } else { 0. };
            return Flat { area: 1., first: [x, y], second: [x * x + u * u / 3., y * y + v * v / 3., x * y] }.times(area);
        };
        for face in &h.faces {
            // Each face is cut along one line, and all the lines run round the figure the same way.
            let mut line = [None; 2];
            for (k, &p) in face.iter().enumerate() {
                let q = face[(k + 1) % face.len()];
                let up = p[a] < s;
                if up != (q[a] < s) {
                    let at = p + (q - p) * ((s - p[a]) / (q[a] - p[a])) + off;
                    line[usize::from(up)] = Some([at[b], at[c]]);
                }
            }
            let [Some([x, y]), Some([u, v])] = line else { continue };
            let turn = x * v - u * y;
            sum.area += turn / 2.;
            sum.first = [sum.first[0] + (x + u) * turn / 6., sum.first[1] + (y + v) * turn / 6.];
            let [xx, yy, xy] = [x * x + x * u + u * u, y * y + y * v + v * v, 0.5 * (x * v + u * y) + x * y + u * v];
            sum.second = [sum.second[0] + xx * turn / 12., sum.second[1] + yy * turn / 12., sum.second[2] + xy * turn / 12.];
        }
        if sum.area < 0. { sum.times(-1.) } else { sum }
    }

    fn times(self, by: f32) -> Flat {
        Flat { area: self.area * by, first: self.first.map(|x| x * by), second: self.second.map(|x| x * by) }
    }

    fn and(self, o: Flat) -> Flat {
        Flat { area: self.area + o.area, first: [0, 1].map(|i| self.first[i] + o.first[i]), second: [0, 1, 2].map(|i| self.second[i] + o.second[i]) }
    }
}

/// Where a body, its middle there, comes nearest to breaking through under all that pulls at it. None if it comes nowhere
/// nearer than `least`.
pub(crate) fn bent(s: &Solid, mid: V, pulls: &[Pull], least: f32) -> Option<Crack> {
    let (all, rot) = (&s.parts, s.rot);
    let spans: Vec<[V; 2]> = all.iter().map(|p| { let (l, h) = p.shape.span(); [l + p.off, h + p.off] }).collect();
    let (low, high) = spans.iter().fold((V::INFINITY, V::NEG_INFINITY), |(low, high), s| (low.min(s[0]), high.max(s[1])));
    let ways = [V::X, V::Y, V::Z].map(|v| V::from(rotate(rot, v.into())));
    // What it is cut through square to one of its ways, and how much of that is sound.
    let cut = |a: usize, at: f32| -> (Flat, f32) {
        all.iter().fold((Flat::default(), 0.), |(flat, sound), p| {
            let own = Flat::cut(&p.shape, a, at - p.off[a], p.off).times(p.full);
            (flat.and(own), sound + p.sound * own.area)
        })
    };
    // What that stands, round where, and half as thick as what it is.
    let section = |a: usize, flat: Flat, sound: f32, notched: f32| -> (Joint, V, f32) {
        let (u, v) = (ways[(a + 1) % 3], ways[(a + 2) % 3]);
        let ([x, y], [xx, yy, xy]) = (flat.first.map(|v| v / flat.area), flat.second.map(|v| v / flat.area));
        let ([xx, yy, xy], mid) = ([xx - x * x, yy - y * y, xy - x * y].map(f64::from), u * x + v * y);
        let (u, v) = (wide(u), wide(v));
        let spread = std::array::from_fn(|i| std::array::from_fn(|j| xx * u[i] * u[j] + yy * v[i] * v[j] + xy * (u[i] * v[j] + v[i] * u[j])));
        let stands = Stands { pull: (s.bend * sound * notched).into(), press: (s.press.max(s.bend) * sound).into(), rough: s.friction.into(), weak: None };
        let tie = Tie::new(0, GROUND, [0.; 3], [0.; 3], wide(-ways[a]), stands.press, stands.pull, &spread);
        (Joint { tie, stands, spread }, mid, (3. * xx.min(yy)).max(0.).sqrt() as f32)
    };
    // All of it on one side, at its worst.
    let push = pulls.iter().map(|p| dot(p.push, p.push).sqrt()).sum::<f64>() as f32;
    let pry = pulls.iter().map(|p| dot(p.push, p.push).sqrt() * dot(p.at, p.at).sqrt() + dot(p.turn, p.turn).sqrt()).sum::<f64>() as f32;
    let mut worst = Crack { share: least, at: V::ZERO, way: V::ZERO };
    for a in 0..3 {
        let long = 0.5 * (high[a] - low[a]);
        if let [p] = &all[..] {
            // About as wide all along: is it long at all, and could all of its load at its worst come anywhere near?
            let (thin, area) = (0.5 * (high - low), p.full * p.shape.volume() / (2. * long));
            let thin = thin[(a + 1) % 3].min(thin[(a + 2) % 3]);
            if long < LONG * thin || push + pry / thin < worst.share * s.bend * p.sound * area { continue; }
        }
        let axis = wide(ways[a]);
        let mut places: Vec<f32> = (1..=PLACES).map(|k| low[a] + 2. * long * k as f32 / (PLACES + 1) as f32).collect();
        let ends = pulls.iter().filter(|p| p.lap.is_some()).map(|p| p.along(axis)).flat_map(|(mid, reach)| [mid - reach, mid + reach]);
        places.extend(ends.map(|s| s as f32));
        if all.len() > 1 {
            let mut ends: Vec<f32> = spans.iter().flatten().map(|p| p[a]).collect();
            ends.sort_by(f32::total_cmp);
            places.extend(ends.windows(2).filter(|e| e[1] - e[0] > 0.01).map(|e| 0.5 * (e[0] + e[1])));
        }
        places.sort_by(f32::total_cmp);
        let cuts: Vec<(Flat, f32)> = places.iter().map(|&at| cut(a, at)).collect();
        let (mut before, mut after) = (0f32, vec![0f32; cuts.len()]);
        for k in (1..cuts.len()).rev() { after[k - 1] = after[k].max(cuts[k].0.area); }
        for ((s, (flat, sound)), after) in places.into_iter().zip(cuts).zip(after) {
            let notched = flat.area < BROKEN * before.min(after);
            before = before.max(flat.area);
            let end = (s - low[a]).min(high[a] - s);
            if flat.area * end < 2. * SLIVER || end < 2. * NEAR * long { continue; }
            let (joint, middle, thin) = section(a, flat, sound, if notched { NOTCHED } else { 1. });
            if end < LONG * thin { continue; }
            let (mut push, mut turn, mut with, off) = ([0.; 3], [0.; 3], 1., wide(middle));
            for p in pulls {
                let p = Pull { at: std::array::from_fn(|i| p.at[i] - off[i]), ..*p };
                let (f, m, part) = p.past(axis, s.into());
                with += p.lap.unwrap_or(0.) * part.min(1. - part) / joint.stands.pull;
                for i in 0..3 {
                    push[i] += f[i];
                    turn[i] += m[i];
                }
            }
            let [pressed, torn] = joint.ratio(push.map(|x| x / with), turn.map(|x| x / with)).map(|r| r.min(1e6) as f32);
            if pressed.max(torn) > worst.share {
                worst = Crack { share: pressed.max(torn), at: mid + middle + ways[a] * s, way: ways[a] };
            }
        }
    }
    (worst.way != V::ZERO).then_some(worst)
}

impl World {
    /// Something large, by all its parts, breaks through. Its two ends stand as long as what they are joined to holds them.
    pub(crate) fn breaks_through(&mut self, parts: &[ThingId], c: Crack) {
        let _work = crate::trace::work(crate::trace::Breaking, "breaks_through", parts.len());
        let Some(th) = self.thing(parts[0]).filter(|t| !t.huge()) else { return };
        if th.wall > 0. {
            // One of its walls will.
            self.unfold(parts[0]);
            return;
        }
        let limit = self.limit(th);
        if limit > 0. && self.not_worth_it(&crate::breaks::Knock { id: parts[0], dir: [0., -1., 0.], speed: limit, ..Default::default() }) { return; }
        // Metal folds, the way its load bears it, before it gives.
        let down = V::NEG_Y - c.way * V::NEG_Y.dot(c.way);
        let folds = down.try_normalize().filter(|d| d.y < -0.3).unwrap_or_else(|| c.way.any_orthonormal_vector());
        if self.sags(parts[0], c.at, folds) { return; }
        let Some(th) = self.thing(parts[0]) else { return };
        let (stuff, way) = (th.place.stuff, self.askew(c.way, ASKEW));
        let (mut ends, mut cut) = ([Vec::new(), Vec::new()], false);
        for &id in parts {
            let Some(th) = self.thing(id) else { continue };
            let n = V::from(th.turned_back(way.into()));
            let d = n.dot(th.to_local(c.at.into()).into());
            let two = self.snaps(id, n, d, SLIVER);
            cut |= two.is_some();
            for id in two.unwrap_or(vec![id]).into_iter().filter(|&id| self.thing(id).is_some_and(|t| !t.spent)).collect::<Vec<_>>() {
                let far = way.dot(V::from(self.thing(id).unwrap().pos) - c.at) > 0.;
                ends[usize::from(far)].push(id);
            }
        }
        let mut stood = 0.;
        for &a in &ends[0] {
            for k in self.holds.of(a).to_vec() {
                let h = &self.holds.list[k];
                if h.broken || !other_end(h, a).is_some_and(|b| ends[1].contains(&b)) { continue; }
                stood += self.holds.strength(k, &self.things, &self.ground, &self.table);
                self.holds.sever(k, 1.);
            }
        }
        if !cut && stood == 0. {
            // Too small there to come in two: it stands it.
            for &id in parts { self.holds.reserve[id as usize].bent *= 1.01 * c.share; }
            return;
        }
        self.holds.shaken.extend(ends.concat());
        self.events.push(Event { what: What::Snap, at: c.at.into(), size: stood / SNAP, stuff });
    }
}
