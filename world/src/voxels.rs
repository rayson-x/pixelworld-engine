//! What a blow has the strength for breaks out where it landed, voxel by voxel, the nearest first, of all that fills the
//! place; and what breaks all through goes to lumps along ragged cracks. What of a thing no longer hangs together goes on
//! as so many things, and each keeps what it was joined to as far as it still touches it.
use crate::bites::{all_of, halve, Blow, STRONGER};
use crate::cells::{Cells, Channel};
use crate::cuts::SMALL;
use crate::holds::MARGIN;
use crate::hull::Hull;
use crate::place::Place;
use crate::things::{rotate, Shape, Spec, Thing, ThingId};
use crate::{Event, What, World};
use rapier3d::math::Vector as V;
use std::f32::consts::PI;

/// Cubic metres of the lumps what is large goes to, and the metres to a side of those that fly out of a hole.
const LUMP: f32 = 0.04;
const SIDE: [f32; 2] = [0.25, 0.9];
/// Into about so many the hole goes.
const MANY: f32 = 14.;
/// The part of what breaking takes that throws the lumps out.
const THROWS: f32 = 0.1;
/// Steps of motion the lumps have to come out of the hole they still fill before they rub on its sides.
const CLEAR: u64 = 24;
/// How ragged the rim of a hole is, in voxels.
const RAGGED: f32 = 0.9;
/// Metres in front of and behind what something went through that what is set into it goes with it.
const FRONT: f32 = 0.3;
/// So many things at the most break in one place.
const AT_ONCE: usize = 40;
/// Metres of a length of what burns, and the most of them.
const LENGTH: f32 = 0.9;
const LENGTHS: usize = 24;
/// Metres between the places where it is looked at whether two things touch.
const FEEL: f32 = 0.125;

/// A hold of a thing, and where it touches there: which voxel lies behind that, and the place in the world.
pub(crate) type Pin = (usize, Vec<(usize, V)>);

/// What breaks out of one thing.
struct Loss {
    id: ThingId,
    grid: Box<Cells>,
    gone: Vec<usize>,
}

/// Points all over the faces of a block, about so far apart, in its own frame.
fn feel(h: &Hull, apart: f32, mut at: impl FnMut(V, V)) {
    for (face, &(n, _)) in h.faces.iter().zip(&h.planes) {
        if n == V::ZERO { continue; }
        let u = n.any_orthonormal_vector();
        // Along the longest side of it, so that a narrow face is not missed.
        let u = face.iter().zip(face.iter().skip(1)).map(|(a, b)| *b - *a).max_by(|a, b| a.length_squared().total_cmp(&b.length_squared())).and_then(|e| e.try_normalize()).unwrap_or(u);
        let v = n.cross(u);
        let (mut low, mut high) = ([f32::INFINITY; 2], [f32::NEG_INFINITY; 2]);
        for p in face {
            for (a, x) in [p.dot(u), p.dot(v)].into_iter().enumerate() { (low[a], high[a]) = (low[a].min(x), high[a].max(x)); }
        }
        let many = [0, 1].map(|a| (((high[a] - low[a]) / apart).ceil() as usize).clamp(1, 80));
        let step = [0, 1].map(|a| (high[a] - low[a]) / many[a] as f32);
        let foot = n * n.dot(face[0]);
        for j in 0..many[1] {
            for i in 0..many[0] {
                let p = foot + u * (low[0] + (i as f32 + 0.5) * step[0]) + v * (low[1] + (j as f32 + 0.5) * step[1]);
                let mut last = face[face.len() - 1];
                let inside = face.iter().all(|&b| { let a = std::mem::replace(&mut last, b); (b - a).cross(p - a).dot(n) >= 0. });
                if inside { at(p, n); }
            }
        }
    }
}

fn holds_in(o: &Thing, p: V) -> bool {
    let l = V::from(o.to_local(p.into()));
    match &o.shape {
        Shape::Hull(h) => h.contains(l, MARGIN),
        s => l.abs().cmple(V::from(s.half()) + V::splat(MARGIN)).all(),
    }
}

impl World {
    /// The voxels of a thing: those it has, or as it is to be seen once something breaks it.
    pub(crate) fn lattice(&self, id: ThingId) -> Box<Cells> {
        let th = self.thing(id).unwrap();
        Box::new(match &th.cells {
            Some(g) => g.again(),
            None => Cells::voxels(&th.whole, &faceted(&th.shape)),
        })
    }

    /// What is round has faces from now on, or a voxel at its rim would be all or nothing.
    fn face(&mut self, id: ThingId) {
        let th = self.things.get_mut(id).unwrap();
        th.shape = faceted(&th.shape);
    }

    /// Where a thing touches what it is joined to.
    pub(crate) fn pins(&self, id: ThingId, grid: &Cells) -> Vec<Pin> {
        let th = self.thing(id).unwrap();
        let of: Vec<usize> = self.holds.of(id).iter().copied().filter(|&k| !self.holds.list[k].broken).collect();
        let one = |k: usize| {
            let h = &self.holds.list[k];
            let at = if h.a == id { th.to_world(h.on_a) } else { self.thing(h.a).unwrap().to_world(h.on_a) };
            vec![(grid.at(V::from(th.to_local(at)) ), V::from(at))]
        };
        if !grid.is_torn() { return of.into_iter().map(|k| (k, one(k))).collect(); }
        let hull = Hull::of(&th.shape);
        let mut own = Vec::new();
        if !of.is_empty() {
            feel(&hull, FEEL, |p, n| {
                let i = grid.at(p - n * 0.01);
                if grid.cells[i].left > 0 { own.push((i, V::from(th.to_world(p.into())))); }
            });
        }
        of.into_iter().map(|k| {
            let h = &self.holds.list[k];
            let other = if h.a == id { h.b } else { Some(h.a) };
            let Some(o) = other else {
                let under = |p: V| self.ground.at(p.x, p.z).is_some() && self.ground.inside([p.x, p.y - MARGIN, p.z]);
                let spots: Vec<_> = own.iter().copied().filter(|s| under(s.1)).collect();
                return (k, if spots.is_empty() { one(k) } else { spots });
            };
            let Some(o) = self.thing(o) else { return (k, one(k)) };
            let mut spots: Vec<_> = own.iter().copied().filter(|s| holds_in(o, s.1)).collect();
            if (spots.len() as f32) * FEEL * FEEL < 0.5 * h.area {
                // It is the other that is set into this one.
                let mut theirs = Vec::new();
                feel(&Hull::of(&o.shape), FEEL, |p, _| {
                    let far = V::from(o.to_world(p.into()));
                    let l = V::from(th.to_local(far.into()));
                    if !hull.contains(l, MARGIN) { return; }
                    let i = grid.at(l);
                    if grid.cells[i].left > 0 { theirs.push((i, far)); }
                });
                if theirs.len() > spots.len() { spots = theirs; }
            }
            (k, if spots.is_empty() { one(k) } else { spots })
        }).collect()
    }

    /// What breaks at a place, of all that is joined there and no stronger: the nearest voxels first, for as long as there
    /// is strength left. `volume`: as many cubic metres of the first of them as that would break.
    fn losses(&self, id: ThingId, hit: V, dir: V, way: &Channel, through: bool, volume: f32) -> Vec<Loss> {
        let first = self.thing(id).unwrap();
        let (takes, sides) = (self.takes(first), first.shape.sides());
        let thin = 2. * sides.into_iter().fold(f32::INFINITY, f32::min);
        let ball = crate::math::cbrt(0.2387 * volume);
        let wide = if through { (volume / (PI * way.depth.max(0.05))).sqrt() } else { (volume / (PI * thin)).sqrt().min(3. * ball).max(ball) };
        let far = 1.3 * wide.max(way.radius) + 2. * SIDE[0];
        // All that comes near enough, by what joins it.
        let mut near = vec![id];
        let mut next = 0;
        while next < near.len() && near.len() < AT_ONCE {
            for o in self.holds.joined(near[next]).collect::<Vec<_>>() {
                if near.contains(&o) { continue; }
                let Some(th) = self.thing(o).filter(|t| !t.earth() && !t.spent && t.wall == 0. && self.limit(t) > 0. && self.takes(t) <= STRONGER * takes) else { continue };
                let deep = if through { way.depth } else { 0. };
                if [0., 0.5, 1.].iter().any(|s| { let p = hit + dir * (s * deep); V::from(th.nearest(p.into())).distance(p) < far }) { near.push(o); }
            }
            next += 1;
        }
        let mut lots: Vec<Loss> = near.into_iter().map(|id| Loss { id, grid: self.lattice(id), gone: Vec::new() }).collect();
        let mut all: Vec<(f32, f32, usize, usize)> = Vec::new();
        for (k, lot) in lots.iter().enumerate() {
            let (th, g) = (self.thing(lot.id).unwrap(), &lot.grid);
            let (cell, grain, dear) = (g.metres(), g.step.max_element(), self.takes(th) / takes);
            for (i, c) in g.cells.iter().enumerate().filter(|(_, c)| c.left > 0) {
                let d = V::from(th.to_world(g.centre(i).into())) - hit;
                let along = d.dot(dir);
                let off = if through {
                    if along < -FRONT || along > way.depth + FRONT { continue; }
                    (d - dir * along).length()
                } else { d.length() };
                if off > far { continue; }
                // What went through has room to.
                let must = through && off < way.radius + 0.3 * grain;
                all.push((if must { -1. } else { off + RAGGED * grain * (g.own(i, 11) - 0.5) }, cell * f32::from(c.left) / 255. * dear, k, i));
            }
        }
        all.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.2, a.3).cmp(&(b.2, b.3))));
        let mut left = volume;
        for (off, cost, k, i) in all {
            if left <= 0. && off >= 0. { break; }
            left -= cost;
            lots[k].gone.push(i);
        }
        lots.retain(|l| !l.gone.is_empty());
        lots
    }

    /// Break out what a blow does. `off`: how fast what is left goes if it is torn off what it stands on; `open`: the way
    /// the lumps come out, if there is only one. Returns them, and what is left of what was hit.
    pub(crate) fn yields(&mut self, id: ThingId, at: V, way: &Channel, dir: V, b: &Blow, closing: f32, off: f32, open: Option<V>) -> (Vec<ThingId>, Vec<ThingId>) {
        let th = self.thing(id).unwrap();
        let (hit, vel, takes, stuff, free) = (V::from(th.to_world(at.into())), V::from(th.vel), self.takes(th), th.place.stuff, th.free);
        let density = self.table.get(stuff).density;
        let deep = Hull::of(&th.shape).along(at, way.axis).map_or(0., |(_, to)| to.max(0.));
        let lots = self.losses(id, hit, dir, way, b.through, b.volume);
        let broken: f32 = lots.iter().map(|l| l.gone.iter().map(|&i| f32::from(l.grid.cells[i].left) / 255.).sum::<f32>() * l.grid.metres()).sum();
        if lots.is_empty() { return (Vec::new(), vec![id]); }
        let size = crate::math::cbrt(broken / MANY).clamp(SIDE[0], SIDE[1]);
        // It comes out at the far side where it broke right through.
        let reach = lots.iter().find(|l| l.id == id).map_or(0., |l| {
            let th = self.thing(id).unwrap();
            l.gone.iter().map(|&i| (V::from(th.to_world(l.grid.centre(i).into())) - hit).dot(dir) + 0.5 * l.grid.step.min_element()).fold(0., f32::max)
        });
        let open = open.unwrap_or(if b.through || reach > 0.8 * deep { dir } else { -dir });
        if off > 0. { self.let_go(id, (vel + dir * off).into()); }
        let (mut lumps, mut left) = (Vec::new(), Vec::new());
        let kg: f32 = broken * density;
        self.events.push(Event { what: What::Shatter, at: hit.into(), size: kg / crate::BUCKET, stuff });
        for l in lots {
            let own = l.id == id;
            let (out, rest) = self.break_off(l.id, l.grid, &l.gone, size);
            lumps.extend(out);
            if own { left = rest; }
        }
        // What stood in the way of something that went through goes with it.
        let goes = if b.through && !free { (b.impulse / kg.max(1.)).min(closing) } else { 0. };
        let vel = vel + dir * goes;
        let has = (2000. * takes / density).sqrt();
        let fast = (has * THROWS.sqrt()).min(0.5 * closing);
        let wide = crate::math::cbrt(broken).max(0.2);
        let mid = lumps.iter().filter_map(|&p| self.thing(p)).map(|t| V::from(t.pos)).sum::<V>() / lumps.len().max(1) as f32;
        let until = self.bodies.after(CLEAR);
        for &p in &lumps {
            let along = open * (fast * (0.4 + 0.6 * self.rand()));
            let Some(th) = self.things.get_mut(p) else { continue };
            let off = V::from(th.pos) - mid;
            let v = vel + (along + (off - open * off.dot(open)) * (0.7 * fast / wide)).clamp_length_max((closing - vel.length()).max(0.5 * fast));
            th.vel = v.into();
            if let Some(b) = th.body { self.bodies.fling(b, v, until); }
        }
        (lumps, left)
    }

    /// These voxels break out of a thing, in lumps; what is left of it stands or moves as it did, each part of it that still
    /// hangs together by itself. Returns the lumps, and what is left.
    pub(crate) fn break_off(&mut self, id: ThingId, mut grid: Box<Cells>, gone: &[usize], size: f32) -> (Vec<ThingId>, Vec<ThingId>) {
        self.face(id);
        self.pour_out(id);
        let (before, pins) = (grid.units(), self.pins(id, &grid));
        let mut seed = self.rng;
        let lots = grid.lumps(gone, size, || next(&mut seed));
        self.rng = seed;
        let lumps: Vec<_> = lots.iter().filter_map(|lot| self.lump(id, &grid, lot, before)).collect();
        grid.clear(gone);
        let mut left = Vec::new();
        self.partition(id, grid, before, pins, &mut left);
        (lumps, left)
    }

    /// All of a thing goes to about so many lumps, loose, each going as that part of it did.
    pub(crate) fn break_up(&mut self, id: ThingId, n: usize, vel: V) -> Vec<ThingId> {
        self.face(id);
        self.pour_out(id);
        self.let_go(id, vel.into());
        // That they are pieces is known before they have bodies: what was built into the ground is let lie there (`fit`).
        if let Some(th) = self.things.get_mut(id) { th.piece = true; }
        let mut grid = self.lattice(id);
        let (before, solid) = (grid.units(), self.solid(self.thing(id).unwrap()));
        let (mut seed, mut out) = (self.rng, Vec::new());
        if solid / n as f32 <= LUMP {
            let all: Vec<usize> = (0..grid.cells.len()).filter(|&i| grid.cells[i].left > 0).collect();
            let lots = grid.lumps(&all, crate::math::cbrt(solid / n as f32), || next(&mut seed));
            self.rng = seed;
            out.extend(lots.iter().filter_map(|lot| self.lump(id, &grid, lot, before)));
            grid.clear(&all);
        } else {
            grid.crack(n, || next(&mut seed));
            self.rng = seed;
        }
        self.partition(id, grid, before, Vec::new(), &mut out);
        for &p in &out {
            if let Some(th) = self.things.get_mut(p) { th.piece = true; }
        }
        out
    }

    /// A thing breaks across, about where this plane of its own frame goes. What it was joined to holds each end of it.
    /// None if one of them would not be worth a part of its own.
    pub(crate) fn snaps(&mut self, id: ThingId, n: V, d: f32, least: f32) -> Option<Vec<ThingId>> {
        let th = self.thing(id)?;
        let stuff = th.place.stuff;
        let two = Hull::of(&th.shape).split(n, d)?;
        if two.halves.iter().any(|h| h.0.volume < least) { return None; }
        self.face(id);
        self.pour_out(id);
        let mut grid = self.lattice(id);
        let (before, pins) = (grid.units(), self.pins(id, &grid));
        let mut seed = self.rng;
        grid.snap(n, d, || next(&mut seed));
        self.rng = seed;
        let mut out = Vec::new();
        self.partition(id, grid, before, pins, &mut out);
        self.splinters(stuff, &out);
        Some(out)
    }

    /// What is long burns where the fire is on it: from the first flame, or the first spark, it is reckoned in lengths, each as
    /// warm, as wet and as sound as it is by itself, grown together as they were.
    pub(crate) fn in_lengths(&mut self, id: ThingId) {
        let Some(th) = self.thing(id).filter(|t| self.long(t)) else { return };
        let whole = all_of(th);
        let (low, size) = (whole.0.low, whole.0.high - whole.0.low);
        let mut n = size.to_array().map(|s| (s / LENGTH).round().max(1.) as usize);
        while n.iter().product::<usize>() > LENGTHS { n = n.map(|x| (2 * x).div_ceil(3)); }
        let mut parts = vec![whole];
        for a in 0..3 {
            let mut across = V::ZERO;
            across[a] = 1.;
            for k in 1..n[a] {
                let at = low[a] + size[a] * k as f32 / n[a] as f32;
                parts = parts.into_iter().flat_map(|p| match halve(&p, across, at) { Some([x, y]) => vec![x, y], None => vec![p] }).collect();
            }
        }
        if parts.len() > 1 { self.divide(id, parts, 0, None); }
    }

    fn long(&self, th: &Thing) -> bool {
        let sides = th.shape.sides();
        2. * sides[0].max(sides[1]).max(sides[2]) > 1.5 * LENGTH && !th.spent && th.limb == 0 && !th.earth() && th.sod.is_none() && th.wall == 0. && th.vessel == 0. && th.turns == 0.
            && (crate::place::burns(&self.table, th.place.stuff) || th.cells.is_none() && crate::melts::melts(&self.table, th.place.stuff).is_some())
    }

    /// The same of all that a spark this wide touches.
    pub(crate) fn lengths_at(&mut self, at: [f32; 3], radius: f32) {
        let near = |th: &&Thing| V::from(th.nearest(at)).distance_squared(at.into()) <= radius * radius;
        let ids: Vec<ThingId> = self.things.iter().filter(|th| self.long(th)).filter(near).map(|th| th.id).collect();
        for id in ids { self.in_lengths(id); }
    }

    /// What a vessel held runs out when it breaks; what has soaked in stays in.
    fn pour_out(&mut self, id: ThingId) {
        let th = self.thing(id).unwrap();
        let soaked = self.table.get(th.place.stuff).soak * (th.place.mass + th.place.ash);
        let (more, at, vel, temp) = (th.place.water - soaked, th.pos, th.vel, th.place.mixed(&self.table).temp);
        if more > 0. { self.spill(at, vel, more, temp); }
        let th = self.things.get_mut(id).unwrap();
        th.place.water = th.place.water.min(soaked);
        (th.place.vessel, th.vessel) = (0., 0.);
    }

    /// Some voxels of a thing as a loose thing of its own, one block. It takes its share of all there was in it `before`.
    pub(crate) fn lump(&mut self, id: ThingId, grid: &Cells, which: &[usize], before: u64) -> Option<ThingId> {
        let th = self.thing(id)?;
        let units: u64 = which.iter().map(|&i| u64::from(grid.cells[i].left)).sum();
        if units == 0 { return None; }
        let (hull, mid) = grid.block(which, &th.shape)?;
        let material = th.place.part(units as f32 / before.max(1) as f32);
        let spin = th.body.map_or(V::ZERO, |b| self.bodies.spin(b).into());
        let off = V::from(rotate(th.rot, mid.into()));
        let (magnet, stiffness, hot, whole, vel) = (th.magnet, th.stiffness, V::from(th.hot) - mid, th.whole.part(mid), V::from(th.vel) + spin.cross(off));
        let spec = Spec {
            cast: Default::default(), stuff: material.stuff, shape: Shape::Hull(hull.into()), pos: (V::from(th.pos) + off).into(), rot: th.rot,
            held: false, vessel: 0., water: 0., assembly: th.assembly,
        };
        let small = (material.mass + material.ash) / self.table.get(material.stuff).density < SMALL;
        let coat = th.coat.clone();
        let child = self.things.add(&self.table, &spec, material.temp);
        let th = self.things.get_mut(child).unwrap();
        th.place = Place { area: th.shape.surface(), vessel: 0., ..material };
        th.coat_from(&coat);
        th.pushed = [0., th.place.borne(&self.table), 0.];
        (th.vel, th.whole, th.stiffness, th.hot) = (vel.into(), whole, stiffness, hot.into());
        (th.piece, th.spent) = (true, small);
        if material.charge > 0. { self.current.wake(crate::charge::Site::Body(child)); }
        if magnet != 0. { self.magnetize(child, magnet); }
        self.embody(child);
        if let Some(b) = self.thing(child).unwrap().body { self.bodies.set_spin(b, spin.into()); }
        self.things.born.push((child, id));
        Some(child)
    }
}

/// The next of the world's own numbers from 0 up to 1.
fn next(seed: &mut u32) -> f32 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 17;
    *seed ^= *seed << 5;
    (*seed >> 8) as f32 / (1u32 << 24) as f32
}

fn faceted(s: &Shape) -> Shape {
    match s {
        Shape::Rod { .. } | Shape::Ball { .. } => Shape::Hull(Hull::of(s).into()),
        s => s.clone(),
    }
}
