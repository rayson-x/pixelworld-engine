//! A plane spends work on the sections it reaches, nearest first. A cut only
//! changes the solid and its joins. Gravity, friction and impacts do the rest.
use crate::holds::Hold;
use crate::hull::{Hull, Split};
use crate::shear::Crag;
use crate::things::{rotate, Shape, Spec, ThingId};
use crate::{Event, What, World};
use rapier3d::math::Vector as V;
use std::collections::HashSet;

/// Twenty litres of solid. Smaller pieces fall once and become rubble.
pub(crate) const SMALL: f32 = 0.02;

pub(crate) fn offcut(th: &crate::things::Thing, t: &crate::stuff::Table) -> bool {
    th.piece && matches!(th.shape, Shape::Hull(_)) && (th.place.mass + th.place.ash) < SMALL * t.get(th.place.stuff).density
}

/// Steps of motion what a stroke went through hangs together as if nothing had happened, and the most that
/// further strokes through it can add up to.
pub(crate) const BEAT: u64 = 24;
const MOST: u64 = 90;
/// Metres past the reach of a stroke in which all stands as it stood until the cut lets go.
const HUSH: f32 = 3.;
/// Steps of motion the faces of a cut stay as smooth as the blade left them.
const SMOOTH: u64 = 1200;
/// How much of its going apart lifts what lies on a cut off it, and the kilograms up to which a thing goes at all that speed.
const LIFTS: f32 = 0.35;
const EASY: f32 = 400.;

/// A face a blade left on a part: which cut it is of, and its plane in the part's own frame, looking out.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cleft {
    pub cut: u32,
    pub n: V,
    pub d: f32,
    /// The step of motion up to which it is smooth.
    pub until: u64,
}

/// What a part is divided into: each its shape, its middle in the frame of the whole, and its share of the cells.
pub(crate) type Part = (Hull, V, Option<crate::cells::Cells>);

/// Two parts, the lower first, and the outline of the level face they rest on each other with.
pub(crate) type Seat = (ThingId, ThingId, Vec<V>);

/// How far a blade reaches: a disc in its plane.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reach {
    pub at: V,
    pub n: V,
    pub radius: f32,
}

impl Reach {
    pub fn new(at: V, n: V, radius: f32) -> Self { Self { at, n: n.normalize_or_zero(), radius } }

    /// As a thing sees it in its own frame.
    fn seen(&self, th: &crate::things::Thing) -> Self {
        Self { at: th.to_local(self.at.into()).into(), n: th.turned_back(self.n.into()).into(), radius: self.radius }
    }

    /// How far off a point in the plane is; nothing within the reach.
    pub fn off(&self, p: V) -> f32 { ((p - self.at).length() - self.radius).max(0.) }

    /// Whether it gets to a face in its plane, and if so how far in the nearest of it lies: nothing inside the face.
    fn meets(&self, face: &[V]) -> Option<f32> {
        let mut far = 0f32;
        for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) { far = far.max((self.at - a).dot((b - a).cross(self.n).normalize_or_zero())); }
        (far <= self.radius).then_some(far)
    }
}

/// A stroke whose cut has yet to let go.
pub(crate) struct Stroke {
    pub at: V,
    pub n: V,
    pub radius: f32,
    /// The step of the first of the strokes that fell together, and the one in which all of it lets go.
    first: u64,
    pub due: u64,
    seats: Vec<Seat>,
    crags: Vec<Crag>,
    /// Kilojoules it has over for what comes loose with others.
    left: f32,
    /// Metres a second its two sides go apart at as it lets go.
    apart: f32,
    /// The columns of water it holds apart, and which way.
    pub wet: Vec<(usize, V)>,
}

#[derive(Default, Debug, Clone, Copy)]
pub struct Cut {
    pub split: usize,
    pub snapped: usize,
    /// Full area encountered, square metres. Depth is the fraction cut in the last section.
    pub area: f32,
    pub depth: f32,
    /// Kilojoules.
    pub spent: f32,
    pub left: f32,
    /// What a slash did to the ground: metres of cut it left in it, kilograms of water it parted, square
    /// metres it mowed, and kilograms of ground it cut off, where it came out on an open side.
    pub seam: f32,
    pub water: f32,
    pub mown: f32,
    pub crag: f32,
}

impl Cut {
    /// And what the same blade did next.
    pub fn add(&mut self, next: Cut) {
        self.split += next.split;
        self.snapped += next.snapped;
        for (a, b) in [(&mut self.area, next.area), (&mut self.spent, next.spent), (&mut self.seam, next.seam), (&mut self.water, next.water), (&mut self.mown, next.mown), (&mut self.crag, next.crag)] { *a += b; }
        self.depth = if next.area > 0. { next.depth } else { self.depth };
        self.left = next.left;
    }
}

#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Notch {
    pub id: ThingId,
    // In the thing's own frame, so the wound moves with it.
    pub(crate) normal: V,
    pub(crate) distance: f32,
    area: f32,
    depth: f32,
}

impl World {
    pub fn stiffen(&mut self, id: ThingId, factor: f32) -> bool {
        let Some(th) = self.things.get_mut(id) else { return false };
        th.stiffness = factor.max(0.);
        true
    }

    pub fn rigidity(&self, id: ThingId) -> f32 {
        let Some(th) = self.thing(id) else { return 0. };
        let p = &th.place;
        // What freezes in the pores makes the section brittle.
        let frozen = (-p.temp / 20.).clamp(0., 1.) * p.wet(&self.table).min(1.);
        self.table.get(p.stuff).rigidity * th.stiffness * th.sound() * (1. - 0.6 * frozen)
    }

    pub fn cut(&mut self, at: [f32; 3], normal: [f32; 3], radius: f32, kj: f32) -> Cut {
        let (out, seats) = self.part(Reach::new(at.into(), normal.into(), radius), kj, 0, None);
        if !seats.is_empty() { self.bedding(seats); }
        out
    }

    /// `until`: the step up to which what is cut hangs together all the same. 0: it lets go at once. `among`: only these.
    fn part(&mut self, reach: Reach, kj: f32, until: u64, among: Option<&HashSet<ThingId>>) -> (Cut, Vec<Seat>) {
        self.begin();
        let mut out = Cut { left: kj.max(0.), ..Cut::default() };
        let (at, n, radius) = (reach.at.to_array(), reach.n, reach.radius);
        let mut faces = Vec::new();
        if n == V::ZERO || radius <= 0. || out.left == 0. {
            return (out, faces);
        }
        self.cuts += 1;
        let ours = |id: &ThingId| among.is_none_or(|a| a.contains(id));
        // The plane in a thing's own frame, if the blade gets to it.
        let meets = |th: &crate::things::Thing| {
            let (p, local, half) = (V::from(th.to_local(at)), V::from(th.turned_back(n.into())), V::from(th.shape.half()));
            let d = p.dot(local);
            (d.abs() < half.dot(local.abs()) - 1e-5 && (p.abs() - half).max(V::ZERO).length() <= radius).then_some((p, local, d))
        };
        let wounds: Vec<ThingId> = self.things.moving().filter(|t| t.limb > 0 && ours(&t.id) && meets(t).is_some()).map(|t| t.id).collect();
        let reached = |th: &crate::things::Thing| meets(th).filter(|_| !th.spent && th.limb == 0 && ours(&th.id));
        let hollow: Vec<_> = self.things.iter().filter(|t| t.wall > 0. && reached(t).is_some()).map(|t| t.id).collect();
        for id in hollow { self.unfold(id); }
        self.wound(&wounds);
        let mut hits = Vec::new();
        for th in self.things.iter() {
            let Some((_, local, d)) = reached(th) else { continue };
            let Some(mut split) = Hull::of(&th.shape).split(local, d) else { continue };
            if let Some(cells) = &th.cells {
                split.area = cells.section(&th.shape, &split.section);
                if split.area <= 1e-8 { continue; }
            }
            if let Some(far) = reach.seen(th).meets(&split.section) { hits.push((far, th.id, local, d, split)); }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, id, normal, distance, split) in hits {
            if out.left <= 0. {
                break;
            }
            let area = split.area;
            let mark = self.notches.iter().position(|q| {
                q.id == id
                    && (normal * q.normal.dot(normal) - q.normal).length() < 0.001
                    && (distance - q.distance * q.normal.dot(normal)).abs() < 0.001
            });
            let before = mark.map_or(0., |i| self.notches.swap_remove(i).depth);
            let full = area * self.rigidity(id);
            let need = (1. - before) * full;
            let spent = out.left.min(need);
            out.area += area;
            out.spent += spent;
            out.left -= spent;
            // Fracture and friction end up as heat in the two faces.
            self.things.get_mut(id).unwrap().place.add_heat(&self.table, spent);
            if spent + 1e-6 < need {
                out.depth = before + spent / full;
                self.notches.push(Notch { id, normal, distance, area, depth: out.depth });
                self.holds.notify(id, crate::holds::Change::Connection);
                break;
            }
            out.depth = 1.;
            out.split += 1;
            out.snapped += self.separate(id, split, until, &mut faces);
        }
        self.cut_knots(&reach, &mut out);
        // A plane can pass exactly through a seam and miss both solids. A shim too small to be cut goes with the side
        // its middle is on.
        let mut regroup = Vec::new();
        for k in 0..self.holds.list.len() {
            if out.left <= 0. {
                break;
            }
            let h = self.holds.list[k];
            if h.broken || !ours(&h.a) {
                continue;
            }
            let Some(b) = h.b else { continue };
            let (Some(a), Some(other)) = (self.thing(h.a), self.thing(b)) else { continue };
            let point = a.to_world(h.on_a);
            let offset = V::from(point) - V::from(at);
            let shim = [a, other].iter().any(|t| t.spent && meets(t).is_some());
            if !shim && (offset.dot(n).abs() > crate::holds::MARGIN || reach.off(point.into()) > crate::holds::MARGIN) {
                continue;
            }
            let signed = |pos: [f32; 3]| (V::from(pos) - V::from(at)).dot(n);
            if signed(a.pos) * signed(other.pos) >= 0. {
                continue;
            }
            let cost = h.area * self.rigidity(h.a).min(self.rigidity(b));
            let spent = cost.min(out.left);
            out.spent += spent;
            out.left -= spent;
            out.area += h.area;
            out.depth = if cost > 0. { spent / cost } else { 1. };
            let (stuff, free) = (a.place.stuff, a.free);
            let strength = self.holds.strength(k, &self.things, &self.ground, &self.table);
            for id in [h.a, b] {
                self.things.get_mut(id).unwrap().place.add_heat(&self.table, spent * 0.5);
            }
            if until > 0 && spent >= cost {
                self.holds.list[k].until = until;
                out.snapped += 1;
                continue;
            }
            self.holds.sever(k, out.depth);
            if spent < cost {
                break;
            }
            if free {
                regroup.extend(self.moves_with(h.a));
            }
            out.snapped += 1;
            self.events.push(Event { what: What::Snap, at: point, size: strength / 3., stuff });
        }
        regroup.sort_unstable();
        regroup.dedup();
        self.regroup(&regroup);
        if out.split + out.snapped > 0 {
            self.settle();
        }
        (out, faces)
    }

    /// A stroke of a blade that goes on after it is through. It pushes nothing. What it cut hangs together for
    /// a beat, and the ground it went through shows no more than a line (`score`). Then the cut lets go, and
    /// what lies on it goes where its own weight takes it on a face as smooth as that: aslant it slides off,
    /// level it stays until something touches it. Strokes that fall into the beat of another let go with it.
    pub fn slash(&mut self, at: [f32; 3], normal: [f32; 3], radius: f32, kj: f32) -> Cut { self.stroke(at, normal, radius, kj, BEAT, 0.) }

    /// The same with a beat of so many steps of motion, after which its two sides go apart at so many metres a second.
    pub(crate) fn stroke(&mut self, at: [f32; 3], normal: [f32; 3], radius: f32, kj: f32, beat: u64, apart: f32) -> Cut {
        let reach = Reach::new(at.into(), normal.into(), radius);
        let n = reach.n;
        if n == V::ZERO || !(radius > 0.) {
            return Cut { left: kj, ..Cut::default() };
        }
        let now = self.steps;
        let near = |s: &Stroke| s.due > now && (s.at - V::from(at)).length() < s.radius + radius;
        let first = self.strokes.iter().filter(|s| near(s)).map(|s| s.first).min().unwrap_or(now);
        let due = (now + beat).min(first + MOST).max(now + 1);
        let mut waits = Vec::new();
        for s in self.strokes.iter_mut().filter(|s| near(s)) { waits.push(std::mem::replace(&mut s.due, due)); }
        // What those cut goes when they go.
        for h in self.holds.list.iter_mut().filter(|h| h.until > 0 && !h.broken && waits.contains(&h.until)) { h.until = due; }
        self.holds.hush.push((at.into(), radius + HUSH));
        let (mut out, seats) = self.part(reach, kj, due, None);
        let wet = self.score(at.into(), n, radius, &mut out);
        let crags = self.overhang(at.into(), n, radius, &mut out);
        self.strokes.push(Stroke { at: at.into(), n, radius, first, due, seats, crags, left: out.left, apart, wet });
        out
    }

    /// What was cut a beat ago lets go.
    pub(crate) fn part_ways(&mut self) {
        let _work = crate::trace::work(crate::trace::Breaking, "part_ways", 0);
        if self.strokes.is_empty() {
            return;
        }
        let now = self.steps;
        let (done, wait): (Vec<_>, Vec<_>) = std::mem::take(&mut self.strokes).into_iter().partition(|s| s.due <= now);
        self.strokes = wait;
        self.holds.hush = self.strokes.iter().map(|s| (s.at, s.radius + HUSH)).collect();
        for k in 0..self.strokes.len() {
            let wet = std::mem::take(&mut self.strokes[k].wet);
            self.hold_apart(&wet);
            self.strokes[k].wet = wet;
        }
        if done.is_empty() {
            return;
        }
        self.ground.land.seams.turn += done.iter().any(|s| !s.wet.is_empty()) as u32;
        let mut loose = Vec::new();
        for k in 0..self.holds.list.len() {
            let h = self.holds.list[k];
            if h.broken || h.until == 0 || h.until > now {
                continue;
            }
            if self.thing(h.a).is_some_and(|t| t.free) {
                loose.extend(self.moves_with(h.a));
            }
            self.holds.sever(k, 1.);
        }
        loose.sort_unstable();
        loose.dedup();
        self.regroup(&loose);
        self.settle();
        let flurry: Vec<_> = done.iter().map(|s| (Reach::new(s.at, s.n, s.radius), s.left)).collect();
        let apart: Vec<_> = flurry.iter().zip(&done).filter(|(_, s)| s.apart > 0.).map(|(f, s)| (f.0, s.apart)).collect();
        let mut fresh = Vec::new();
        for s in done {
            if !s.seats.is_empty() { self.bedding(s.seats); }
            fresh.extend(self.loosen(s.crags, s.at, s.n));
        }
        // The ground one of them cut off is cut by the others as well.
        if flurry.len() > 1 && !fresh.is_empty() { self.part_blocks(fresh, &flurry); }
        if !apart.is_empty() { self.go_apart(&apart); }
    }

    /// Every one of these strokes sets what is loose on either side of it going: off its plane, and down it where it lies
    /// on it. All seams open alike, so what has more of them between itself and the middle goes faster; what is heavy
    /// takes its time.
    fn go_apart(&mut self, strokes: &[(Reach, f32)]) {
        // Once for all that moves as one.
        let loose: Vec<_> = self.things.iter().filter(|th| th.free).filter_map(|th| Some((th.id, th.body?)))
            .filter(|&(id, b)| self.bodies.members(b).first() == Some(&id)).map(|(_, b)| b).collect();
        for b in loose {
            let (mid, heft) = (self.bodies.centre(b), self.bodies.heft(b));
            let (mut way, mut of) = (V::ZERO, 0f32);
            for &(reach, fast) in strokes {
                let from = mid - reach.at;
                let off = from.dot(reach.n);
                if (from - reach.n * off).length() > reach.radius || off.abs() > reach.radius { continue; }
                let out = reach.n * off.signum();
                let down = if out.y > 0. { (out * out.y - V::Y).normalize_or_zero() * (1. - out.y * out.y).sqrt() } else { V::ZERO };
                way += (out * if out.y > 0. { LIFTS } else { 1. } + down) * fast;
                of += 1.;
            }
            if of == 0. { continue; }
            let slow = (EASY / heft.max(1.)).powf(1. / 3.).clamp(0.3, 1.);
            let was = self.bodies.going(b);
            self.bodies.launch(b, was + way * ((2. / of).min(1.) * slow));
        }
    }

    /// Blocks that have just come out of the ground, each with the way up of the cut it lies on, go apart along all these
    /// strokes: what is left of each slides like the whole of it would.
    fn part_blocks(&mut self, blocks: Vec<(ThingId, V)>, strokes: &[(Reach, f32)]) {
        let mut lies: std::collections::HashMap<ThingId, V> = blocks.into_iter().collect();
        for &(reach, kj) in strokes {
            let (those, seen) = (lies.keys().copied().collect(), self.things.born.len());
            self.part(reach, kj, 0, Some(&those));
            for k in seen..self.things.born.len() {
                let (id, of) = self.things.born[k];
                let Some(&n) = lies.get(&of) else { continue };
                lies.insert(id, n);
                if let Some(b) = self.things.get(id).and_then(|th| th.body) { self.bodies.hew(b, n, self.bodies.after(crate::shear::CLEAR)); }
            }
        }
    }

    /// What is hollow, as its walls: one behind each face, joined to each other, and each to what the whole was
    /// joined to there. For whatever goes through it, which works on what is solid all through. It stands as
    /// it stood.
    pub(crate) fn unfold(&mut self, id: ThingId) {
        let Some(th) = self.thing(id).filter(|t| t.wall > 0.) else { return };
        let walls = Hull::of(&th.shape).walls(th.wall).0;
        self.divide(id, walls.into_iter().map(|(h, at)| (h, at, None)).collect(), 0, None);
    }

    /// A thing in several parts, which stand or move as it did: joined to each other, and to all it was joined to.
    /// `out`: so many of the last of them are joined to nothing. `off`: the others are torn off what it was joined to,
    /// and go at that speed.
    pub(crate) fn divide(&mut self, id: ThingId, parts: Vec<Part>, out: usize, off: Option<V>) -> Vec<ThingId> {
        self.divide_down_to(SMALL, id, parts, out, off)
    }

    /// The same, where a part goes on as a thing down to `least` cubic metres.
    pub(crate) fn divide_down_to(&mut self, least: f32, id: ThingId, parts: Vec<Part>, out: usize, off: Option<V>) -> Vec<ThingId> {
        let th = self.things.track_motion(id).unwrap();
        let (free, origin) = (th.free, th.whole.at);
        if let Some(vel) = off { (th.free, th.vel) = (true, vel.into()); }
        let joins: Vec<_> = self.holds.of(id).iter().map(|&k| self.holds.list[k]).filter(|h| !h.broken).collect();
        let mut group = if free { self.moves_with(id) } else { Vec::new() };
        let parts = self.pieces(id, parts, true, least, None);
        let left = &parts[..parts.len() - out];
        if off.is_none() {
            for h in joins { self.restore_hold(h, id, origin, left, true); }
        }
        for (i, &a) in left.iter().enumerate() {
            for &b in &left[..i] {
                self.holds.rejoin(self.things.get(a).unwrap(), self.things.get(b), &self.ground);
                self.holds.fuse(a, b);
            }
        }
        if free || off.is_some() {
            group.extend(left);
            self.regroup(&group);
        }
        self.holds.notify(id, crate::holds::Change::Connection);
        parts
    }

    /// Share the old place, including burnt material, absorbed water, heat and charge.
    /// The shift of each centre carries both its texture and its old velocity.
    /// `least`: cubic metres of solid a part needs to go on as a thing. `cut`: the plane that made two of it, in its own
    /// frame, the first part under it.
    pub(crate) fn pieces(&mut self, id: ThingId, parts: Vec<Part>, seated: bool, least: f32, cut: Option<(V, f32)>) -> Vec<ThingId> {
        let th = self.thing(id).unwrap();
        let (mut p, rot, mid, vel, whole, assembly, free, stiffness, hot, piece) =
            (th.place, th.rot, th.pos, th.vel, th.whole.clone(), th.assembly, th.free, th.stiffness, th.hot, th.piece);
        let coat = th.coat.clone();
        let spin = th.body.map_or([0.; 3], |b| self.bodies.spin(b));
        let s = self.table.get(p.stuff);
        let density = s.density;
        let spill = (p.water - s.soak * (p.mass + p.ash)).max(0.);
        p.water -= spill;
        p.vessel = 0.;
        let volume = parts.iter().map(|p| p.0.volume).sum::<f32>();
        // A drilled parent divides its remaining material on the original
        // lattice. A pair of solid hull volumes would fill the old hole.
        let units = th.cells.as_ref().map_or(0, |g| g.units());
        let marks: Vec<_> = self.notches.iter().copied().filter(|q| q.id == id).collect();
        // The children, not the ground, inherit this charge.
        let magnet = th.magnet;
        let clefts = th.clefts.clone();
        let (number, smooth) = (self.cuts, self.bodies.after(SMOOTH));
        // A clod in parts is so many clods, which share its kilograms to the last.
        let sod = th.sod.clone();
        let whole_kg = th.cells.as_ref().and_then(|g| g.exact()).unwrap_or(f64::from(p.mass));
        let (mut rest, last) = (whole_kg, parts.len().saturating_sub(1));
        let turf = self.things.get_mut(id).unwrap().turf.take();
        self.things.get_mut(id).unwrap().place.charge = 0.;
        let pressure = self.holds.pressure.get(id as usize).copied().unwrap_or_default();
        let strain = self.holds.strain.get(id as usize).copied().unwrap_or_default();
        let load = self.holds.load.get(id as usize).copied().unwrap_or_default();
        let reserve = self.holds.reserve.get(id as usize).copied().unwrap_or_default();
        let ties = self.untied(id);
        self.end(id);
        let mut children = Vec::new();
        for (side, (h, mut shift, mut grid)) in parts.into_iter().enumerate() {
            let share = match &grid {
                Some(g) if units > 0 => g.units() as f32 / units as f32,
                _ => h.volume / volume,
            };
            if grid.is_some() && share == 0. { continue; }
            let mut shape = Shape::Hull(h.into());
            if let Some((left, by)) = grid.as_mut().and_then(|g| g.fit(&shape)) {
                (shape, shift) = (left, shift + by);
            }
            let solid = (p.mass + p.ash) * share / density;
            let small = solid < least;
            let offset = V::from(rotate(rot, shift.into()));
            let pos = (V::from(mid) + offset).into();
            let spec = Spec { cast: Default::default(), stuff: p.stuff, shape, pos, rot, held: !free && (seated || !small), vessel: 0., water: 0., assembly };
            let child = self.things.add(&self.table, &spec, p.temp);
            self.holds.inherit(child, reserve);
            if self.holds.strain.len() <= child as usize {
                self.holds.strain.resize(child as usize + 1, 0.);
                self.holds.load.resize(child as usize + 1, 0.);
            }
            if self.holds.pressure.len() <= child as usize { self.holds.pressure.resize(child as usize + 1, 0.); }
            self.holds.pressure[child as usize] = pressure;
            self.holds.strain[child as usize] = strain;
            self.holds.load[child as usize] = load;
            let th = self.things.get_mut(child).unwrap();
            th.place = crate::place::Place { area: th.shape.surface(), vessel: p.vessel, ..p.part(share) };
            th.pushed = [0., th.place.borne(&self.table), 0.];
            th.vel = (V::from(vel) + V::from(spin).cross(offset)).into();
            th.piece = piece || small;
            th.spent = small;
            if small && !seated {
                self.events.push(Event { what: What::Shatter, at: pos, size: th.mass() / crate::BUCKET, stuff: p.stuff });
            }
            th.whole = whole.part(shift);
            if let Some(mut g) = grid.filter(|_| units > 0) {
                g.rebuild(&th.shape, &th.whole, &mut self.cell_cost);
                th.cells = Some(Box::new(g));
            }
            // What came out of the ground stays that ground to look at, however it breaks.
            if th.cells.is_some() { th.sod = sod.clone(); }
            if let (Some(sod), Shape::Hull(h)) = (sod.as_ref().filter(|s| s.top.is_some()), th.shape.clone()) {
                let kg = if side == last { rest } else { whole_kg * f64::from(share) };
                rest -= kg;
                th.place.mass = kg as f32;
                th.cells = Some(Box::new(crate::cells::Cells::clod(&h, kg)));
                th.sod = Some(sod.clone());
            }
            th.stiffness = stiffness;
            th.coat_from(&coat);
            th.hot = (V::from(hot) - shift).into();
            th.clefts = clefts.iter().map(|c| Cleft { d: c.d - shift.dot(c.n), ..*c }).collect();
            if let Some((n, d)) = cut {
                let out = if side == 0 { 1. } else { -1. };
                th.clefts.push(Cleft { cut: number, n: n * out, d: (d - shift.dot(n)) * out, until: smooth });
            }
            for q in &marks {
                let distance = q.distance - shift.dot(q.normal);
                if let Some(cut) = Hull::of(&th.shape).split(q.normal, distance) {
                    self.notches.push(Notch { id: child, distance, area: cut.area, ..*q });
                }
            }
            if th.place.charge > 0. {
                self.current.wake(crate::charge::Site::Body(child));
            }
            if magnet != 0. {
                self.magnetize(child, magnet);
            }
            self.embody(child);
            if free {
                let b = self.thing(child).unwrap().body.unwrap();
                self.bodies.set_spin(b, spin);
            }
            self.things.born.push((child, id));
            children.push(child);
        }
        if spill > 0. {
            self.spill(mid, vel, spill, p.mixed(&self.table).temp);
        }
        self.share_turf(turf, mid, rot, whole.at, &children);
        self.tie_on(ties, id, &children);
        children
    }

    /// Reuse an untouched join exactly. Sampling a box and clipping a
    /// polyhedron can otherwise give two areas for the same old face.
    pub(crate) fn restore_hold(&mut self, mut h: crate::holds::Hold, id: ThingId, origin: [f32; 3], parts: &[ThingId], seated: bool) -> bool {
        let other = if h.a == id { h.b } else { Some(h.a) }.and_then(|i| self.things.get(i));
        // A pin that already belonged to one cluster follows its cell
        // through the next plane cut. Do not rejoin across the empty part.
        if parts.iter().any(|&part| self.thing(part).is_some_and(|a| a.cells.is_some())) {
            for &part in parts {
                let a = self.thing(part).unwrap();
                if a.spent && !seated { continue; }
                let Some(cells) = &a.cells else { continue };
                let Shape::Hull(shape) = &a.shape else { continue };
                let at = if h.a == id {
                    V::from(h.on_a) + V::from(origin) - V::from(a.whole.at)
                } else {
                    V::from(a.to_local(self.thing(h.a).unwrap().to_world(h.on_a)))
                };
                if cells.cells[cells.at(at)].left == 0 || !shape.contains(at, 0.002) { continue; }
                if h.a == id { h.a = part; h.on_a = at.into(); } else { h.b = Some(part); }
                self.holds.link(h);
                return true;
            }
            return false;
        }
        if let Some(b) = other {
            for &part in parts {
                let a = self.things.get(part).unwrap();
                if a.spent && !seated { continue; }
                let Shape::Hull(shape) = &a.shape else { continue };
                let centre = V::from(a.to_local(b.pos));
                let uncut = shape.faces.iter().all(|face| {
                    let n = crate::hull::area_vector(face).normalize_or_zero();
                    let old = n.dot(face[0] + V::from(a.whole.at));
                    if old + 1e-4 >= n.abs().dot(a.whole.half.into()) { return true; }
                    let world = rotate(a.rot, n.into());
                    let reach = V::from(b.turned_back(world)).abs().dot(b.shape.half().into());
                    n.dot(centre - face[0]) + reach <= 1e-5
                });
                if uncut {
                    if h.a == id {
                        h.a = part;
                        h.on_a = (V::from(h.on_a) + V::from(origin) - V::from(a.whole.at)).into();
                    } else {
                        h.b = Some(part);
                    }
                    self.holds.link(h);
                    return true;
                }
            }
        }
        let mut kept = false;
        for &part in parts {
            let a = self.things.get(part).unwrap();
            if a.spent && !seated { continue; }
            if self.holds.rejoin(a, other, &self.ground) {
                self.holds.like(part, other.map(|b| b.id), &h);
                kept = true;
            }
        }
        kept
    }

    fn separate(&mut self, id: ThingId, split: Split, until: u64, faces: &mut Vec<Seat>) -> usize {
        let joins: Vec<_> = self.holds.of(id).iter().copied().filter(|&k| !self.holds.list[k].broken).map(|k| self.holds.list[k]).collect();
        let free = self.thing(id).unwrap().free;
        let mut lot = if free { self.moves_with(id) } else { Vec::new() };
        // Two freshly cut faces fit exactly, even where a rigid solver
        // only needs a few of them to balance the weight above.
        let th = self.thing(id).unwrap();
        let origin = th.whole.at;
        let face = split.section.iter().copied().sum::<V>() / split.section.len() as f32;
        let at = th.to_world(face.into());
        let normal = crate::hull::area_vector(&split.section).normalize_or_zero();
        let th_rot = th.rot;
        let up = rotate(th_rot, normal.into())[1];
        // A thin slice pinched between two faces is still a shim until
        // the join to its neighbour goes. It cannot be cut any further.
        let seated = up.abs() > 0.9999 && !free && !joins.is_empty();
        let points = if seated { split.section.iter().map(|v| V::from(th.to_world((*v).into()))).collect() } else { Vec::new() };
        let grids = th.cells.as_ref().filter(|_| !th.is_clod()).map_or([None, None], |g| g.divide(&th.shape, normal, face, [split.halves[0].1, split.halves[1].1]).map(Some));
        let plane = (normal, normal.dot(face));
        let spots: Vec<[f32; 3]> = joins.iter().map(|h| self.thing(h.a).unwrap().to_world(h.on_a)).collect();
        let halves = split.halves.into_iter().zip(grids).map(|((h, at), g)| (h, at, g)).collect();
        let children = self.pieces(id, halves, seated || until > 0, SMALL, Some(plane));
        if up.abs() > 0.9999 && children.len() == 2 {
            let (a, b) = if up > 0. { (children[0], children[1]) } else { (children[1], children[0]) };
            if seated { faces.push((a, b, points)); }
            self.bearing.rest(self.things.get(a).unwrap(), self.things.get(b).unwrap(), at, split.area);
        }
        let mut severed = 0;
        for (mut h, spot) in joins.into_iter().zip(spots) {
            if self.restore_hold(h, id, origin, &children, seated || until > 0) {
                continue;
            }
            severed += 1;
            // The cut took what the join was: it goes with the cut, not before.
            let off = |c: ThingId| crate::terrain::off(self.thing(c).unwrap(), spot);
            if let Some(near) = children.iter().copied().filter(|_| until > 0).min_by(|&a, &b| off(a).total_cmp(&off(b))) {
                if h.a == id { (h.a, h.on_a) = (near, self.thing(near).unwrap().to_local(spot)); } else { h.b = Some(near); }
                h.until = until;
                self.holds.link(h);
            }
        }
        if let ([a, b], true) = (&children[..], until > 0) {
            let (one, out) = (self.thing(*a).unwrap(), V::from(rotate(th_rot, normal.into())));
            let area = split.area;
            self.holds.link(Hold {
                a: *a, b: Some(*b), area, at, on_a: one.to_local(at), face: normal.into(),
                a_on_b: area * (-out.y).max(0.), b_on_a: area * out.y.max(0.), spread: crate::holds::spread(&split.section), broken: false, gave: false, one: false, until, met: 0,
            });
        }
        if free {
            lot.extend(children);
            self.regroup(&lot);
        }
        self.holds.notify(id, crate::holds::Change::Connection);
        severed
    }

    /// A blow can also finish a notch, including one in a loose part.
    pub(crate) fn open_notch(&mut self, id: ThingId, impulse: f32) -> bool {
        let Some(q) =
            self.notches.iter().filter(|q| q.id == id).min_by(|a, b| (a.area * (1. - a.depth)).total_cmp(&(b.area * (1. - b.depth)))).copied()
        else {
            return false;
        };
        let th = self.thing(id).unwrap();
        let grip = q.area * (1. - q.depth) * self.table.get(th.place.stuff).strong * th.sound();
        if impulse < 1000. * grip * crate::breaks::KNOCK {
            return false;
        }
        let Some(split) = Hull::of(&th.shape).split(q.normal, q.distance) else { return false };
        self.events.push(Event { what: What::Snap, at: th.to_world((q.normal * q.distance).into()), size: grip / 3., stuff: th.place.stuff });
        self.separate(id, split, 0, &mut Vec::new());
        true
    }

    /// The uncut section still has to transmit the load, with the same lever rule as a join.
    pub(crate) fn try_notches(&mut self) {
        let mut worst = 1.;
        let mut broken = None;
        for q in &self.notches {
            let Some(th) = self.thing(q.id).filter(|t| !t.free && !self.holds.hushed(t.pos)) else { continue };
            let strong = self.table.get(th.place.stuff).strong * th.sound();
            let ix = q.id as usize;
            let n = V::from(rotate(th.rot, q.normal.into()));
            let load = self.holds.load[ix];
            let [pressed, x, z] = self.pressed.get(ix).copied().unwrap_or_default();
            let centre = V::from(th.pos);
            let section = centre + n * q.distance;
            // Count the moment of a loose weight where it lies on the beam.
            let moment =
                V::new(x - pressed * section.x, 0., z - pressed * section.z) + (centre - section) * V::new(1., 0., 1.) * (load - pressed);
            let ratio = load.max(moment.length() / q.area.sqrt()) / (strong * q.area * (1. - q.depth)).max(1e-6);
            self.holds.strain[ix] = self.holds.strain[ix].max(ratio);
            if ratio > worst {
                worst = ratio;
                broken = Some(*q);
            }
        }
        if let Some(q) = broken {
            let th = self.thing(q.id).unwrap();
            if let Some(split) = Hull::of(&th.shape).split(q.normal, q.distance) {
                self.events.push(Event {
                    what: What::Snap,
                    at: th.to_world((q.normal * q.distance).into()),
                    size: q.area * (1. - q.depth) * self.table.get(th.place.stuff).strong * th.sound() / 3.,
                    stuff: th.place.stuff,
                });
                self.separate(q.id, split, 0, &mut Vec::new());
            }
        }
    }
}
