//! Things: the separate bodies of the world. A plank, a rock, a trough, a tree trunk, an animal.
//! A thing is a place (so every rule of `place` acts on it exactly as on the ground) that also has a shape
//! and a position, and can move.

use crate::bodies::Body;
use crate::hull::Hull;
use crate::place::Place;
use crate::stuff::{StuffId, Table};
use rapier3d::math::Vector as V;
use std::sync::Arc;

pub type ThingId = u32;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Shape {
    Hull(#[serde(with = "crate::stow::shared")] Arc<Hull>),
    /// Half the length along each of its own axes.
    Box { half: [f32; 3] },
    Ball { r: f32 },
    /// A cylinder along its own y axis.
    Rod { r: f32, half: f32 },
}

impl Shape {
    /// The name a scene has for it.
    pub fn name(&self) -> &'static str {
        match self {
            Shape::Hull(_) => "hull",
            Shape::Box { .. } => "box",
            Shape::Ball { .. } => "ball",
            Shape::Rod { .. } => "rod",
        }
    }

    pub fn volume(&self) -> f32 {
        match *self {
            Shape::Hull(ref h) => h.volume,
            Shape::Box { half } => 8.0 * half[0] * half[1] * half[2],
            Shape::Ball { r } => 4.0 / 3.0 * std::f32::consts::PI * r * r * r,
            Shape::Rod { r, half } => std::f32::consts::PI * r * r * 2.0 * half,
        }
    }

    pub fn surface(&self) -> f32 {
        match *self {
            Shape::Hull(ref h) => h.surface,
            Shape::Box { half } => 8.0 * (half[0] * half[1] + half[1] * half[2] + half[0] * half[2]),
            Shape::Ball { r } => 4.0 * std::f32::consts::PI * r * r,
            Shape::Rod { r, half } => 2.0 * std::f32::consts::PI * r * (r + 2.0 * half),
        }
    }

    /// Half the size of the box that just holds it, along its own axes.
    pub fn half(&self) -> [f32; 3] {
        match *self {
            Shape::Hull(ref h) => h.half,
            Shape::Box { half } => half,
            Shape::Ball { r } => [r, r, r],
            Shape::Rod { r, half } => [r, half, r],
        }
    }

    /// The two corners of the box that just holds it, along its own axes.
    pub fn span(&self) -> (V, V) {
        match *self {
            Shape::Hull(ref h) => (h.low, h.high),
            _ => (-V::from(self.half()), self.half().into()),
        }
    }

    /// Half its length along each of its own axes.
    pub fn sides(&self) -> [f32; 3] {
        match *self {
            Shape::Hull(ref h) => (0.5 * (h.high - h.low)).into(),
            _ => self.half(),
        }
    }

    /// Square metres it shows along each of its own axes, a rod or a ball as much as the box round it.
    pub(crate) fn fronts(&self) -> [f32; 3] {
        let [x, y, z] = self.half();
        match *self {
            Shape::Hull(ref h) => h.fronts(),
            _ => [4. * y * z, 4. * x * z, 4. * x * y],
        }
    }

    /// The radius of the ball that just holds it.
    pub fn reach(&self) -> f32 {
        let h = self.half();
        (h[0] * h[0] + h[1] * h[1] + h[2] * h[2]).sqrt()
    }

    /// How much of its bounding box's faces are really surface: a round thing touches with less than a box.
    pub fn round(&self) -> f32 {
        match self {
            Shape::Box { .. } | Shape::Hull(_) => 1.0,
            Shape::Rod { .. } => 0.8,
            Shape::Ball { .. } => 0.5,
        }
    }
}

/// How a thing is made when it is no plain solid box, ball or rod.
#[derive(Clone, Debug)]
pub struct Cast {
    /// What is left of the width of a box or a rod at its top, along x and along z, 0..1: 0 along one is a
    /// ridge, along both a point. For a rod the first counts.
    pub top: [f32; 2],
    /// Metres its walls are thick when it is hollow: a room, a bell, a hull of planks. 0: solid.
    pub wall: f32,
    /// The points a convex block is wrapped round, in its own frame. None: the shape is as it says.
    pub hull: Vec<V>,
}

impl Default for Cast {
    fn default() -> Cast {
        Cast { top: [1.; 2], wall: 0., hull: Vec::new() }
    }
}

impl Cast {
    /// The shape it gives, about its centre of mass. Nothing: a plain shape.
    fn form(&self, shape: &Shape) -> Option<Form> {
        let (hull, at) = if !self.hull.is_empty() {
            Hull::around(&self.hull)?
        } else {
            let top = match shape {
                Shape::Box { .. } => self.top,
                Shape::Rod { .. } => [self.top[0]; 2],
                _ => return None,
            };
            if top.iter().all(|&t| t >= 1.) {
                return None;
            }
            Hull::tapered(shape, top)
        };
        Some(Form { top: self.top.map(|t| t.clamp(0., 1.)), hull: hull.into(), at })
    }
}

/// What an unbroken thing was made as, when it was no plain box, ball or rod.
#[derive(Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Form {
    /// See `Cast::top`.
    pub top: [f32; 2],
    /// Its shape about its centre of mass, and where that lies in the scene's frame for it.
    #[serde(with = "crate::stow::shared")]
    pub hull: Arc<Hull>,
    pub at: V,
}

/// What a scene says about a thing it places.
#[derive(Clone, Debug)]
pub struct Spec {
    pub stuff: StuffId,
    pub shape: Shape,
    pub cast: Cast,
    /// The middle of the box that just holds it. Of a piece, its centre of mass.
    pub pos: [f32; 3],
    /// Rotation as a quaternion, x y z w.
    pub rot: [f32; 4],
    /// True: joined at the start to whatever it touches. False: loose from the start.
    pub held: bool,
    /// Cubic metres of liquid it can carry. Zero: not a vessel.
    pub vessel: f32,
    /// How wet it starts, or how full if it is a vessel, 0..1.
    pub water: f32,
    /// 0: built into the world, it joins the ground and whatever else is built in. Otherwise the number of
    /// the assembly it is a part of (a table, a cask): it joins the other parts of that one and nothing
    /// else, so the assembly is loose from the start and moves as one.
    pub assembly: u32,
}

/// Where a thing comes from. Broken, a thing is gone and its pieces are new things; each piece keeps
/// which unbroken thing it was part of and where in it, however often it breaks again.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Whole {
    /// The number the unbroken thing had. Its own, for a thing that never broke off anything.
    pub id: ThingId,
    /// What a scene calls the shape of the unbroken thing: "box", "rod", "ball" or "hull".
    #[serde(with = "crate::stow::name")]
    pub name: crate::stow::Name,
    /// Half the size of the box that just held the unbroken thing, along its own axes.
    pub half: [f32; 3],
    /// Where this thing's middle sat in the unbroken thing's own frame. A piece is born facing as what
    /// it broke off, so the two frames differ by this shift alone.
    pub at: [f32; 3],
    /// The shape of the unbroken thing, when it was no plain box, ball or rod.
    #[serde(with = "crate::stow::perhaps")]
    pub form: Option<Arc<Form>>,
}

impl Whole {
    /// Where a part of it comes from whose middle lies so far from its own.
    pub(crate) fn part(&self, shift: V) -> Whole {
        Whole { at: (V::from(self.at) + shift).into(), ..self.clone() }
    }

    /// Does this flat face of a part, given in the part's own frame, lie in the surface of the unbroken thing?
    pub fn skin(&self, face: &[V]) -> bool {
        const NEAR: f32 = 1e-3;
        let (at, half) = (V::from(self.at), V::from(self.half));
        if let Some(form) = &self.form {
            return form.hull.planes.iter().any(|&(n, d)| face.iter().all(|&p| (n.dot(p + at - form.at) - d).abs() < NEAR));
        }
        if (0..3).any(|k| [1., -1.].iter().any(|s| face.iter().all(|p| (p[k] + at[k] - s * half[k]).abs() < NEAR))) {
            return true;
        }
        let out = |p: V| match self.name {
            "rod" => crate::math::hypot(p.x, p.z) / half.x,
            "ball" => p.length() / half.x,
            _ => 0.,
        };
        // A cut through the middle has its corners on the round too, but not its own middle.
        let mid = face.iter().sum::<V>() / face.len() as f32;
        out(mid + at) > 0.95 && face.iter().all(|&p| out(p + at) > 0.98)
    }
}

/// The liquid a loose thing lies in, as the rules last found it. Motion works out from it, step by step,
/// how far under the thing is, how hard it is lifted and where it is taken.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bath {
    /// How high the liquid's surface stands, metres.
    pub top: f32,
    /// Newtons it lifts the thing with when the thing is wholly under.
    pub lift: f32,
    /// Kilograms in a cubic metre of it.
    pub dense: f32,
    /// Metres per second it runs, along x and z.
    pub run: [f32; 2],
}

#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub struct Thing {
    pub id: ThingId,
    pub whole: Whole,
    pub cells: Option<Box<crate::cells::Cells>>,
    /// The faces a blade left on it.
    pub clefts: Vec<crate::cuts::Cleft>,
    /// The ground it was, if a blade cut it out of a slope or a field tore it out.
    #[serde(with = "crate::stow::perhaps")]
    pub sod: Option<std::sync::Arc<crate::shear::Sod>>,
    /// What grows on it, if it was ground.
    pub turf: Option<Box<crate::turf::Turf>>,
    /// It is a piece of something that broke, and not itself too large to break as one. A piece stands more than the
    /// whole did, the more the smaller it is, and what breaks a small one leaves only bits.
    pub piece: bool,
    /// It has broken past holding together: it holds and bears nothing any more, falls as it is and lies as it fell (`swept`).
    pub spent: bool,
    /// See `Spec::assembly`.
    pub assembly: u32,
    /// Whose body it is a part of (`folk.rs`). 0: nobody's.
    pub limb: u32,
    pub shape: Shape,
    /// See `Cast::wall`. A piece is solid.
    pub wall: f32,
    /// Radians it has been folded by, if it is of what does not break (`bows.rs`).
    pub(crate) bowed: f32,
    pub stiffness: f32,
    /// Its centre of mass; of a plain shape, its middle.
    pub pos: [f32; 3],
    /// Where in its own frame the frame lies in which the outside has it: off its centre of mass while it is still the
    /// uneven block a scene placed.
    pub origin: [f32; 3],
    pub rot: [f32; 4],
    pub vel: [f32; 3],
    pub place: Place,
    /// Remanence along local y, signed turns of wire and charge moved in the last tick.
    pub magnet: f32,
    pub turns: f32,
    pub current: f32,
    /// Litres it can carry when upright.
    pub vessel: f32,
    /// How the water it carries lies.
    pub sway: crate::vessel::Sway,
    /// False while it stands: joined, through whatever it is joined to, to the ground. True once it is
    /// loose; then it moves, as one with whatever it is still joined to.
    pub free: bool,
    /// It moved in the last step.
    pub moved: bool,
    /// How much of it is under water, 0..1.
    pub sunk: f32,
    /// Square metres of it the sky sees: where sun and rain land on it.
    pub sky: f32,
    /// Kilograms of water running down it: they came faster than it soaks them up.
    pub(crate) film: f32,
    /// Newtons independent of velocity: what it bears itself up with
    /// and, while fixed, the push of a stream.
    pub pushed: [f32; 3],
    pub(crate) wind: Option<crate::aero::Wind>,
    /// The liquid it lies in, while it is loose.
    pub bath: Option<Bath>,
    /// The point of it, in its own frame, that flames reach hardest. Once it burns, where it caught.
    pub hot: [f32; 3],
    /// Its velocity before the last step of motion: how fast it was going when it hit something.
    pub(crate) was: [f32; 3],
    /// Steps of motion to go before another knock on it is worth telling about.
    pub(crate) quiet: u8,
    #[serde(skip)]
    pub(crate) body: Option<Body>,
    /// The mass motion was last told about.
    pub(crate) weighed: f32,
    /// What its warmth leaves of its strength (`Place::firm`), as it was last weighed with.
    #[serde(skip, default = "whole")]
    pub(crate) firm: f32,
    /// How warm its outside was when it was last looked at; and how many degrees of that it lost at once just now.
    #[serde(skip)]
    pub(crate) skin: f32,
    #[serde(skip)]
    pub(crate) chill: f32,
    /// The part of it that something strewn over it keeps the air from just now.
    #[serde(skip)]
    pub(crate) covered: f32,
    /// What of a liquid clings to it (`coats.rs`).
    #[serde(skip)]
    pub coat: Option<Box<Place>>,
    /// When the rules look at it again.
    pub(crate) turn: crate::pace::Turn,
}

fn whole() -> f32 { 1. }

impl Thing {
    /// Rule 4: how much of its strength it still has, as far as it is burnt and as hot as it is.
    pub fn sound(&self) -> f32 { self.place.sound() * self.firm }

    pub fn new(t: &Table, id: ThingId, spec: &Spec, temp: f32) -> Thing {
        Self::cast(t, id, spec, temp, spec.cast.form(&spec.shape).map(Arc::new))
    }

    fn cast(t: &Table, id: ThingId, spec: &Spec, temp: f32, form: Option<Arc<Form>>) -> Thing {
        let s = t.get(spec.stuff);
        let shape = form.as_ref().map_or_else(|| spec.shape.clone(), |f| Shape::Hull(f.hull.clone()));
        let at = form.as_ref().map_or([0.; 3], |f| f.at.into());
        let half = form.as_ref().map_or_else(|| shape.half(), |f| (f.hull.high + f.at).max(-(f.hull.low + f.at)).into());
        let shift = rotate(spec.rot, at);
        // Walls are what is left of its volume after the room inside: of a vessel, or of whatever is hollow.
        let volume = shape.volume();
        let room = if spec.cast.wall > 0. {
            Hull::of(&shape).walls(spec.cast.wall).1.map_or(0., |r| r.0.volume)
        } else {
            spec.vessel.min(0.85 * volume)
        };
        let mut place = Place::of(spec.stuff, (volume - room) * s.density, shape.surface(), temp);
        place.vessel = spec.vessel * 1000.0;
        place.water = spec.water.clamp(0.0, 1.0) * place.water_room(t);
        let sway = crate::vessel::Sway { stands: place.stands(t), ..Default::default() };
        Thing {
            id,
            whole: Whole { id, name: if spec.cast.hull.is_empty() { spec.shape.name() } else { "hull" }, half, at, form },
            cells: None,
            clefts: Vec::new(),
            sod: None,
            turf: None,
            piece: false,
            spent: false,
            assembly: spec.assembly,
            limb: 0,
            shape,
            wall: spec.cast.wall,
            stiffness: 1.,
            bowed: 0.,
            pos: std::array::from_fn(|k| spec.pos[k] + shift[k]),
            origin: at.map(|x| 0. - x),
            rot: spec.rot,
            vel: [0.0; 3],
            place,
            magnet: 0.,
            turns: 0.,
            current: 0.,
            vessel: spec.vessel * 1000.0,
            sway,
            free: !spec.held,
            moved: true,
            sunk: 0.0,
            film: 0.,
            sky: 0.0,
            pushed: [0., place.borne(t), 0.],
            wind: None,
            bath: None,
            hot: [0.0; 3],
            was: [0.0; 3],
            quiet: 0,
            body: None,
            weighed: 0.0,
            firm: 1.,
            skin: temp,
            chill: 0.,
            covered: 0.,
            coat: None,
            turn: Default::default(),
        }
    }

    /// Ground a field tore out in a shape of its own (`clods`), or a part of that.
    pub fn is_clod(&self) -> bool {
        self.sod.as_ref().is_some_and(|s| s.top.is_some())
    }

    /// Kilograms, with the water it carries.
    pub fn mass(&self) -> f32 {
        self.place.mass + self.place.ash + self.place.water
    }

    /// A point given in its own frame, in the world.
    pub fn to_world(&self, local: [f32; 3]) -> [f32; 3] {
        let r = rotate(self.rot, local);
        [r[0] + self.pos[0], r[1] + self.pos[1], r[2] + self.pos[2]]
    }

    /// A point of the world, in its own frame.
    pub fn to_local(&self, world: [f32; 3]) -> [f32; 3] {
        let d = [world[0] - self.pos[0], world[1] - self.pos[1], world[2] - self.pos[2]];
        rotate([-self.rot[0], -self.rot[1], -self.rot[2], self.rot[3]], d)
    }

    /// A convex block as it was made: nothing was cut or broken off it.
    pub(crate) fn entire(&self) -> bool {
        matches!((&self.shape, &self.whole.form), (Shape::Hull(own), Some(form)) if Arc::ptr_eq(own, &form.hull))
    }

    /// Where the outside has it: there it stays, whatever is shot out of it.
    pub fn stood(&self) -> [f32; 3] {
        self.to_world(self.origin)
    }

    /// Was it folded? Then it lies outside of what it was cut from.
    pub fn folded(&self) -> bool { self.bowed > 0. }

    /// Where that place sat in the unbroken thing's own frame.
    pub fn sat(&self) -> [f32; 3] {
        (V::from(self.whole.at) + V::from(self.origin)).into()
    }

    /// Half the size of the box about that place that just holds it.
    pub fn outer(&self) -> [f32; 3] {
        let ((low, high), from) = (self.shape.span(), V::from(self.origin));
        (high - from).abs().max((low - from).abs()).into()
    }

    /// A direction of the world, in its own frame.
    pub fn turned_back(&self, world: [f32; 3]) -> [f32; 3] {
        rotate([-self.rot[0], -self.rot[1], -self.rot[2], self.rot[3]], world)
    }

    /// The point of it nearest to a point of the world (taking a ball or a rod as the box that just holds it).
    pub fn nearest(&self, world: [f32; 3]) -> [f32; 3] {
        let (l, h) = (self.to_local(world), self.shape.half());
        if let Shape::Hull(ref hull) = self.shape {
            return self.to_world(hull.nearest(l.into()).into());
        }
        assert!(h.iter().all(|h| *h >= 0.), "thing {} of {} kg has no size: {:?}", self.id, self.mass(), self.shape);
        self.to_world([l[0].clamp(-h[0], h[0]), l[1].clamp(-h[1], h[1]), l[2].clamp(-h[2], h[2])])
    }

    /// Half the size of the upright box that just holds it as it stands now, along the world's x, y, z.
    pub fn extent(&self) -> [f32; 3] {
        let h = self.shape.half();
        if let Shape::Hull(ref hull) = self.shape {
            let mut e = [0.0f32; 3];
            for p in hull.vertices() {
                let v = rotate(self.rot, (*p).into());
                for i in 0..3 { e[i] = e[i].max(v[i].abs()); }
            }
            return e;
        }
        let mut e = [0.0; 3];
        for (a, half) in h.iter().enumerate() {
            let mut axis = [0.0; 3];
            axis[a] = 1.0;
            let w = rotate(self.rot, axis);
            for k in 0..3 {
                e[k] += w[k].abs() * half;
            }
        }
        e
    }

    /// Metres across it the narrower way of its broadest face.
    pub(crate) fn broad(&self) -> f32 {
        let [a, b, c] = self.shape.sides();
        2. * a.max(b).min(a.min(b).max(c))
    }

    /// Ground that came up is no block: it falls into clods.
    pub(crate) fn earth(&self) -> bool {
        self.cells.as_ref().is_some_and(|g| g.earth)
    }

    /// Half its height as it stands now.
    pub fn tall(&self) -> f32 {
        if let Shape::Hull(ref hull) = self.shape {
            let (low, high) = self.rise(hull);
            return 0.5 * (high - low);
        }
        self.extent()[1]
    }

    /// How low it reaches as it stands now, and how high, on the world's y.
    pub fn base(&self) -> f32 {
        if let Shape::Hull(ref hull) = self.shape { self.pos[1] + self.rise(hull).0 } else { self.pos[1] - self.tall() }
    }

    pub fn crest(&self) -> f32 {
        if let Shape::Hull(ref hull) = self.shape { self.pos[1] + self.rise(hull).1 } else { self.pos[1] + self.tall() }
    }

    fn rise(&self, hull: &Hull) -> (f32, f32) {
        let up = V::from(self.turned_back([0., 1., 0.]));
        hull.vertices().iter().map(|p| p.dot(up)).fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), y| (a.min(y), b.max(y)))
    }

    /// The stretch of a plumb line through a point of the world that runs inside it, metres over that point (a ball or
    /// a rod taken as the box that just holds it). `up`: the world's up in its own frame.
    pub(crate) fn plumb(&self, at: [f32; 3], up: [f32; 3]) -> Option<(f32, f32)> {
        let (o, h) = (self.to_local(at), self.shape.half());
        if let Shape::Hull(ref hull) = self.shape {
            return hull.along(o.into(), up.into());
        }
        let (mut from, mut to) = (f32::NEG_INFINITY, f32::INFINITY);
        for k in 0..3 {
            if up[k].abs() < 1e-6 {
                if o[k].abs() > h[k] {
                    return None;
                }
            } else {
                let (a, b) = ((-h[k] - o[k]) / up[k], (h[k] - o[k]) / up[k]);
                from = from.max(a.min(b));
                to = to.min(a.max(b));
            }
        }
        (from <= to).then_some((from, to))
    }

    /// How near a lasting squeeze is to crushing it, 1 at the limit. `force`: kilonewtons along its own
    /// axes. A section stands pressed what a seat of the same area does.
    pub(crate) fn pinched(&self, t: &Table, force: V) -> f32 {
        let stuff = t.get(self.place.stuff);
        let solid = (self.place.mass + self.place.ash) / stuff.density;
        (2. * force.abs() * V::from(self.shape.sides())).max_element() / (stuff.press * self.sound() * solid).max(1e-6)
    }

    /// How many times taller than its least width it stands, when it stands upright on one of its
    /// ends; 0 for what lies or leans.
    pub fn slender(&self) -> f32 {
        let h = self.shape.sides();
        (0..3)
            .filter(|&a| {
                let mut axis = [0.0; 3];
                axis[a] = 1.0;
                rotate(self.rot, axis)[1].abs() > 0.95
            })
            .map(|a| h[a] / h[(a + 1) % 3].min(h[(a + 2) % 3]).max(1e-3))
            .fold(0.0, f32::max)
    }

    /// Its lowest corner: where what runs off it drips from.
    pub fn low(&self) -> [f32; 3] {
        let h = self.shape.half();
        if let Shape::Hull(ref hull) = self.shape {
            return hull.vertices().iter().map(|p| self.to_world((*p).into())).min_by(|a,b| a[1].total_cmp(&b[1])).unwrap_or(self.pos);
        }
        let mut best = self.pos;
        for c in 0..8 {
            let corner = [
                if c & 1 == 0 { -h[0] } else { h[0] },
                if c & 2 == 0 { -h[1] } else { h[1] },
                if c & 4 == 0 { -h[2] } else { h[2] },
            ];
            let p = self.to_world(corner);
            if c == 0 || p[1] < best[1] {
                best = p;
            }
        }
        best
    }

    /// A place on its lowest edge, for what runs off it. `a` and `b`, 0..1, say which.
    pub(crate) fn eave(&self, a: f32, b: f32) -> [f32; 3] {
        let h = self.shape.half();
        if let Shape::Ball { r } = self.shape {
            let ((sin, cos), out) = (crate::math::sin_cos(a * std::f32::consts::TAU), r * b.sqrt());
            return [self.pos[0] + out * cos, self.pos[1] - (r * r - out * out).sqrt(), self.pos[2] + out * sin];
        }
        if let Shape::Hull(ref hull) = self.shape {
            let low = self.low();
            let near = hull.faces.iter().flatten().map(|p| self.to_world((*p).into())).filter(|p| p[1] < low[1] + 0.05);
            let far = near.max_by(|p, q| crate::math::hypot(p[0] - low[0], p[2] - low[2]).total_cmp(&crate::math::hypot(q[0] - low[0], q[2] - low[2])));
            return std::array::from_fn(|k| low[k] + a * (far.unwrap_or(low)[k] - low[k]));
        }
        let up: [f32; 3] = std::array::from_fn(|k| rotate(self.rot, std::array::from_fn(|j| f32::from(u8::from(j == k))))[1]);
        let stands = (0..3).max_by(|&j, &k| up[j].abs().total_cmp(&up[k].abs())).unwrap();
        // Along a side that lies level it may be anywhere, but not in the middle of two.
        let (j, k) = ((stands + 1) % 3, (stands + 2) % 3);
        let level = |k: usize| h[k] * up[k].abs() < 0.03;
        if level(j) && level(k) && stands == 1 && matches!(self.shape, Shape::Rod { .. }) {
            let (sin, cos) = crate::math::sin_cos(a * std::f32::consts::TAU);
            return self.to_world([h[0] * cos, -h[1] * up[1].signum(), h[2] * sin]);
        }
        let end = level(j) && level(k);
        let first = b * (h[j] + h[k]) < h[k];
        self.to_world(std::array::from_fn(|n| {
            if n == stands || !level(n) {
                -h[n] * up[n].signum()
            } else if end && (n == j) == first {
                h[n] * if b * 97. % 1. < 0.5 { -1. } else { 1. }
            } else {
                h[n] * (2. * a - 1.)
            }
        }))
    }

    /// Its longest side, as an axis of its own frame, and how many stretches of about `every` metres it is
    /// cut into along it: six at most.
    fn along(&self, every: f32) -> (usize, usize) {
        let h = self.shape.sides();
        let k = if h[0] >= h[1] && h[0] >= h[2] {
            0
        } else if h[1] >= h[2] {
            1
        } else {
            2
        };
        (k, ((2.0 * h[k] / every).ceil() as usize).clamp(1, 6))
    }

    /// The middle of each stretch along its length: where its flames stand.
    pub fn spots(&self, every: f32) -> ([[f32; 3]; 6], usize) {
        let ((low, _), h) = (self.shape.span(), self.shape.sides());
        let (k, n) = self.along(every);
        let mut out = [[0.0; 3]; 6];
        for (j, o) in out.iter_mut().enumerate().take(n) {
            let mut l = [0.0; 3];
            l[k] = low[k] + 2.0 * h[k] * (j as f32 + 0.5) / n as f32;
            *o = self.to_world(l);
        }
        (out, n)
    }

    /// Points in it, each for an equal part of it: along its length as its flames stand, and where it is broad
    /// also across, about a metre apart, so that a slab half in a field is pulled by that half. How many.
    pub(crate) fn spread(&self, mut each: impl FnMut(V)) -> usize {
        let h = self.shape.sides();
        let (long, n) = self.along(0.45);
        let cuts = [0, 1, 2].map(|k| if k == long { n } else { ((2. * h[k]).round() as usize).clamp(1, 6) });
        let at = |k: usize, i: usize| h[k] * ((2 * i + 1) as f32 / cuts[k] as f32 - 1.);
        let hull = match self.shape { Shape::Hull(ref hull) => Some((&**hull, 0.5 * (hull.low + hull.high))), _ => None };
        let mut count = 0;
        for i in 0..cuts[0] {
            for j in 0..cuts[1] {
                for k in 0..cuts[2] {
                    let mut p = V::new(at(0, i), at(1, j), at(2, k));
                    if let Some((hull, mid)) = hull {
                        p += mid;
                        if !hull.contains(p, 0.) { continue; }
                    }
                    each(self.to_world(p.into()).into());
                    count += 1;
                }
            }
        }
        if count == 0 {
            each(self.pos.into());
            count = 1;
        }
        count
    }

    /// Which stretch along its length a point of the world belongs to.
    pub fn stretch(&self, world: [f32; 3], every: f32) -> usize {
        let ((low, _), h) = (self.shape.span(), self.shape.sides());
        let (k, n) = self.along(every);
        let along = (self.to_local(world)[k] - low[k]) / (2.0 * h[k]).max(1e-6);
        ((along * n as f32) as usize).min(n - 1)
    }

    /// Square metres of ground it stands over.
    pub fn foot(&self) -> f32 {
        (self.shape.volume() / (2.0 * self.tall()).max(0.02)).max(0.0)
    }

    /// Its own y axis in the world: which way is "up" for it.
    pub fn up(&self) -> [f32; 3] {
        let [x, y, z, w] = self.rot;
        [2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + w * x)]
    }
}

/// Steps the number of what is gone rests: a push of a blast, or a crack, may wait for some to be felt.
pub(crate) const RESTS: u64 = 120;

/// Visit slots in the same order as a full scan, even after removal and reuse.
/// The sets for thing numbers and rigid body handles are separate.
#[derive(Clone, Default)]
pub(crate) struct Slots(Vec<u64>);

impl Slots {
    pub fn insert(&mut self, id: u32) {
        let i = id as usize / 64;
        if i >= self.0.len() { self.0.resize(i + 1, 0); }
        self.0[i] |= 1 << (id % 64);
    }

    pub fn remove(&mut self, id: u32) {
        if let Some(bits) = self.0.get_mut(id as usize / 64) { *bits &= !(1 << (id % 64)); }
    }

    pub fn has(&self, id: u32) -> bool {
        self.0.get(id as usize / 64).is_some_and(|bits| bits >> (id % 64) & 1 == 1)
    }

    pub fn include(&mut self, other: &Self) {
        if self.0.len() < other.0.len() { self.0.resize(other.0.len(), 0); }
        for (a, b) in self.0.iter_mut().zip(&other.0) { *a |= b; }
    }

    pub fn len(&self) -> usize { self.0.iter().map(|word| word.count_ones() as usize).sum() }

    pub fn ids(&self) -> impl Iterator<Item = u32> + '_ {
        self.0.iter().enumerate().flat_map(|(word, &value)| {
            let mut bits = value;
            std::iter::from_fn(move || {
                if bits == 0 { return None; }
                let id = word as u32 * 64 + bits.trailing_zeros();
                bits &= bits - 1;
                Some(id)
            })
        })
    }
}

/// All things, each under a number that stays its own for as long as it exists.
#[derive(Clone, Default)]
pub struct Things {
    writes: Writes,
    // Loose things, including sleepers, and standing things hit hard enough
    // to start their sound cooldown. A slot stays listed until removal.
    pub(crate) motion: Slots,
    slots: Vec<Option<Thing>>,
    // Holes can remain until the bridge has published their removal.
    live: usize,
    // How often each number was given. What waits for longer than numbers rest (the far end of a queue of blasts) tells
    // by it whether the number still means the thing it meant.
    generations: Vec<u32>,
    // Used only while the scene is being built. A moving world must not
    // retain the points of everything it has ever seen.
    forms: Option<std::collections::HashMap<Vec<u32>, Option<Arc<Form>>>>,
    spare: Vec<ThingId>,
    /// Numbers the outside has heard the end of, and since which step.
    resting: std::collections::VecDeque<(u64, ThingId)>,
    steps: u64,
    /// Things that came to be since the outside last asked: each piece, and the thing it broke off
    /// (gone by now).
    pub born: Vec<(ThingId, ThingId)>,
    /// Things that ceased to be since the outside last asked.
    pub gone: Vec<ThingId>,
}

impl Things {
    pub(crate) fn building() -> Self {
        Self { forms: Some(Default::default()), ..Self::default() }
    }

    pub(crate) fn built(&mut self) { self.forms = None; }

    pub fn add(&mut self, t: &Table, spec: &Spec, temp: f32) -> ThingId {
        let id = self.spare.pop().unwrap_or(self.slots.len() as ThingId);
        let cast = &spec.cast;
        let thing = if let (Some(forms), 1..=crate::hull::POINTS) = (&mut self.forms, cast.hull.len()) {
            // The order, even which copy of a rounded point came first, matters.
            let mut key = Vec::with_capacity(2 + 3 * cast.hull.len());
            key.extend(cast.top.map(f32::to_bits));
            for point in &cast.hull { key.extend(point.to_array().map(f32::to_bits)); }
            let form = forms.entry(key).or_insert_with(|| cast.form(&spec.shape).map(Arc::new));
            Thing::cast(t, id, spec, temp, form.clone())
        } else {
            Thing::new(t, id, spec, temp)
        };
        self.writes.one(id);
        if thing.free { self.motion.insert(id); }
        if (id as usize) < self.slots.len() {
            let generation = &mut self.generations[id as usize];
            *generation = generation.wrapping_add(1);
            if self.slots[id as usize].replace(thing).is_none() { self.live += 1; }
        } else {
            self.generations.push(0);
            self.slots.push(Some(thing));
            self.live += 1;
        }
        id
    }

    pub fn remove(&mut self, id: ThingId) -> Option<Thing> {
        let thing = self.slots.get_mut(id as usize)?.take()?;
        self.live -= 1;
        self.motion.remove(id);
        self.gone.push(id);
        Some(thing)
    }

    /// Hand back numbers of removed things for reuse. Call once the outside has heard they are gone.
    pub fn recycle(&mut self, ids: &[ThingId]) {
        self.resting.extend(ids.iter().map(|&id| (self.steps, id)));
    }

    /// Another step. A number rests before a new thing gets it: what was still on its way to the old one must not come to
    /// the new.
    pub(crate) fn pass(&mut self) {
        self.steps += 1;
        while let Some((_, id)) = self.resting.pop_front_if(|n| n.0 + RESTS <= self.steps) {
            self.spare.push(id);
        }
    }

    pub(crate) fn generation(&self, id: ThingId) -> u32 {
        self.generations[id as usize]
    }

    pub fn get(&self, id: ThingId) -> Option<&Thing> {
        self.slots.get(id as usize)?.as_ref()
    }

    pub fn get_mut(&mut self, id: ThingId) -> Option<&mut Thing> {
        let th = self.slots.get_mut(id as usize)?.as_mut()?;
        self.writes.one(id);
        Some(th)
    }

    /// Use this before setting free or starting a cooldown.
    pub(crate) fn track_motion(&mut self, id: ThingId) -> Option<&mut Thing> {
        let th = self.slots.get_mut(id as usize)?.as_mut()?;
        self.writes.one(id);
        self.motion.insert(id);
        Some(th)
    }

    pub(crate) fn moving(&self) -> impl Iterator<Item = &Thing> {
        self.motion.ids().map(|id| self.get(id).unwrap())
    }

    pub(crate) fn moving_mut(&mut self) -> impl Iterator<Item = &mut Thing> {
        // Increasing ids let us hand out each slot once, without aliasing.
        if self.writes.active && !self.writes.all { self.writes.ids.include(&self.motion); }
        let mut tail = self.slots.as_mut_slice();
        let mut first = 0;
        self.motion.ids().map(move |id| {
            let (_, rest) = std::mem::take(&mut tail).split_at_mut((id - first) as usize);
            let (slot, after) = rest.split_first_mut().unwrap();
            first = id + 1;
            tail = after;
            slot.as_mut().unwrap()
        })
    }

    pub fn iter(&self) -> impl Iterator<Item = &Thing> {
        self.slots.iter().flatten()
    }

    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut Thing> {
        self.writes.all = true;
        self.slots.iter_mut().flatten()
    }

    /// One more than the highest number any thing has had.
    pub fn span(&self) -> usize {
        self.slots.len()
    }

    /// The numbers of all things there are now.
    pub fn ids(&self) -> Vec<ThingId> {
        self.iter().map(|th| th.id).collect()
    }

    /// Two different things at once.
    pub fn pair_mut(&mut self, a: ThingId, b: ThingId) -> Option<(&mut Thing, &mut Thing)> {
        let (a, b) = (a as usize, b as usize);
        if a == b || a >= self.slots.len() || b >= self.slots.len() {
            return None;
        }
        let (lo, hi) = (a.min(b), a.max(b));
        self.writes.one(a as ThingId);
        self.writes.one(b as ThingId);
        let (head, tail) = self.slots.split_at_mut(hi);
        let (x, y) = (head[lo].as_mut()?, tail[0].as_mut()?);
        Some(if a < b { (x, y) } else { (y, x) })
    }

    pub fn len(&self) -> usize {
        self.live
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Turn a vector by a quaternion (x y z w).
pub fn rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let (u, w) = ([q[0], q[1], q[2]], q[3]);
    let c1 = cross(u, v);
    let c2 = cross(u, c1);
    [v[0] + 2.0 * (w * c1[0] + c2[0]), v[1] + 2.0 * (w * c1[1] + c2[1]), v[2] + 2.0 * (w * c1[2] + c2[2])]
}

pub fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

impl Things {
    // Append a contiguous range; reusing holes would also need to permute
    // the prepared support graph and its local solver indices.
    pub(crate) fn append_opening(&mut self, mut other: Self) {
        let first = self.span() as u32;
        for t in other.iter_mut() {
            t.id += first;
            t.whole.id += first;
            if t.free || t.quiet != 0 { self.motion.insert(t.id); }
        }
        self.live += other.live;
        self.generations.append(&mut other.generations);
        self.writes.all = true;
        self.slots.append(&mut other.slots);
    }
}

impl Things {
    /// A thing that was put away is back, under a number of its own here.
    pub(crate) fn put(&mut self, mut th: Thing) -> ThingId {
        let id = self.spare.pop().unwrap_or(self.slots.len() as ThingId);
        th.id = id;
        self.writes.one(id);
        if th.free { self.motion.insert(id); }
        if let Some(slot) = self.slots.get_mut(id as usize) {
            self.generations[id as usize] = self.generations[id as usize].wrapping_add(1);
            *slot = Some(th);
        } else {
            self.generations.push(0);
            self.slots.push(Some(th));
        }
        self.live += 1;
        id
    }
}

// Any mutable reference may change motion or geometry. Mark it conservatively
// at the access boundary. Whole-array access invalidates the full observation.
// Tracking is off unless a packet reader requests it.
#[derive(Clone, Default)]
pub(crate) struct Writes {
    active: bool,
    all: bool,
    ids: Slots,
}
impl Writes {
    #[inline]
    fn one(&mut self, id: ThingId) {
        if self.active && !self.all { self.ids.insert(id); }
    }
}

impl Things {
    /// Report the objects that may have changed, in slot order. True
    /// means that the caller should inspect all objects. Changes are ignored
    /// until end_packet so reading and clearing moved flags does not loop.
    pub fn begin_packet(&mut self, mut visit: impl FnMut(ThingId)) -> bool {
        let all = !self.writes.active || self.writes.all;
        if !all { self.writes.ids.ids().for_each(&mut visit); }
        self.writes.active = false;
        all
    }

    /// Start observing the next frame after consuming the previous one.
    pub fn end_packet(&mut self) {
        self.writes.active = true;
        self.writes.all = false;
        self.writes.ids.0.fill(0);
    }
}

// During a weather visit callers may read the object and adjust only its
// scheduling state. Obtaining mutable access to the whole thing necessarily
// records its id. In particular a skipped thermal visit cannot change its
// pose, cell revision, or any field used by the picture.
pub(crate) struct Survey<'a>(&'a mut Thing);
impl std::ops::Deref for Survey<'_> {
    type Target = Thing;
    fn deref(&self) -> &Thing { self.0 }
}
impl<'a> Survey<'a> {
    pub(crate) fn schedule(&mut self) -> (&mut crate::pace::Turn, &Place) {
        (&mut self.0.turn, &self.0.place)
    }
    pub(crate) fn edit(self, log: &mut Writes) -> &'a mut Thing {
        log.one(self.0.id);
        self.0
    }
}
impl Things {
    pub(crate) fn survey(&mut self) -> (impl Iterator<Item = Survey<'_>>, &mut Writes) {
        (self.slots.iter_mut().flatten().map(Survey), &mut self.writes)
    }
}

#[test]
fn a_skipped_weather_visit_does_not_dirty_every_packet_row() {
    let mut w = crate::World::new(32, 32, 0.5, 7);
    for i in 0..136 {
        w.add(Spec {
            stuff: w.table.id("wood"), shape: Shape::Box { half: [0.1; 3] },
            pos: [i as f32 * 0.1, 2., 3.], rot: [0., 0., 0., 1.], held: true,
            water: 0., vessel: 0., assembly: 0, cast: Default::default(),
        });
    }
    let all = &mut w.things;
    assert!(all.begin_packet(|_| unreachable!()));
    all.end_packet();
    let (survey, changed) = all.survey();
    for mut th in survey {
        let _ = th.schedule();
        if th.id == 129 { th.edit(changed).moved = true; }
    }
    all.pair_mut(64, 3).unwrap();
    all.get_mut(64).unwrap().moved = true;
    let mut seen = Vec::new();
    assert!(!all.begin_packet(|id| seen.push(id)));
    assert_eq!(seen, [3, 64, 129]);
    all.get_mut(64).unwrap().moved = false;
    all.end_packet();
    assert!(!all.begin_packet(|_| unreachable!()));
    all.end_packet();
    all.iter_mut().next().unwrap().moved = true;
    assert!(all.begin_packet(|_| unreachable!()));
}
