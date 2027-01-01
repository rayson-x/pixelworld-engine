//! What there is to hear round a place: what burns, runs, blows, rolls and flies there goes on making a noise, and the
//! louder and the nearer it is the more of it arrives. What happens at one moment is told apart from that (`Event`).
use crate::ground::Ground;
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::World;
use rapier3d::math::Vector as V;

/// Metres round the ear in which it is listened for running water and for leaves, and for what burns and moves.
const WATER: f32 = 22.;
const AIR: f32 = 26.;
const FAR: f32 = 90.;
/// Metres of a drop from which water falls and does not run.
const FALLS: f32 = 0.25;
/// Metres to look for walls and for a roof round the ear.
const ROOM: f32 = 10.;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Fire,
    /// Water that runs, and water that falls.
    Brook,
    Fall,
    Rain,
    Wind,
    Leaves,
    /// Something fast goes through the air; something heavy rolls or slides.
    Rush,
    Roll,
    /// Fields, by what they do: press down, bear up, draw in, push out, turn or hold still, pull at iron.
    Heavy,
    Light,
    Draw,
    Shove,
    Still,
    Magnet,
}

pub const KINDS: usize = 14;

/// A noise that goes on: how much of it arrives, about 1 when it drowns the rest; where on the whole it comes from; and
/// how large what makes it is, metres (of wind: metres per second).
#[derive(Clone, Copy, Default, Debug)]
pub struct Noise {
    pub loud: f32,
    pub at: [f32; 3],
    pub large: f32,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Heard {
    pub noises: [Noise; KINDS],
    /// How far the ear is shut in, 0 out in the open, 1 with walls all round and a roof.
    pub inside: f32,
    /// It is under water.
    pub under: bool,
}

#[derive(Clone, Copy, Default)]
struct Sum {
    all: f32,
    at: V,
    large: f32,
}

impl Sum {
    fn add(&mut self, much: f32, at: V, large: f32) {
        self.all += much;
        self.at += at * much;
        self.large += large * much;
    }

    /// What arrives grows as the root of the power; what is loud already hardly gets louder.
    fn told(self, much: f32) -> Noise {
        if self.all <= 0. { return Noise::default(); }
        let x = much * self.all.sqrt();
        Noise { loud: x / (1. + 0.6 * x), at: (self.at / self.all).into(), large: self.large / self.all }
    }
}

impl World {
    /// All that goes on making a noise round an ear.
    pub fn heard(&self, ear: [f32; 3]) -> Heard {
        let (mut out, mut sums) = (Heard::default(), [Sum::default(); KINDS]);
        let here = V::from(ear);
        let mut add = |k: Kind, much: f32, at: V, large: f32| sums[k as usize].add(much, at, large);
        for f in &self.visible_flames {
            let d = V::from(f.at).distance_squared(here);
            if d < FAR * FAR { add(Kind::Fire, f.burn * f.area / (d + 9.), f.at.into(), f.area.sqrt()); }
        }
        let (g, t, wind) = (&self.ground, &self.table, self.wind_near(here));
        waters(g, t, here, |fall, much, at, large| add(if fall { Kind::Fall } else { Kind::Brook }, much, at, large));
        growth(g, t, here, |much, at| add(Kind::Leaves, much * wind * wind, at, 1.));
        for th in self.things.iter() {
            let d = V::from(th.pos).distance_squared(here);
            if d > AIR * AIR { continue; }
            let row = t.get(th.place.stuff);
            if row.density < 200. && row.strong < 10. && !th.spent {
                add(Kind::Leaves, 0.02 * th.place.area * wind * wind / (d + 16.), th.pos.into(), 1.);
            }
            if !th.free { continue; }
            let (vel, wide) = (V::from(th.vel), crate::math::cbrt(th.shape.volume()));
            let fast = vel.length();
            if fast > 5. {
                add(Kind::Rush, wide * wide * crate::math::square(crate::math::square(fast / 18.)) / (d + 4.), th.pos.into(), wide);
            }
            let low = th.base() - g.height_at(th.pos[0], th.pos[2]);
            if fast > 0.25 && low < 0.2 && vel.y.abs() < 0.5 * fast + 0.2 {
                add(Kind::Roll, 0.0001 * th.mass() * fast * fast / (d + 9.), th.pos.into(), wide);
            }
        }
        for f in self.fields.all() {
            let (up, flat) = (f.acceleration[1], crate::math::hypot(f.acceleration[0], f.acceleration[2]));
            let (kind, much) = if f.turn.is_some() { (Kind::Still, 25.) }
                else if f.magnetic { (Kind::Magnet, f.radial.abs().max(up.abs()).max(flat)) }
                else if f.radial.abs() > up.abs().max(flat) { (if f.radial < 0. { Kind::Draw } else { Kind::Shove }, f.radial.abs()) }
                else if flat > up.abs() { (Kind::Draw, flat) }
                else if up != 0. { (if up < 0. { Kind::Heavy } else { Kind::Light }, up.abs()) }
                else { (Kind::Still, 10. * f.velocity.abs()) };
            let off = (V::from(f.at).distance(here) - f.radius).max(0.);
            add(kind, much.min(400.) * f.radius.min(60.) / (off * off + 36.), f.at.into(), f.radius);
        }
        for (k, much) in [
            (Kind::Fire, 5.), (Kind::Brook, 4.), (Kind::Fall, 3.5), (Kind::Leaves, 1.1), (Kind::Rush, 5.), (Kind::Roll, 1.6), (Kind::Heavy, 0.28),
            (Kind::Light, 0.25), (Kind::Draw, 0.25), (Kind::Shove, 0.25), (Kind::Still, 0.25), (Kind::Magnet, 0.25),
        ] { out.noises[k as usize] = sums[k as usize].told(much); }
        let wet = self.sky.rain - self.sky.snow() + self.clouds.wets(ear[0], ear[2]);
        let over: [f32; 3] = (here + V::Y * 6.).into();
        out.noises[Kind::Rain as usize] = Noise { loud: 0.85 * wet.max(0.).powf(0.6), at: over, large: wet };
        out.noises[Kind::Wind as usize] = Noise { loud: (wind / 13.).powf(1.4).min(1.), at: over, large: wind };
        out.inside = self.shut_in(here);
        out.under = g.at(ear[0], ear[2]).is_some_and(|i| { let deep = g.depth(t, i); deep > 0.3 && ear[1] < g.height[i] + deep - 0.1 });
        out
    }

    fn wind_near(&self, at: V) -> f32 {
        let (x, z) = self.ground.at(at.x, at.z).map_or(self.air.wind, |i| self.air.wind_at(i));
        crate::math::hypot(x, z)
    }

    /// How far a place has walls round it and something over it that stands; deep in the ground it is as dark as it is shut.
    fn shut_in(&self, at: V) -> f32 {
        if let Some(room) = self.ground.at(at.x, at.z).and_then(|i| self.ground.land.caves.room(i, at.y)) { return 1. - room.day.min(1.); }
        let met = |way: V| self.bodies.stands(at, way, ROOM, &|_| true).is_some();
        if !met(V::Y) { return 0.; }
        let round = (0..8).filter(|k| { let a = *k as f32 * std::f32::consts::FRAC_PI_4; met(V::new(a.cos(), 0.05, a.sin())) }).count();
        (round as f32 - 2.).max(0.) / 5f32.max(round as f32 - 2.)
    }

    /// Whether something that stands, or the ground, lies between an ear and what it hears, well before that.
    pub fn muffled(&self, ear: [f32; 3], at: [f32; 3]) -> bool {
        let (here, to) = (V::from(ear), V::from(at));
        let far = here.distance(to);
        if far < 1.5 { return false; }
        let (way, g) = ((to - here) / far, &self.ground);
        let earth = |p: V| g.at(p.x, p.z).is_some_and(|i| p.y < g.height[i] - 0.5 && g.land.caves.room(i, p.y).is_none());
        self.bodies.stands(here, way, far - 1.2, &|_| true).is_some() || (1..40).map(|k| k as f32).take_while(|k| *k < far - 1.5).any(|k| earth(here + way * k))
    }

    /// What lies on the ground where something struck close over it. None: it struck higher up.
    pub fn landed_on(&self, at: [f32; 3]) -> Option<StuffId> {
        let (g, t) = (&self.ground, &self.table);
        let i = g.at(at[0], at[2]).filter(|_| at[1] - g.height_at(at[0], at[2]) < 0.7)?;
        let lies = &g.cover[i];
        Some(if g.depth(t, i) > 0.1 { g.pool[i].stuff } else if lies.stuff != NONE && t.get(lies.stuff).phase == Phase::Solid && g.thick(t, i) > 0.05 { lies.stuff } else { g.soil[i].stuff })
    }
}

/// The columns round a place, `every` so many of them.
fn round(g: &Ground, at: V, reach: f32, every: usize) -> impl Iterator<Item = usize> + '_ {
    let span = move |x: f32, n: usize| (((x - reach) / g.cell).max(0.) as usize, ((x + reach) / g.cell).clamp(0., n as f32) as usize);
    let ((x0, x1), (z0, z1)) = (span(at.x, g.w), span(at.z, g.h));
    (z0..z1).step_by(every).flat_map(move |z| (x0..x1).step_by(every).map(move |x| z * g.w + x))
}

/// Water that runs gives up its height, and that is what is heard of it: kilowatts, by how far off they are.
fn waters(g: &Ground, t: &Table, here: V, mut each: impl FnMut(bool, f32, V, f32)) {
    for i in round(g, here, WATER, 1) {
        if g.pool[i].stuff == NONE { continue; }
        let (x, z) = g.flow(t, i);
        let fast = crate::math::hypot(x, z);
        if fast < 0.05 { continue; }
        let on = if x.abs() > z.abs() { if x > 0. { (i % g.w + 1 < g.w).then_some(i + 1) } else { (i % g.w > 0).then(|| i - 1) } }
            else if z > 0. { (i + g.w < g.h * g.w).then_some(i + g.w) } else { i.checked_sub(g.w) };
        let Some(j) = on else { continue };
        let deep = g.depth(t, i);
        let drop = (g.height[i] + deep - g.height[j] - g.depth(t, j)).clamp(0., 40.);
        let at = V::from(g.center(i));
        // A little of it is lost all along a level stretch as well.
        let power = 9.81 * deep.min(1.) * fast * g.cell * (drop + 0.002 * fast * fast);
        each(drop > FALLS, power / (at.distance_squared(here) + 4.), at, if drop > FALLS { drop } else { deep });
    }
}

/// What grows on the ground and can rustle.
fn growth(g: &Ground, t: &Table, here: V, mut each: impl FnMut(f32, V)) {
    for i in round(g, here, AIR, 4) {
        let c = &g.cover[i];
        if c.stuff == NONE || t.get(c.stuff).phase != Phase::Plant { continue; }
        let at = V::from(g.center(i));
        each(0.02 * c.mass / (at.distance_squared(here) + 16.), at);
    }
}
