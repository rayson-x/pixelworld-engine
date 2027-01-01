//! Water in a vessel is loose in it. Its surface lies across whatever pulls on it, however the vessel leans; move
//! the vessel and it swings, as water does in a basin of that size; and what comes over the rim runs out there.
//! Once it has set on top it stays as it lay, whichever way the vessel is turned.
use crate::bodies::STEP;
use crate::spray::{number, Spray};
use crate::stuff::{Phase, StuffId, Table};
use crate::things::{rotate, Shape, Spec, Thing, ThingId};
use crate::{What, World};
use rapier3d::math::Vector as V;

/// The part of its speed a swing loses in a second, and the seconds a ruffled surface takes to calm down.
const FADES: f32 = 1.;
const CALMS: f32 = 1.;
/// It does not swing faster than so many radians per second: it breaks up.
const WILD: f32 = 12.;
/// Seconds till all of it feels how the vessel is moved from under it: a knock is over before that.
const LAGS: f32 = 0.1;
/// Metres per second it goes over the rim, through so much of the mouth.
const POURS: f32 = 1.6;
const GAP: f32 = 0.4;
/// Kilograms that gather at the rim before they fall, and of one parcel of what pours over it.
pub(crate) const DRIP: f32 = 0.12;
const PARCEL: f32 = 2.;
/// Of what stands in a vessel, the share that has to have set to hold it, and how thick it is where that is a block once the
/// vessel has gone, metres.
const SKIN: f32 = 0.01;
const BLOCK: f32 = 0.03;

/// How the water in a vessel lies.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Sway {
    /// Which way is up for it: its surface lies across this.
    pub up: V,
    /// How fast that turns, radians per second. Once it has set: which way was up for it then, in the vessel's own frame.
    pub turn: V,
    /// How ruffled its surface is, 0..1. Less than nought: so much of it has set, down to -1.
    pub stir: f32,
    /// How thick drops fall into it, 0..1: 1 is the heaviest rain.
    pub pelt: f32,
    /// Kilograms of it that stand in there, over what the walls soaked up.
    pub(crate) stands: f32,
    /// How fast the vessel went a step ago, and what the water feels pulling on it, metres per second squared.
    pub(crate) went: V,
    pub(crate) felt: V,
}

impl Default for Sway {
    fn default() -> Sway {
        Sway { up: V::Y, turn: V::ZERO, stir: 0., pelt: 0., stands: 0., went: V::ZERO, felt: V::Y * -9.81 }
    }
}

/// The room inside a vessel, in the vessel's own frame: half its width, and how high its floor lies, the surface when
/// it is full, and the rim. The picture makes the walls as thick (`Shapes._trough`, `Shapes._barrel`).
struct Room {
    half: [f32; 2],
    round: bool,
    floor: f32,
    full: f32,
    rim: f32,
}

impl Room {
    fn of(shape: &Shape) -> Room {
        let ([x, y, z], (low, high)) = (shape.sides(), shape.span());
        let (round, mid) = (!matches!(shape, Shape::Box { .. }), 0.5 * (low.y + high.y));
        let wall = (0.3 * x.min(z)).min(0.07);
        let (half, floor) = if round { ([0.74 * x; 2], -0.9 * y) } else { ([x - wall, z - wall], wall.min(0.5 * y) - y) };
        Room { half, round, floor: mid + floor, full: mid + 0.82 * y, rim: mid + y }
    }

    /// How much higher the surface stands at the wall than in the middle, lying across `up`.
    fn rise(&self, up: V) -> f32 {
        let across = if self.round {
            self.half[0] * crate::math::hypot(up.x, up.z)
        } else {
            self.half[0] * up.x.abs() + self.half[1] * up.z.abs()
        };
        across / up.y
    }

    /// How high it stands over the middle of the floor with this part of what fills it: less than nothing once it has
    /// drawn off to one side.
    fn deep(&self, part: f32, rise: f32) -> f32 {
        let even = part * (self.full - self.floor);
        if even >= rise { even } else { 2. * (even * rise).sqrt() - rise }
    }

    /// The part of what fills it that stays in it when the surface stands so much higher at the wall.
    fn keeps(&self, rise: f32) -> f32 {
        let top = self.rim - self.floor;
        let most = if rise <= 0.5 * top { top - rise } else { 0.25 * top * top / rise };
        (most / (self.full - self.floor)).min(1.)
    }
}

impl Thing {
    /// How full a vessel is, 0..1. Zero for what is not a vessel.
    pub fn fill(&self) -> f32 {
        if self.vessel > 0. { (self.sway.stands / self.vessel).min(1.) } else { 0. }
    }

    /// Which way is up for the water in it, in its own frame.
    fn water_up(&self) -> V {
        V::from(self.turned_back(self.sway.up.into()))
    }

    /// The part of what stands in it that has set.
    pub fn iced(&self) -> f32 { (-self.sway.stir).max(0.) }

    /// What stands in it follows the lines of its stuff: what it is past one pays for so much of it to set, or to melt again.
    pub(crate) fn sets(&mut self, t: &Table) -> Option<What> {
        let stands = self.place.stands(t);
        let was = self.iced() * stands;
        let line = t.get(t.water).lines.iter().find(|l| !l.over && l.heat > 0. && t.get(l.into).phase == Phase::Solid)?;
        let cap = self.place.cap(t);
        let kg = ((line.at - self.place.temp) * cap / line.heat).clamp(-was, stands - was);
        if kg == 0. { return None; }
        self.place.temp += kg * line.heat / cap;
        let part = (was + kg) / stands.max(1e-6);
        let up = self.water_up();
        let s = &mut self.sway;
        if part > if was > 0. { 1e-4 } else { SKIN } {
            s.stir = -part.min(1.);
            if was > 0. { return None; }
            (s.turn, s.pelt) = (up, 0.);
            return Some(What::Freeze);
        }
        if was <= 0. {
            // Not enough of it to hold: it goes on as it was, as cold as it got.
            self.place.temp -= kg * line.heat / cap;
            return None;
        }
        (s.stir, s.turn) = (0., V::ZERO);
        Some(What::Melt)
    }

    /// The block that what has set in it is: its stuff, its shape, where its middle is, and its kilograms. None where it is but
    /// a skin.
    fn block(&self, t: &Table) -> Option<(StuffId, Shape, [f32; 3], f32)> {
        let line = t.get(t.water).lines.iter().find(|l| !l.over && l.heat > 0. && t.get(l.into).phase == Phase::Solid)?;
        let (room, kg) = (Room::of(&self.shape), self.iced() * self.place.stands(t));
        let [a, b] = room.half;
        let flat = if room.round { std::f32::consts::PI * a * b } else { 4. * a * b };
        let tall = kg / (t.get(line.into).density * flat);
        if tall < BLOCK { return None; }
        let half = [a, 0.5 * tall, b];
        let shape = if room.round { Shape::Rod { r: a, half: half[1] } } else { Shape::Box { half } };
        let top = room.floor + self.fill() * (room.full - room.floor);
        Some((line.into, shape, self.to_world([0., (top - half[1]).max(room.floor + half[1]), 0.]), kg))
    }

    /// Kilograms of water that stay in it, as it leans now and as the water in it swings.
    pub fn holds(&self) -> f32 {
        if self.sway.stir < 0. { return self.vessel; }
        let (room, up) = (Room::of(&self.shape), self.water_up());
        if up.y > 0.01 { self.vessel * room.keeps(room.rise(up)) } else { 0. }
    }

    /// The surface of its water, in its own frame: how high it stands in the middle, how much it climbs for each metre
    /// along x and along z, and how ruffled it is, 0..1, or less than nought where it has set.
    pub fn brim(&self) -> [f32; 4] {
        let (room, mut up) = (Room::of(&self.shape), self.water_up());
        up.y = up.y.max(0.05);
        // What it cannot keep is on its way over the rim, and stands no higher than that.
        let rise = room.rise(up);
        let keeps = if self.sway.stir < 0. { 1. } else { room.keeps(rise) };
        [room.floor + room.deep(self.fill().min(keeps), rise), -up.x / up.y, -up.z / up.y, self.sway.stir]
    }

    /// Half the width of the room inside it, along x and along z.
    pub fn mouth(&self) -> [f32; 2] {
        Room::of(&self.shape).half
    }

    /// Something fell into it.
    pub(crate) fn ruffle(&mut self, kg: f32) {
        if self.sway.stir < 0. { return; }
        self.sway.stir = (self.sway.stir + 0.1 * kg).min(1.);
        self.sway.pelt = (self.sway.pelt + 0.5).min(1.);
    }

    /// One step of motion of the water in it. `pull`: what pulls on everything here, metres per second squared.
    fn swing(&mut self, pull: V) {
        let (room, axis, rot, now) = (Room::of(&self.shape), V::from(self.up()), self.rot, V::from(self.vel));
        let deep = self.fill() * (room.full - room.floor);
        let s = &mut self.sway;
        let jolt = now - std::mem::replace(&mut s.went, now);
        if s.stir < 0. {
            s.up = V::from(rotate(rot, s.turn.into()));
            return;
        }
        s.stir = (s.stir + 0.3 * (jolt.length() - 0.2).max(0.) + 0.004 * s.turn.length()).min(1.) * (1. - STEP / CALMS);
        s.pelt *= 1. - 2. * STEP;
        if s.stir < 0.005 {
            s.stir = 0.;
        }
        if s.pelt < 0.02 {
            s.pelt = 0.;
        }
        // What it feels is the pull and the vessel being moved from under it.
        s.felt += (pull - jolt / STEP - s.felt) * (STEP / LAGS);
        let felt = s.felt;
        let hard = felt.length();
        if hard < 1. {
            // It falls as the vessel does.
            return;
        }
        let to = -felt / hard;
        if to.dot(axis) <= 0. {
            // There is nothing between it and where it is pulled.
            (s.up, s.turn) = (to, V::ZERO);
            return;
        }
        let miss = to - s.up * to.dot(s.up);
        if miss.length_squared() + 0.01 * s.turn.length_squared() < 1e-6 {
            (s.up, s.turn) = (to, V::ZERO);
            return;
        }
        // The slowest wave of a basin so wide that way and so deep.
        let way = rotate([-rot[0], -rot[1], -rot[2], rot[3]], (miss + s.turn * 0.1).into());
        let (x, z) = (way[0] * way[0], way[2] * way[2] + 1e-9);
        let k = std::f32::consts::PI * (x + z) / (2. * (room.half[0] * x + room.half[1] * z));
        let quick = hard * k * (1. - 2. / (crate::math::exp(2. * k * deep) + 1.));
        s.turn = ((s.turn + miss * (quick * STEP)) * (1. - FADES * STEP)).clamp_length_max(WILD);
        s.up = (s.up + s.turn * STEP).normalize();
        s.turn -= s.up * s.turn.dot(s.up);
    }

    /// Kilograms that get out through its mouth in so many seconds.
    pub(crate) fn pours(&self, t: &Table, dt: f32) -> f32 {
        let Room { half: [a, b], round, .. } = Room::of(&self.shape);
        let mouth = if round { std::f32::consts::PI * a * b } else { 4. * a * b };
        t.get(t.water).density * mouth * GAP * POURS * dt
    }

    /// What stands over the rim goes over it on the side the water leans to, and down from there.
    pub(crate) fn run_over(&self, stuff: StuffId, kg: f32, out: &mut Vec<Spray>) {
        let (room, up, [x, y, z]) = (Room::of(&self.shape), self.water_up(), self.shape.half());
        let n = ((kg / PARCEL).ceil() as usize).clamp(1, 8);
        for k in 0..n {
            let seed = number(self.id as usize + (self.place.water * 64.) as usize, k);
            let own = |bits: u32| ((seed >> bits) & 0xff) as f32 / 127.5 - 1.;
            let (at, way) = if up.y <= 0.01 {
                (V::new(0.7 * x * own(8), y + 0.05, 0.7 * z * own(16)), V::Y)
            } else {
                // Where on the rim, -1..1 across it both ways. Lying level it goes over the middle of a long side.
                let (mut a, mut b) = (-up.x * x, -up.z * z);
                if a.abs().max(b.abs()) < 0.004 {
                    let side = if self.id & 1 == 0 { 1. } else { -1. };
                    (a, b) = if x < z { (side, 0.) } else { (0., side) };
                }
                if room.round {
                    let far = crate::math::hypot(a, b);
                    (a, b) = ((a - 0.4 * own(8) * b) / far, (b + 0.4 * own(8) * a) / far);
                    let far = crate::math::hypot(a, b);
                    (a, b) = (a / far, b / far);
                } else {
                    let far = a.abs().max(b.abs());
                    (a, b) = (a / far, b / far);
                    a += 0.7 * own(8) * (1. - a.abs());
                    b += 0.7 * own(8) * (1. - b.abs());
                }
                let way = if room.round { V::new(a, 0., b) } else if a.abs() >= b.abs() { V::X * a.signum() } else { V::Z * b.signum() };
                (V::new(a * x, y + 0.02, b * z) + way * 0.08, way)
            };
            let fast = 0.4 + 0.5 * self.sway.turn.length() * x.max(z);
            let vel = V::from(self.vel) + V::from(rotate(self.rot, way.into())) * fast;
            out.push(Spray { at: self.to_world(at.into()), vel: vel.into(), kg: kg / n as f32, stuff, temp: self.place.temp, wet: 0., seed });
        }
    }
}

impl World {
    /// What stands in a vessel is without it from now on: what had set is a block in the shape of it, the rest runs out. It has
    /// not felt the knock, and goes on so fast.
    pub(crate) fn lets_out(&mut self, id: ThingId, vel: [f32; 3], temp: f32) {
        let Some(th) = self.things.get(id) else { return };
        let t = &self.table;
        let (mut more, at, rot) = (th.place.stands(t), th.pos, th.rot);
        if more <= 0. { return; }
        let block = th.block(t);
        if let Some(th) = self.things.get_mut(id) { (th.sway.stir, th.sway.turn) = (0., V::ZERO); }
        if let Some((stuff, shape, pos, kg)) = block {
            let spec = Spec { cast: Default::default(), stuff, shape, pos, rot, held: false, vessel: 0., water: 0., assembly: 0 };
            let own = self.things.add(&self.table, &spec, temp);
            if let Some(new) = self.things.get_mut(own) { (new.vel, new.place.mass, new.place.full) = (vel, kg, kg); }
            self.things.born.push((own, own));
            self.embody(own);
            self.shaded = false;
            more -= kg;
        }
        if more > 0. { self.spill(at, vel, more, temp); }
    }

    /// One step of motion of the water in every vessel, after the vessels have moved.
    pub(crate) fn swing(&mut self) {
        let mut vessels = std::mem::take(&mut self.vessels);
        vessels.retain(|&id| {
            let Some(th) = self.things.get_mut(id).filter(|th| th.vessel > 0.) else { return false };
            th.sway.stands = th.place.stands(&self.table);
            if th.sway.stands > 0. {
                th.swing(V::from(self.fields.at(th.pos, th.vel, false)) - 9.81 * V::Y);
            }
            true
        });
        self.vessels = vessels;
    }
}
