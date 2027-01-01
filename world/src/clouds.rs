//! What goes up from the land comes together over it. Hot air takes the damp of the land up with it, steam goes up of itself,
//! and where enough of that meets, a cloud hangs over the place: as large and as dark as it has water, charged by the air that
//! still rushes up through it. It goes with the wind and wears thin. Heavy with water it rains on what is under it, wet through
//! and full of charge it lets that down on what stands highest there. None of this knows of the rest: that a fire gets a cloud,
//! that the cloud puts it out or lights the next one, comes of it. The weather of the whole sky is another matter (`sky.rs`).
use crate::drift::Lies;
use crate::math::{hypot, square};
use crate::pace::Weather;
use crate::sky::Sky;
use crate::stuff::NONE;
use crate::things::Thing;
use crate::World;
use rapier3d::math::Vector as V;
use serde::{Deserialize, Serialize};

/// How many there are at the most.
const MOST: usize = 12;
/// Metres from the middle to the rim of one with a kilogram of water in it; it grows with the cube root of that.
const WIDE: f32 = 0.92;
/// Kilograms of water one can have, what it has to have to begin to rain, and what is left when it stops.
const FULL: f32 = 1600.;
const HEAVY: f32 = 420.;
const DRY: f32 = 90.;
/// What it has when it rains as hard as the whole sky does in a downpour, and how much harder it can: it is all over one
/// place. Once it rains it goes on as hard until it has rained out.
const POURS: f32 = 220.;
const HARDEST: f32 = 5.;
/// How much less a fire gets of the air it wants where it rains so hard on it: there are drops and steam about it instead.
const DROWNS: f32 = 1.5;
/// What burns under something else gets that rain on so much of it, and loses by it so much of the air it would in the open.
const THROUGH: [f32; 2] = [0.09, 0.2];
/// Degrees from which a thing counts for that as one that is on fire, flames or not.
const GLOWS: f32 = 200.;
/// Seconds until the rain is as hard as it is going to be.
const BEGINS: f32 = 1.;
/// Kilograms of water that a megajoule of heat takes up with it out of wringing wet air.
const TAKES_UP: f32 = 1.25;
/// Kilojoules that a kilogram of steam goes up on, as it turns to cloud and gives back what boiled it.
const LATENT: f32 = 1000.;
/// Which part of the wind a cloud goes with, in a breeze and in a gale, and metres a second of each.
const DRIFTS: [f32; 2] = [0.25, 0.6];
const GALES: [f32; 2] = [4., 12.];
/// Metres a second of air past it that tear away twice as much of it.
const TEARS: f32 = 5.;
/// Of what shoves the air about it, or pulls, such a part moves it, and it goes a third as fast after so many seconds. Of its
/// water so much is scattered by a blast right in it.
const HEAVES: f32 = 0.5;
const CALMS: f32 = 1.2;
const SCATTERS: f32 = 0.6;
/// Metres that a megawatt going up into it bears it up, and no more than so many.
const LIFTS: [f32; 2] = [0.05, 4.];
/// Seconds in which the dry air about it takes most of one that nothing holds up any more, the kilograms a second that any
/// loses, and the megawatts that go up into a ton of it for it to last twice as long.
const WEARS: f32 = 8.;
const FRAYS: f32 = 0.6;
const BEARS_UP: f32 = 30.;
/// Metres it hangs over open ground, over what stands there, and how fast it finds its height.
const HANGS: f32 = 9.5;
const CLEARS: f32 = 3.;
const CLIMBS: f32 = 2.;
/// Metres past its rim from where what goes up still goes into it, and how much harder than by its weight that holds it
/// over the place: what rushes up draws in the air about it.
const DRAWS: f32 = 2.;
const KEEPS: f32 = 4.;
/// Two whose middles are nearer than this part of both their widths are one.
const MEETS: f32 = 0.65;
/// Charge that a megawatt going up parts in a second in one that is wet through; a hundred part ten times as much. From how
/// many kilograms to how many it gets to be wet through, and the part of its charge that is lost in a second.
const PARTS: f32 = 4.;
const SOAKS: [f32; 2] = [200., 600.];
const LEAKS: f32 = 0.02;
/// The charge it can hold, empty and for every kilogram. Of that so much comes down in one stroke.
const HOLDS: [f32; 2] = [120., 0.3];
const LETS_GO: f32 = 0.85;
/// The part of its water that is scattered by that, and how much harder it pours then for a moment.
const SHEDS: f32 = 0.35;
const GUSHES: f32 = 1.5;
/// °C of the day below which what falls out of it is snow, as out of the whole sky. What is hot has that of the ice to melt as well:
/// water so cold would take as much out of it.
const SNOWS: f32 = 3.;
const ICY: f32 = -80.;
/// Metres of height that count for as much as lying at its rim instead of under its middle, for where a stroke comes down.
const RIM: f32 = 7.;
/// The columns it rains on are wetted in turn, one row in so many.
const ROWS: usize = 4;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Cloud {
    pub id: u32,
    pub at: [f32; 3],
    /// Kilograms of water, and of smoke.
    pub water: f32,
    pub soot: f32,
    pub charge: f32,
    /// How hard it rains, 1: as the whole sky does at its worst.
    pub rain: f32,
    /// Megawatts that go up into it, over the last few seconds.
    pub churn: f32,
    /// Kilojoules that came up since the last turn.
    warm: f32,
    /// Which part of the charge it can hold it takes to let go the next time.
    nerve: f32,
    /// Metres a second it goes besides what the wind takes it along.
    vel: [f32; 3],
}

impl Cloud {
    /// Metres from its middle to its rim.
    pub fn radius(&self) -> f32 {
        WIDE * crate::math::cbrt(self.water.max(0.4))
    }

    /// How dark it is, 0..1: water shuts out the light, and smoke more so.
    pub fn dark(&self) -> f32 {
        1. - crate::math::exp(-self.water / 380. - self.soot / 60.)
    }

    /// The charge it can hold.
    pub fn bears(&self) -> f32 {
        HOLDS[0] + HOLDS[1] * self.water
    }

    /// How hard it rains out of it on a place: less toward the rim.
    fn falls(&self, x: f32, z: f32) -> f32 {
        if self.rain <= 0. { return 0. }
        let k = (square(x - self.at[0]) + square(z - self.at[2])).sqrt() / self.radius();
        self.rain * (1. - smooth(0.8, 1.05, k))
    }
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let k = ((x - a) / (b - a)).clamp(0., 1.);
    k * k * (3. - 2. * k)
}

/// What went up from a place: kilojoules, kilograms of water, of smoke.
#[derive(Clone, Copy, Serialize, Deserialize)]
pub(crate) struct Plume {
    at: [f32; 2],
    heat: f32,
    water: f32,
    soot: f32,
}

impl Plume {
    fn lift(&self) -> f32 { self.heat + LATENT * self.water }
}

/// All that went up since the clouds had their last turn.
#[derive(Clone, Default, Serialize, Deserialize)]
pub(crate) struct Plumes(Vec<Plume>);

impl Plumes {
    /// What goes up next to what was told last goes up with it.
    pub fn add(&mut self, [x, z]: [f32; 2], heat: f32, water: f32, soot: f32) {
        let new = Plume { at: [x, z], heat: heat.max(0.), water: water.max(0.), soot: soot.max(0.) };
        if new.lift() <= 0. { return; }
        match self.0.last_mut().filter(|p| square(p.at[0] - x) + square(p.at[1] - z) < 9.) {
            Some(p) => {
                let part = new.lift() / (p.lift() + new.lift());
                p.at = [p.at[0] + (x - p.at[0]) * part, p.at[1] + (z - p.at[1]) * part];
                (p.heat, p.water, p.soot) = (p.heat + new.heat, p.water + new.water, p.soot + new.soot);
            }
            None => self.0.push(new),
        }
    }

    /// Smoke that went up where the last of it did.
    pub fn soot(&mut self, kg: f32) {
        if let Some(p) = self.0.last_mut() { p.soot += kg; }
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct Clouds {
    pub list: Vec<Cloud>,
    born: u32,
    /// Kilograms that fell on things and have yet to come out of one of them.
    pub(crate) owed: f32,
    /// It is cold enough for snow.
    #[serde(skip)]
    snows: bool,
}

impl Clouds {
    /// Whether any rain falls out of them.
    pub(crate) fn rains(&self) -> bool {
        self.list.iter().any(|c| c.rain > 0.)
    }

    /// Whether what falls out of them is snow.
    pub fn snowing(&self) -> bool {
        self.snows
    }

    /// How hard it rains out of them on a place.
    pub fn wets(&self, x: f32, z: f32) -> f32 {
        if self.snows { 0. } else { self.falls(x, z) }
    }

    /// How hard it rains or snows out of them there.
    fn falls(&self, x: f32, z: f32) -> f32 {
        self.list.iter().map(|c| c.falls(x, z)).sum::<f32>().min(HARDEST)
    }

    /// °C of what comes out of them, for what it falls on.
    pub(crate) fn cool(&self, sky: &Sky) -> f32 {
        if self.snows { ICY } else { sky.rain_temp().max(1.) }
    }

    /// How hard it rains out of them on a thing, on how many square metres of it, and how much is left there of the air a fire
    /// on it wants, 0..1. What burns or glows under something else gets a part of it: a fire makes a way for it.
    pub(crate) fn falls_on(&self, th: &Thing) -> (f32, f32, f32) {
        let hot = th.place.burn > 0. || th.place.temp > GLOWS;
        // Snow lies on what is not.
        if self.snows && !hot { return (0., th.sky, 1.); }
        let seen = if hot { th.sky.max(THROUGH[0] * th.place.area) } else { th.sky };
        let hard = if seen > 0. { self.falls(th.pos[0], th.pos[2]) } else { 0. };
        if hard <= 0. { return (0., th.sky, 1.); }
        (hard, seen, 1. / (1. + DROWNS * hard * if th.sky > 0. { 1. } else { THROUGH[1] }))
    }

    /// Kilograms of water in all of them.
    pub fn water(&self) -> f64 {
        self.list.iter().map(|c| f64::from(c.water)).sum::<f64>() - f64::from(self.owed)
    }

    /// The one that what goes up there goes into: the nearest that reaches so far, and a new one if there is none and room
    /// for it.
    fn over(&mut self, x: f32, z: f32, y: f32) -> usize {
        let off = |c: &Cloud| (square(x - c.at[0]) + square(z - c.at[2])).sqrt() - c.radius();
        let near = (0..self.list.len()).min_by(|&a, &b| off(&self.list[a]).total_cmp(&off(&self.list[b])));
        if let Some(k) = near.filter(|&k| off(&self.list[k]) < DRAWS || self.list.len() >= MOST) { return k; }
        self.born += 1;
        self.list.push(Cloud { id: self.born, at: [x, y, z], water: 0., soot: 0., charge: 0., rain: 0., churn: 0., warm: 0., nerve: 1., vel: [0.; 3] });
        self.list.len() - 1
    }

    /// Something shoves the air about a point, as far as `reach`: outward from there so many metres a second, and along `way`.
    /// Those there go along, and are torn. Returns the kilograms that are scattered.
    pub(crate) fn shoved(&mut self, at: V, reach: f32, out: f32, way: V) -> f32 {
        let mut gone = 0.;
        for c in &mut self.list {
            let (off, r) = (V::from(c.at) - at, c.radius());
            // What is small beside it does little to it.
            let near = (1. - (off.length() - r).max(0.) / reach).max(0.) * (reach / (2. * r)).min(1.);
            if near <= 0. { continue; }
            let v = (off.try_normalize().unwrap_or(V::Y) * out + way) * (HEAVES * near);
            c.vel = (V::from(c.vel) + v).into();
            let lost = c.water * SCATTERS * square(near) * (v.length() / 8.).min(1.);
            (c.water, gone) = (c.water - lost, gone + lost);
        }
        gone
    }

    /// Those that have come close are one: it goes on as the larger of them. Returns the kilograms it has no room for.
    fn meet(&mut self) -> f32 {
        let (mut k, mut over) = (0, 0.);
        while k < self.list.len() {
            let a = &self.list[k];
            let close = |b: &Cloud| square(a.at[0] - b.at[0]) + square(a.at[2] - b.at[2]) < square(MEETS * (a.radius() + b.radius()));
            let Some(j) = (k + 1..self.list.len()).find(|&j| close(&self.list[j])) else { k += 1; continue };
            let b = self.list.remove(j);
            let a = &mut self.list[k];
            let part = b.water / (a.water + b.water).max(1e-6);
            if part > 0.5 { a.id = b.id; }
            for i in 0..3 { a.at[i] += (b.at[i] - a.at[i]) * part; }
            a.rain += (b.rain - a.rain) * part;
            for i in 0..3 { a.vel[i] += (b.vel[i] - a.vel[i]) * part; }
            (a.water, a.soot, a.charge, a.churn, a.warm) = (a.water + b.water, a.soot + b.soot, a.charge + b.charge, a.churn + b.churn, a.warm + b.warm);
            over += (a.water - FULL).max(0.);
            a.water = a.water.min(FULL);
            // It may reach one now that it did not before.
            k = 0;
        }
        over
    }
}

impl World {
    /// What has gone up joins the clouds, they go on, and what they have too much of comes down.
    pub(crate) fn cloud_turn(&mut self, dt: f32) {
        self.goes_into_clouds();
        self.clouds.snows = self.sky.temp < SNOWS && self.table.get(self.table.water).flakes != NONE;
        if self.clouds.list.is_empty() {
            self.air.goes_up(-f64::from(std::mem::take(&mut self.clouds.owed)));
            return;
        }
        let _work = crate::trace::work(crate::trace::Air, "clouds", self.clouds.list.len());
        let over = self.clouds.meet();
        self.air.goes_up(f64::from(over));
        for k in 0..self.clouds.list.len() {
            let high = self.hangs(&self.clouds.list[k]);
            let World { clouds, sky, air, fields, .. } = self;
            let c = &mut clouds.list[k];
            let wind = hypot(sky.wind.0, sky.wind.1);
            let part = DRIFTS[0] + (DRIFTS[1] - DRIFTS[0]) * smooth(GALES[0], GALES[1], wind);
            let pulls = V::from(fields.at(c.at, c.vel, false)) * HEAVES;
            let vel = (V::from(c.vel) + pulls * dt) * crate::math::exp(-dt / CALMS);
            c.vel = if vel.length_squared() < 1e-4 { [0.; 3] } else { vel.into() };
            c.at[0] += (part * sky.wind.0 + vel.x) * dt;
            c.at[2] += (part * sky.wind.1 + vel.z) * dt;
            // What rushes up under it bears it up.
            let high = high + (LIFTS[0] * c.churn).clamp(0., LIFTS[1]);
            c.at[1] += (high - c.at[1]).clamp(-CLIMBS * dt, CLIMBS * dt) + vel.y * dt;
            let torn = 1. + square(((1. - part) * wind + vel.length()) / TEARS);
            let came = std::mem::take(&mut c.warm) * 0.001;
            c.churn += (came / dt - c.churn) * (0.5 * dt);
            let lasts = WEARS * (1. + 1000. * c.churn.max(0.) / (BEARS_UP * c.water.max(1.)));
            let lost = ((FRAYS + c.water / lasts) * torn * (1.4 - sky.humid) * dt).min(c.water);
            c.soot -= ((0.01 + 0.02 * c.rain) * dt + lost / c.water.max(1e-6)).min(1.) * c.soot;
            c.water -= lost;
            air.goes_up(f64::from(lost));
            c.charge += (PARTS * c.churn.max(0.).sqrt() * smooth(SOAKS[0], SOAKS[1], c.water) - LEAKS * c.charge) * dt;
            let hard = if c.water > if c.rain > 0. { DRY } else { HEAVY } { (c.water / POURS).clamp(0.4, HARDEST).max(c.rain) } else { 0. };
            c.rain += (hard - c.rain).clamp(-dt / BEGINS, dt / BEGINS);
        }
        self.rains_down(dt);
        self.flashes();
        let World { clouds, ground: g, air, .. } = self;
        clouds.list.retain(|c| {
            let over = g.at(c.at[0], c.at[2]).is_some();
            if c.water > 0.05 && over { return true; }
            air.goes_up(f64::from(c.water));
            false
        });
    }

    fn goes_into_clouds(&mut self) {
        let plumes = std::mem::take(&mut self.air.plumes.0);
        let damp = 0.001 * TAKES_UP * self.sky.humid;
        for p in &plumes {
            let [x, z] = p.at;
            let y = self.ground.height_at(x, z) + 3.;
            let k = self.clouds.over(x, z, y);
            let c = &mut self.clouds.list[k];
            let all = p.water + damp * p.heat;
            let kg = all.min(FULL - c.water).max(0.);
            self.air.goes_up(-f64::from(kg));
            let part = (KEEPS * all / (c.water + all).max(1e-6)).min(1.);
            c.at[0] += (x - c.at[0]) * part;
            c.at[2] += (z - c.at[2]) * part;
            (c.water, c.soot, c.warm) = (c.water + kg, c.soot + p.soot, c.warm + p.lift());
        }
        // The room is used again.
        self.air.plumes.0 = plumes;
        self.air.plumes.0.clear();
    }

    /// How high it is to hang: over whatever stands under it.
    fn hangs(&self, c: &Cloud) -> f32 {
        let (g, r) = (&self.ground, 0.3 * c.radius());
        let low = g.height_at(c.at[0], c.at[2]) + HANGS;
        (0..25).map(|k| {
            let (x, z) = (c.at[0] + (k % 5 - 2) as f32 * r, c.at[2] + (k / 5 - 2) as f32 * r);
            self.shades.over(g, [x, 0., z]).max(g.height_at(x, z)) + CLEARS
        }).fold(low, f32::max)
    }

    /// Their rain on the ground. What stands there takes its own (`touch.rs`), and that is made good here.
    fn rains_down(&mut self, dt: f32) {
        let World { clouds, ground: g, table: t, air, sky, .. } = self;
        let owed = std::mem::take(&mut clouds.owed);
        let much = |c: &Cloud| c.rain * square(c.radius());
        let all: f32 = clouds.list.iter().map(much).sum();
        if all <= 0. {
            air.goes_up(-f64::from(owed));
            return;
        }
        let (squares, turn) = (g.squares(), self.ticks as usize % ROWS);
        let snows = clouds.snows;
        for c in &mut clouds.list {
            if c.rain <= 0. { continue; }
            let mut fell = owed * much(c) / all;
            let r = c.radius();
            let span = |x: f32, n: usize| (((x - r) / g.cell).max(0.) as usize, ((x + r) / g.cell).clamp(0., n as f32) as usize);
            let ((x0, x1), (z0, z1)) = (span(c.at[0], g.w), span(c.at[2], g.h));
            for z in (z0..z1).filter(|z| z % ROWS == turn) {
                for x in x0..x1 {
                    let i = z * g.w + x;
                    let rain = c.falls((x as f32 + 0.5) * g.cell, (z as f32 + 0.5) * g.cell);
                    if rain < 0.02 || g.open[i] <= 0. && !snows || g.near.get(squares.of(i)) == Some(&false) { continue; }
                    let dt = dt * ROWS as f32;
                    let smoke = air.smoke[i];
                    if smoke > 0. { *air.smoke.quiet(i) -= smoke * (crate::air::WASHES * rain * dt).min(1.); }
                    fell += if snows {
                        let kg = crate::ground::RAIN * rain * g.area() * dt;
                        g.snows_on(t, i, Lies { stuff: t.get(t.water).flakes, kg, temp: sky.temp.min(0.) });
                        kg
                    } else {
                        g.weather(t, i, &Weather { sun: 0., rain, temp: sky.rain_temp().max(1.) }, dt)
                    };
                }
            }
            // It had that much, or the open sky over it did.
            let has = fell.min(c.water);
            c.water -= has;
            air.goes_up(-f64::from(fell - has));
        }
    }

    /// What holds more charge than it can lets it down on what stands highest under it.
    fn flashes(&mut self) {
        for k in 0..self.clouds.list.len() {
            let c = &self.clouds.list[k];
            if c.charge < c.nerve * c.bears() { continue; }
            let (at, r, much) = (c.at, c.radius(), LETS_GO * c.charge);
            if self.ground.at(at[0], at[2]).is_none_or(|i| self.ground.near.get(self.ground.squares().of(i)) == Some(&false)) { continue; }
            let (x, z) = (self.rand() - 0.5, self.rand() - 0.5);
            let before = self.struck;
            self.come_down(much, [at[0] + x * r, at[2] + z * r], RIM / (r * r));
            if self.struck == before { continue; }
            self.sky.bolt_from = at;
            let nerve = 0.75 + 0.5 * self.rand();
            let c = &mut self.clouds.list[k];
            (c.charge, c.nerve) = (c.charge - much, nerve);
            // It shakes loose what it had, and tears the cloud open.
            let lost = SHEDS * c.water;
            (c.water, c.rain) = (c.water - lost, (c.rain + GUSHES).min(HARDEST));
            self.air.goes_up(lost.into());
        }
    }
}
