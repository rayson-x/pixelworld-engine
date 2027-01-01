//! A pool follows the slope of the surface while the ground can support it.
//! Pull it clear and each parcel has to travel all the way to where it lands. What lies loose on the
//! ground holds to nothing either: it comes up as crumbs, and is ground again where they come down.
use crate::bodies::STEP;
use crate::ground::FILM;
use crate::heaps::{Way, CRUMBLES};
use crate::place::Place;
use crate::stuff::{Phase, StuffId, Table};
use crate::terrain::SLICE;
use crate::things::ThingId;
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;

/// In each step one column in so many gives up its loose earth, down to a `SLICE` of it, so that it streams;
/// a crumb is of no more than a layer so deep, and no more than so many of them are in the air.
const TURNS: u32 = 12;
const CRUMB: f32 = 0.17;
/// Kilograms. A parcel of no more water than this is a drop or a gush over an edge, not a body of water.
pub const DROP: f32 = 3.;
const CRUMBS: usize = 6000;
/// Kilograms of water that cling to a square metre of whatever it hits.
const CLINGS: f32 = 1.;
/// °C from which on what comes on something loose does not pass it by: it puts it out, or melts on it.
const HOT: f32 = 120.;
/// The part of a heap hanging in the air that is not air. How fast a parcel that is too near its middle goes out,
/// in metres per second for each metre, and how fast it goes round to where there is room.
const FILLS: f32 = 0.6;
const OUT: f32 = 5.;
const ROUND: f32 = 2.;
/// Kilograms of one parcel of a body of water that nothing holds any more, and no more parcels than this.
const LUMP: f32 = 8.;
const LUMPS: usize = 40;
/// Kilograms of a pool that a field takes up from one column at once: less than that stays till there is so much.
const LIFTS: f32 = 0.1;
/// Of a body of water that comes down, the part that goes up again for each metre per second, and the most of it.
const BACK: f32 = 0.06;
const MOST: f32 = 0.35;

#[derive(Clone, Copy, Default, serde::Serialize, serde::Deserialize)]
pub struct Spray {
    pub at: [f32; 3],
    pub vel: [f32; 3],
    pub kg: f32,
    pub stuff: StuffId,
    pub temp: f32,
    /// How wet a crumb is, 0..1.
    pub wet: f32,
    /// A number of its own (`number`), for whatever should not be the same for all of them.
    pub seed: u32,
}

/// The number of the `k`th parcel out of a column: those that come up side by side have nothing in common.
pub(crate) fn number(i: usize, k: usize) -> u32 {
    ((i * 8 + k) as u32).wrapping_mul(0x9e37_79b9)
}

/// Whether a step goes to something so far off from where it starts, and after which part of it.
fn meets(d: V, step: V) -> Option<f32> {
    if d.length_squared() < 1e-8 || d.dot(step) <= 0. {
        return None;
    }
    let f = d.dot(step) / step.length_squared().max(1e-12);
    (f <= 1.001 && (d - step * f).length_squared() <= 0.0025).then_some(f)
}

impl Spray {
    /// Whether it is water that drips or runs over an edge, and no body of it.
    pub fn drips(&self, t: &Table) -> bool {
        self.stuff == t.water && self.kg <= DROP
    }

    /// The way along the ground it goes where nothing tells it which.
    fn heading(&self) -> V {
        let (sin, cos) = crate::math::sin_cos((self.seed & 0xffff) as f32 * (std::f32::consts::TAU / 65536.));
        V::new(cos, 0., sin)
    }

    /// Its place about the middle of a heap that hangs in the air, spread evenly over all of them.
    fn way(&self) -> V {
        let up = (self.seed >> 16) as f32 / 32768. - 1.;
        self.heading() * (1. - up * up).max(0.).sqrt() + V::Y * up
    }
}

impl World {
    /// Loose earth a field lifts comes up as crumbs, as wet as it lay.
    pub(crate) fn crumbs(&mut self) {
        let turn = (self.steps % u64::from(TURNS)) as u32;
        for i in self.fields.cells(&self.ground) {
            if (number(i, 0) >> 16) % TURNS != turn || !self.airy() {
                continue;
            }
            self.crumb(i);
        }
    }

    /// A delayed clod may expose loose material after the column's
    /// turn has passed. Let it catch that turn once, without waiting
    /// another whole circuit before the next pull.
    pub(crate) fn missed_crumb(&mut self, i: usize, since: u64) {
        let turn = (number(i, 0) >> 16) % TURNS;
        let age = (self.steps % u64::from(TURNS) + u64::from(TURNS - turn)) % u64::from(TURNS);
        if age < self.steps - since && self.airy() { self.crumb(i); }
    }

    fn crumb(&mut self, i: usize) {
        if self.lift_drift(i) || self.lift_litter(i) { return; }
        let Some(top) = self.ground.top(&self.table, i).filter(|b| b.loose && b.kg > 0.) else { return };
        let at = self.ground.center(i);
        let up = self.fields.at(at, [0.; 3], self.table.get(top.stuff).magnetic)[1] - 9.81;
        if up <= 0. {
            return;
        }
        let Some((bed, water, temp)) = self.ground.take(&self.table, i, SLICE) else { return };
        self.scatter(Spray { at, stuff: bed.stuff, temp, ..Default::default() }, bed.kg, water, (0.1 * up).min(4.));
    }

    /// Water that nothing holds any more goes on as it went, and falls apart under its own weight.
    pub(crate) fn spill(&mut self, at: [f32; 3], vel: [f32; 3], kg: f32, temp: f32) {
        let water = self.table.water;
        self.events.push(Event { what: What::Splash, at, size: kg / BUCKET, stuff: water });
        let n = ((kg / LUMP).ceil() as usize).clamp(1, LUMPS);
        // As a ball of it is wide, and as fast as it would sink to half of that.
        let wide = crate::math::cbrt(kg / (self.table.get(water).density * std::f32::consts::PI * 4. / 3.));
        let fast = (9.81 * wide).sqrt();
        for k in 0..n {
            let seed = number((self.rand() * 65536.) as usize, k);
            let mut p = Spray { at, vel, kg: kg / n as f32, stuff: water, temp, wet: 0., seed };
            let way = p.way() * crate::math::cbrt((k as f32 + 0.5) / n as f32);
            p.at = (V::from(at) + way * wide).into();
            p.vel = (V::from(vel) + way * fast).into();
            self.spray.push(p);
        }
    }

    /// How much dust can rise at a place, of all there is, 0..1. Rain lays it, and so does water that is there, in the
    /// ground, on it or in the air.
    pub fn dusty(&self, at: [f32; 3]) -> f32 {
        let (g, t) = (&self.ground, &self.table);
        let Some(i) = g.at(at[0], at[2]) else { return 1. };
        let rain = if at[1] + 0.5 > self.shades.over(g, at) { (self.sky.rain + self.clouds.wets(at[0], at[2])).min(1.) } else { 0. };
        let near = |p: &&Spray| p.stuff == t.water && V::from(p.at).distance_squared(at.into()) < 2.;
        let flies = self.spray.iter().filter(near).map(|p| p.kg).sum::<f32>();
        let lies = g.depth(t, i) / FILM.max(5e-4);
        (1. - rain) * (1. - (0.1 * flies).min(1.)) * (1. - lies.min(1.)) * (1. - (2.5 * g.soil[i].wet(t) - 1.25).clamp(0., 1.))
    }

    /// Whether there is room for more crumbs in the air.
    pub(crate) fn airy(&self) -> bool {
        self.spray.len() < CRUMBS
    }

    /// Earth as wide as a column, its top where `whole` is and all of it going as that goes, is crumbs from now on, the
    /// fewer the more there are in the air already. They go up at no more than `up` besides.
    pub(crate) fn scatter(&mut self, whole: Spray, kg: f64, water: f32, up: f32) {
        let (s, at, vel) = (self.table.get(whole.stuff), whole.at, V::from(whole.vel));
        let (cell, deep) = (self.ground.cell, kg as f32 / (self.ground.area() * s.density));
        let room = s.soak * kg as f32;
        let wet = if room > 0. { (water / room).min(1.) } else { 0. };
        // A saturated clod can still have water on its surface. The
        // crumbs carry up to capacity. The rest continues as liquid.
        if water > room {
            self.spray.push(Spray { stuff: self.table.water, wet: 0., kg: water - room, ..whole });
        }
        let n = ((deep / CRUMB).ceil() as usize).clamp(1, (CRUMBS / 4 / (self.spray.len() + 1)).max(1));
        let mut rest = kg;
        for k in 0..n {
            let [x, y, z, much, fast]: [f32; 5] = std::array::from_fn(|_| self.rand());
            let part = if k + 1 == n { rest } else { rest * f64::from(0.7 + 0.6 * much) / (n - k) as f64 };
            let kg = part as f32;
            rest -= f64::from(kg);
            let at = [at[0] + (x - 0.5) * cell, at[1] - deep * (k as f32 + y) / n as f32, at[2] + (z - 0.5) * cell];
            let seed = number((x * 65536.) as usize, k);
            self.spray.push(Spray { at, vel: (vel + V::Y * (up * fast)).into(), kg, wet, seed, ..whole });
        }
    }

    /// What has broken past holding together is crumbs from now on where a field has hold of it, as fast as it was
    /// going and as wet. What water it had besides goes on as water.
    pub(crate) fn mill(&mut self, id: ThingId) {
        let _work = crate::trace::work(crate::trace::Spray, "grinding", 1);
        let Some(th) = self.things.get(id) else { return };
        let (p, mid, vel, half) = (th.place, V::from(th.pos), V::from(th.vel), th.shape.half());
        let spin: V = th.body.map_or(V::ZERO, |b| self.bodies.spin(b).into());
        let (mut bits, mut over) = (Vec::new(), p.water);
        for (stuff, kg) in [(p.stuff, p.mass), (p.ash_of, p.ash)] {
            if kg <= 0. { continue; }
            let room = self.table.get(stuff).soak * kg;
            let wet = if room > 0. { (p.water / (p.mass + p.ash) * kg / room).min(1.) } else { 0. };
            over -= wet * room;
            let deep = kg / (self.ground.area() * self.table.get(stuff).density);
            let n = ((deep / CRUMB).ceil() as usize).clamp(1, (CRUMBS / 4 / (self.spray.len() + 1)).max(1));
            for k in 0..n {
                let [x, y, z, own]: [f32; 4] = std::array::from_fn(|_| self.rand());
                let at = self.things.get(id).unwrap().to_world([(1.6 * x - 0.8) * half[0], (1.6 * y - 0.8) * half[1], (1.6 * z - 0.8) * half[2]]);
                let vel = vel + spin.cross(V::from(at) - mid);
                bits.push(Spray { at, vel: vel.into(), kg: kg / n as f32, stuff, temp: p.temp, wet, seed: number((own * 65536.) as usize, k) });
            }
        }
        self.spray.append(&mut bits);
        self.events.push(Event { what: What::Shatter, at: mid.into(), size: (p.mass + p.ash) / BUCKET, stuff: p.stuff });
        if over > 1e-3 {
            self.spill(mid.into(), vel.into(), over, p.mixed(&self.table).temp);
        }
        self.things.get_mut(id).unwrap().place.water = 0.;
        self.end(id);
    }

    /// What a field draws to a point takes up room there: each parcel comes no nearer to it than the ball that all
    /// nearer to it makes, the loose things there with them, and hangs in it, round on the side where it has its place.
    /// Bits go as parcels do: they press on nothing.
    fn make_room(&self, parcels: &mut [Spray]) {
        let t = &self.table;
        for f in self.fields.all().filter(|f| f.radial < 0. && !f.magnetic) {
            let mid = V::from(f.at);
            let away = |at: [f32; 3]| V::from(at).distance(mid);
            if !parcels.iter().any(|p| away(p.at) < f.radius) {
                continue;
            }
            // How far, how many cubic metres, and which parcel: none for a thing.
            let things = self.things.iter().filter(|th| th.free && !th.spent).map(|th| (away(th.pos), th.place.mass / t.get(th.place.stuff).density, usize::MAX));
            let mut lot: Vec<(f32, f32, usize)> = parcels.iter().enumerate().map(|(k, p)| (away(p.at), p.kg / t.get(p.stuff).density, k))
                .chain(things).filter(|l| l.0 < f.radius).collect();
            lot.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.2.cmp(&b.2)));
            let mut nearer = 0.;
            for (far, much, k) in lot {
                let room = crate::math::cbrt(nearer / (FILLS * std::f32::consts::PI * 4. / 3.));
                nearer += much;
                let Some(p) = parcels.get_mut(k).filter(|_| far < room) else { continue };
                let (v, way) = (V::from(p.vel), p.way());
                let out = (V::from(p.at) - mid).try_normalize().unwrap_or(way);
                let pull = V::from(self.fields.at(p.at, p.vel, t.get(p.stuff).magnetic)) - 9.81 * V::Y;
                let along = (v - out * v.dot(out)) * 0.8 + (way - out * way.dot(out)) * (0.2 * ROUND);
                p.vel = (along + out * ((room - far) * OUT) - pull * STEP).into();
            }
        }
    }

    /// A film clings to the surface. It still conducts, as it does after a pool drains downhill.
    fn lift_liquid(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        for i in self.fields.cells(g) {
            let depth = g.depth(t, i);
            if g.pool[i].mass < FILM * g.area() * t.get(g.pool[i].stuff).density + LIFTS || depth <= FILM {
                continue;
            }
            if self.spray.len() >= CRUMBS { return; }
            let mut at = g.center(i);
            at[1] += depth;
            let stuff = g.pool[i].stuff;
            let s = t.get(stuff);
            let (x, z) = g.flow(t, i);
            let vel = [x, 0., z];
            if self.fields.at(at, vel, s.magnetic)[1] <= 9.81 {
                continue;
            }
            let left = FILM * g.area() * s.density;
            let p = &mut g.pool[i];
            let kg = p.mass - left;
            p.mass = left;
            self.spray.push(Spray { at, vel, kg, stuff, temp: p.temp, wet: 0., seed: number(i, 0) });
        }
    }

    pub(crate) fn fly(&mut self) {
        let lift = self.fields.active() && (self.steps % 3 == 1 || self.steps >= self.ground.land.next_pull);
        let bits: Vec<ThingId> = if self.fields.all().any(|f| f.radial < 0. && !f.magnetic) {
            self.things.iter().filter(|th| th.free && th.spent).map(|th| th.id).collect()
        } else {
            Vec::new()
        };
        if !lift && self.spray.is_empty() && bits.is_empty() {
            return;
        }
        let start = std::time::Instant::now();
        if lift {
            self.lift_liquid();
        }
        if !self.spray.is_empty() || !bits.is_empty() {
            self.nearby.refresh(&self.ground, &self.things);
            let mut parcels = std::mem::take(&mut self.spray);
            let crumbs = parcels.len();
            parcels.extend(bits.iter().filter_map(|&id| self.things.get(id)).map(|th| Spray { at: th.pos, vel: th.vel, kg: th.mass(), stuff: th.place.stuff, temp: th.place.temp, wet: 0., seed: number(th.id as usize, 1) }));
            self.make_room(&mut parcels);
            for (p, id) in parcels.drain(crumbs..).zip(bits) {
                let th = self.things.get(id).unwrap();
                if let (true, Some(b)) = (p.vel != th.vel, th.body) { self.bodies.launch(b, p.vel.into()); }
            }
            // Solid crumbs collide only with fixed things. In a shower
            // over bare ground the entire dynamic pile can be ignored.
            let fixed = parcels.len() < 64 || self.things.iter().any(|th| !th.free);
            parcels.retain_mut(|p| self.flight(p, fixed));
            // What splashed up in this step.
            parcels.append(&mut self.spray);
            self.spray = parcels;
        }
        self.spent.spray += start.elapsed().as_secs_f64();
    }

    fn flight(&mut self, p: &mut Spray, fixed: bool) -> bool {
        let (g, t) = (&mut self.ground, &self.table);
        let push = V::from(self.fields.at(p.at, p.vel, t.get(p.stuff).magnetic));
        let before = V::from(p.vel);
        let wind = self.wafts.bears(t, g, &self.air, p);
        let v = (before + (push + wind - 9.81 * V::Y) * STEP) / (1. + 0.15 * STEP);
        self.field_work.record(p.kg * push.dot(before), p.kg * push.dot(v));
        let v = self.fields.turned(p.at.into(), v, 0., STEP).map_or(v, |t| t.1);
        p.vel = v.into();
        let solid = t.get(p.stuff).phase != Phase::Liquid;
        // Of what drips or runs one in four is heard.
        let heard = !p.drips(t) || p.seed >> 30 == 0;
        // Follow the path across cell boundaries, even for a fast sideways jet.
        let n = (v.length() * STEP / (0.5 * g.cell)).ceil().clamp(1., 64.) as usize;
        let step = v * (STEP / n as f32);
        for _ in 0..n {
            let prev = p.at;
            p.at = (V::from(prev) + step).into();
            if solid {
                // Nothing loose leaves the world.
                (p.at[0], p.at[2]) = (p.at[0].clamp(0., g.cell * g.w as f32 - 0.01), p.at[2].clamp(0., g.cell * g.h as f32 - 0.01));
            }
            let [x, y, z] = p.at;
            let Some(i) = g.at(x, z) else {
                g.ran_off += p.kg;
                return false;
            };
            if p.glows(t) {
                p.fades(if g.open[i] > 0. { self.sky.wets() + self.clouds.wets(x, z) } else { 0. }, STEP / n as f32);
                let on = self.nearby.over(i).iter().copied().find(|&id| self.things.get(id).is_some_and(|th| th.place.burn <= 0. && V::from(th.nearest(p.at)).distance_squared(p.at.into()) < 0.004));
                if let Some(th) = on.and_then(|id| self.things.get_mut(id)) { p.lights(t, &mut th.place); }
            }
            // A crumb runs off whatever stands in its way, and so does a liquid that nothing soaks up. What is loose is
            // not in the way, unless it is hot: it is on its way itself. One in a thousand goes through all the same, or
            // what finds no way off would stay there for good.
            if p.stuff != t.water && fixed && (p.seed ^ self.steps as u32).wrapping_mul(0x9e37_79b9) >> 22 != 0 {
                let (mut along, mut met, mut by) = (v, false, None);
                let clings = crate::coats::clings(t, p.stuff);
                for th in self.nearby.over(i).iter().filter_map(|&id| self.things.get(id)).filter(|th| !th.free || clings || th.place.temp > HOT) {
                    let d = V::from(th.nearest(prev)) - V::from(prev);
                    if meets(d, step).is_some() {
                        let into = d.normalize();
                        along -= into * along.dot(into).max(0.);
                        (met, by) = (true, Some(th.id));
                    }
                }
                if met {
                    if let Some(th) = by.and_then(|id| self.things.get_mut(id)) {
                        crate::melts::sears(t, p, th, STEP);
                        self.air.vapor[i] += crate::melts::douses(t, p, th);
                        if clings { p.kg -= th.coats(t, p.stuff, p.kg, p.temp); }
                        if p.kg < 1e-4 { return false; }
                    }
                    p.at = (V::from(prev) + along * (STEP / n as f32)).into();
                    p.vel = (along * 0.9 + p.heading() * 0.15).into();
                    return true;
                }
            }
            // The first surface in the path takes the drops. Water held beyond capacity
            // drains off through the same rule that empties a wet thing in rain.
            if p.stuff == t.water {
                let mut hit: Option<(f32, crate::things::ThingId)> = None;
                for &id in self.nearby.over(i) {
                    let Some(th) = self.things.get(id) else {
                        continue;
                    };
                    // The grid indexes x and z only. Reject things above or
                    // below the swept drop before projecting onto every face.
                    let gap = (prev[1] - th.pos[1]).abs() - step.y.abs() * 1.001 - 0.051;
                    if gap > 0. && gap * gap > V::from(th.shape.half()).length_squared() { continue; }
                    // A drop can meet a face only if its swept segment
                    // reaches the block's local bounds, allowing for the
                    // same radius and end tolerance as meets().
                    if let crate::things::Shape::Hull(h) = &th.shape {
                        let q = V::from(th.to_local(prev));
                        let gap = (q - h.high).max(h.low - q).max_element() - 0.051;
                        if gap > 0. && gap * gap > 1.003 * step.length_squared() { continue; }
                    }
                    let Some(f) = meets(V::from(th.nearest(prev)) - V::from(prev), step) else { continue };
                    if hit.is_none_or(|h| f < h.0) {
                        hit = Some((f, id));
                    }
                }
                if let Some((_, id)) = hit {
                    let th = self.things.get_mut(id).unwrap();
                    // A body of it stays only as far as it soaks in, or clings. The rest runs off and goes on.
                    let holds = (th.place.water_room(t) + CLINGS * th.place.area - th.place.water).max(0.);
                    let stays = if p.kg <= DROP { p.kg } else { holds.min(p.kg) };
                    let into = (V::from(th.nearest(prev)) - V::from(prev)).try_normalize().unwrap_or(v.normalize_or_zero());
                    let steam = th.place.drops(t, stays, p.temp, th.foot().min(g.area()));
                    th.ruffle(stays);
                    self.air.vapor[i] += steam;
                    if heard {
                        self.events.push(Event { what: What::Splash, at: p.at, size: p.kg / BUCKET, stuff: p.stuff });
                    }
                    if stays < p.kg {
                        let along = v - into * v.dot(into).max(0.);
                        p.kg -= stays;
                        p.at = (V::from(prev) + along * (STEP / n as f32)).into();
                        p.vel = (along * 0.9 + p.heading() * 0.15).into();
                        return true;
                    }
                    return false;
                }
            }
            // A crumb sinks through what stands on the ground, and is out of the ground before it can come down.
            let caved = g.land.caves.room(i, prev[1]).copied();
            let floor = match caved {
                Some(r) => r.lo + if solid { 0. } else { r.deep },
                None => g.height_at(x, z) + g.drifted(t, i) + if solid { 0. } else { g.depth(t, i) },
            };
            // Against a wall it goes no further, and comes down before it.
            if caved.is_none() && floor - y > 0.6 && g.at(prev[0], prev[2]).is_some_and(|j| j != i && g.stand(t, j, prev[1]).0 <= prev[1] + 0.05) {
                (p.at[0], p.at[2]) = (prev[0], prev[2]);
                p.vel = [-0.1 * v.x, v.y, -0.1 * v.z];
                return true;
            }
            if y > floor || solid && step.y > 0. {
                if let Some(r) = caved.filter(|r| y > r.hi) {
                    // The roof.
                    p.at[1] = r.hi - 0.02;
                    p.vel[1] = 0.;
                    return true;
                }
                continue;
            }
            if caved.is_some() {
                if solid {
                    g.lay_in(t, i, prev[1], p.stuff, p.kg.into(), p.wet * t.get(p.stuff).soak * p.kg, p.temp);
                } else if p.stuff == t.water {
                    g.pour_in(t, i, prev[1], p.kg, p.temp);
                } else {
                    g.pour(t, i, p.stuff, p.kg, p.temp);
                }
                return false;
            }
            if solid {
                if p.glows(t) && g.depth(t, i) <= FILM && !g.drift.lies(i) {
                    let on = if g.cover[i].is_empty() { &mut g.soil[i] } else { &mut g.cover[i] };
                    p.lights(t, on);
                }
                if let Some((kg, runs, temp)) = crate::melts::strews(t, p, g, i) {
                    self.spray.push(Spray { at: [x, floor + 0.1, z], vel: [0., -0.5, 0.], kg, stuff: runs, temp, wet: 0., seed: p.seed.rotate_left(7) });
                    if p.kg < 1e-4 { return false; }
                }
                let water = p.wet * t.get(p.stuff).soak * p.kg;
                if crate::terrain::grain(t, p.stuff) {
                    let way = Way { fields: &self.fields, things: &self.things, nearby: &self.nearby, turn: p.seed >> 8 };
                    g.comes_down(t, i, p.stuff, p.kg.into(), water, p.temp, CRUMBLES, &way);
                } else {
                    g.heap(t, i, &Place { water, ..Place::of(p.stuff, p.kg, g.area(), p.temp) });
                }
                // One in eight is heard.
                let deep = g.depth(t, i);
                if p.seed >> 29 == 0 {
                    self.events.push(if deep > FILM {
                        Event { what: What::Splash, at: [x, floor + deep, z], size: p.kg / BUCKET, stuff: g.pool[i].stuff }
                    } else {
                        Event { what: What::Thud, at: [x, floor, z], size: p.kg * v.length() / 100., stuff: p.stuff }
                    });
                }
                return false;
            }
            let mut kg = p.kg;
            // The harder a body of it comes down the more of it splashes up again, and that comes down as drops.
            let hard = v.length();
            if p.stuff == t.water && kg > DROP && hard > 2. && self.spray.len() < 200 {
                let up = kg * (BACK * hard).min(MOST);
                let n = ((up / DROP).ceil() as usize).clamp(3, 8);
                let each = (up / n as f32).min(0.9 * DROP);
                for k in 0..n {
                    let mut q = Spray { at: [x, floor + 0.02, z], kg: each, seed: number(p.seed as usize >> 4, k), ..*p };
                    let own = (q.seed >> 16) as f32 / 65536.;
                    let along = V::new(v.x, 0., v.z) * 0.5 + q.heading() * (hard * (0.15 + 0.25 * own));
                    q.vel = (along + V::Y * (hard * (0.55 - 0.3 * own))).into();
                    self.spray.push(q);
                    kg -= each;
                }
            }
            if p.stuff == t.water && !g.cover[i].is_empty() {
                let area = g.area();
                let c = &mut g.cover[i];
                let take = (c.water_room(t) - c.water).max(0.).min(kg);
                self.air.vapor[i] += c.drops(t, take, p.temp, area);
                kg -= take;
            }
            g.pour(t, i, p.stuff, kg, p.temp);
            if !p.drips(t) {
                g.shove(t, &[i], [v.x * kg, v.z * kg], [v.x, v.z]);
            }
            if heard {
                self.events.push(Event { what: What::Splash, at: [x, floor, z], size: p.kg / BUCKET, stuff: p.stuff });
            }
            return false;
        }
        true
    }
}

#[test]
fn scattering_a_soaked_piece_keeps_the_surface_water() {
    let mut w = World::new(8, 8, 0.5, 3);
    for stuff in [w.table.id("dirt"), w.table.id("stone")] {
        let before = w.water();
        let water = 10. * w.table.get(stuff).soak + 3.5;
        w.scatter(Spray { at: [2., 5., 2.], stuff, ..Default::default() }, 10., water, 0.);
        assert!((w.water() - before - water).abs() < 0.001);
    }
}
