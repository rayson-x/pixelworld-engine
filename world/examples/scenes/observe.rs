//! All there is to see of a world after a step, each with one number for it: what a save would hold, and what it does not
//! (who touches whom, what is left of a blast, the air). A thing, a layer, a person go along whole. What is nothing says
//! nothing, and it does not matter in which field of a struct a number lies: a new field that is empty and one that has
//! moved change no scene. It is not a way to look into the physics library.
use super::*;
use walk::{mix, walk, Hears};

/// What several have in common is written down once and is only a number for the others, in whatever order they come. So
/// these are not gone into, and a field of that kind has to be added here. How large a thing is is asked for apart, and the
/// save at the end has all of it.
const COMMON: [&str; 4] = ["shape", "form", "sod", "blocks"];

/// Something there is to see: what, of whom, which field of it, and one number for that.
#[derive(Clone, Copy)]
pub(super) struct Seen {
    what: &'static str,
    of: u64,
    field: &'static str,
    pub(super) sum: u64,
}

impl std::fmt::Display for Seen {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{} {} {}", self.what, self.of, self.field)
    }
}

#[derive(Default)]
pub(super) struct Look {
    pub(super) all: Vec<Seen>,
    what: &'static str,
    of: u64,
    field: &'static str,
    /// How many structs it is in.
    deep: u32,
    whole: bool,
    salt: u64,
    sum: u64,
}

impl Hears for Look {
    fn enters(&mut self, name: &'static str) -> bool {
        if self.whole {
            return true;
        }
        if self.deep == 0 {
            self.says();
            self.field = name;
        }
        let goes = !COMMON.contains(&name);
        self.deep += u32::from(goes);
        goes
    }

    fn leaves(&mut self) {
        if self.whole {
            return;
        }
        self.deep -= 1;
        if self.deep == 0 {
            self.says();
        }
    }

    fn hears(&mut self, at: u64, bits: u64, _: f64) {
        if bits != 0 {
            self.sum = self.sum.wrapping_add(mix(self.salt ^ at, bits));
        }
    }
}

impl Look {
    /// What is nothing says nothing.
    fn says(&mut self) {
        let sum = std::mem::take(&mut self.sum);
        if sum != 0 {
            self.all.push(Seen { what: self.what, of: self.of, field: self.field, sum });
        }
        self.field = "";
    }

    /// Each field of it for itself.
    fn see(&mut self, what: &'static str, of: impl Into<u64>, it: impl Serialize) {
        (self.what, self.of) = (what, of.into());
        self.salt = mix(what.len() as u64, self.of);
        walk(&it, self);
        self.says();
    }

    /// All of it as one: there are many of these.
    fn see_whole(&mut self, what: &'static str, of: usize, it: impl Serialize) {
        self.whole = true;
        self.see(what, of as u64, it);
        self.whole = false;
    }

    /// One number for everything, in whatever order it came.
    fn sum(&self) -> u64 {
        self.all.iter().fold(0, |s, x| s.wrapping_add(x.sum))
    }
}

impl Yard<'_> {
    pub(super) fn sample(&mut self) {
        let (w, look) = (&mut self.w, &mut self.look);
        let n = self.result.frames.len();
        if !w.unsettled() {
            self.result.open.push(n);
        }
        look.all.clear();
        for (k, e) in w.drain_events().iter().enumerate() {
            let totals = self.events.entry(e.what.name()).or_default();
            totals.0 += 1;
            totals.1 += f64::from(e.size);
            look.see("event", k as u64, (e.what.name(), e.at, e.size, e.stuff));
        }
        for (k, hit) in w.drain_impacts().iter().enumerate() {
            let how = (hit.through, hit.snapped, hit.plug, hit.split, hit.area);
            look.see("hit", k as u64, (hit.id, hit.target, hit.at, how, hit.before, hit.after, hit.work, hit.impulse));
        }
        look.see("who", 0u64, (&w.things.gone, &w.things.born, w.census(), w.unsettled(), w.joints()));
        for t in w.things.iter() {
            look.see("thing", t.id, t);
            look.see("thing (size)", t.id, (t.shape.volume(), t.shape.half()));
            look.see("thing (spin)", t.id, w.spin(t.id));
            look.see("thing (sound)", t.id, t.sound());
            look.see("thing (coat)", t.id, &t.coat);
            look.see("thing (touches)", t.id, w.touching(t.id));
        }
        for p in w.folks() {
            look.see("somebody", p.id, p);
        }
        for (k, drop) in w.spray.iter().enumerate() {
            look.see("drop", k as u64, drop);
        }
        let h = &w.holds;
        for (k, hold) in h.list.iter().enumerate() {
            look.see("hold", k as u64, hold);
        }
        look.see("holds", 0u64, (h.overloads, h.snapped, &h.load, &h.strain, w.swaying().collect::<Vec<_>>()));
        let currents = (w.grounded, w.charge_given, w.struck, w.joule_heat, w.induced, w.induction_work);
        let works = [&w.field_work, &w.flow_work].map(|k| (k.given, k.taken));
        look.see("sums", 0u64, (w.given, w.rained, currents, works));
        let mut blast = Vec::new();
        w.visit_blast_queue(|v| blast.push(v));
        look.see("blast", 0u64, &blast);
        look.see("sky", 0u64, &w.sky);
        look.see("clouds", 0u64, &w.clouds);
        for (id, f) in w.fields_now() {
            look.see("field", id, f);
        }
        look.see("flames", 0u64, w.flame_tips().collect::<Vec<_>>());
        for (k, c) in w.gas.seen(&w.table).enumerate() {
            look.see("gas", k as u64, (c.at, c.drift, c.full, c.lies, c.color, c.temp, c.burn, c.sky));
        }
        let (g, a) = (&w.ground, &w.air);
        for i in 0..g.height.len() {
            look.see_whole("soil", i, g.soil[i]);
            look.see_whole("cover", i, g.cover[i]);
            look.see_whole("pool", i, g.pool[i]);
            look.see_whole("square", i, (g.height[i], g.open[i], g.green[i], g.lie[i], g.flow(&w.table, i), g.drift.at(i)));
            look.see_whole("air", i, (a.temp[i], a.vapor[i], a.smoke[i], a.glow[i]));
        }
        self.tape.see(self.name, n, look);
        self.result.frames.push(mix(self.result.frames.last().copied().unwrap_or(0), look.sum()));
    }

    pub(super) fn finish(mut self) -> Run {
        let mut loose = 0.;
        let mut spread = 0.;
        let mut kinetic = 0.;
        let mut top = 0f32;
        let mut count = 0;
        let mut free = 0;
        for t in self.w.things.iter() {
            count += 1;
            top = top.max(t.pos[1]);
            if !t.free {
                continue;
            }
            free += 1;
            let tons = f64::from(t.mass()) * 0.001;
            loose += tons;
            spread += tons * f64::from(world::math::hypot(t.pos[0] - self.origin[0], t.pos[2] - self.origin[1]));
            kinetic += 0.5 * tons * f64::from(t.vel.iter().map(|v| v * v).sum::<f32>());
        }
        if count > 0 || self.w.holds.snapped > 0 {
            self.read("standing", count - free);
            self.read("loose", free);
            self.read("loose_t", loose);
            self.read("spread_t_m", spread);
            self.read("top_m", top);
            self.read("motion_kj", kinetic);
            self.read("broken_joins", self.w.holds.snapped as f64);
        }
        self.read("water_kg", self.w.water());
        self.read("charge", self.w.charge());
        self.read("spray_kg", self.w.spray.iter().map(|p| f64::from(p.kg)).sum::<f64>());
        self.read("peak_air_c", self.w.air.temp.iter().copied().fold(f32::NEG_INFINITY, f32::max));
        self.read("soil_water_kg", self.w.ground.soil.iter().map(|p| f64::from(p.water)).sum::<f64>());
        for (event, (count, size)) in self.events {
            self.result.values.insert(format!("events.{event}"), count as f64);
            self.result.values.insert(format!("size.{event}"), size);
        }
        // What lies deep under the ground, and all a save would say.
        let (w, look, n) = (&mut self.w, &mut self.look, self.result.frames.len());
        look.all.clear();
        for s in w.table.all() {
            look.see("earth", s.id, w.earth_mass(s.id));
        }
        self.result.frames.push(mix(self.result.frames[n - 1], look.sum()));
        look.see("save", 0u64, w.save(&mut |_| Vec::new()));
        self.tape.see(self.name, n, look);
        self.result
    }
}
