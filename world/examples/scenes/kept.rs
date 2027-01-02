//! What a save keeps. All there is to be told of a world is written down before it is put away and again as soon as it is
//! back, number by number, and each is held against the one it was. What is off is a part of what there was, in
//! hundredths: 100 is gone. So it says the same whether a scene has a little or a lot of something.
//!
//! A field that somebody gives a thing, a place or anybody comes along by itself. What only the world keeps to itself has
//! to be asked for here.
use super::*;
use walk::{walk, Hears};

/// What it is, whose it is, which of them, and how much.
#[derive(Default)]
pub(super) struct Told(BTreeMap<String, BTreeMap<[u64; 2], f64>>);

/// Worked out again from the rest, or about when something has its turn. `shape` and what has one are told by their size.
const AGAIN: [&str; 15] =
    ["id", "turn", "moved", "quiet", "was", "weighed", "sky", "until", "met", "shape", "form", "sod", "blocks", "came", "parts"];
/// Nobody there was before.
const NEW: u64 = u32::MAX as u64;

struct Teller<'a> {
    told: &'a mut Told,
    name: String,
    whose: u64,
}

impl Hears for Teller<'_> {
    fn enters(&mut self, name: &'static str) -> bool {
        let goes = !AGAIN.contains(&name);
        if goes {
            self.name = format!("{}.{name}", self.name);
        }
        goes
    }

    fn leaves(&mut self) {
        self.name.truncate(self.name.rfind('.').unwrap());
    }

    fn hears(&mut self, at: u64, _: u64, x: f64) {
        self.told.put(&self.name, self.whose, at, x);
    }
}

impl Told {
    fn put(&mut self, name: &str, whose: u64, which: u64, x: impl Into<f64>) {
        let all = self.0.entry(name.to_string()).or_default();
        *all.entry([whose, which]).or_default() += x.into();
    }

    fn tell(&mut self, name: &str, whose: u64, it: impl Serialize) {
        walk(&it, &mut Teller { told: self, name: name.into(), whose });
    }

    /// Kilograms go by their stuff. Where there is nothing, nothing is warm.
    fn place(&mut self, name: &str, whose: u64, p: &world::place::Place) {
        for (stuff, kg) in [(p.stuff, p.mass), (p.ash_of, p.ash)] {
            if kg > 0. {
                self.put(&format!("{name}.kg"), whose, stuff.into(), kg);
            }
        }
        if p.mass + p.ash > 0. {
            for (k, x) in [("temp", p.temp), ("whole", p.full), ("owed", p.owed), ("burn", p.burn), ("water", p.water)] {
                self.put(&format!("{name}.{k}"), whose, 0, x);
            }
        }
        self.put(&format!("{name}.charge"), whose, 0, p.charge);
    }

    /// `name`: what a thing that is back was called before.
    pub(super) fn of(w: &World, name: impl Fn(ThingId) -> Option<ThingId>) -> Told {
        let id = |id| name(id).map_or(NEW, u64::from);
        let mut s = Told::default();
        for t in w.things.iter() {
            let whose = id(t.id);
            s.tell("thing", whose, t);
            s.tell("thing.size", whose, (t.shape.volume(), t.shape.half(), t.place.area));
            s.tell("thing.spin", whose, w.spin(t.id));
            if let Some(c) = &t.coat {
                s.place("thing.coat", whose, c);
            }
        }
        // What lies still is given a hair of speed when it is back.
        for name in ["thing.vel", "thing.spin"] {
            s.0.entry(name.into()).or_default().retain(|_, x| x.abs() > 1e-4);
        }
        for h in w.holds.list.iter().filter(|h| !h.broken) {
            let ends = h.b.map_or(NEW + 1, &id) << 32 | id(h.a);
            s.put("hold.area", ends, 0, h.area);
            s.tell("hold.at", ends, h.at);
            s.tell("hold.bears", ends, [h.a_on_b, h.b_on_a]);
            s.tell("hold.spread", ends, h.spread);
            s.tell("hold.gave", ends, [h.gave, h.one]);
        }
        s.put("joints", 0, 0, w.joints() as f64);
        for (k, v) in w.folks().iter().enumerate() {
            s.tell("folk", k as u64, v);
        }
        for (k, v) in w.spray.iter().enumerate() {
            s.tell("spray", k as u64, v);
        }
        for (k, v) in w.fields_now() {
            s.tell("field", k.into(), v);
        }
        s.tell("sky", 0, &w.sky);
        s.tell("clouds", 0, &w.clouds);
        s.put("in_hand.m3", 0, w.in_hand().0.into(), w.in_hand().1);
        let sums = [w.charge_given, w.struck, w.induced, w.induction_work, w.grounded, w.joule_heat];
        s.tell("sums", 0, (w.rained, w.given, sums));
        s.land(w);
        s
    }

    fn land(&mut self, w: &World) {
        let (g, a, t) = (&w.ground, &w.air, &w.table);
        for i in 0..g.height.len() {
            let whose = i as u64;
            for (name, p) in [("soil", &g.soil[i]), ("cover", &g.cover[i]), ("pool", &g.pool[i])] {
                self.place(name, whose, p);
            }
            let (x, z) = g.flow(t, i);
            let (snow, lies) = (g.drift.at(i), g.litter(t, i));
            for (name, which, v) in [
                ("height", 0, g.height[i]),
                ("green", 0, g.green[i]),
                ("lie", 0, g.lie[i][0]),
                ("lie", 1, g.lie[i][1]),
                ("flow", 0, x),
                ("flow", 1, z),
                ("ice", 0, g.ice(i)),
                ("mud", 0, g.mud(t, i)),
                ("snow.kg", 0, snow.kg),
                ("snow.temp", 0, if snow.kg > 0. { snow.temp } else { 0. }),
                ("litter.kg", 0, lies.1),
                ("air.temp", 0, a.temp[i]),
                ("air.vapor", 0, a.vapor[i]),
                ("air.smoke", 0, a.smoke[i]),
            ] {
                if v != 0. {
                    self.put(name, whose, which, v);
                }
            }
        }
        for s in t.all() {
            self.put("earth.kg", s.id.into(), 0, w.earth_mass(s.id));
        }
    }

    /// What hangs in the air is only there again with the next turn of the rules: kilograms of each, and how much warmer
    /// than the day it is.
    pub(super) fn of_gas(w: &World) -> Told {
        let mut s = Told::default();
        for k in w.table.all() {
            s.put("gas.kg", k.id.into(), 0, w.gas.mass(k.id));
        }
        for cloud in w.gas.seen(&w.table) {
            s.put("gas.warm", 0, 0, (cloud.temp - w.sky.temp).max(0.));
        }
        s
    }

    /// Of each, the hundredths that are off now. Less than one in ten thousand is none.
    pub(super) fn lost(&self, now: &Told) -> BTreeMap<String, f64> {
        let none = BTreeMap::new();
        let mut out = BTreeMap::new();
        for name in self.0.keys().chain(now.0.keys()) {
            let (was, now) = (self.0.get(name).unwrap_or(&none), now.0.get(name).unwrap_or(&none));
            let (mut off, mut all) = (0., 0.);
            for (k, a) in was {
                let b = now.get(k).copied().unwrap_or(0.);
                off += (a - b).abs();
                all += a.abs().max(b.abs());
            }
            for b in now.iter().filter(|b| !was.contains_key(b.0)) {
                off += b.1.abs();
                all += b.1.abs();
            }
            let part = 100. * off / all.max(f64::MIN_POSITIVE);
            if part >= 0.01 {
                out.insert(name.clone(), part);
            }
        }
        out
    }
}
