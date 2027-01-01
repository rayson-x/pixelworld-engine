//! End-of-visit checks, made on request. Hash the simulation, not its
//! asynchronously built drawing meshes. Keep separate readings so a
//! failed replay says which part of the world first disagreed.
use godot::prelude::*;
use world::{place::Place, things::Shape, World};

struct Mark(u64);

impl Mark {
    fn new() -> Self { Self(0xcbf29ce484222325) }

    fn bytes(&mut self, all: impl IntoIterator<Item = u8>) {
        for x in all { self.0 = (self.0 ^ x as u64).wrapping_mul(0x100000001b3); }
    }

    fn floats(&mut self, all: impl IntoIterator<Item = f32>) {
        for x in all { self.bytes(x.to_bits().to_le_bytes()); }
    }

    fn place(&mut self, p: &Place) {
        self.bytes(p.stuff.to_le_bytes());
        self.bytes(p.ash_of.to_le_bytes());
        self.bytes([p.boiling as u8]);
        self.floats([p.mass, p.full, p.water, p.vessel, p.ash, p.temp, p.charge, p.burn, p.area]);
    }

    fn text(self) -> GString { GString::from(format!("{:016x}", self.0).as_str()) }
}

/// Only at a checkpoint. Millions of pending arrivals may share a scene.
pub(super) fn blasts(w: &World) -> GString {
    let mut mark = Mark::new();
    w.visit_blast_queue(|value| mark.bytes(value.to_le_bytes()));
    mark.text()
}

pub(super) fn read(w: &World) -> VarDictionary {
    let mut out = VarDictionary::new();
    let mut bodies = Mark::new();
    let mut bonds = Mark::new();
    let mut terrain = Mark::new();
    let mut air = Mark::new();
    let (mut fragments, mut free, mut burning) = (0i64, 0i64, 0i64);
    for t in w.things.iter() {
        bodies.bytes(t.id.to_le_bytes());
        bodies.bytes(t.whole.id.to_le_bytes());
        bodies.bytes([t.free as u8, t.piece as u8, t.spent as u8]);
        bodies.bytes(t.shape.name().bytes());
        bodies.floats(t.shape.half());
        bodies.floats(t.pos);
        bodies.floats(t.origin);
        bodies.floats(t.rot);
        bodies.floats(t.vel);
        bodies.floats(w.spin(t.id));
        bodies.floats([t.pole(), t.fill(), t.sky, t.stiffness]);
        bodies.place(&t.place);
        if let Shape::Hull(h) = &t.shape {
            for face in &h.faces {
                bodies.bytes((face.len() as u32).to_le_bytes());
                for v in face { bodies.floats(v.to_array()); }
            }
        }
        if let Some(g) = &t.cells {
            for c in &g.cells { bodies.bytes([c.left, c.bonds]); }
            bodies.floats(g.vertices.iter().flatten().copied());
            bodies.bytes(g.exposed.iter().copied());
            for kg in &g.kg { bodies.bytes(kg.to_bits().to_le_bytes()); }
        }
        fragments += i64::from(t.piece || t.id != t.whole.id);
        free += i64::from(t.free);
        burning += i64::from(t.place.burn > 0.);
    }
    for h in &w.holds.list {
        bonds.bytes(h.a.to_le_bytes());
        bonds.bytes(h.b.unwrap_or(u32::MAX).to_le_bytes());
        bonds.bytes([h.broken as u8, h.one as u8]);
        bonds.bytes(h.until.to_le_bytes());
        bonds.floats([h.area, h.a_on_b, h.b_on_a]);
        bonds.floats(h.at);
        bonds.floats(h.on_a);
        bonds.floats(h.face);
        bonds.floats(h.spread.into_iter().flatten());
    }
    bonds.floats(w.holds.strain.iter().copied());
    bonds.floats(w.holds.load.iter().copied());
    let g = &w.ground;
    for i in 0..g.height.len() {
        terrain.floats([g.height[i], g.open[i], g.green[i], g.dig_depth(&w.table, i), g.ice(i)]);
        terrain.floats(g.lie[i]);
        for p in [&g.soil[i], &g.cover[i], &g.pool[i]] { terrain.place(p); }
        air.floats([w.air.temp[i], w.air.vapor[i], w.air.smoke[i], w.air.glow[i]]);
    }
    for p in &w.spray {
        air.bytes(p.seed.to_le_bytes());
        air.bytes(p.stuff.to_le_bytes());
        air.floats(p.at);
        air.floats(p.vel);
        air.floats([p.kg, p.temp, p.wet]);
    }
    air.floats(w.wind_key());
    out.set("step", w.motion_steps() as i64);
    out.set("bodies", &bodies.text());
    out.set("bonds", &bonds.text());
    out.set("ground", &terrain.text());
    out.set("air", &air.text());
    out.set("count", w.things.len() as i64);
    out.set("pieces", fragments);
    out.set("loose", free);
    out.set("burning", burning);
    out.set("parcels", w.spray.len() as i64);
    out
}
