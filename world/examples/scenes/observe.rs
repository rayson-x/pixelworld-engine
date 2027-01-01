//! A checkpoint includes the portable save and observations which cannot
//! be reconstructed from a save (contacts, current blast queue, air and
//! exact cell values). A fingerprint is a regression signal, not a way to
//! inspect the physics library's private caches.
use super::*;

/// Fixed word order across platforms, including the signs of zeroes.
fn fingerprint(bytes: &[u8]) -> u64 {
    let mut h = 0x9e3779b185ebca87u64 ^ bytes.len() as u64;
    let mut words = bytes.chunks_exact(8);
    for b in &mut words {
        h = (h ^ u64::from_le_bytes(b.try_into().unwrap())).rotate_left(21).wrapping_mul(0x9e3779b185ebca87);
    }
    for &b in words.remainder() {
        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
    }
    h ^ (h >> 31)
}

// A column has no padding in this representation. Only send changed
// columns, with their indices, since the previous frame is identical.
pub(super) type Column = [[u8; 4]; 50];
fn place(p: &world::place::Place) -> [[u8; 4]; 12] {
    [
        u32::from(p.stuff) | (u32::from(p.ash_of) << 16),
        p.mass.to_bits(),
        p.full.to_bits(),
        p.ash.to_bits(),
        p.temp.to_bits(),
        p.water.to_bits(),
        p.vessel.to_bits(),
        p.charge.to_bits(),
        p.burn.to_bits(),
        p.area.to_bits(),
        p.owed.to_bits(),
        p.boiling as u32,
    ]
    .map(u32::to_le_bytes)
}
impl Yard<'_> {
    pub(super) fn sample(&mut self) {
        let (w, bytes) = (&mut self.w, &mut self.bytes);
        let n = self.result.frames.len();
        if !w.unsettled() {
            self.result.open.push(n);
        }
        bytes.clear();
        macro_rules! add {
            ($x:expr) => {
                bincode::serialize_into(&mut *bytes, &$x).unwrap()
            };
        }
        let events = w.drain_events();
        add!(events.len());
        for e in events {
            let totals = self.events.entry(e.what.name()).or_default();
            totals.0 += 1;
            totals.1 += f64::from(e.size);
            add!((e.what.name(), e.at, e.size, e.stuff));
        }
        for hit in w.drain_impacts() {
            add!((
                hit.id,
                hit.target,
                hit.at,
                hit.through,
                hit.snapped,
                hit.plug,
                hit.split,
                hit.area,
                hit.before,
                hit.after,
                hit.work,
                hit.impulse
            ));
        }
        add!((&w.things.gone, &w.things.born, w.census(), w.unsettled(), w.joints(), w.folks(), &w.spray));
        for t in w.things.iter() {
            add!((
                t.id,
                t.whole.id,
                t.pos,
                t.rot,
                t.vel,
                w.spin(t.id),
                t.free,
                t.spent,
                t.sound(),
                &t.place,
                &t.coat,
                w.touching(t.id)
            ));
        }
        let h = &w.holds;
        add!((&h.list, h.overloads, h.snapped, &h.load, &h.strain, w.swaying().collect::<Vec<_>>()));
        add!((
            w.given,
            w.rained,
            w.grounded,
            w.charge_given,
            w.struck,
            w.joule_heat,
            w.induced,
            w.induction_work,
            w.field_work.given,
            w.field_work.taken,
            w.flow_work.given,
            w.flow_work.taken
        ));
        w.visit_blast_queue(|v| bytes.extend(v.to_le_bytes()));
        let (g, a) = (&w.ground, &w.air);
        add!((&w.sky, &w.clouds, w.fields_now().collect::<Vec<_>>(), w.flame_tips().collect::<Vec<_>>()));
        for cloud in w.gas.seen(&w.table) {
            add!((cloud.at, cloud.drift, cloud.full, cloud.lies, cloud.color, cloud.temp, cloud.burn, cloud.sky));
        }
        if n == 0 {
            self.cells.resize(g.height.len(), [[0; 4]; 50]);
        }
        for (i, last) in self.cells.iter_mut().enumerate() {
            let mut cell = [[0; 4]; 50];
            let (x, z) = g.flow(&w.table, i);
            let snow = g.drift.at(i);
            cell[..12].copy_from_slice(&place(&g.soil[i]));
            cell[12..24].copy_from_slice(&place(&g.cover[i]));
            cell[24..36].copy_from_slice(&place(&g.pool[i]));
            cell[36..].copy_from_slice(
                &[
                    g.height[i],
                    g.open[i],
                    g.green[i],
                    g.lie[i][0],
                    g.lie[i][1],
                    x,
                    z,
                    snow.kg,
                    snow.temp,
                    f32::from(snow.stuff),
                    a.temp[i],
                    a.vapor[i],
                    a.smoke[i],
                    a.glow[i],
                ]
                .map(f32::to_le_bytes),
            );
            if n == 0 || cell != *last {
                bytes.extend_from_slice(&(i as u32).to_le_bytes());
                bytes.extend_from_slice(cell.as_flattened());
                *last = cell;
            }
        }
        self.tape.see(self.name, n, bytes);
        self.result.frames.push(fingerprint(bytes));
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
        let bytes = self.w.save(&mut |_| Vec::new());
        let n = self.result.frames.len() - 1;
        self.tape.see(self.name, n, &bytes);
        self.result.state = fingerprint(&bytes);
        self.result.state ^= fingerprint(&bincode::serialize(&self.result.frames).unwrap()).rotate_left(7);
        self.tape.see(self.name, n, &bincode::serialize(&self.result).unwrap());
        self.result
    }
}
