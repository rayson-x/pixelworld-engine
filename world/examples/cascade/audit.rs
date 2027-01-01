//! Evidence for a separate replay, never for timing. Each section carries its own step number.
//! A save contains full parts, sleep, links, reserves and the random state. It omits work in
//! flight and averages some ground. Also record the observations below, in their original order.
//! This still cannot see solver caches, every deferred operation or unloaded regions.
use std::io::Write;
use world::{Event, World};

// Consecutive columns with identical *bytes* share a count. In particular -0 and +0 differ.
fn columns(w: &World) -> Vec<u8> {
    let (g, a, t) = (&w.ground, &w.air, &w.table);
    let (mut data, mut previous, mut current) = (Vec::new(), Vec::new(), Vec::new());
    let mut count = 0u64;
    for i in 0..g.height.len() {
        current.clear();
        bincode::serialize_into(
            &mut current,
            &(
                (g.height[i], g.open[i], g.green[i], g.lie[i], g.ice(i), g.dig_depth(t, i)),
                (g.soil[i], g.cover[i], g.pool[i], g.flow(t, i), g.drift.at(i), g.litter(t, i)),
                (a.temp[i], a.vapor[i], a.smoke[i], a.glow[i], a.plume_at(i)),
            ),
        )
        .unwrap();
        if current != previous {
            if count != 0 {
                bincode::serialize_into(&mut data, &(count, &previous)).unwrap();
            }
            std::mem::swap(&mut current, &mut previous);
            count = 0;
        }
        count += 1;
    }
    if count != 0 {
        bincode::serialize_into(&mut data, &(count, previous)).unwrap();
    }
    data
}

/// After begin, then after every complete motion step, before clearing birth and removal lists.
/// The caller supplies ordered inputs and replies, including any drained impacts, without timers.
pub fn record(out: &mut impl Write, w: &mut World, calls: &[u8], balance: f32, events: &[Event]) {
    assert!(!w.is_vast(), "the column recorder covers resident worlds only");
    let step = w.motion_steps();
    let mut section = |tag: &[u8; 4], bytes: &[u8]| {
        out.write_all(tag).unwrap();
        out.write_all(&step.to_le_bytes()).unwrap();
        out.write_all(&(bytes.len() as u64).to_le_bytes()).unwrap();
        out.write_all(bytes).unwrap();
    };
    section(
        b"PWA1",
        &bincode::serialize(&(w.ticks(), w.ground.w, w.ground.h, w.ground.cell, w.census(), w.unsettled(), w.things.span()))
            .unwrap(),
    );
    if step == 0 {
        section(b"MATL", include_bytes!("../../../content/stuff.toml"));
    }
    section(b"CALL", calls);
    section(b"BANK", &balance.to_le_bytes());
    let events: Vec<_> = events.iter().map(|e| (e.what.name(), e.at, e.size, e.stuff)).collect();
    section(b"EVNT", &bincode::serialize(&events).unwrap());
    section(b"NEWS", &bincode::serialize(&(&w.things.born, &w.things.gone)).unwrap());
    let mut blast = Vec::new();
    w.visit_blast_queue(|word| blast.push(word));
    section(b"BLST", &bincode::serialize(&(w.pending_blast_hits(), blast)).unwrap());
    let motion: Vec<_> = w.things.iter().map(|t| (t.id, t.pos, t.rot, t.vel, w.spin(t.id))).collect();
    section(b"MOVE", &bincode::serialize(&motion).unwrap());
    let contacts: Vec<_> = w
        .things
        .iter()
        .map(|t| {
            (
                t.id,
                w.moves_with(t.id),
                w.weight_with(t.id),
                w.touching(t.id),
                w.holds.of(t.id),
                t.mass(),
                t.sound(),
                &t.coat,
                t.free,
                t.spent,
                t.whole.id,
                &t.place,
            )
        })
        .collect();
    section(b"PART", &bincode::serialize(&contacts).unwrap());
    let h = &w.holds;
    section(
        b"BOND",
        &bincode::serialize(&(
            &h.list,
            h.overloads,
            h.snapped,
            &h.strain,
            &h.load,
            w.joints(),
            w.swaying().collect::<Vec<_>>(),
        ))
        .unwrap(),
    );
    let l = w.landings();
    section(
        b"WORK",
        &bincode::serialize(&(
            (w.water(), w.given, w.rained, w.ground.sprung, w.ground.ran_off, w.air.risen),
            (w.charge(), w.charge_given, w.struck, w.induced, w.induction_work, w.grounded, w.joule_heat),
            (w.field_work.given, w.field_work.taken, w.flow_work.given, w.flow_work.taken),
            (l.before, l.crushed, l.after, l.broken, l.ground, l.loose, l.heat, l.down, l.up),
        ))
        .unwrap(),
    );
    let gas: Vec<_> =
        w.gas.seen(&w.table).map(|p| (p.at, p.drift, p.full, p.lies, p.color, p.temp, p.burn, p.sky)).collect();
    section(
        b"SKY_",
        &bincode::serialize(&(
            w.wind_key(),
            gas,
            w.fields_now().collect::<Vec<_>>(),
            w.flame_tips().collect::<Vec<_>>(),
            w.ground.drift.prints(),
        ))
        .unwrap(),
    );
    section(b"CELL", &columns(w));
    // Save resets the shared-shape table for every pack. Independently serializing Thing
    // with stow::write here could mistake a reused address for an already written shape.
    section(b"SAVE", &w.save(&mut |id| id.to_le_bytes().to_vec()));
}
