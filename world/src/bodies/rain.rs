//! Run with cargo test -p world --lib rain_on_rubble -- --ignored --nocapture.
//! Set PW_RAIN_RECORD to keep each body's motion and the ordered contacts in a separate run.
use super::*;
use std::{io::Write, time::Instant};

#[test]
#[ignore = "fixed-step load for the motion library"]
fn rain_on_rubble() {
    crew(|| {});
    let mut yard = Vec::new();
    for z in 0..16 {
        for x in 0..16 {
            let (x, z) = (0.5 + x as f32 * 0.6, 0.5 + z as f32 * 0.6);
            yard.push(("brick", Shape::Box { half: [0.26, 0.1, 0.26] }, [x, 0.1, z], UPRIGHT, false));
            yard.push(("wood", Shape::Box { half: [0.23, 0.04, 0.23] }, [x, 0.24, z], UPRIGHT, false));
        }
    }
    let (mut w, mut handles) = blocks(&yard);
    let mut touches = Vec::new();
    for _ in 0..90 { w.bodies.step(&w.ground, &mut touches); }
    let resting = handles.iter().skip(1).step_by(2).filter(|b| w.bodies.lies(b.body)).count();
    assert!(resting > 200, "only {resting} boards came to rest");
    for (i, &(_, _, [x, _, z], _, _)) in yard.iter().step_by(2).enumerate() {
        let id = w.add(crate::things::Spec {
            stuff: w.table.id("stone"), shape: Shape::Box { half: [0.09; 3] },
            pos: [x, 1.75 + (i % 4) as f32 * 0.1, z], rot: UPRIGHT, held: false,
            vessel: 0., water: 0., assembly: 0, cast: Default::default(),
        });
        let b = w.thing(id).unwrap().body.unwrap();
        w.bodies.crumble(b);
        handles.push(b);
    }
    let mut record = std::env::var_os("PW_RAIN_RECORD")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).unwrap()));
    let mut times = Vec::new();
    for step in 1..=180 {
        let start = Instant::now();
        w.bodies.step(&w.ground, &mut touches);
        let elapsed = start.elapsed().as_nanos();
        let boards = handles[..512].iter().skip(1).step_by(2).filter(|b| {
            let rb = &w.bodies.phys.bodies[b.body];
            rb.is_dynamic() && !rb.is_sleeping()
        }).count();
        times.push((step, elapsed, w.awake(), boards, touches.len()));
        if let Some(out) = &mut record {
            let word = |x: f32| x.to_bits().to_le_bytes();
            out.write_all(&(step as u32).to_le_bytes()).unwrap();
            for &b in &handles {
                let (p, q, v, still) = w.bodies.pose(b).unwrap();
                for value in p.into_iter().chain(q).chain(v).chain(w.bodies.spin(b)) {
                    out.write_all(&word(value)).unwrap();
                }
                out.write_all(&[still as u8, w.bodies.lies(b.body) as u8]).unwrap();
            }
            out.write_all(&(touches.len() as u32).to_le_bytes()).unwrap();
            for t in &touches {
                for id in [t.a, t.b] { out.write_all(&id.unwrap_or(u32::MAX).to_le_bytes()).unwrap(); }
                for x in t.at.into_iter().chain(t.dir).chain([t.closing, t.impulse, t.share]) {
                    out.write_all(&word(x)).unwrap();
                }
            }
        }
    }
    if let Some(mut out) = record { out.flush().unwrap(); }
    println!("rain,step,ns,awake,boards,touches,resting_at_start");
    for (step, ns, awake, boards, contacts) in times {
        println!("rain,{step},{ns},{awake},{boards},{contacts},{resting}");
    }
}
