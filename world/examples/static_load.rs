//! A dry reference for measuring changes to the cost of material rules.
//! Run with cargo run --locked -p world --example static_load -- pier (or block).
//! One second to settle, then ten seconds of uninterrupted motion steps.
//! All dimensions are metres. The first line gives the build time, part count,
//! total mass and number of joins. Per-step times exclude the observations.
use std::time::Instant;
use world::{
    bodies::{crew, STEP},
    sky::Pin,
    things::{Shape, Spec},
    World,
};

fn add(w: &mut World, material: &str, pos: [f32; 3], size: [f32; 3]) {
    w.add(Spec {
        stuff: w.table.id(material),
        shape: Shape::Box { half: size.map(|v| v * 0.5) },
        pos,
        rot: [0., 0., 0., 1.],
        held: true,
        vessel: 0.,
        water: 0.,
        assembly: 0,
        cast: Default::default(),
    });
}

fn house(w: &mut World, x: f32, z: f32) {
    for floor in 0..2 {
        let base = floor as f32 * 2.93;
        for row in 0..6 {
            let y = base + (row as f32 + 0.5) * 0.45;
            for side in [-1., 1.] {
                for i in 0..6 {
                    add(w, "brick", [x + i as f32 - 2.5, y, z + side * 2.9], [1., 0.45, 0.2]);
                }
                for i in 0..4 {
                    add(w, "brick", [x + side * 2.9, y, z + (i as f32 - 1.5) * 1.4], [0.2, 0.45, 1.4]);
                }
            }
        }
        for i in 0..6 {
            for j in 0..6 {
                add(w, "brick", [x + i as f32 - 2.5, base + 2.815, z + j as f32 - 2.5], [1., 0.23, 1.]);
            }
        }
    }
}

fn main() {
    let site = std::env::args().nth(1).expect("pier or block");
    let start = Instant::now();
    crew(|| {});
    let mut w = World::new(80, 80, 0.5, 73);
    for pin in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
        w.sky.pin(pin, Some(0.));
    }
    w.sky.pin(Pin::Temp, Some(20.));
    w.sky.temp = 20.;
    match site.as_str() {
        "pier" => {
            add(&mut w, "brick", [20., 1.5, 20.], [0.3, 3., 0.3]);
            add(&mut w, "stone", [20., 3.25, 20.], [1., 0.5, 1.]);
        }
        "block" => {
            for z in 0..4 {
                for x in 0..4 {
                    house(&mut w, 5. + 10. * x as f32, 5. + 10. * z as f32);
                }
            }
        }
        _ => panic!("pier or block"),
    }
    w.begin();
    let cold = start.elapsed().as_nanos();
    let count = w.things.len();
    assert_eq!(count, if site == "block" { 4992 } else { 2 });
    let kg = w.things.iter().map(|t| f64::from(t.mass())).sum::<f64>();
    let joins = w.holds.list.len();
    let mut samples = Vec::with_capacity(660);
    for n in 1..=660 {
        let now = Instant::now();
        w.step(STEP);
        let ns = now.elapsed().as_nanos();
        assert_eq!(n, w.motion_steps());
        samples.push((n, ns, w.awake(), w.holds.snapped, w.drain_events().len()));
    }
    assert_eq!(w.things.len(), count);
    assert!(w.things.iter().all(|t| !t.free));
    println!("site,{site},{cold},{count},{kg},{joins}");
    println!("step,ns,awake,snapped,events");
    for (n, ns, awake, snapped, events) in samples {
        println!("{n},{ns},{awake},{snapped},{events}");
    }
}
