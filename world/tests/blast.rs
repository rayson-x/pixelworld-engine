//! A front has one push for what it meets. Whatever waits for its turn must not get it again with every step it waits.
//! cargo test -p world --test blast -- --nocapture

use world::bodies::STEP;
use world::sky::Pin;
use world::things::{Shape, Spec, ThingId};
use world::World;

fn yard(side: f32) -> World {
    let n = (side / 0.5) as usize;
    let mut w = World::new(n, n, 0.5, 16);
    for pin in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
        w.sky.pin(pin, Some(0.));
    }
    w
}

fn block(w: &mut World, stuff: &str, size: [f32; 3], pos: [f32; 3], assembly: u32) -> ThingId {
    w.add(Spec {
        stuff: w.table.id(stuff),
        shape: Shape::Box { half: size.map(|v| v * 0.5) },
        pos,
        rot: [0., 0., 0., 1.],
        held: true,
        assembly,
        cast: Default::default(),
        vessel: 0.,
        water: 0.,
    })
}

/// Two storeys of brick, six metres each way, with a floor of beams on each.
fn house(w: &mut World, x: f32, z: f32) {
    for storey in 0..2 {
        let low = 3.2 * storey as f32;
        for row in 0..6 {
            let y = low + 0.25 + 0.5 * row as f32;
            for wall in 0..4 {
                // Every other course the other two walls go to the corner, and the joints lie half a brick aside.
                let (along, off) = (wall < 2, if wall % 2 == 0 { 2.85 } else { -2.85 });
                let long = if along == (row % 2 == 0) { 6. } else { 5.4 };
                let n = long as usize + row % 2;
                let each = long / n as f32;
                for k in 0..n {
                    let s = (k as f32 + 0.5) * each - 0.5 * long;
                    let (size, at) = if along { ([each, 0.5, 0.3], [x + s, y, z + off]) } else { ([0.3, 0.5, each], [x + off, y, z + s]) };
                    block(w, "brick", size, at, 0);
                }
            }
        }
        for k in 0..12 {
            block(w, "wood", [6., 0.2, 0.5], [x, low + 3.1, z - 2.75 + 0.5 * k as f32], 0);
        }
    }
}

/// Megajoules of going, and of lying above the ground.
fn energy(w: &World) -> [f64; 2] {
    w.things.iter().fold([0.; 2], |[going, high], th| {
        let (kg, speed) = (1e-6 * f64::from(th.mass()), th.vel.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>());
        [going + if th.free { 0.5 * kg * speed } else { 0. }, high + kg * 9.81 * f64::from(th.pos[1])]
    })
}

#[test]
fn a_wave_sets_no_more_going_than_it_may() {
    for mj in [60., 120.] {
        let mut w = yard(96.);
        house(&mut w, 48., 48.);
        w.begin();
        w.step(12. * STEP);
        // Four tenths of it may end up as motion, and what comes down goes by its height.
        let most = 0.4 * mj + energy(&w)[1];
        w.blast([48., 1., 48.], 1000. * mj as f32);
        let (mut waited, mut going) = (0, 0f64);
        for _ in 0..120 {
            w.step(STEP);
            waited = waited.max(w.pending_blast_hits());
            going = going.max(energy(&w)[0]);
        }
        println!("a wave of {mj} MJ in a house: {going:.2} MJ going, {most:.1} may be; {waited} parts waited");
        assert!(waited > 0, "nothing had to wait");
        assert!(going <= most, "{going:.1} MJ are going, {most:.1} may be");
    }
}

/// How fast a raft of four, twenty metres off, goes after these waves were let loose at these steps, and the fewest that
/// waited for their turn from when the first of them came by. `crowded`: a house stands round where they are let loose.
/// All of it is nearer than the raft and has its turn before it.
fn raft(waves: &[(usize, [f32; 3])], crowded: bool) -> ([f32; 3], usize) {
    let mut w = yard(64.);
    let parts: Vec<_> = (0..4).map(|k| block(&mut w, "wood", [0.1, 1., 1.], [44., 6., 30.5 + k as f32], 1)).collect();
    if crowded { house(&mut w, 24., 32.); }
    w.begin();
    w.step(STEP);
    assert_eq!(w.weight_with(parts[0]), parts.iter().map(|&id| w.thing(id).unwrap().mass()).sum::<f32>(), "they hang together");
    let mut fewest = usize::MAX;
    for step in 0..14 {
        for (_, at) in waves.iter().filter(|(when, _)| *when == step) { w.blast(*at, 20_000.); }
        w.step(STEP);
        if (5..12).contains(&step) { fewest = fewest.min(w.pending_blast_hits()); }
    }
    (w.thing(parts[0]).unwrap().vel, fewest)
}

#[test]
fn what_waits_gets_the_push_of_each_wave_once() {
    let sub = |a: [f32; 3], b: [f32; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let long = |a: [f32; 3]| a.iter().map(|v| v * v).sum::<f32>().sqrt();
    let still = raft(&[], false).0;
    // The later one may be let loose nearer to it or farther off than the one it still waits for.
    for (first, second) in [([24., 1., 32.], [22.5, 1., 34.]), ([22.5, 1., 34.], [24., 1., 32.])] {
        let (a, b) = ((0, first), (4, second));
        let alone = [a, b].map(|wave| sub(raft(&[wave], false).0, still));
        let once = [alone[0][0] + alone[1][0], alone[0][1] + alone[1][1], alone[0][2] + alone[1][2]];
        let (both, waited) = raft(&[a, b], true);
        let got = sub(both, still);
        println!("one after the other {once:.3?} m/s, both while it waits {got:.3?}; no fewer than {waited} waited");
        assert!(waited > 0, "it did not wait");
        assert!(long(sub(got, once)) < 0.03 * long(once), "{got:?} m/s, each once makes {once:?}");
    }
}
