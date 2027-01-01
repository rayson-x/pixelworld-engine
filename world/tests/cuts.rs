//! A plane costs the area it opens up. What the two sides do next is up to their own weight.
//! cargo test -p world --test cuts -- --nocapture --test-threads 1

use world::sky::Pin;
use world::things::{Shape, Spec, ThingId};
use world::{World, TICK};

const UP: [f32; 3] = [0.0, 1.0, 0.0];
const EAST: [f32; 3] = [1.0, 0.0, 0.0];

fn yard() -> World {
    let mut w = World::new(32, 32, 0.5, 1);
    for pin in [Pin::WindX, Pin::WindZ, Pin::Rain] {
        w.sky.pin(pin, Some(0.0));
    }
    w
}

fn put(w: &mut World, stuff: &str, size: [f32; 3], pos: [f32; 3], held: bool) -> ThingId {
    w.add(Spec {
        cast: Default::default(),
        stuff: w.table.id(stuff),
        shape: Shape::Box {
            half: size.map(|v| v * 0.5),
        },
        pos,
        rot: [0.0, 0.0, 0.0, 1.0],
        held,
        vessel: 0.0,
        water: 0.0,
        assembly: 0,
    })
}

fn run(w: &mut World, seconds: f32) {
    for _ in 0..(seconds / TICK).round() as usize {
        w.step(TICK);
    }
}

// Measure after begin, when the depth of the soil has been set. Keep the
// target material separate so a gain in the soil cannot hide lost fragments.
fn mass(w: &World, stuff: &str) -> [f64; 2] {
    [stuff, "dirt"].map(|name| w.earth_mass(w.table.id(name)))
}

fn check_mass(w: &World, stuff: &str, before: [f64; 2]) {
    for (was, now) in before.into_iter().zip(mass(w, stuff)) {
        assert!((now - was).abs() < 0.01, "{was} kg before, {now} kg after");
    }
}

#[test]
fn the_same_area_costs_more_in_stone_and_iron() {
    let mid = [8.0, 1.0, 8.0];
    for (stuff, size, factor, rigidity) in [
        ("wood", [0.4, 2.0, 0.4], 1.0, 60.0),
        ("stone", [1.6, 2.0, 0.1], 1.0, 350.0),
        ("iron", [0.2, 2.0, 0.8], 1.0, 1200.0),
        ("wood", [0.4, 2.0, 0.4], 4.0, 60.0),
    ] {
        let mut w = yard();
        let id = put(&mut w, stuff, size, mid, true);
        let outside = put(&mut w, stuff, size, [12.0, 1.0, 8.0], true);
        w.begin();
        let before = mass(&w, stuff);
        let old_area = w.thing(id).unwrap().shape.surface();
        if factor != 1.0 {
            w.stiffen(id, factor);
        }
        let cut = w.cut(mid, UP, 1.0, 24.0);
        let cost = 0.16 * factor * rigidity;
        println!(
            "{stuff} ×{factor:.0}: {:.4} m², {:.2} kJ spent, {:.2} left, {:.1}% through, {} split",
            cut.area,
            cut.spent,
            cut.left,
            100.0 * cut.depth,
            cut.split
        );
        assert!((cut.area - 0.16).abs() < 1e-4);
        assert!((cut.spent - cost.min(24.0)).abs() < 1e-3);
        assert!((cut.spent + cut.left - 24.0).abs() < 1e-3);
        assert!((cut.depth - (24.0 / cost).min(1.0)).abs() < 1e-3);
        assert_eq!(cut.split, usize::from(cost <= 24.0));
        assert_eq!(w.thing(outside).unwrap().pos, [12.0, 1.0, 8.0]);
        check_mass(&w, stuff, before);
        if cut.split == 0 {
            assert!(w.thing(id).is_some());
            continue;
        }
        let halves: Vec<_> = w.things.iter().filter(|th| th.whole.id == id).collect();
        assert_eq!(halves.len(), 2);
        let surface: f32 = halves.iter().map(|th| th.shape.surface()).sum();
        assert!((surface - old_area - 2.0 * cut.area).abs() < 1e-4);
        for th in halves {
            // Both halves are still large enough to fracture again.
            assert!(!th.piece && !th.spent && matches!(th.shape, Shape::Hull(_)));
            assert!((th.shape.volume() - 0.16).abs() < 1e-4);
            assert!(((th.pos[1] - 1.0).abs() - 0.5).abs() < 1e-4);
            assert!((th.whole.at[1] + 1.0 - th.pos[1]).abs() < 1e-4);
        }
    }
}

#[test]
fn a_load_the_beam_carried_opens_the_notch() {
    for notched in [false, true] {
        let mut w = yard();
        put(&mut w, "stone", [0.6, 2.6, 0.8], [6.7, 1.3, 8.0], true);
        let beam = put(&mut w, "wood", [2.0, 0.2, 0.2], [8.0, 2.0, 8.0], true);
        run(&mut w, 1.5);
        if notched {
            let cut = w.cut([7.55, 2.0, 8.0], EAST, 0.5, 0.7 * 0.04 * 60.0);
            println!(
                "beam: {:.1}% notch, {:.2} kJ spent, {} split under its own weight",
                cut.depth * 100.0,
                cut.spent,
                cut.split
            );
            assert_eq!(cut.split, 0);
            assert!((cut.depth - 0.7).abs() < 0.001);
            run(&mut w, 0.75);
        }
        assert!(!w.thing(beam).unwrap().free);
        let stone = put(&mut w, "stone", [0.3, 0.25, 0.3], [8.75, 2.225, 8.0], false);
        let kg = w.thing(stone).unwrap().mass();
        let mut split_at = None;
        for i in 1..=40 {
            w.step(TICK);
            if w.thing(beam).is_none() {
                split_at = Some(i as f32 * TICK);
                break;
            }
        }
        let mut parts: Vec<_> = w
            .things
            .iter()
            .filter(|t| t.whole.id == beam)
            .map(|t| (t.whole.at[0], t.shape.volume()))
            .collect();
        parts.sort_by(|a, b| a.0.total_cmp(&b.0));
        println!(
            "  {kg:.1} kg near the end, notched {notched}: split at {split_at:.2?} s, centres and volumes {parts:.3?}"
        );
        assert_eq!(split_at.is_some(), notched);
        if notched {
            assert_eq!(parts.len(), 2);
            for ((x, volume), (centre, cubic)) in parts.iter().zip([(-0.725, 0.022), (0.275, 0.058)]) {
                assert!((x - centre).abs() < 0.001 && (volume - cubic).abs() < 0.001);
            }
        } else {
            assert!(!w.thing(beam).unwrap().free && (w.thing(stone).unwrap().pos[1] - 2.225).abs() < 0.125);
        }
    }
}

#[test]
fn a_plane_along_a_joint_parts_only_that_joint() {
    let mut w = yard();
    let lower = put(&mut w, "wood", [0.6, 1.0, 0.6], [8.0, 0.5, 8.0], true);
    let upper = put(&mut w, "wood", [0.6, 1.0, 0.6], [8.0, 1.5, 8.0], true);
    let cap = put(&mut w, "wood", [0.6, 1.0, 0.6], [8.0, 2.5, 8.0], true);
    run(&mut w, 1.5);
    let cut = w.cut([8.0, 1.0, 8.0], UP, 1.0, 100.0);
    run(&mut w, 0.2);
    println!(
        "along the seam: {} split, {} joints parted, {} parts still together above",
        cut.split,
        cut.snapped,
        w.moves_with(upper).len()
    );
    assert_eq!((cut.split, cut.snapped), (0, 1));
    assert!(!w.thing(lower).unwrap().free);
    assert!(w.thing(upper).unwrap().free && w.moves_with(upper).contains(&cap));
}

#[test]
fn a_blow_finishes_a_notch_in_a_loose_beam() {
    let mut w = yard();
    let pos = [8., 4., 8.];
    let id = put(&mut w, "wood", [2., 0.2, 0.2], pos, false);
    w.begin();
    let before = mass(&w, "wood");
    let a = w.cut(pos, EAST, 1., 1.68);
    assert_eq!(a.split, 0);
    let kg = w.weight_with(id);
    w.push(pos, 0.2, [0., 0., kg * 4.]);
    let pieces: Vec<_> = w.things.iter().filter(|t| t.whole.id == id).collect();
    println!(
        "4 m/s blow on {:.1} kg, {:.0}% notch: {} pieces",
        kg,
        a.depth * 100.,
        pieces.len()
    );
    assert_eq!(pieces.len(), 2);
    assert!(pieces.iter().all(|t| (t.vel[2] - 4.).abs() < 0.01));
    check_mass(&w, "wood", before);
}

#[test]
fn a_cut_magnet_keeps_its_poles_and_shares_its_charge_once() {
    let mut w = yard();
    let at = [8., 4., 8.];
    let id = put(&mut w, "iron", [1., 0.4, 0.4], at, false);
    w.begin();
    assert!(w.magnetize(id, 0.7));
    w.give(world::Quantity::Charge, at, 0.2, 8.);
    let before = w.charge();
    let c = w.cut([8.25, 4., 8.], EAST, 1., 300.);
    let poles: Vec<_> = w.things.iter().map(|t| (t.pole(), t.place.charge)).collect();
    println!(
        "charged magnet: {before:.4} Q -> {:.4} Q, children (pole, Q) {poles:.4?}",
        w.charge()
    );
    assert_eq!((c.split, poles.len()), (1, 2));
    assert!((before - 8.).abs() < 0.001 && (w.charge() - before).abs() < 0.0001);
    assert!(poles.iter().all(|&(m, q)| (m - 0.7).abs() < 1e-6 && q > 1.99));
    run(&mut w, 0.1);
    assert!((w.charge() + w.grounded - w.induced - before).abs() < 0.001);
}
