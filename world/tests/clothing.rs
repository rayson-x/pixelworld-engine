//! A rise in the amount of water on a body is not evidence of a flame.
//! Count 60 Hz motion steps from the first input, after one second at rest.
use world::{
    bodies::STEP,
    ground::Layer,
    place::Place,
    sky::Pin,
    things::{Shape, Spec},
    Quantity, World,
};

fn yard() -> World {
    let mut w = World::new(32, 32, 0.5, 73);
    for i in 0..1024 {
        w.lay(Layer::Soil, w.table.id("glass"), i, 0.);
    }
    for pin in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
        w.sky.pin(pin, Some(0.));
    }
    w.sky.pin(Pin::Temp, Some(20.));
    w.sky.temp = 20.;
    w
}

fn wall(w: &mut World, name: &str, pos: [f32; 3], half: [f32; 3]) -> u32 {
    w.add(Spec {
        stuff: w.table.id(name),
        shape: Shape::Box { half },
        pos,
        rot: [0., 0., 0., 1.],
        held: true,
        vessel: 0.,
        water: 0.,
        assembly: 0,
        cast: Default::default(),
    })
}

fn wet(w: &mut World, share: f32) {
    for part in w.folks()[0].parts.clone() {
        let p = &mut w.things.get_mut(part).unwrap().place;
        p.water = p.water_room(&w.table) * share;
    }
}

fn stand(w: &mut World, damp: f32) {
    let id = w.folk("person", [8., 0., 8.], 0.);
    assert!(w.folk_go(id, [0.; 3]));
    if damp > 0. {
        wet(w, damp);
    }
    for _ in 0..60 {
        w.step(STEP);
    }
}

fn first_fire(w: &mut World, steps: usize, mut input: impl FnMut(&mut World, usize)) -> Option<usize> {
    for n in 1..=steps {
        input(w, n);
        w.step(STEP);
        if w.folks()[0].burning > 0. {
            return Some(n);
        }
    }
    None
}

fn rinse(w: &mut World, temp: f32) {
    w.pour(w.table.water, [8., 1.25, 8.5], [0., 0., -6.], 100., Some(temp));
}

fn straw(w: &mut World, x: usize, z: usize) {
    let i = z * 32 + x;
    let kind = w.table.id("thatch");
    w.lay(Layer::Cover, kind, i, 1.);
    w.ground.cover[i] = Place::of(kind, 3., 0.25, 620.);
}

#[test]
fn neither_a_cold_rinse_nor_a_hot_one_lights_the_clothing() {
    for temp in [20., 80.] {
        let mut w = yard();
        stand(&mut w, 0.);
        rinse(&mut w, temp);
        let mut warm = 0_f32;
        assert_eq!(
            first_fire(&mut w, 600, |w, _| {
                if temp == 20. {
                    assert_eq!(w.folks()[0].hurt, 0.);
                }
                for t in w.things.iter() {
                    warm = warm.max(t.place.temp);
                }
            }),
            None
        );
        assert!(warm < temp.max(30.) + 0.01);
        if temp > 20. {
            assert!(warm > 50.);
        }
    }
}

#[test]
fn a_rinse_beside_a_small_fire_does_not_light_the_clothing() {
    for water in [false, true] {
        let mut w = yard();
        stand(&mut w, 0.);
        for z in 15..=16 {
            straw(&mut w, 18, z);
        }
        let mut felt = false;
        assert_eq!(
            first_fire(&mut w, 660, |w, n| {
                if n == 61 && water {
                    rinse(w, 20.);
                }
                for t in w.things.iter() {
                    felt |= t.place.owed > 0.;
                    assert!(t.place.temp < 250.);
                }
            }),
            None
        );
        assert!(felt);
    }
}

#[test]
fn flames_reach_dry_and_wet_clothing() {
    for (early, now, water, step) in
        [(0., 0., false, 23), (0., 0.01, false, 29), (0., 0.3, false, 176), (0.01, 0., false, 29), (0., 0., true, 59)]
    {
        let mut w = yard();
        stand(&mut w, early);
        if early == 0. {
            wet(&mut w, now);
        }
        for z in 14..18 {
            for x in 14..18 {
                straw(&mut w, x, z);
            }
        }
        if water {
            rinse(&mut w, 20.);
        }
        assert_eq!(first_fire(&mut w, 240, |_, _| {}), Some(step));
    }
}

#[test]
fn heat_can_still_arrive_by_hand_or_from_red_hot_iron() {
    let mut w = yard();
    stand(&mut w, 0.);
    let chest = w.folks()[0].parts[1];
    w.give_to(Quantity::Heat, Some(chest), [8., 1.27, 8.], 0.2, 100., [0.; 3]);
    assert_eq!(first_fire(&mut w, 90, |_, _| {}), Some(5));

    let mut w = yard();
    let iron = wall(&mut w, "iron", [8., 1., 7.795], [0.7, 1., 0.1]);
    stand(&mut w, 0.);
    w.things.get_mut(iron).unwrap().place.temp = 950.;
    assert_eq!(first_fire(&mut w, 180, |_, _| {}), Some(119));
}

#[test]
fn heat_crosses_the_gap_above_a_hot_pool() {
    let mut w = yard();
    stand(&mut w, 0.);
    for z in 13..19 {
        for x in 13..19 {
            let i = z * 32 + x;
            if x >= 17 {
                w.lay(Layer::Pool, w.table.id("lava"), i, 0.4);
                w.ground.pool[i].temp = 2200.;
            } else {
                w.ground.height[i] = 0.41;
            }
        }
    }
    assert_eq!(first_fire(&mut w, 350, |_, _| {}), Some(239));
}

#[test]
fn hot_smoke_in_a_room_still_lights_the_clothing() {
    let mut w = yard();
    for side in [-1., 1.] {
        wall(&mut w, "glass", [8. + side * 1.6, 1.5, 8.], [0.1, 1.5, 1.5]);
        wall(&mut w, "glass", [8., 1.5, 8. + side * 1.6], [1.7, 1.5, 0.1]);
    }
    wall(&mut w, "glass", [8., 3.1, 8.], [1.7, 0.1, 1.7]);
    stand(&mut w, 0.);
    assert_eq!(
        first_fire(&mut w, 850, |w, n| {
            if n % 3 == 1 {
                for x in [7.75, 8.25] {
                    for z in [7.75, 8.25] {
                        for y in [0.25, 0.75, 1.25, 1.75] {
                            w.pour(w.table.id("smoke"), [x, y, z], [0.; 3], 0.12, Some(1600.));
                        }
                    }
                }
            }
        }),
        Some(716)
    );
}

#[test]
fn oil_on_cool_clothing_does_not_burn() {
    let mut w = yard();
    stand(&mut w, 0.);
    w.pour(w.table.id("oil"), [8., 1.25, 8.5], [0., 0., -6.], 4., Some(20.));
    assert_eq!(first_fire(&mut w, 600, |_, _| {}), None);
}

#[test]
fn the_first_sample_after_loading_establishes_a_baseline() {
    let mut w = yard();
    stand(&mut w, 0.);
    let save = w.save(&mut |_| vec![]);
    let mut new = yard();
    new.load(&save).unwrap();
    assert_eq!(new.folks().len(), 1);
    rinse(&mut new, 20.);
    assert_eq!(first_fire(&mut new, 600, |_, _| {}), None);
}
