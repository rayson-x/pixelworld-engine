//! Observe a fast body as the observer leaves and returns. The distances are in metres.
//! A state while packed away is different from continued flight. Report both paths.
use world::{
    bodies::{crew, STEP},
    things::{Shape, Spec},
    vast::Land,
    Quantity, World,
};

fn plain() -> World {
    let mut world = World::new(1088, 1088, 0.5, 7);
    let t = &world.table;
    world.set_land(Land {
        seed: 7,
        earth: t.id("dirt"),
        shore: t.id("dirt"),
        rock: t.id("stone"),
        water: t.water,
        level: -10.,
        ..Default::default()
    });
    world
}

fn run(sign: f32, follow: bool, reload: bool) {
    let mut w = plain();
    let x = 272.;
    let mut label = |_: u32| vec![1];
    w.roam([x, 0., 272.], &mut label);
    let id = w.add(Spec {
        stuff: w.table.id("iron"),
        pos: [x, 40., 272.],
        shape: Shape::Box { half: [0.25; 3] },
        held: false,
        rot: [0., 0., 0., 1.],
        vessel: 0.,
        water: 0.,
        assembly: 0,
        cast: Default::default(),
    });
    assert!(w.launch(id, [sign * 90., 0., 0.]));
    let mut present = true;
    let mut returns = 0;
    let mut paid = false;
    for i in 0..132 {
        let camera = if follow {
            x + sign * i as f32 * 1.5
        } else if i < 45 {
            x
        } else if i < 90 {
            x - sign * 60.
        } else {
            x + sign * 120.
        };
        if i == 84 && reload {
            assert!(!w.unsettled());
            let bytes = w.save(&mut label);
            let mut next = plain();
            next.load(&bytes).unwrap();
            w = next;
        }
        w.roam([camera, 0., 272.], &mut label);
        let back = w.returned();
        returns += back.iter().filter(|b| b.1 == [1]).count();
        assert!(w.things.len() <= 1);
        let now = w.things.iter().next().map(|t| (t.id, t.pos, t.vel));
        if present != now.is_some() || i % 15 == 0 || !back.is_empty() {
            println!(
                "direction {sign} follow {follow} reload {reload} step {i} camera {camera} returns {returns} body {now:?}"
            );
        }
        present = now.is_some();
        if !paid && i >= 95 {
            if let Some((who, at, _)) = now {
                let got = w.take(Quantity::Motion, at, 1., 0.01, 1.);
                let sent = w.give_to(Quantity::Motion, Some(who), at, 1., got, [0., 1., 0.]);
                println!("step {i} took {got} sent {sent}");
                paid = got > 0. && sent > 0.;
            }
        }
        w.step(STEP);
        w.drain_events();
        let gone = std::mem::take(&mut w.things.gone);
        w.things.recycle(&gone);
        w.things.born.clear();
    }
    assert!(paid, "no motion could be taken and returned");
    assert_eq!(returns, usize::from(!follow), "a single return is expected after leaving");
}
fn main() {
    crew(|| {});
    for sign in [1., -1.] {
        run(sign, true, false);
        run(sign, false, false);
        run(sign, false, true);
    }
}
