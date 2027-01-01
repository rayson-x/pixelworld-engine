//! Kilojoules that one body gives up, the hand keeps, and another body receives.
//! These checks are against mechanics, independent of the solver's energy readings.
use world::bodies::STEP;
use world::things::{Shape, Spec, ThingId};
use world::{Quantity::Motion, World};

const A: [f32; 3] = [3., 8., 5.];
const B: [f32; 3] = [11., 8., 5.];
const EAST: [f32; 3] = [1., 0., 0.];

fn bar(w: &mut World, pos: [f32; 3], kg: f32, assembly: u32) -> ThingId {
    let stuff = w.table.id("iron");
    let volume = kg / w.table.get(stuff).density;
    w.add(Spec {
        stuff,
        shape: Shape::Box {
            half: [0.4, 0.1, volume / (0.8 * 0.2 * 2.)],
        },
        pos,
        rot: [0., 0., 0., 1.],
        held: assembly != 0,
        assembly,
        cast: Default::default(),
        vessel: 0.,
        water: 0.,
    })
}

fn near(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-5, "got {actual}, expected {expected}");
}

fn pair() -> (World, ThingId, ThingId) {
    let mut w = World::new(32, 32, 0.5, 71);
    let a = bar(&mut w, A, 100., 0);
    let b = bar(&mut w, B, 200., 0);
    w.begin();
    assert!(w.launch(a, [10., 0., 0.]));
    for (id, mass) in [(a, 100.), (b, 200.)] {
        assert!((w.weight_with(id) - mass).abs() < 1e-4);
        assert_eq!(w.spin(id), [0.; 3]);
    }
    (w, a, b)
}

fn translation(w: &World, id: ThingId) -> f32 {
    let th = w.thing(id).unwrap();
    0.0005 * th.mass() * th.vel.iter().map(|v| v * v).sum::<f32>()
}

fn heating(w: &World, id: ThingId, initial: f32, kj: f32) {
    let p = &w.thing(id).unwrap().place;
    let cap = p.cap(&w.table);
    let measured = (p.temp - initial) * cap;
    // Subtraction of two f32 temperatures can lose a full unit in the last place.
    let error = f32::EPSILON * initial.abs().max(p.temp.abs()) * cap + 1e-6;
    assert!(
        (measured - kj).abs() <= error,
        "measured {measured} kJ, expected {kj} ± {error}"
    );
}

#[test]
fn five_kilojoules_split_between_motion_heat_and_two_payments() {
    let (mut w, a, b) = pair();
    let temp = w.thing(a).unwrap().place.temp;
    near(translation(&w, a), 5.);
    near(translation(&w, b), 0.);
    let mut balance = w.take(Motion, A, 1., 0.4, 10.);
    near(balance, 1.8);
    near(translation(&w, a), 3.);
    heating(&w, a, temp, 0.2);
    assert_eq!(w.thing(b).unwrap().vel, [0.; 3]);

    for (received, left) in [(1., 0.8), (1.8, 0.)] {
        let request = if left == 0. { balance } else { 1. };
        let paid = w.give_to(Motion, Some(b), B, 1., request, EAST);
        balance -= paid;
        near(balance, left);
        near(translation(&w, b), received);
        let [x, y, z] = w.thing(b).unwrap().vel;
        near(x, (2000. * received / w.weight_with(b)).sqrt());
        assert_eq!([y, z], [0.; 2]);
        assert_eq!(w.spin(b), [0.; 3]);
        near(translation(&w, a) + translation(&w, b) + balance + 0.2, 5.);
    }
    assert_eq!(w.motion_steps(), 0);
}

#[test]
fn a_limit_is_on_the_receipt_after_losses() {
    let (mut w, a, _) = pair();
    let temp = w.thing(a).unwrap().place.temp;
    near(w.take(Motion, A, 1., 0.4, 0.9), 0.9);
    near(translation(&w, a), 4.);
    heating(&w, a, temp, 0.1);
}

#[test]
fn the_second_hand_can_take_only_from_what_is_left() {
    for first in [0, 1] {
        let (mut w, a, _) = pair();
        let mut balances = [0.; 2];
        for source in [first, 1 - first] {
            balances[source] = w.take(Motion, A, 1., 0.4, 10.);
        }
        near(balances[first], 1.8);
        near(balances[1 - first], 1.08);
        near(translation(&w, a), 1.8);
        assert_eq!(w.motion_steps(), 0);
    }
}

#[test]
fn misses_and_empty_requests_leave_the_motion_alone() {
    let (mut w, a, b) = pair();
    let temp = w.thing(a).unwrap().place.temp;
    for (at, share, most) in [(B, 1., 10.), (A, 0., 10.), (A, 1., 0.), ([7., 8., 5.], 1., 10.)] {
        assert_eq!(w.take(Motion, at, 1., share, most), 0.);
    }
    assert_eq!(w.give_to(Motion, Some(b), B, 1., 0., EAST), 0.);
    assert_eq!(w.thing(a).unwrap().place.temp, temp);
    assert_eq!(w.thing(a).unwrap().vel, [10., 0., 0.]);
    assert_eq!(w.thing(b).unwrap().vel, [0.; 3]);
}

#[test]
fn paying_a_falling_body_changes_its_energy_by_the_receipt() {
    let (mut w, _, b) = pair();
    let balance = w.take(Motion, A, 1., 0.4, 10.);
    near(balance, 1.8);
    for _ in 0..30 {
        w.step(STEP);
    }
    assert_eq!((w.motion_steps(), w.ticks()), (30, 10));
    let before = translation(&w, b);
    let th = w.thing(b).unwrap();
    let [_, y, z] = th.vel;
    assert!(y < -4. && before > 1.);
    let paid = w.give_to(Motion, Some(b), th.pos, 1., balance, EAST);
    near(paid, balance);
    near(translation(&w, b) - before, paid);
    let vel = w.thing(b).unwrap().vel;
    assert_eq!([vel[1], vel[2]], [y, z]);
}

#[test]
fn spinning_and_travelling_both_slow() {
    let (mut w, a, _) = pair();
    assert_eq!(w.push([3.38, 8., 5.], 0.03, [0., 100., 0.]), 1);
    let th = w.thing(a).unwrap();
    let [x, y, _] = th.shape.half();
    let inertia = th.mass() * (x * x + y * y) / 3.;
    let spin = w.spin(a);
    assert_eq!([spin[0], spin[1]], [0.; 2]);
    assert!(spin[2] > 1.);
    let rotational = 0.0005 * inertia * spin[2].powi(2);
    let linear = translation(&w, a);
    near(w.take(Motion, A, 1., 0.4, 10.), 0.9 * 0.4 * (linear + rotational));
    near(translation(&w, a), linear * 0.6);
    near(w.spin(a)[2], spin[2] * 0.6_f32.sqrt());
}

#[test]
fn an_assembly_is_charged_once_in_proportion_to_the_parts_in_reach() {
    for (radius, expected) in [(0.3, 4.5), (2., 9.)] {
        let mut w = World::new(32, 32, 0.5, 71);
        let a = bar(&mut w, A, 100., 7);
        let other = bar(&mut w, [3.8, 8., 5.], 100., 7);
        w.begin();
        assert!(w.moves_with(a).contains(&other));
        assert!(w.launch(a, [10., 0., 0.]));
        let temp = w.thing(other).unwrap().place.temp;
        near(w.take(Motion, A, radius, 1., 20.), expected);
        near(translation(&w, a) + translation(&w, other), 10. - expected / 0.9);
        assert_eq!(w.thing(a).unwrap().vel, w.thing(other).unwrap().vel);
        heating(&w, a, temp, 0.5);
        heating(&w, other, temp, if radius < 1. { 0. } else { 0.5 });
    }
}

#[test]
fn giving_after_a_cut_accounts_for_the_actual_recipient() {
    // Record where a request to a vanished id goes without prescribing a fallback.
    for use_old_id in [false, true] {
        let (mut w, a, b) = pair();
        let balance = w.take(Motion, A, 1., 0.4, 10.);
        assert_eq!(w.cut(B, EAST, 1., 100.).split, 1);
        assert!(w.thing(b).is_none());
        let before = translation(&w, a);
        let target = use_old_id.then_some(b);
        let paid = w.give_to(Motion, target, A, 1., balance, EAST);
        let delta = translation(&w, a) - before;
        let pieces: Vec<_> = w.things.iter().filter(|th| th.whole.id == b).collect();
        assert_eq!(pieces.len(), 2);
        let children = pieces.iter().map(|th| translation(&w, th.id)).sum::<f32>();
        println!("target {target:?}, paid {paid} kJ, nearby gain {delta} kJ, pieces {children} kJ");
        assert!((0.0..=balance).contains(&paid));
        near(delta + children, paid);
        if target.is_none() {
            near(delta, balance);
        }
    }
}

#[test]
fn what_cannot_be_delivered_stays_with_the_caller() {
    let (mut w, _, b) = pair();
    let requested = 500_000.;
    let paid = w.give_to(Motion, Some(b), B, 1., requested, EAST);
    let balance = requested - paid;
    assert!(balance > 0.);
    let actual = translation(&w, b);
    assert!((actual - paid).abs() <= f32::EPSILON * actual);
    assert_eq!(w.thing(b).unwrap().vel, [2000., 0., 0.]);
}

#[test]
fn a_payment_can_be_finished_after_restoring_the_bodies() {
    let (mut w, a, b) = pair();
    let mut balance = w.take(Motion, A, 1., 0.4, 10.);
    balance -= w.give_to(Motion, Some(b), B, 1., 1., EAST);
    assert!(!w.unsettled());
    let saved = w.save(&mut |id| id.to_le_bytes().to_vec());
    // The caller owns the balance and the mapping from the old recipients.
    let mut restored = World::new(32, 32, 0.5, 71);
    restored.load(&saved).unwrap();
    let ids = restored.returned();
    assert_eq!(ids.len(), 2);
    let [source, target] = [a, b].map(|old| {
        let id = ids.iter().find(|entry| entry.1 == old.to_le_bytes()).unwrap().0;
        let now = restored.thing(id).unwrap();
        let was = w.thing(old).unwrap();
        assert_eq!(now.pos, was.pos);
        assert_eq!(now.vel, was.vel);
        assert_eq!(now.mass(), was.mass());
        assert_eq!(now.place.temp, was.place.temp);
        id
    });
    let paid = restored.give_to(Motion, Some(target), B, 1., balance, EAST);
    near(paid, 0.8);
    near(translation(&restored, source), 3.);
    near(translation(&restored, target), 1.8);
    near(balance - paid, 0.);
}

#[test]
fn a_push_reaches_each_body_once_even_when_parts_are_interleaved() {
    let mut w = World::new(32, 32, 0.5, 71);
    // Every second item belongs to the same pair. The first body is the lighter one.
    let left = bar(&mut w, A, 100., 1);
    let far = bar(&mut w, B, 100., 2);
    let right = bar(&mut w, [3.8, 8., 5.], 100., 1);
    let last = bar(&mut w, [11.8, 8., 5.], 300., 2);
    let single = bar(&mut w, [7., 8., 5.], 100., 0);
    w.begin();
    assert!(w.moves_with(left).contains(&right));
    assert!(w.moves_with(far).contains(&last));
    assert_eq!(w.push(A, 10., [0., 200., 0.]), 5);
    for (id, speed) in [(left, 1.), (right, 1.), (far, 0.5), (last, 0.5), (single, 1.)] {
        let [x, y, z] = w.thing(id).unwrap().vel;
        near(x, 0.);
        near(y, speed);
        near(z, 0.);
        // Splitting the impulse by mass makes its line pass through the centre.
        for component in w.spin(id) {
            near(component, 0.);
        }
    }
}

/// A distant assembly must not change even the last bit of a neighbouring single body's share.
/// Choose a non-binary impulse where cancelling the two mass terms would round differently.
#[test]
fn a_single_part_keeps_both_roundings_of_its_share() {
    let run = |radius| {
        let mut w = World::new(32, 32, 0.5, 71);
        let a = bar(&mut w, A, 107., 0);
        let b = bar(&mut w, B, 100., 1);
        bar(&mut w, [11.8, 8., 5.], 200., 1);
        bar(&mut w, [12.6, 8., 5.], 150., 1);
        w.begin();
        assert_eq!(w.moves_with(b).len(), 3);
        let kg = w.thing(a).unwrap().mass();
        let q = (250..1000).map(|i| i as f32 / 1000.).find(|&q| {
            let rounded = q * kg / kg;
            rounded != q && rounded * kg.recip() != q * kg.recip()
        }).unwrap();
        assert_eq!(w.push(A, radius, [q, 0., 0.]), if radius < 2. { 1 } else { 4 });
        let state = |w: &World| (w.thing(a).unwrap().vel.map(f32::to_bits), w.spin(a).map(f32::to_bits));
        let before = state(&w);
        w.step(STEP);
        (before, state(&w))
    };
    assert_eq!(run(1.), run(10.));
}
