//! Small cases where it is not plain what should become of it: two hands on one thing, something meant for a thing that is
//! no more, what the halves of a thing keep, what is kept of what is under way, whether far debris changes what happens
//! here, in which order the same things are asked for. Each only says what does become of it.
use crate::yard::{long, sub, Words, Yard, G, V3};
use std::collections::BTreeMap;
use world::bodies::STEP;
use world::things::{Shape, Spec, ThingId};
use world::{Field, Quantity, World};

fn at(w: &World, id: ThingId) -> V3 { w.thing(id).map_or([f32::NAN; 3], |th| th.pos) }
fn speed(w: &World, id: ThingId) -> f32 { w.thing(id).map_or(f32::NAN, |th| long(th.vel)) }

/// Two hands pull for a second: at one block from both sides, and then each at a block of its own.
pub fn contest(_: &Words) {
    let run = |who: &[usize], apart: bool| {
        let mut y = Yard::new(48., 5);
        let a = y.block("stone", [0.4; 3], [if apart { 18. } else { 24. }, 6., 24.], false);
        let b = if apart { y.block("stone", [0.4; 3], [30., 6., 24.], false) } else { a };
        y.w.begin();
        let (kg, mut said) = (y.w.thing(a).unwrap().mass(), [0; 2]);
        // Each holds its weight and pulls it aside besides, one to the left and one to the right.
        for _ in 0..60 {
            for &k in who { said[k] += usize::from(y.w.pull([a, b][k], [[4., 10., 24.], [44., 10., 24.]][k], 3. * G * kg)); }
            y.step();
        }
        (at(&y.w, a), at(&y.w, b), said)
    };
    for (name, who, apart) in [("one block, the left hand only", &[0usize][..], false), ("one block, left then right", &[0, 1], false), ("one block, right then left", &[1, 0], false),
        ("a block each, left then right", &[0, 1], true), ("a block each, right then left", &[1, 0], true)] {
        let (a, b, said) = run(who, apart);
        println!("{name}: the first is at x {:.2} y {:.2}, the second at x {:.2} y {:.2}; told `it has hold` {said:?} times", a[0], a[1], b[0], b[1]);
    }
}

/// Fifty kilojoules are meant for a block that has just been cut in two; and then for one that is gone with nothing near.
pub fn gone(_: &Words) {
    for (name, near, aim) in [("the block is there", true, 0), ("cut in two just before, others lie about", true, 1), ("gone, nothing loose about, a wall 2 m off", false, 2)] {
        let mut y = Yard::new(48., 6);
        let t = y.block("wood", [0.6; 3], [24., 0.3, 24.], false);
        let others: Vec<ThingId> = if near { (0..4).map(|k| y.block("stone", [0.3; 3], [23. + 0.66 * k as f32, 0.15, 25.2], false)).collect() } else { Vec::new() };
        let wall: Vec<ThingId> = (0..8).map(|k| y.block("brick", [0.3, 0.5, 2.], [26.2, 0.25 + 0.5 * (k / 2) as f32, 23. + 2. * (k % 2) as f32], true)).collect();
        y.w.begin();
        y.run(0.5);
        match aim { 1 => { y.w.cut([24., 0.3, 24.], [1., 0., 0.], 2., 1000.); } 2 => y.w.remove(t), _ => () }
        let halves: Vec<ThingId> = y.w.things.born.iter().filter(|b| b.1 == t).map(|b| b.0).collect();
        // What a caller does who still knows the old number.
        let went = y.w.give_to(Quantity::Motion, Some(t), [24., 0.3, 24.], 2., 50., [0., 1., 0.]);
        let fast = |ids: &[ThingId]| ids.iter().map(|&id| format!("{:.1}", speed(&y.w, id))).collect::<Vec<_>>().join(" ");
        println!("{name}: {went:.1} kJ went in; speeds m/s: the block {}, its halves [{}], the others [{}]", fast(&[t]), fast(&halves), fast(&others));
        y.step();
        y.run(1.);
        let off = wall.iter().filter(|&&id| y.w.thing(id).is_none_or(|th| th.free)).count();
        println!("    a second later {off} of the 8 blocks of the wall no longer stand; told {:?}", y.told.iter().map(|(k, v)| format!("{k} {} ({:.2})", v.0, v.1)).collect::<Vec<_>>());
    }
}

/// What the two halves of a thing have of what the whole had.
pub fn heirs(_: &Words) {
    let mut y = Yard::new(48., 7);
    let t = y.block("iron", [1., 0.2, 0.2], [24., 4., 24.], false);
    y.w.begin();
    y.w.stiffen(t, 5.);
    y.w.magnetize(t, 300.);
    y.w.wind_coil(t, 50.);
    y.w.give_to(Quantity::Heat, Some(t), [24., 4., 24.], 1., 3000., [0.; 3]);
    y.w.give_to(Quantity::Charge, Some(t), [24., 4., 24.], 1., 10., [0.; 3]);
    y.w.launch(t, [3., 0., 0.]);
    let say = |w: &World, ids: &[ThingId]| for &id in ids {
        let Some(th) = w.thing(id) else { println!("    {id}: gone"); continue };
        println!("    {id}: {:.1} kg, {:.0} °C, charge {:.2}, magnet {:.0}, coil {:.0}, stiffness {:.1}, speed {:.2}, of whole {}", th.mass(), th.place.temp, th.place.charge, th.magnet, th.turns, th.stiffness, long(th.vel), th.whole.id);
    };
    println!("before:");
    say(&y.w, &[t]);
    let cut = y.w.cut([24.15, 4., 24.], [1., 0., 0.], 1., 1e5);
    let halves: Vec<ThingId> = y.w.things.born.iter().filter(|b| b.1 == t).map(|b| b.0).collect();
    println!("cut aside of its middle for {:.1} kJ:", cut.spent);
    say(&y.w, &halves);
}

/// Two changes to the same property, and the first taken back.
pub fn stacked(_: &Words) {
    let mut y = Yard::new(48., 8);
    let t = y.block("iron", [1., 0.2, 0.2], [24., 4., 24.], false);
    y.w.begin();
    let say = |y: &mut Yard, what: &str, by: Option<f32>| { if let Some(by) = by { y.w.stiffen(t, by); } println!("{what}: cutting a square metre takes {:.0} kJ", y.w.rigidity(t)); };
    say(&mut y, "as it is", None);
    say(&mut y, "the first makes it 4 times as stiff", Some(4.));
    say(&mut y, "the second makes it a quarter as stiff", Some(0.25));
    say(&mut y, "the first ends and sets it back to 1, the second still at work", Some(1.));
}

/// What is under way is written down and read back.
pub fn midway(_: &Words) {
    let field = |secs: f32| Field { at: [24., 3., 24.], radius: 3., acceleration: [0., 12., 0.], seconds: secs, ..Default::default() };
    type Do = fn(&mut Yard);
    let cases: [(&str, Do); 6] = [
        ("nothing", |_| ()),
        ("a slash a moment ago", |y| { y.w.slash([24., 1., 24.], [0., 1., 0.3], 3., 500.); }),
        ("a ball of space being cut", |y| { y.w.rift([24., 1., 24.], 3., &[([1., 0., 0.], 0.), ([0., 1., 0.2], 0.3), ([0., 0., 1.], 0.)], 0.5, 500.); }),
        ("a blast just now", |y| y.w.blast([20., 0.5, 24.], 500.)),
        ("land held up", |y| { y.w.raise([24., 0., 24.], 4., 4.); }),
        ("earth in the hand", |y| { y.w.bore([30., 0., 30.], 1.); }),
    ];
    for (name, go) in cases {
        let build = || {
            let mut y = Yard::new(48., 9);
            y.house([24., 24.], 4., 1);
            y.w.begin();
            y
        };
        let mut y = build();
        y.run(0.5);
        let (stays, ends) = (y.w.field(0, field(0.)), y.w.field(0, field(5.)));
        go(&mut y);
        y.run(0.1);
        let (before, loose) = (y.w.unsettled(), y.w.census()[1]);
        let bytes = y.w.save(&mut |_| Vec::new());
        let mut z = build();
        let how = z.w.load(&bytes);
        let fields: Vec<String> = z.w.fields_now().map(|(id, f)| format!("{id} ({:.1} s)", f.seconds)).collect();
        println!("{name}: `unsettled` {before}; fields {stays} (no end) and {ends} (5 s) came back as [{}]; land held {} before, {} after; earth in the hand {:.0} kg before, {:.0} after; loose {loose} before, {} after; {how:?}",
            fields.join(", "), y.w.isle().is_some(), z.w.isle().is_some(), y.w.in_hand().1, z.w.in_hand().1, z.w.census()[1]);
        let (mut a, mut b) = (y, z);
        a.run(2.);
        b.run(2.);
        let c = |y: &Yard| (y.w.census()[0], y.w.census()[1]);
        println!("    two seconds on: {:?} things and loose ones where it went on, {:?} where it was read back; isle {:?} and {:?}", c(&a), c(&b), a.w.isle().map(|i| i.2), b.w.isle().map(|i| i.2));
    }
}

/// A beam comes down on somebody, and on a loose crate; with and without so many bricks falling 90 m away in the same moment.
pub fn crowd(a: &Words) {
    let most = a.many("most", 1200);
    for far in [0, 300, 550, 700, most] {
        let mut y = Yard::new(192., 10);
        let n = (far as f32).cbrt().ceil() as usize;
        for k in 0..far { y.block("brick", [0.5, 0.25, 0.25], [150. + 0.7 * (k % n) as f32, 6. + 0.5 * (k / n / n) as f32, 90. + 0.5 * (k / n % n) as f32], false); }
        let who = y.w.folk("person", [40., 0., 96.], 0.);
        let crate_ = y.block("wood", [0.6; 3], [46., 4., 96.], false);
        // Each comes down on what is under it; the crate is falling itself.
        let on_him = y.block("wood", [1.6, 0.12, 0.12], [40., 5., 96.], false);
        let on_it = y.block("iron", [0.8, 0.1, 0.1], [46., 7., 96.], false);
        y.w.begin();
        y.w.launch(on_him, [0., -6., 0.]);
        y.w.launch(on_it, [0., -12., 0.]);
        let (mut low, mut met) = (f32::MAX, 0f32);
        for _ in 0..90 {
            y.step();
            low = low.min(at(&y.w, on_him)[1]);
            met += y.w.touching(crate_).iter().filter(|t| t.0 == Some(on_it)).map(|t| t.1).sum::<f32>();
        }
        let s = y.w.somebody(who).unwrap();
        let is = |id| if y.w.thing(id).is_some() { "is still a thing" } else { "IS NO MORE" };
        println!("{far:5} bricks falling 110 m away, {} awake at the most: he is hurt {:.3}; the beam came down to {low:.2} m and {}; the crate had {met:.0} N s from the iron, which {}", y.peak[2], s.hurt, is(on_him), is(on_it));
    }
}

/// Land is lifted: a second time while the first hangs, wider than it goes, and it is pushed aside.
pub fn land(_: &Words) {
    let mut y = Yard::new(96., 11);
    let house = y.house([48., 48.], 5., 1);
    y.w.begin();
    y.run(0.5);
    println!("lifting 30 m wide: {}", y.w.raise([48., 0., 48.], 30., 8.));
    println!("    it is {:?}", y.w.isle());
    println!("a second piece elsewhere at the same time: {}", y.w.raise([12., 0., 12.], 4., 4.));
    y.run(3.);
    let stands = |y: &Yard| house.iter().filter(|&&id| y.w.thing(id).is_some_and(|th| !th.free)).count();
    println!("    3 s later it hangs {:.1} m up and {} of the {} parts of the house on it stand", y.w.isle().map_or(0., |i| i.2), stands(&y), house.len());
    let from = at(&y.w, house[0]);
    y.w.field(0, Field { at: [48., 8., 48.], radius: 30., acceleration: [30., 0., 0.], seconds: 2., ..Default::default() });
    y.run(1.);
    println!("    a field of 30 m/s² aside for a second moved the land {:?}, and a brick of the house {:.2} m; {} parts stand", y.w.isle().map(|i| sub(i.0, [48., 0., 48.])), long(sub(at(&y.w, house[0]), from)), stands(&y));
    y.w.drop_isle(30.);
    y.run(3.);
    println!("    dropped: {} parts stand, told {:?}", stands(&y), y.told.iter().map(|(k, v)| format!("{k} {}", v.0)).collect::<Vec<_>>());
}

/// The same two things asked for between the same two steps, in one order and in the other.
pub fn order(_: &Words) {
    type Do = fn(&mut World, ThingId);
    let all: [(&str, Do, Do); 8] = [
        ("launch left, launch right", |w, t| { w.launch(t, [-8., 2., 0.]); }, |w, t| { w.launch(t, [8., 2., 0.]); }),
        ("push left, push up", |w, _| { w.push([24., 4., 24.], 1., [-400., 0., 0.]); }, |w, _| { w.push([24., 4., 24.], 1., [0., 400., 0.]); }),
        ("give 5 kJ left, give 5 kJ right", |w, t| { w.give_to(Quantity::Motion, Some(t), [24., 4., 24.], 1., 5., [-1., 0., 0.]); }, |w, t| { w.give_to(Quantity::Motion, Some(t), [24., 4., 24.], 1., 5., [1., 0., 0.]); }),
        ("give 5 kJ up, take half", |w, t| { w.give_to(Quantity::Motion, Some(t), [24., 4., 24.], 1., 5., [0., 1., 0.]); }, |w, _| { w.take(Quantity::Motion, [24., 4., 24.], 1., 0.5, 100.); }),
        ("2 MJ of heat in, 2 MJ out", |w, t| { w.give_to(Quantity::Heat, Some(t), [24., 4., 24.], 1., 2000., [0.; 3]); }, |w, _| { w.take(Quantity::Heat, [24., 4., 24.], 1., 1., 2000.); }),
        ("heat in, water on", |w, t| { w.give_to(Quantity::Heat, Some(t), [24., 4., 24.], 1., 2000., [0.; 3]); }, |w, _| w.give(Quantity::Water, [24., 4., 24.], 1., 5.)),
        ("a field up, a field down", |w, _| { w.field(0, Field { at: [24., 4., 24.], radius: 3., acceleration: [0., 20., 0.], seconds: 1., ..Default::default() }); }, |w, _| { w.field(0, Field { at: [24.3, 4., 24.], radius: 3., acceleration: [0., -20.3, 0.1], seconds: 1., ..Default::default() }); }),
        ("cut it, pull at it", |w, _| { w.cut([24., 4., 24.], [1., 0., 0.], 1., 1e4); }, |w, t| { w.pull(t, [24., 20., 24.], 1e5); }),
    ];
    for (name, one, two) in all {
        let run = |first: Do, then: Do| {
            let mut y = Yard::new(48., 12);
            let t = y.block("wood", [0.5; 3], [24., 4., 24.], false);
            y.w.begin();
            first(&mut y.w, t);
            then(&mut y.w, t);
            y.run(0.5);
            let all: Vec<V3> = y.w.things.iter().map(|th| th.pos).collect();
            let n = all.len().max(1) as f32;
            let hot = y.w.things.iter().map(|th| th.place.temp).fold(f32::MIN, f32::max);
            (y.state(), all.iter().fold([0.; 3], |s, p| [s[0] + p[0] / n, s[1] + p[1] / n, s[2] + p[2] / n]), hot, all.len())
        };
        let (a, b) = (run(one, two), run(two, one));
        println!("{name}: {}; half a second on {:.2} m apart, {:.0} and {:.0} °C, {} and {} things", if a.0 == b.0 { "the same to the bit" } else { "NOT the same" }, long(sub(a.1, b.1)), a.2, b.2, a.3, b.3);
    }
}

/// What a wave of heat, a stroke and a blast say of themselves: nothing here says who it was.
pub fn told(_: &Words) {
    let mut y = Yard::new(48., 13);
    let who = y.w.folk("person", [24., 0., 24.], 0.);
    y.w.begin();
    y.run(0.2);
    y.w.blast([22., 1., 24.], 300.);
    y.w.give(Quantity::Heat, [24., 1., 24.], 1.5, 60_000.);
    y.w.give(Quantity::Charge, [24., 1., 24.], 1., 30.);
    let mut seen = BTreeMap::new();
    for _ in 0..30 {
        y.w.step(STEP);
        for e in y.w.drain_events() { seen.entry(e.what.name()).or_insert(e); }
        let (gone, _) = (std::mem::take(&mut y.w.things.gone), std::mem::take(&mut y.w.things.born));
        y.w.things.recycle(&gone);
    }
    for e in seen.values() { println!("{e:?}"); }
    let s = y.w.somebody(who).unwrap();
    println!("he is {} with hurt {:.2}, burning {:.2}, shock {:.2}: three sources, one number", s.state.name(), s.hurt, s.burning, s.shock);
}

/// The same house of two storeys brought down in one way and another: how much of it comes down, and into how many bodies.
pub fn fall(a: &Words) {
    let secs = a.num("seconds", 5.);
    type Do = fn(&mut Yard);
    let ways: [(&str, Do); 11] = [
        ("nothing", |_| ()),
        ("a blast of 6 MJ inside", |y| y.w.blast([24., 1., 24.], 6e3)),
        ("a blast of 20 MJ inside", |y| y.w.blast([24., 1., 24.], 2e4)),
        ("a blast of 60 MJ inside", |y| y.w.blast([24., 1., 24.], 6e4)),
        ("a blast of 60 MJ 3 m from a wall", |y| y.w.blast([18., 1., 24.], 6e4)),
        ("a stroke right through, level", |y| { y.w.slash([24., 1.2, 24.], [0., 1., 0.], 6., 1e4); }),
        ("a stroke right through, aslant by 17°", |y| { y.w.slash([24., 1.2, 24.], [0.3, 0.95, 0.], 6., 1e4); }),
        ("a stroke right through, aslant by 35°", |y| { y.w.slash([24., 2., 24.], [0.57, 0.82, 0.], 6., 1e4); }),
        ("two strokes that cross", |y| { for s in [0.57, -0.57] { y.w.slash([24., 2., 24.], [s, 0.82, 0.], 6., 1e4); } }),
        ("20 t of stone at 15 m/s", |y| { let b = y.block("stone", [2.; 3], [16., 1.2, 24.], false); y.w.launch(b, [15., 1., 0.]); }),
        ("three times its weight for two seconds", |y| { y.w.field(0, Field { at: [24., 3., 24.], radius: 6., acceleration: [0., -2. * crate::yard::G, 0.], seconds: 2., ..Default::default() }); }),
    ];
    for (name, go) in ways {
        let mut y = Yard::new(48., 14);
        let parts = y.house([24., 24.], 6., 2);
        y.w.begin();
        y.run(0.5);
        let was = y.left(&parts);
        y.anew();
        go(&mut y);
        y.run(secs);
        let is = y.left(&parts);
        println!("{name}: {:.2} of {:.2} MJ came down; its top is {:.1} m up, it was {:.1}; of {} parts {} stand, the rest make {} bodies; {} awake at the most, p95 {:.1} ms",
            was.0[0] - is.0[0], was.0[0], is.0[1], was.0[1], parts.len(), is.1[0], is.1[1], y.peak[2], { let mut m = y.steps.clone(); m.sort_by(f32::total_cmp); m[m.len() * 95 / 100] });
    }
}

/// Waves one after the other beside single crates, rafts of four that hang together, a house and somebody, too far off to
/// break much: each is done with in the step it arrives. One number for it all, to hold against another build or another
/// number of threads.
pub fn calm(a: &Words) {
    let mut y = Yard::new(96., 18);
    y.house([76., 48.], 6., 2);
    for k in 0..36 { y.block("wood", [0.5; 3], [20. + 1.1 * (k % 6) as f32, 0.25, 20. + 1.1 * (k / 6) as f32], false); }
    for k in 0..24 {
        let (stuff, shape) = (y.w.table.id(["wood", "brick"][k / 4 % 2]), Shape::Box { half: [0.05, 0.5, 0.5] });
        y.w.add(Spec { stuff, shape, pos: [24. + 3. * (k / 4) as f32, 0.5, 40. + (k % 4) as f32], held: true, assembly: 1 + k as u32 / 4, rot: [0., 0., 0., 1.], cast: Default::default(), vessel: 0., water: 0. });
    }
    let who = y.w.folk("person", [50., 0., 70.], 0.);
    y.w.begin();
    y.run(0.5);
    let (mut waited, mut steps) = (0, 0);
    for (k, mj) in [3., 2., 1., 10., 5., 4., 2., 12., 6., 5., 3., 14.].into_iter().enumerate() {
        let at = [[13., 0.5, 23.], [17., 1., 41.5], [41., 1., 70.], [61., 1., 48.]][k % 4];
        y.w.blast(at, 1000. * mj * a.num("times", 1.));
        let mut most = 0f64;
        for _ in 0..40 {
            y.step();
            most = most.max(y.motion());
            waited = waited.max(y.w.pending_blast_hits());
            steps += usize::from(y.w.pending_blast_hits() > 0);
        }
        println!("{mj:4.0} MJ: state {:016x}, {most:.3} kJ going at the most, {} loose; {steps} steps ended with something waiting, {waited} at the most", y.state(), y.now()[1]);
    }
    println!("somebody is hurt {:.3}", y.w.somebody(who).map_or(f32::NAN, |s| s.hurt));
}

/// One house and one wave let loose in it, nothing else asked: the most going there is at any step, beside what the wave may
/// set going and what the house has for lying above the ground.
pub fn surge(a: &Words) {
    for mj in [20., 60., 120.] {
        let mut y = Yard::new(96., 16);
        let parts = y.house([48., 48.], 6., 2);
        y.w.begin();
        y.run(0.2);
        let high = y.left(&parts).0[0];
        y.anew();
        y.w.blast([48., 1., 48.], 1000. * mj);
        let (mut most, mut when, mut queued) = (0f64, 0, 0);
        for s in 0..120 {
            y.step();
            queued += usize::from(y.w.pending_blast_hits() > 0);
            let m = y.motion() * 0.001;
            if m > most { (most, when) = (m, s); }
            if a.num("trace", 0.) > 0. && s % 6 == 0 { println!("    step {s}: {m:.1} MJ; {}", y.movers(3)); }
        }
        let all = 0.4 * mj + high;
        y.check(&format!("a wave of {mj:.0} MJ sets no more going than it may"), most <= f64::from(all), format!("{most:.1} MJ at step {when}; 0.4 of the wave and {high:.1} MJ of height are {all:.1}; for {queued} steps parts waited for their turn"));
    }
}
