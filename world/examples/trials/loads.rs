//! What asks more of the world than one hand does.
use crate::yard::{add, at_most, by, long, sub, Words, Yard, G};
use world::bodies::STEP;
use world::things::ThingId;
use world::{Field, Quantity};

/// Many loose iron bars, each steered to a place of its own by a force of its own, no more than so many times its weight.
/// `by`: a field round each of them (`field`), its speed set anew (`launch`), or a hand that holds on to it (`pull`).
/// `rubble=1`: they are pieces of something that broke, not whole things.
pub fn steer(a: &Words) {
    let (many, secs, how, most) = (a.many("many", 200), a.num("seconds", 4.), a.word("by", "field"), a.num("most", 80.));
    let (long_, apart) = (a.num("long", 1.), a.num("apart", 1.2));
    let side = a.num("side", 96.);
    let mut y = Yard::new(side, 1);
    let n = (many as f32).sqrt().ceil() as usize;
    let (mid, half) = (0.5 * side, 0.5 * (n - 1) as f32);
    let ids: Vec<ThingId> = (0..many).map(|k| {
        let at = [mid - 15. + ((k % n) as f32 - half) * apart, 2., mid + ((k / n) as f32 - half) * apart];
        y.block("iron", [long_, 0.02, 0.08], at, false)
    }).collect();
    y.w.begin();
    if a.num("rubble", 0.) > 0. { for &id in &ids { y.w.things.get_mut(id).unwrap().piece = true; } }
    // A wall of places 20 m on, so many apart.
    let place = |k: usize| [mid + 8., 2. + (k / n) as f32 * apart * 0.5, mid + ((k % n) as f32 - half) * apart];
    let mut fields: Vec<u32> = vec![0; many];
    y.anew();
    let mut calls = 0usize;
    for _ in 0..(secs / STEP) as usize {
        y.ask(|w| {
            for (k, &id) in ids.iter().enumerate() {
                let Some(th) = w.thing(id) else { continue };
                let (pos, vel) = (th.pos, th.vel);
                let to = place(k);
                // To be there soon and come to rest there.
                let pull = at_most(add(by(sub(to, pos), 9.), by(vel, -6.)), most);
                let up = add(pull, [0., G, 0.]);
                calls += 1;
                match how {
                    "field" => fields[k] = w.field(fields[k], Field { at: pos, radius: 0.55 * long_ + 0.05, acceleration: up, ..Default::default() }),
                    "launch" => { w.launch(id, add(vel, by(up, STEP))); }
                    "pull" => { w.pull(id, to, most * th.mass()); }
                    _ => panic!("by=field, launch or pull"),
                }
            }
        });
        y.step();
    }
    let (mut there, mut lost, mut off) = (0, 0, 0f32);
    for (k, &id) in ids.iter().enumerate() {
        match y.w.thing(id) { Some(th) => { let d = long(sub(th.pos, place(k))); off = off.max(d); there += usize::from(d < 1.); } None => lost += 1 }
    }
    y.check("every one of them is there", there == many, format!("{there} of {many} within a metre of its place, {lost} are no things any more, the farthest {off:.1} m off"));
    println!("calls  {calls}, {:.0} in each step", calls as f32 / y.steps.len() as f32);
    y.report();
}

/// Fields of several sources, each of them moved in every step, over standing houses: up, down, in, out and aside.
/// A second world has the same fields asked for in the other order, step by step beside the first.
pub fn fields(a: &Words) {
    let (many, houses, secs) = (a.many("many", 16), a.many("houses", 4), a.num("seconds", 4.));
    let (reach, hard) = (a.num("reach", 6.), a.num("hard", 2.));
    let side = 96.;
    let n = (houses as f32).sqrt().ceil() as usize;
    let build = || {
        let mut y = Yard::new(side, 2);
        for k in 0..houses { y.house([side * 0.5 + ((k % n) as f32 - 0.5 * (n - 1) as f32) * 14., side * 0.5 + ((k / n) as f32 - 0.5 * (n - 1) as f32) * 14.], 6., 2); }
        y.w.begin();
        y.run(1.);
        y.anew();
        y
    };
    let field = |k: usize, t: f32| {
        let turn = std::f32::consts::TAU * (k as f32 / many as f32) + 0.4 * t;
        let far = 7. * n as f32 * (0.35 + 0.65 * ((k * 7 % many) as f32 / many as f32));
        let at = [side * 0.5 + far * turn.cos(), 3., side * 0.5 + far * turn.sin()];
        let g = G * hard;
        let f = match k % 4 {
            0 => Field { acceleration: [0., G + g, 0.], ..Default::default() },
            1 => Field { acceleration: [0., -2. * g, 0.], ..Default::default() },
            2 => Field { radial: -2. * g, velocity: -1., ..Default::default() },
            _ => Field { acceleration: [g * turn.sin(), 0., -g * turn.cos()], ..Default::default() },
        };
        Field { at, radius: reach, ..f }
    };
    let (mut y, mut z) = (build(), build());
    let (mut ids, mut other) = (vec![0u32; many], vec![0u32; many]);
    let (mut parted, twice) = (None, a.num("twice", 1.) > 0.);
    for s in 0..(secs / STEP) as usize {
        let t = s as f32 * STEP;
        y.ask(|w| for k in 0..many { ids[k] = w.field(ids[k], field(k, t)); });
        y.step();
        if !twice { continue; }
        for k in (0..many).rev() { other[k] = z.w.field(other[k], field(k, t)); }
        z.step();
        if parted.is_none() && y.state() != z.state() { parted = Some(s); }
    }
    if twice {
        let mut far: Vec<f32> = y.w.things.iter().filter_map(|th| z.w.thing(th.id).map(|o| long(sub(o.pos, th.pos)))).collect();
        far.sort_by(f32::total_cmp);
        let at = |p: f32| far.get((far.len() as f32 * p) as usize).copied().unwrap_or(0.);
        y.check("the order they were asked for in makes no difference", parted.is_none(), format!("{}; at the end {} of {} things are in both worlds, half of those within {:.2} m, nine in ten within {:.2} m",
            parted.map_or("the same to the bit".into(), |s| format!("the same to the bit up to step {s}")), far.len(), y.w.things.len(), at(0.5), at(0.9)));
    }
    let work = y.w.field_work;
    println!("work   the fields gave {:.0} kJ and took {:.0} kJ, all of them together: whose it was is not known", work.given / 1000., work.taken / 1000.);
    y.report();
}

/// Houses come down and come to rest. Then all that lies there is lifted at once and thrown at a house that stands, and
/// that `times` over. What is thrown is what the time before left behind.
pub fn rubble(a: &Words) {
    let (houses, rest, kj, times, fast) = (a.many("houses", 4), a.num("rest", 6.), a.num("kj", 20_000.), a.many("times", 2), a.num("fast", 15.));
    let n = (houses as f32).sqrt().ceil() as usize;
    let reach = 5. * n as f32 + 4.;
    let side = 2. * reach + 80.;
    let mut y = Yard::new(side, 3);
    let mid = [reach + 12., side * 0.5];
    let spot = |k: usize| [mid[0] + ((k % n) as f32 - 0.5 * (n - 1) as f32) * 9., mid[1] + ((k / n) as f32 - 0.5 * (n - 1) as f32) * 9.];
    let mut parts = Vec::new();
    for k in 0..houses { parts.extend(y.house(spot(k), 6., 2)); }
    // It stands about where what is thrown comes down.
    let other = y.house([mid[0] + reach + 20., mid[1]], 6., 2);
    y.w.begin();
    y.run(0.5);
    let all = y.kilograms("brick");
    println!("built  {} parts in {houses} houses, {:.0} t of brick with the one that stands aside", parts.len(), all[3] / 1000.);
    y.anew();
    y.ask(|w| for k in 0..houses { let [x, z] = spot(k); w.blast([x, 1., z], kj); });
    y.run(0.5);
    let took = 0.5 + y.settle(rest);
    println!("-- it falls: {took:.1} s, {} awake then; {}", y.w.awake(), y.lies("brick"));
    y.report();
    for time in 1..=times {
        y.anew();
        let stood = y.left(&other).1[0];
        let near = |w: &world::World, p: [f32; 3]| (p[0] - mid[0]).hypot(p[2] - mid[1]) < reach && p[1] < w.ground.height_at(p[0], p[2]) + 30.;
        let lie = y.w.things.iter().filter(|th| th.free && near(&y.w, th.pos)).count();
        // Lifted by a little more than its weight, and then all of it gets one going to the side.
        let up = y.ask(|w| w.field(0, Field { at: [mid[0], 2., mid[1]], radius: reach, acceleration: [0., 2.2 * G, 0.], velocity: -0.4, ..Default::default() }));
        y.run(1.2);
        let (mut high, mut heavy, mut count) = (0f32, 0f32, 0);
        for th in y.w.things.iter().filter(|th| th.free && near(&y.w, th.pos) && th.pos[1] > 1.5) { high += th.mass(); heavy = heavy.max(th.mass()); count += 1; }
        let went = y.ask(|w| { w.clear_field(up); w.give_to(Quantity::Motion, None, [mid[0], 4., mid[1]], reach, 0.0005 * high * fast * fast, [1., 0.3, 0.]) });
        for half in 1..=8 {
            let go: Vec<_> = y.w.things.iter().filter(|th| th.free && th.pos[1] > 1. && long(th.vel) > 2.).collect();
            let kg: f32 = go.iter().map(|th| th.mass()).sum();
            let mean = |f: &dyn Fn(&world::things::Thing) -> f32| go.iter().map(|th| th.mass() * f(th)).sum::<f32>() / kg.max(1.);
            if a.num("trace", 0.) > 0. { println!("    {:.1} s after: {} things, {:.0} t, go over 2 m/s above the ground; their middle is {:.1} m on and {:.1} m up, going {:.1} m/s on and {:.1} up", 0.5 * (half - 1) as f32, go.len(), kg / 1000., mean(&|t| t.pos[0]) - mid[0], mean(&|t| t.pos[1]), mean(&|t| t.vel[0]), mean(&|t| t.vel[1])); }
            y.run(0.5);
        }
        let hit = y.left(&other);
        let took = 5.2 + y.settle(rest);
        println!("-- time {time}: {lie} loose things lay there, after 1.2 s {count} were over 1.5 m up, {:.1} t (the heaviest {heavy:.0} kg); {went:.0} kJ given to them; the house aside: {} of {} parts stood before, {} after; {took:.1} s, {} awake then; {}",
            high / 1000., stood, other.len(), hit.1[0], y.w.awake(), y.lies("brick"));
        y.report();
    }
    let end = y.kilograms("brick");
    y.check("no brick is lost", (end[3] - all[3]).abs() < 1e-4 * all[3], format!("{:.2} t at first, {:.2} t at last", all[3] / 1000., end[3] / 1000.));
}

/// Many hands in the same step while houses come down: each takes the motion out of what is about it, gives what it holds to
/// a block of its own, looks along rays and asks what is near.
pub fn hands(a: &Words) {
    let (many, houses, secs, rays, trace) = (a.many("many", 8), a.many("houses", 4), a.num("seconds", 4.), a.many("rays", 8), a.num("trace", 0.) > 0.);
    let side = 96.;
    let mut y = Yard::new(side, 4);
    let n = (houses as f32).sqrt().ceil() as usize;
    let spot = |k: usize| [side * 0.5 + ((k % n) as f32 - 0.5 * (n - 1) as f32) * 10., side * 0.5 + ((k / n) as f32 - 0.5 * (n - 1) as f32) * 10.];
    for k in 0..houses { y.house(spot(k), 6., 2); }
    let own: Vec<ThingId> = (0..many).map(|i| { let t = std::f32::consts::TAU * i as f32 / many as f32; y.block("stone", [1.; 3], [side * 0.5 + 30. * t.cos(), 0.5, side * 0.5 + 30. * t.sin()], false) }).collect();
    y.w.begin();
    y.run(0.5);
    y.anew();
    let kj = a.num("kj", 20_000.);
    y.ask(|w| for k in 0..houses { let [x, z] = spot(k); w.blast([x, 1., z], kj); });
    let (mut got, mut went, mut held, mut seen) = (vec![0f32; many], vec![0f32; many], vec![0f32; many], 0usize);
    for s in 0..(secs / STEP) as usize {
        y.ask(|w| for i in 0..many {
            let [x, z] = spot(i % houses.max(1));
            let t = std::f32::consts::TAU * i as f32 / many as f32;
            let at = [x + 2. * t.cos(), 3., z + 2. * t.sin()];
            let took = w.take(Quantity::Motion, at, 5., 0.15, 1e6);
            got[i] += took;
            held[i] += took;
            if s % 6 == i % 6 && held[i] > 1. {
                let gave = w.give_to(Quantity::Motion, Some(own[i]), at, 0., held[i], [t.cos(), 0.6, t.sin()]);
                went[i] += gave;
                held[i] -= gave;
            }
            for r in 0..rays { let u = t + 0.1 * r as f32; seen += usize::from(w.ray([at[0], 8., at[2]], [u.cos(), -0.5, u.sin()]).is_some()); }
        });
        y.step();
        if trace && s % 12 == 0 { println!("    step {s}: {} loose, {} awake, {:.0} kJ of going, {:.0} kJ taken; most of it in: {}", y.now()[1], y.w.awake(), y.motion(), got.iter().sum::<f32>(), y.movers(4)); }
    }
    println!("hands  took {:.0} kJ, gave {:.0} kJ, hold {:.0} kJ; the most any took {:.0}, the least {:.0}; {seen} rays met something", got.iter().sum::<f32>(), went.iter().sum::<f32>(), held.iter().sum::<f32>(), got.iter().copied().fold(0., f32::max), got.iter().copied().fold(f32::MAX, f32::min));
    let even = got.iter().zip(&went).zip(&held).all(|((g, w), h)| (g - w - h).abs() <= 1e-3 * g.max(1.));
    y.check("every hand's book closes", even, "what it took is what it gave and holds".into());
    y.report();
}
