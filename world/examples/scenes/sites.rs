//! One small experiment per entry. All lengths are in metres, heat and work in kJ.
use super::*;

fn pool(y: &mut Yard, stuff: &str) {
    let s = y.w.table.id(stuff);
    let g = &y.w.ground;
    let mut kg = 0.;
    let mut wide = 0;
    let mut ice = 0.;
    let mut wet = 0.;
    for i in 0..g.height.len() {
        if g.pool[i].stuff == s {
            kg += g.pool[i].mass;
            wide += i32::from(g.pool[i].mass > 1.);
            ice += g.pool[i].ash;
        }
        wet += g.soil[i].water;
    }
    y.read("surface_kg", kg);
    y.read("cells_over_kg", wide);
    y.read("frozen_kg", ice);
    y.read("in_soil_kg", wet);
}

pub(super) const CASES: &[Case] = &[
    case("stands", 48, 1, |y| {
        y.house([12., 12.], 4., 2);
        y.begin();
        y.run(2.);
    }),
    case("blast", 64, 2, |y| {
        y.house([16., 16.], 4., 1);
        y.begin();
        y.run(0.3);
        y.w.blast([12., 1., 16.], 12_000.);
        y.run(2.);
    }),
    case("ball", 64, 3, |y| {
        y.house([16., 16.], 4., 2);
        let b = y.put("iron", Shape::Ball { r: 0.35 }, [9., 2., 16.], false);
        y.begin();
        y.run(0.2);
        y.w.launch(b, [28., 2., 0.]);
        y.run(3.);
    }),
    case("cut", 64, 4, |y| {
        y.house([16., 16.], 4., 2);
        y.begin();
        y.run(0.3);
        let c = y.w.cut([16., 1.2, 16.], [0.25, 1., 0.], 4., 4000.);
        y.run(3.);
        y.read("cut_kj", c.spent);
    }),
    case("shove", 48, 5, |y| {
        for k in 0..5 {
            y.block("brick", [0.5, 0.25, 0.25], [12., 0.125 + 0.25 * k as f32, 12.], false);
        }
        y.block("wood", [0.15, 3., 0.15], [14., 1.5, 12.], true);
        y.begin();
        y.run(0.5);
        y.w.push([12., 0.8, 11.5], 0.6, [0., 0., 300.]);
        y.w.push([14., 2.6, 11.9], 0.4, [0., 0., 260.]);
        y.run(2.);
    }),
    case("drop", 48, 6, |y| {
        for (k, s) in ["stone", "brick", "glass", "wood", "ice", "clay", "iron", "tile"].iter().enumerate() {
            y.block(s, [0.5; 3], [5. + 2. * k as f32, 9., 12.], false);
        }
        y.begin();
        y.run(2.5);
    }),
    case("fire", 48, 7, |y| {
        for k in 0..6 {
            y.block("wood", [0.25, 2., 0.1], [10. + 0.5 * k as f32, 1., 12.], true);
        }
        y.block("thatch", [3.2, 0.3, 1.], [11.25, 2.15, 12.], true);
        y.begin();
        y.w.give(Quantity::Heat, [10., 0.5, 12.], 0.6, 4000.);
        y.run(20.);
        let (a, b, c, d) = (y.kg("wood"), y.kg("char"), y.kg("thatch"), y.hottest());
        y.read("wood", a);
        y.read("char", b);
        y.read("thatch", c);
        y.read("hottest_c", d);
    }),
    case("melt", 48, 8, |y| {
        let (i, j) =
            (y.block("iron", [3., 0.2, 0.2], [12., 2.1, 12.], true), y.block("stone", [0.4, 2., 0.4], [10.7, 1., 12.], true));
        y.block("stone", [0.4, 2., 0.4], [13.3, 1., 12.], true);
        y.block("stone", [0.6; 3], [12., 2.5, 12.], false);
        y.begin();
        y.run(0.3);
        y.w.give_to(Quantity::Heat, Some(i), [12., 2.1, 12.], 1., 260_000., [0.; 3]);
        y.run(4.);
        let (a, b) = (y.kg("iron"), y.w.thing(y.id(j)).map_or(0., |t| t.place.temp));
        y.read("iron", a);
        y.read("stone_c", b);
    }),
    case("flood", 48, 9, |y| {
        let n = 48;
        for i in 0..n * n {
            let (x, z) = (i % n, i / n);
            y.w.ground.height[i] = 0.05 * x as f32 + if x < 3 || z < 2 || z > 45 { 1. } else { 0. };
        }
        y.block("brick", [0.3, 1., 8.], [8., 0.9, 12.], true);
        y.begin();
        for z in 18..30 {
            let w = y.w.table.water;
            for x in 36..44 {
                y.w.ground.set_pool(&y.w.table, z * n + x, w, 0.8, 15.);
            }
        }
        y.run(6.);
        pool(y, "water");
    }),
    case("freeze", 48, 10, |y| {
        let n = 48;
        let w = y.w.table.water;
        for z in 18..30 {
            for x in 18..30 {
                y.w.ground.height[z * n + x] = -0.5;
                y.w.ground.set_pool(&y.w.table, z * n + x, w, 0.06, 0.3);
            }
        }
        y.w.sky.pin(Pin::Temp, Some(-30.));
        y.begin();
        y.run(20.);
        pool(y, "water");
        let n = y.w.ground.height.len();
        y.read("sum_ice_m", (0..n).map(|i| y.w.ground.ice(i)).sum::<f32>());
        y.read("avg_soil_c", (0..n).map(|i| y.w.ground.soil[i].temp).sum::<f32>() / n as f32);
    }),
    case("heap", 48, 11, |y| {
        let n = 48;
        let s = y.w.table.id("sand");
        for z in 20..28 {
            for x in 20..28 {
                let i = z * n + x;
                y.w.ground.set_soil(&y.w.table, i, s, 15.);
                y.w.ground.height[i] = 2.;
            }
        }
        y.begin();
        y.w.blast([9.6, 0.2, 12.], 900.);
        y.run(4.);
        let top = y.w.ground.height.iter().copied().fold(0., f32::max);
        let wide = y.w.ground.height.iter().filter(|h| **h > 0.05).count() as f32;
        y.read("top", top);
        y.read("wide", wide);
    }),
    case("cave", 48, 12, |y| {
        let n = 48;
        for i in 0..n * n {
            let (x, z) = (i % n, i / n);
            if x > 14 && x < 34 && z > 14 && z < 34 {
                y.w.ground.height[i] = 3.;
            }
        }
        y.begin();
        let mut out = 0.;
        for k in 0..9 {
            out += y.w.bore([9. + 2. * (k % 3) as f32, 1.2, 10. + 2. * (k / 3) as f32], 1.3);
            y.run(0.2);
        }
        y.run(2.);
        let sum: f32 = y.w.ground.height.iter().sum();
        y.read("dug", out);
        y.read("sum_height_m", sum);
    }),
    case("crater", 48, 13, |y| {
        y.begin();
        y.w.blast([12., 0.2, 12.], 4000.);
        y.run(3.);
        let (low, high) = y.w.ground.height.iter().fold((0f32, 0f32), |(a, b), &h| (a.min(h), b.max(h)));
        y.read("low", low);
        y.read("high", high);
    }),
    case("lift", 48, 14, |y| {
        y.begin();
        y.w.field(
            0,
            Field { at: [12., 0., 12.], radius: 3., acceleration: [0., 30., 0.], seconds: 1.2, ..Default::default() },
        );
        y.run(3.);
        let low = y.w.ground.height.iter().copied().fold(0., f32::min);
        y.read("low", low);
    }),
    case("bolt", 48, 15, |y| {
        y.block("wood", [0.3, 4., 0.3], [12., 2., 12.], true);
        y.block("iron", [0.2, 1., 2.], [13.2, 0.5, 12.], true);
        y.begin();
        y.run(0.2);
        y.w.bolt([12., 4., 12.], 20.);
        y.run(3.);
        let (a, b) = (y.hottest(), y.w.grounded as f32);
        y.read("hottest_c", a);
        y.read("post_earthed", b);
    }),
    case("snow", 48, 16, |y| {
        y.w.sky.pin(Pin::Temp, Some(-8.));
        y.w.sky.pin(Pin::Rain, Some(1.));
        let b = y.block("stone", [1.; 3], [12., 3., 12.], false);
        y.begin();
        y.run(20.);
        let (d, p) = ((0..2304).map(|i| y.w.ground.drift.at(i).kg).sum::<f32>(), y.w.thing(y.id(b)).map_or(0., |t| t.pos[1]));
        y.read("snow", d);
        y.read("sunk", p);
    }),
    case("walk", 48, 17, |y| {
        y.block("brick", [0.3, 0.3, 3.], [13., 0.15, 12.], true);
        let w = y.w.folk("person", [9., 0., 12.], 0.);
        y.begin();
        y.run(0.5);
        y.w.folk_go(w, [2.5, 0., 0.]);
        y.run(3.);
        let p = y.w.somebody(w).map(|s| y.w.thing(s.parts[0]).map_or([0.; 3], |t| t.pos)).unwrap_or_default();
        y.w.push([p[0], p[1], p[2] - 0.4], 0.6, [0., 0., 420.]);
        y.run(1.5);
        let s = y.w.somebody(w).cloned();
        let q = s.as_ref().and_then(|s| y.w.thing(s.parts[0])).map_or([0.; 3], |t| t.pos);
        y.read("x", p[0]);
        y.read("after_z", q[2]);
        y.read("after_y", q[1]);
        y.read("hurt", s.as_ref().map_or(1., |s| s.hurt));
        y.read("tone", s.map_or(0., |s| s.tone));
    }),
    case("wind", 48, 18, |y| {
        y.w.sky.pin(Pin::WindX, Some(16.));
        for k in 0..4 {
            y.block("cloth", [1., 0.02, 1.], [6., 1. + k as f32, 8. + 2. * k as f32], false);
        }
        y.block("wood", [0.05, 2., 1.2], [14., 1., 12.], false);
        y.begin();
        y.run(3.);
        y.origin = [6., 12.];
    }),
    case("steam", 48, 19, |y| {
        let n = 48;
        let (w, l) = (y.w.table.water, y.w.table.id("lava"));
        for z in 20..28 {
            for x in 20..28 {
                y.w.ground.height[z * n + x] = -0.6;
                y.w.ground.set_pool(&y.w.table, z * n + x, w, 0.4, 15.);
            }
        }
        y.begin();
        for k in 0..4 {
            let i = y.w.ground.at(11. + 0.5 * k as f32, 12.).unwrap();
            y.w.ground.pour(&y.w.table, i, l, 120., 1250.);
        }
        y.run(3.);
        pool(y, "water");
        y.read("gas", y.w.gas.len() as f32);
    }),
];
