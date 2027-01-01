//! Original boxes on a flat site. The same description drives the Rust and viewport runs.
use std::io::Write;
use world::{
    sky::Pin,
    things::{Shape, Spec},
    World,
};

pub const CUT: usize = 75;
pub const PARTS: u32 = 8;
const SEED: u32 = 7;
pub type Point = [f32; 3];

pub struct Site {
    pub boxes: Vec<(&'static str, Point, Point, bool)>,
    pub commands: Vec<Vec<Call>>,
    pub columns: u32,
}

#[derive(Debug, Copy, Clone)]
pub struct Call {
    pub op: &'static str,
    pub at: Point,
    pub dir: Point,
    pub radius: f32,
    pub amount: f32,
    pub share: f32,
    pub target: Option<u32>,
}

impl Call {
    fn cut(x: f32, z: f32) -> Self {
        Self { op: "cut", at: [x, 0.75, z], dir: [-0.55, 1., 0.], radius: 1.3, amount: 800., share: 0., target: None }
    }
    pub fn line(&self, step: usize) -> String {
        let Self { op, at: [x, y, z], dir: [a, b, c], radius: r, amount: q, share, target } = *self;
        match op {
            "cut" => format!("cut {step} {x} {y} {z} {a} {b} {c} {r} {q}"),
            "take" => format!("take {step} {x} {y} {z} {r} {share} {q}"),
            "give" => format!("give {step} {} {x} {y} {z} {r} {a} {b} {c} {q}", target.unwrap()),
            "push" => format!("push {step} {x} {y} {z} {r} {a} {b} {c}"),
            _ => unreachable!(),
        }
    }
}

impl Site {
    pub fn build(name: &str) -> Self {
        if name == "mixed" {
            // The upper and lower halves of each assembly are 512 places apart in the scan.
            // The middle layer moves separately. Partial coverage changes every step.
            let mut boxes = Vec::new();
            for (material, y, held) in [("wood", 11.75, true), ("stone", 14., false), ("brick", 12.25, true)] {
                for i in 0..256 {
                    let at = [9. + 2. * (i % 16) as f32, y, 9. + 2. * (i / 16) as f32];
                    boxes.push((material, at, [0.25; 3], held));
                }
            }
            let mut commands = vec![Vec::new(); 60];
            for (i, batch) in commands.iter_mut().take(30).enumerate() {
                let radius = [30., 6.9, 15., 0.01, 10.5][i % 5];
                batch.push(Call {
                    op: "push",
                    at: [21., 11.75, 21.],
                    dir: [0.3, 0.4, 0.],
                    radius,
                    amount: 0.5,
                    share: 0.,
                    target: None,
                });
            }
            return Self { boxes, commands, columns: 0 };
        }
        if let Some(n) = name.strip_prefix("push") {
            let n: usize = n.parse().unwrap();
            assert!((1..=4096).contains(&n));
            let mut boxes = Vec::new();
            let side = (n.isqrt() + usize::from(n.isqrt().pow(2) != n)).next_power_of_two();
            for i in 0..n {
                let coord = |k: usize| 24. + (k as f32 - (side - 1) as f32 * 0.5) * 0.6;
                boxes.push(("wood", [coord(i % side), 12., coord(i / side)], [0.22; 3], false));
            }
            // Far enough above the ground that the first 30 steps are still in flight.
            let mut commands = vec![Vec::new(); 60];
            for (i, batch) in commands.iter_mut().take(30).enumerate() {
                let x = if i % 2 == 0 { 0.5 } else { -0.5 };
                batch.push(Call {
                    op: "push",
                    at: [24., 12., 24.],
                    dir: [x, 0., 0.],
                    radius: 30.,
                    amount: 0.5,
                    share: 0.,
                    target: None,
                });
            }
            return Self { boxes, commands, columns: 0 };
        }
        let (rows, columns) = if name.starts_with("pair") || name == "screen" { (1, 2) } else { (9, 9) };
        let mut commands = vec![Vec::new(); if name == "recovery" { 1800 } else { 600 }];
        let mut boxes = Vec::new();
        let middle = if name == "edge" { 32. } else { 24. };
        let row = |j: i32| middle + (if j % 2 == 0 { j / 2 } else { -(j + 1) / 2 }) as f32 * 2.5;
        for j in 0..rows {
            let z = row(j);
            for i in 0..columns {
                let x = 8. + 2.5 * i as f32;
                let material = if i == 0 { "stone" } else { "brick" };
                for floor in 0..4 {
                    let y = floor as f32 * (2. + 0.48);
                    boxes.push((material, [x, y + 1., z], [0.36, 1., 0.55], true));
                    boxes.push((material, [x + 0.3, y + 2. + 0.24, z], [1., 0.24, 0.8], true));
                }
            }
        }
        if matches!(name, "loaded" | "loaded-transfer" | "recovery") {
            for j in 0..rows {
                for i in 0..columns {
                    for side in [-0.5, 0.5] {
                        for front in [-0.4, 0.4] {
                            let centre = [8. + 2.5 * i as f32 + 0.3 + side, 8. + 4. * 2. * 0.24 + 0.25, row(j) + front];
                            boxes.push(("brick", centre, [0.25; 3], false));
                        }
                    }
                }
            }
        }
        if name == "screen" {
            // No joint with either structure. Catch the leading roof before the second one.
            boxes.push(("iron", [9.55, 6., 24.], [0.14, 6., 12.], true));
        }
        let receiver = boxes.len() as u32;
        let at = [4., 0.3, 21.5];
        boxes.push(("iron", at, [0.3; 3], false));
        let cut = Call::cut(8., row(0));
        match name {
            "still" | "pair-still" => (),
            "miss" => commands[CUT].push(Call::cut(2., 6.)),
            "loaded" | "loaded-transfer" | "recovery" | "screen" | "edge" | "chain" | "pair" | "transfer"
            | "pair-transfer" => commands[CUT].push(cut),
            "e1" | "e2" | "e4" | "e6" | "repeat" => {
                let n = if name == "repeat" { 6 } else { name[1..].parse().unwrap() };
                for j in 0..n {
                    commands[CUT].push(Call::cut(8., if name == "repeat" { row(0) } else { row(j) }));
                }
            }
            _ => panic!("unknown site {name}"),
        }
        if name.ends_with("transfer") {
            for batch in &mut commands[80..=115] {
                batch.push(Call {
                    op: "take",
                    at: [8., 5., 24.],
                    dir: [0.; 3],
                    radius: 6.,
                    share: 0.02,
                    amount: 10.,
                    target: None,
                });
            }
            for (step, amount) in [(145, -0.5), (150, -1.)] {
                commands[step].push(Call {
                    op: "give",
                    at,
                    dir: [1., 0.1, 0.],
                    radius: 1.,
                    share: 0.,
                    amount,
                    target: Some(receiver),
                });
            }
        }
        Self { boxes, commands, columns }
    }
    pub fn world(&self) -> World {
        let mut w = World::new(96, 96, 0.5, SEED);
        for key in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
            w.sky.pin(key, Some(0.));
        }
        for &(stuff, pos, half, held) in &self.boxes {
            w.add(Spec {
                stuff: w.table.id(stuff),
                pos,
                shape: Shape::Box { half },
                held,
                rot: [0., 0., 0., 1.],
                vessel: 0.,
                water: 0.,
                assembly: 0,
                cast: Default::default(),
            });
        }
        w.begin();
        w
    }
    pub fn export(&self, mut out: impl Write) {
        writeln!(out, "world 96 96 0.5 {SEED} {}", self.commands.len()).unwrap();
        for &(stuff, [x, y, z], [a, b, c], held) in &self.boxes {
            writeln!(out, "thing {stuff} box {} {x} {y} {z} {} {} {}", u8::from(held), a * 2., b * 2., c * 2.).unwrap();
        }
        for (step, batch) in self.commands.iter().enumerate() {
            for call in batch {
                writeln!(out, "{}", call.line(step)).unwrap();
            }
        }
    }
}
