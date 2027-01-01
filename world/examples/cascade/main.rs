//! Run a fixed list of inputs before their motion steps. Timing, causal checks, step-by-step
//! comparison and viewport playback use the same geometry and the same command generator.
mod audit;
mod fixture;
#[path = "../../../bridge/src/work.rs"]
mod work;

use fixture::{Call, Site, CUT, PARTS};
use std::{
    env,
    fs::File,
    io::{BufWriter, Write},
    time::Instant,
};
use world::{
    bodies::{crew, STEP},
    Quantity::Motion,
    World,
};

struct Receipt {
    step: usize,
    sequence: usize,
    call: Call,
    requested: f32,
    accepted: f32,
    balance: f32,
    elapsed: u128,
    instructions: i64,
}

impl Receipt {
    fn run(w: &mut World, step: usize, sequence: usize, call: Call, money: &mut f32, log: Option<&mut Vec<u8>>) -> Self {
        let Call { op, at, dir, radius, amount, share, target } = call;
        let requested = if op == "give" {
            if amount < 0. {
                -*money * amount
            } else {
                amount.min(*money)
            }
        } else {
            amount
        };
        let before = work::instructions();
        let start = Instant::now();
        let mut cut = None;
        let accepted = match op {
            "cut" => {
                let c = w.cut(at, dir, radius, requested);
                cut = Some(c);
                c.spent
            }
            "take" => w.take(Motion, at, radius, share, requested),
            "give" => w.give_to(Motion, target, at, radius, requested, dir),
            "push" => w.push(at, radius, dir) as f32,
            _ => unreachable!(),
        };
        let elapsed = start.elapsed().as_nanos();
        let instructions = work::instructions() - before;
        match op {
            "take" => *money += accepted,
            "give" => *money -= accepted,
            _ => (),
        }
        assert!(accepted.is_finite() && *money >= 0.);
        if let Some(out) = log {
            bincode::serialize_into(&mut *out, &(sequence, call.line(step), requested, accepted, *money)).unwrap();
            if let Some(c) = cut {
                bincode::serialize_into(
                    out,
                    &(c.split, c.snapped, c.area, c.depth, c.spent, c.left, c.seam, c.water, c.mown, c.crag),
                )
                .unwrap();
            }
        }
        Self { step, sequence, call, requested, accepted, balance: *money, elapsed, instructions }
    }
    fn print(&self) {
        let Call { op, at: [x, y, z], dir: [a, b, c], radius, share, target, .. } = self.call;
        let target = target.map_or(-1, i64::from);
        let (unit, received) = if op == "push" { ("Ns", "hits") } else { ("kJ", "kJ") };
        println!(
            "call,{},{},0,{op},{target},{x},{y},{z},{radius},{a},{b},{c},{share},{unit},{},{},{received},{},{},{}",
            self.step, self.sequence, self.requested, self.accepted, self.balance, self.elapsed, self.instructions
        );
    }
}

// A record of what hit each still-standing building. No bookkeeping here is in the timed path.
struct Watch {
    hit: Vec<bool>,
    fell: Vec<bool>,
    paid_hit: bool,
    receiver: u32,
    mass: Vec<f32>,
}
impl Watch {
    fn new(site: &Site, w: &World) -> Self {
        let n = site.columns as usize;
        let receiver = site.boxes.len() as u32 - 1;
        let mass = w.things.iter().map(|t| t.mass()).collect();
        Self { hit: vec![false; n], fell: vec![false; n], paid_hit: false, receiver, mass }
    }
    fn observe(&mut self, w: &World) {
        let step = w.motion_steps();

        for col in 0..self.fell.len() {
            if self.fell[col] {
                continue;
            }
            let first = col as u32 * PARTS;
            let ids = first..first + PARTS;
            for id in ids.clone() {
                for (other, impulse) in w.touching(id) {
                    let Some(other) = other else { continue };
                    let source = w.thing(other).map_or(other, |t| t.whole.id);
                    if !self.hit[col] && source < first && impulse > 0. {
                        println!("impact,{step},{col},{id},{other},{impulse}");
                        self.hit[col] = true;
                    }
                }
            }
            if ids.clone().any(|id| w.thing(id).is_none_or(|t| t.free || t.whole.id != id)) {
                self.fell[col] = true;
                let kg: f32 = ids
                    .filter(|&id| w.thing(id).is_none_or(|t| t.free || t.whole.id != id))
                    .map(|id| self.mass[id as usize])
                    .sum();
                println!("loss,{step},{col},{kg},{}", self.hit[col]);
            }
        }
        if !self.fell.is_empty() && step > 145 && !self.paid_hit {
            if let Some((Some(id), j)) = w.touching(self.receiver).into_iter().find(|p| p.0.is_some() && p.1 > 0.) {
                println!("return_hit,{step},{id},{j}");
                self.paid_hit = true;
            }
        }
    }
}

fn main() {
    let args: Vec<_> = env::args().collect();
    let name = args.get(1).expect("pass a site name and optionally time, check, export, audit FILE or profile");
    let mode = args.get(2).map_or("time", String::as_str);
    let site = Site::build(name);
    if mode == "export" {
        site.export(std::io::stdout().lock());
        return;
    }
    assert!(matches!(mode, "time" | "audit" | "check" | "profile"));
    let mut record = (mode == "audit").then(|| BufWriter::new(File::create(&args[3]).unwrap()));
    let profile = mode == "profile";
    let check = mode == "check";
    let cold = Instant::now();
    crew(|| {});
    let mut w = site.world();
    let cold_ns = cold.elapsed().as_nanos();
    if name == "mixed" {
        for id in 0..256 {
            assert_eq!(w.moves_with(id).len(), 2);
            assert!(w.moves_with(id).contains(&(id + 512)));
        }
    }
    if profile {
        world::trace::ask("all").unwrap();
    }
    let mut watch = check.then(|| Watch::new(&site, &w));
    let mut balance = 0.;
    let mut logs = Vec::new();
    let mut samples = Vec::with_capacity(site.commands.len());
    let mut inputs = Vec::new();
    let initial_events = w.drain_events();
    if let Some(out) = &mut record {
        site.export(&mut inputs);
        audit::record(out, &mut w, &inputs, balance, &initial_events);
    }
    println!(
        "site,{name},{mode},{cold_ns},{},{},{},{}",
        w.things.len(),
        w.holds.list.len(),
        w.awake(),
        w.things.iter().map(|t| f64::from(t.mass())).sum::<f64>()
    );
    let began = Instant::now();
    for (step, commands) in site.commands.iter().enumerate() {
        assert_eq!(w.motion_steps(), step as u64);
        inputs.clear();
        if record.is_some() {
            bincode::serialize_into(&mut inputs, &commands.len()).unwrap();
        }
        let calls = logs.len();
        for (sequence, &call) in commands.iter().enumerate() {
            logs.push(Receipt::run(&mut w, step, sequence, call, &mut balance, record.as_ref().map(|_| &mut inputs)));
        }
        let before = w.spent;
        let start_instructions = work::instructions();
        let start = Instant::now();
        w.step(STEP);
        let elapsed = start.elapsed().as_nanos();
        let instructions = work::instructions() - start_instructions;
        assert_eq!(w.motion_steps(), step as u64 + 1);
        assert_eq!(w.ticks(), w.motion_steps() / 3);
        let events = w.drain_events();
        let impacts = w.drain_impacts();
        if let Some(out) = &mut record {
            bincode::serialize_into(&mut inputs, &impacts.len()).unwrap();
            for h in impacts {
                let hole = h.hole.map(|v| {
                    (
                        v.entry, v.exit, v.depth, v.area, v.work, v.emptied, v.units, v.split, v.kg, v.eject, v.recoil,
                        v.impulse,
                    )
                });
                bincode::serialize_into(
                    &mut inputs,
                    &(
                        (h.id, h.target, h.at, h.through, h.snapped, h.plug, h.split, hole),
                        (h.area, h.before, h.after, h.work, h.impulse),
                    ),
                )
                .unwrap();
            }
            audit::record(out, &mut w, &inputs, balance, &events);
        }
        if let Some(ref mut watch) = watch {
            watch.observe(&w);
        }
        if profile {
            for s in world::trace::heard().1 {
                println!("scope,{},{},{},{},{}", step + 1, s.name, s.times, s.many, s.seconds * 1e6);
            }
        }
        let gone = std::mem::take(&mut w.things.gone);
        w.things.recycle(&gone);
        let born = w.things.born.len();
        w.things.born.clear();
        let a = w.spent;
        let laps = [
            a.moving - before.moving,
            a.breaking - before.breaking,
            a.weighing - before.weighing,
            a.things - before.things,
            a.ground - before.ground,
            a.air - before.air,
            a.charge - before.charge,
            a.terrain - before.terrain,
            a.spray - before.spray,
            a.magnets - before.magnets,
            a.phase - before.phase,
        ];
        let api: u128 = logs[calls..].iter().map(|r| r.elapsed).sum();
        samples.push((
            step + 1,
            api,
            elapsed,
            instructions,
            w.census(),
            events.len(),
            w.holds.snapped,
            born,
            gone.len(),
            w.pending_blast_hits(),
            w.unsettled(),
            laps,
            began.elapsed().as_nanos(),
        ));
    }
    if let Some(out) = &mut record {
        out.flush().unwrap();
    }
    if let Some(obs) = watch {
        if matches!(name.as_str(), "still" | "pair-still" | "miss") {
            assert!(!obs.fell.contains(&true));
        }
        if name == "screen" {
            assert!(obs.fell[0] && !obs.fell[1], "screen did not arrest the collapse");
        }
        if matches!(
            name.as_str(),
            "loaded" | "loaded-transfer" | "recovery" | "edge" | "chain" | "pair" | "transfer" | "pair-transfer"
        ) {
            assert!(obs.fell[0] && obs.hit[1] && obs.fell[1], "no secondary collapse");
            assert!(logs.first().is_some_and(|r| r.step == CUT && r.accepted > 0.));
        }
        if name == "chain" {
            assert!(obs.fell.iter().all(|&lost| lost) && obs.hit[1..].iter().all(|&hit| hit));
        }
        if name.ends_with("transfer") {
            assert!(logs.iter().filter(|r| r.call.op == "take" && r.accepted > 0.).count() > 1);
            assert_eq!(logs.iter().filter(|r| r.call.op == "give" && r.accepted > 0.).count(), 2);
            if name == "transfer" || name == "loaded-transfer" {
                assert!(obs.paid_hit, "recipient did not hit anything");
            }
        }
    }
    println!("call,step,sequence,source,op,target,x,y,z,radius,dx,dy,dz,share,requested_unit,requested,accepted,accepted_unit,balance_kj,elapsed_ns,instructions");
    for receipt in logs {
        receipt.print();
    }
    println!("step,number,api_ns,step_ns,instructions,count,tracked,awake,spray,events,snapped,born,gone,blast_pending,unsettled,wall_ns,moving_us,breaking_us,weighing_us,things_us,ground_us,air_us,charge_us,terrain_us,spray_us,magnets_us,phase_us");
    let stdout = std::io::stdout();
    let mut out = BufWriter::new(stdout.lock());
    for (
        step,
        api,
        elapsed,
        ins,
        [count, tracked, awake, spray, ..],
        events,
        snapped,
        born,
        gone,
        pending,
        busy,
        laps,
        wall,
    ) in samples
    {
        write!(out,"step,{step},{api},{elapsed},{ins},{count},{tracked},{awake},{spray},{events},{snapped},{born},{gone},{pending},{},{wall}",u8::from(busy)).unwrap();
        for x in laps {
            write!(out, ",{:.3}", x * 1e6).unwrap();
        }
        writeln!(out).unwrap();
    }
    out.flush().unwrap();
}
