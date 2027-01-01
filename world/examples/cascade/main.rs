//! # One cut, then the neighbouring frames fall
//!
//! From the repository root, build once with the lockfile. The default profile has optimization level 3. Use one process per thread count. The motion library may choose to work alone on a light step even with a larger pool.
//!
//! ```sh
//! cargo build --locked -p world --example cascade --example crossing
//! bin=target/debug/examples/cascade
//! for site in pair-still pair pair-transfer still miss screen edge chain transfer loaded loaded-transfer recovery e1 e2 e4 e6 repeat mixed push4096
//! do
//!     PW_THREADS=1 "$bin" "$site" check > "$site.check" || exit 1
//! done
//! PW_THREADS=1 target/debug/examples/crossing
//! ```
//!
//! The small and large sites use the built-in materials, seed 7, 96 × 96 half-metre cells, no wind, rain or storm, and four storeys per frame. A central row is added first. In each storey a 0.72 × 2 × 1.1 m pier carries a 2 × 0.48 × 1.6 m slab offset by 0.3 m. Centre spacing is 2.5 m. Neighbouring buildings have no shared joints. The cut is made after 75 steps, beyond the initial reinforcement period. It only reaches the first pier. Gravity and collisions decide the rest.
//!
//! * `pair` uses two frames. `chain` uses nine rows of nine. `pair-still` and `still` omit the cut. `miss` cuts empty space, `screen` tests an intervening obstacle and `edge` moves the cut onto the 32 m line of this resident map.
//! * `transfer` and `pair-transfer` add motion collection after steps 80 through 115 inclusive. The caller keeps each actual receipt. After 30 more steps it requests half the balance for a loose iron block, then the rest five steps later. A returned fraction can leave a small balance.
//! * `loaded` and `loaded-transfer` add four loose blocks per roof. `recovery` continues the loaded cut for 1,800 steps.
//! * `e1`, `e2`, `e4` and `e6` cut that many independent supports in one step. `repeat` cuts the same support six times in order. These actions need not commute.
//! * `mixed` interleaves 256 unattached two-part assemblies with 256 single bodies. Five radii exercise partial and full coverage.
//! * `push64` through `push4096` are separate scaling probes. The first 30 of 60 steps each have a full-area alternating push on an array of loose wooden boxes. These calls do not measure the cost of taking motion.
//! * `crossing` observes a single fast body with a following camera, a departing camera and an intervening save. It uses a separate resident-window configuration. Inspect its positions and returns for gaps in flight.
//!
//! ## Evidence
//!
//! ```sh
//! python3 -B world/examples/cascade/compare.py --self-test
//! for n in 1 3
//! do
//!     PW_THREADS=$n "$bin" transfer audit "$n.bin" > "$n.csv"
//! done
//! python3 -B world/examples/cascade/compare.py --steps 600 1.bin 3.bin
//! "$bin" transfer export > fixture.txt
//! ```
//!
//! Keep a separate reference executable. Compare two runs of each build, then compare across builds and thread counts. Use 60 for the push sites and `mixed` and 1800 for recovery. The comparator requires the independent expected length, inclusive of the final step, and checks bytes in order from step zero. It also reads gzip files. The export is the initial call record and the input to the viewport harness in example/bench/bench.gd.
//!
//! In check mode, box rows give initial mass, temperature and analytical principal moments. Loss rows measure
//! the mass of a frame that is free at its first release, including any detached part of a cut column.
//!
//! The recorder covers the save format, each resident column, the moving parts, their displayed contacts, connections, blast witness, ordered events, caller balance, inputs and responses. It does not expose all internal work queues, inaccessible solver caches, or unloaded regions. A matching replay is evidence for these observations. For changes in calculation, compare the affected intermediate results directly too.
//!
//! ## Timing
//!
//! ```sh
//! for i in 0 1 2 3 4 5 6
//! do
//!     PW_THREADS=1 "$bin" chain time > "chain-$i.csv"
//! done
//! python3 -B world/examples/cascade/report.py chain-[2-6].csv
//! PW_THREADS=1 "$bin" chain profile > scopes.csv
//! ```
//!
//! Interleave reference and candidate runs in alternating order on an otherwise idle machine. Keep all runs, using rounds 0 and 1 only to warm up. Each CSV uses the first field as a record type. The site row gives the name, mode, time to open in ns, number of things, joins, awake bodies and mass of things in kg. Call steps count completed steps before a command. Step records count completed steps after the command. Step and API clocks exclude observer work. Elapsed wall time includes collection, bookkeeping and motion. Steps are exactly 1/60 s with no clock adjustment. The reported throughput is offline capacity. Process instructions are sampled on macOS when available. The external process timer can also report peak memory.
//!
//! The world clocks are partial and can overlap. In particular the motion clock excludes early force preparation, and breaking includes work outside the motion loop. Scope tracing enables debug output and locks. Use that pass only for diagnosis. The unsettled flag records the engine's save restriction and does not measure every background queue.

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
}
impl Watch {
    fn new(site: &Site, w: &World) -> Self {
        let n = site.columns as usize;
        let receiver = site.boxes.len() as u32 - 1;
        // Principal moments for the original solid boxes, in their own frames.
        println!("box,id,material,x,y,z,mass_kg,temperature_c,ixx,iyy,izz,free");
        for t in w.things.iter() {
            let [x, y, z] = t.pos;
            let [a, b, c] = t.shape.half().map(|x| x * x);
            let kg = t.mass();
            let inertia = |cross| kg * cross / 3_f32;
            println!("box,{},{},{x},{y},{z},{kg},{},{},{},{},{}", t.id, t.place.stuff, t.place.temp,
                inertia(b + c), inertia(a + c), inertia(a + b), t.free);
        }
        Self { hit: vec![false; n], fell: vec![false; n], paid_hit: false, receiver }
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
            // A cut replaces a pier with two new IDs. Count only the part that actually
            // came loose, not the stump that remains attached to the ground.
            let kg: f32 = w.things.iter().filter(|t| t.free && ids.contains(&t.whole.id)).map(|t| t.mass()).sum();
            if kg > 0. {
                self.fell[col] = true;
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
