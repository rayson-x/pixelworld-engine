//! cargo run -q -p world --example scenes
//! cargo run -q -p world --example scenes -- --accept cut fire
//!
//! Cases build their own ground. Each runs straight through, with another
//! worker count in a fresh process, and through a save into a new World.
//! Never time or sample from the picture. Record steps separately so a change
//! to one trace cannot hide the units and magnitudes in the review.
use serde::Serialize;
use std::collections::BTreeMap;
use std::io::{BufReader, BufWriter, Read, Write};
use std::process::{ChildStdout, Command, Stdio};
use std::time::Instant;
use world::{
    bodies::STEP,
    sky::Pin,
    things::{Cast, Shape, Spec, ThingId},
    Field, Quantity, World,
};

mod builder;
mod check;
mod observe;
mod sites;
type V3 = [f32; 3];

struct Case {
    name: &'static str,
    n: usize,
    seed: u32,
    run: fn(&mut Yard),
}

const fn case(name: &'static str, n: usize, seed: u32, run: fn(&mut Yard)) -> Case {
    Case { name, n, seed, run }
}

fn cases() -> impl Iterator<Item = &'static Case> {
    sites::CASES.iter()
}

#[derive(Default, Serialize)]
struct Run {
    values: BTreeMap<String, f64>,
    frames: Vec<u64>,
    state: u64,
    open: Vec<usize>,
}

// The thread check compares actual bytes. Only the much smaller step
// fingerprints and plain numbers need to remain in the repository.
enum Tape {
    Send(BufWriter<std::io::Stdout>),
    Check(BufReader<ChildStdout>, Vec<u8>),
    None,
}
impl Tape {
    fn see(&mut self, name: &str, step: usize, bytes: &[u8]) {
        match self {
            Self::None => {}
            Self::Send(out) => {
                out.write_all(&(bytes.len() as u64).to_le_bytes()).unwrap();
                out.write_all(bytes).unwrap();
            }
            Self::Check(input, other) => {
                let mut len = [0; 8];
                input.read_exact(&mut len).expect("missing three-thread frame");
                assert_eq!(
                    u64::from_le_bytes(len),
                    bytes.len() as u64,
                    "{name} size differs with 1 and 3 threads at step {step}"
                );
                other.resize(bytes.len(), 0);
                input.read_exact(other).expect("truncated three-thread frame");
                if bytes != other {
                    let at = bytes.iter().zip(other.iter()).position(|(a, b)| a != b).unwrap();
                    panic!("{name} differs with 1 and 3 threads at step {step}, byte {at}: {} -> {}", bytes[at], other[at]);
                }
            }
        }
    }
}

struct Yard<'a> {
    name: &'static str,
    tape: &'a mut Tape,
    cells: Vec<observe::Column>,
    w: World,
    origin: [f32; 2],
    result: Run,
    seed: u32,
    resume: Option<usize>,
    fresh: Option<World>,
    ids: BTreeMap<ThingId, ThingId>,
    events: BTreeMap<&'static str, (usize, f64)>,
    bytes: Vec<u8>,
}

impl Case {
    fn play(&self, at: Option<usize>, tape: &mut Tape) -> Run {
        let mut w = World::new(self.n, self.n, 0.5, self.seed);
        for k in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
            w.sky.pin(k, Some(0.));
        }
        w.sky.pin(Pin::Hour, Some(12.));
        let mut y = Yard {
            name: self.name,
            tape,
            cells: Vec::new(),
            w,
            origin: [self.n as f32 * 0.25; 2],
            result: Run::default(),
            seed: self.seed,
            resume: at,
            fresh: None,
            ids: BTreeMap::new(),
            events: BTreeMap::new(),
            bytes: Vec::new(),
        };
        (self.run)(&mut y);
        assert!(y.result.frames.len() > 2 && y.fresh.is_none(), "{} did not reach the save", self.name);
        y.finish()
    }
}

impl Yard<'_> {
    fn begin(&mut self) {
        assert!(self.result.frames.is_empty());
        // An unchanged square can be stored as weather over its original
        // terrain. Give the reader the same bare ground before loading it.
        if self.resume.is_some() {
            let g = &self.w.ground;
            let mut new = World::new(g.w, g.h, g.cell, self.seed);
            new.ground.height = g.height.clone();
            new.ground.soil = g.soil.clone();
            new.ground.cover = g.cover.clone();
            new.ground.pool = g.pool.clone();
            new.ground.green = g.green.clone();
            new.sky = self.w.sky.clone();
            self.fresh = Some(new);
        }
        self.w.begin();
        self.sample();
    }

    fn id(&self, id: ThingId) -> ThingId {
        self.ids.get(&id).copied().unwrap_or(id)
    }

    fn reload(&mut self) {
        let bytes = self.w.save(&mut |id| id.to_le_bytes().to_vec());
        self.w = self.fresh.take().unwrap();
        self.w.load(&bytes).expect("read into the new world");
        for (now, label, _) in self.w.returned() {
            self.ids.insert(ThingId::from_le_bytes(label.try_into().unwrap()), now);
        }
    }

    fn run(&mut self, secs: f32) {
        assert!(!self.result.frames.is_empty(), "begin the scene first");
        for _ in 0..(secs / STEP).round() as usize {
            self.w.step(STEP);
            self.sample();
            let gone = std::mem::take(&mut self.w.things.gone);
            self.w.things.born.clear();
            self.w.things.recycle(&gone);
            if self.resume == Some(self.result.frames.len() - 1) {
                self.reload();
            }
        }
    }

    fn read(&mut self, key: &'static str, value: impl Into<f64>) {
        let x = value.into();
        assert!(x.is_finite(), "non-finite {key} = {x}");
        assert!(self.result.values.insert(key.into(), x).is_none(), "duplicate {key}");
    }
}

fn main() {
    let mut args = std::env::args().skip(1).collect::<Vec<_>>();
    if args.first().is_some_and(|s| s == "--three") {
        world::bodies::crew(|| {});
        let mut tape = Tape::Send(BufWriter::with_capacity(256 * 1024, std::io::stdout()));
        for c in cases() {
            c.play(None, &mut tape);
        }
        if let Tape::Send(mut out) = tape {
            out.flush().unwrap();
        }
        return;
    }
    let accept = if args.first().is_some_and(|s| s == "--accept") {
        args.remove(0);
        args
    } else {
        assert!(args.is_empty(), "expected --accept followed by scene names");
        Vec::new()
    };
    // The physics crew is global and can only be created once per process.
    let start = Instant::now();
    std::env::set_var("PW_THREADS", "1");
    world::bodies::crew(|| {});
    let mut other = Command::new(std::env::current_exe().unwrap())
        .env("PW_THREADS", "3")
        .arg("--three")
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut tape = Tape::Check(BufReader::new(other.stdout.take().unwrap()), Vec::new());
    let mut book = check::Book::new(&accept);
    for c in cases() {
        let now = Instant::now();
        let straight = c.play(None, &mut tape);
        let time = now.elapsed();
        let mid = straight.frames.len() / 2;
        let at = straight
            .open
            .iter()
            .copied()
            .filter(|&n| n > 0 && n + 1 < straight.frames.len())
            .min_by_key(|n| n.abs_diff(mid))
            .unwrap_or_else(|| panic!("{} has no safe checkpoint", c.name));
        let back = c.play(Some(at), &mut Tape::None);
        book.review(c.name, &straight, &back, at, time);
    }
    if let Tape::Check(mut input, _) = tape {
        assert_eq!(input.read(&mut [0]).unwrap(), 0, "extra three-thread frame");
    }
    assert!(other.wait().unwrap().success(), "three-thread replay failed");
    book.finish(start.elapsed());
}
