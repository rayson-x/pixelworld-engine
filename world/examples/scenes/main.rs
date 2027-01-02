//! cargo run -q -p world --example scenes
//! cargo run -q -p world --example scenes -- cut fire
//! cargo run -q -p world --example scenes -- --accept cut fire
//!
//! Small worlds that build their own ground, each about one thing that happens. Each runs straight through; with another
//! count of workers in a fresh process, held against the first bit by bit; and in a third process through a save, where
//! what is there as soon as it is back is held against what was put away (`kept`). `check` says what of that is written
//! down, and what of it may be changed.
//! Never time or sample from the picture.
use kept::Told;
use observe::Look;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;
use world::{
    bodies::STEP,
    sky::Pin,
    stuff::StuffId,
    things::{Cast, Shape, Spec, ThingId},
    Field, Quantity, World,
};

mod builder;
mod check;
mod kept;
mod observe;
mod walk;

/// The files with the scenes: a line here for each, and its scenes as `CASES` in it.
macro_rules! files {
    ($($file:ident)*) => {
        $(mod $file;)*
        fn cases() -> impl Iterator<Item = &'static Case> {
            [$($file::CASES),*].into_iter().flatten()
        }
    };
}
files! {
    charges
    sites
    winds
}

type V3 = [f32; 3];
/// Steps of motion in which every rule has its turn once.
const ROUND: usize = 3;

struct Case {
    name: &'static str,
    n: usize,
    seed: u32,
    run: fn(&mut Yard),
}

const fn case(name: &'static str, n: usize, seed: u32, run: fn(&mut Yard)) -> Case {
    Case { name, n, seed, run }
}

/// What came out of one way through a scene.
#[derive(Default, Serialize, Deserialize)]
struct Run {
    values: BTreeMap<String, f64>,
    /// After each step one number for all there was to see up to then. The last is for what a save at the end says.
    frames: Vec<u64>,
    /// The steps after which it can be put away.
    open: Vec<usize>,
    /// What a save did not keep, in hundredths of what there was of it.
    lost: BTreeMap<String, f64>,
    /// Milliseconds the world took for all of its steps.
    took: f64,
}

/// The same with every count of workers: one number for each thing there is to see.
enum Tape {
    Send(BufWriter<std::io::Stdout>),
    Check(BufReader<ChildStdout>, Vec<u8>),
    None,
}

impl Tape {
    fn see(&mut self, name: &str, step: usize, look: &Look) {
        match self {
            Self::None => {}
            Self::Send(out) => {
                out.write_all(&(look.all.len() as u64).to_le_bytes()).unwrap();
                look.all.iter().for_each(|x| out.write_all(&x.sum.to_le_bytes()).unwrap());
            }
            Self::Check(input, other) => {
                let mut len = [0; 8];
                input.read_exact(&mut len).expect("as many steps with 3 threads");
                other.resize(8 * u64::from_le_bytes(len) as usize, 0);
                input.read_exact(other).expect("a whole step with 3 threads");
                let same = look.all.iter().zip(other.chunks(8)).take_while(|(x, o)| x.sum.to_le_bytes() == *o).count();
                if same < look.all.len().max(other.len() / 8) {
                    let at = look.all.get(same).map_or("more than here".into(), |x| x.to_string());
                    panic!("{name} is not the same with 1 and 3 threads from step {step} on: {at}");
                }
            }
        }
    }
}

struct Yard<'a> {
    name: &'static str,
    tape: &'a mut Tape,
    w: World,
    origin: [f32; 2],
    result: Run,
    seed: u32,
    /// After this step it is put away and read into a new world.
    resume: Option<usize>,
    /// What lies deep under a square: what, which square, and under how many metres.
    under: Vec<(StuffId, usize, f32)>,
    fresh: Option<[World; 2]>,
    /// What was called so before is this now.
    ids: BTreeMap<ThingId, ThingId>,
    events: BTreeMap<&'static str, (usize, f64)>,
    look: Look,
}

impl Case {
    fn play(&self, resume: Option<usize>, tape: &mut Tape) -> Run {
        let mut w = World::new(self.n, self.n, 0.5, self.seed);
        for k in [Pin::WindX, Pin::WindZ, Pin::Rain, Pin::Storm] {
            w.sky.pin(k, Some(0.));
        }
        w.sky.pin(Pin::Hour, Some(12.));
        let mut y = Yard {
            name: self.name,
            tape,
            w,
            origin: [self.n as f32 * 0.25; 2],
            result: Run::default(),
            seed: self.seed,
            resume,
            under: Vec::new(),
            fresh: None,
            ids: BTreeMap::new(),
            events: BTreeMap::new(),
            look: Look::default(),
        };
        (self.run)(&mut y);
        assert!(y.result.frames.len() > 2 && y.fresh.is_none(), "{} did not reach the save", self.name);
        y.finish()
    }
}

impl Yard<'_> {
    fn begin(&mut self) {
        assert!(self.result.frames.is_empty());
        if self.resume.is_some() {
            self.fresh = Some([self.bare(), self.bare()]);
        }
        self.w.begin();
        self.sample();
    }

    /// A save says what has become of the ground, not how it was made: whoever reads it makes the same one first.
    fn bare(&self) -> World {
        let g = &self.w.ground;
        let mut new = World::new(g.w, g.h, g.cell, self.seed);
        new.ground.height = g.height.clone();
        new.ground.soil = g.soil.clone();
        new.ground.cover = g.cover.clone();
        new.ground.pool = g.pool.clone();
        new.ground.green = g.green.clone();
        for &(stuff, i, skin) in &self.under {
            new.ground.lay_under(stuff, i, skin);
        }
        new.sky = self.w.sky.clone();
        new
    }

    fn id(&self, id: ThingId) -> ThingId {
        self.ids.get(&id).copied().unwrap_or(id)
    }

    fn reload(&mut self) {
        let was = Told::of(&self.w, Some);
        let bytes = self.w.save(&mut |id| id.to_le_bytes().to_vec());
        let [mut now, mut next] = self.fresh.take().unwrap();
        for w in [&mut now, &mut next] {
            w.load(&bytes).expect("read into the new world");
        }
        for (id, label, _) in now.returned() {
            self.ids.insert(ThingId::from_le_bytes(label.try_into().unwrap()), id);
        }
        let names = self.ids.iter().map(|(was, now)| (*now, *was)).collect::<BTreeMap<_, _>>();
        self.result.lost = was.lost(&Told::of(&now, |id| names.get(&id).copied()));
        // What hangs in the air is only there again after that.
        for w in [&mut self.w, &mut next] {
            (0..ROUND).for_each(|_| w.step(STEP));
        }
        self.result.lost.extend(Told::of_gas(&self.w).lost(&Told::of_gas(&next)));
        self.w = now;
    }

    fn run(&mut self, secs: f32) {
        assert!(!self.result.frames.is_empty(), "begin the scene first");
        for _ in 0..(secs / STEP).round() as usize {
            let start = Instant::now();
            self.w.step(STEP);
            self.result.took += start.elapsed().as_secs_f64() * 1000.;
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
        assert!(x.is_finite(), "{} {key} is {x}", self.name);
        assert!(self.result.values.insert(key.into(), x).is_none(), "{} reads {key} twice", self.name);
    }
}

/// This program again beside this one.
fn beside(threads: &str, way: &str, names: &[String], asked: Stdio) -> Child {
    let me = std::env::current_exe().unwrap();
    Command::new(me).env("PW_THREADS", threads).arg(way).args(names).stdin(asked).stdout(Stdio::piped()).spawn().unwrap()
}

/// Straight through, and every byte there is to see goes out.
fn three(names: &[String]) {
    let mut tape = Tape::Send(BufWriter::with_capacity(256 * 1024, std::io::stdout()));
    for c in wanted(names) {
        c.play(None, &mut tape);
    }
    if let Tape::Send(mut out) = tape {
        out.flush().unwrap();
    }
}

/// Through a save, for every scene and step that comes in.
fn back() {
    for line in std::io::stdin().lock().lines().map(Result::unwrap) {
        let (name, at) = line.split_once(' ').unwrap();
        let run = cases().find(|c| c.name == name).unwrap().play(at.parse().ok(), &mut Tape::None);
        let mut out = std::io::stdout();
        bincode::serialize_into(&mut out, &run).unwrap();
        out.flush().unwrap();
    }
}

/// All of them if nobody is named.
fn wanted(names: &[String]) -> impl Iterator<Item = &'static Case> + '_ {
    cases().filter(|c| names.is_empty() || names.iter().any(|n| n == c.name))
}

fn main() {
    let mut names = std::env::args().skip(1).collect::<Vec<_>>();
    let way = if names.first().is_some_and(|s| s.starts_with("--")) { names.remove(0) } else { String::new() };
    if !matches!(way.as_str(), "--three" | "--back") {
        std::env::set_var("PW_THREADS", "1");
    }
    // There is one crew in a process, made once.
    world::bodies::crew(|| {});
    match way.as_str() {
        "--three" => return three(&names),
        "--back" => return back(),
        "--accept" => assert!(!names.is_empty(), "--accept goes before the names of scenes"),
        "" => {}
        _ => panic!("{way}?"),
    }
    let start = Instant::now();
    let mut book = check::Book::new(way == "--accept", &names);
    let mut other = beside("3", "--three", &names, Stdio::null());
    let mut again = beside("1", "--back", &[], Stdio::piped());
    let mut tape = Tape::Check(BufReader::new(other.stdout.take().unwrap()), Vec::new());
    let (mut ask, mut said) = (again.stdin.take().unwrap(), BufReader::new(again.stdout.take().unwrap()));
    let (tell, told) = std::sync::mpsc::channel::<Run>();
    std::thread::spawn(move || {
        while let Ok(run) = bincode::deserialize_from(&mut said) {
            if tell.send(run).is_err() {
                return;
            }
        }
    });
    let mut waiting = VecDeque::new();
    for c in wanted(&names) {
        let run = c.play(None, &mut tape);
        let steps = run.frames.len() - 2;
        let apart = |n: &usize| n.abs_diff(steps / 2);
        let at = run.open.iter().copied().filter(|&n| n > 0 && n < steps).min_by_key(apart);
        let at = at.unwrap_or_else(|| panic!("{} can never be put away", c.name));
        writeln!(ask, "{} {at}", c.name).expect("somebody to read it back");
        waiting.push_back((c.name, run, at));
        while let Ok(back) = told.try_recv() {
            let (name, run, at) = waiting.pop_front().unwrap();
            book.review(name, &run, &back, at);
        }
    }
    drop(ask);
    for (name, run, at) in waiting {
        book.review(name, &run, &told.recv().unwrap_or_else(|_| panic!("{name} did not come back from its save")), at);
    }
    if let Tape::Check(mut input, _) = tape {
        assert_eq!(input.read(&mut [0]).unwrap(), 0, "more steps with 3 threads");
    }
    assert!(other.wait().unwrap().success() && again.wait().unwrap().success());
    book.finish(start.elapsed());
}
