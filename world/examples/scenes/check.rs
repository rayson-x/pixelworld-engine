//! What is written down of the scenes, and what of that may be changed.
//!
//! `numbers.txt`: what each scene reads in the end, and `lost.…`, what a save did not keep of it, in hundredths.
//! `steps.txt`: a line for each scene, with one character for each step, which says something else from the first step on
//! that is not what it was; and behind it the whole number for the end.
//!
//! `--accept` takes down what has changed for the scenes named. More lost than before is not taken: not at all if what
//! was put away is the same as before, and otherwise no more than twice as much. What a rule needs to be kept has to go
//! into the save. What the scene reads in the end after a save is only told.
use super::*;
use std::{collections::BTreeSet, fs, path::PathBuf, time::Duration};

type Lines = BTreeMap<String, String>;

const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";

fn path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/scenes").join(name)
}

/// Where two branches both wrote, both are read and the later stands: the next run says what is true.
fn read(name: &str) -> Vec<String> {
    let text = fs::read_to_string(path(name)).unwrap_or_default();
    let between = ["<<<<<<<", "|||||||", "=======", ">>>>>>>"];
    text.lines().filter(|l| !l.is_empty() && !between.iter().any(|b| l.starts_with(b))).map(str::to_string).collect()
}

fn numbers() -> BTreeMap<String, Lines> {
    let mut all = BTreeMap::<String, Lines>::new();
    let mut of = String::new();
    for line in read("numbers.txt") {
        if let Some(name) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            of = name.into();
            continue;
        }
        let (key, value) = line.split_once(" = ").unwrap_or_else(|| panic!("numbers.txt: {line}?"));
        all.entry(of.clone()).or_default().insert(key.into(), value.into());
    }
    all
}

fn steps() -> Lines {
    read("steps.txt").iter().filter_map(|l| l.split_once(" = ")).map(|(name, s)| (name.into(), s.into())).collect()
}

fn trace(run: &Run) -> String {
    let digit = |n: u64| DIGITS[n as usize & 63] as char;
    let (end, frames) = run.frames.split_last().unwrap();
    frames.iter().map(|h| digit(h >> 58)).chain([' ']).chain((0..11).map(|k| digit(end >> (6 * k)))).collect()
}

/// The first step at which two of them are not the same. If only the end is not, the last they both have.
fn parts(a: &str, b: &str) -> Option<usize> {
    let (x, y) = (a.split(' ').next()?, b.split(' ').next()?);
    let at = x.bytes().zip(y.bytes()).position(|(a, b)| a != b);
    at.or_else(|| (a != b).then(|| x.len().min(y.len()).saturating_sub(1)))
}

fn short(x: f64, digits: usize) -> String {
    (format!("{x:.*e}", digits - 1).parse::<f64>().unwrap() + 0.).to_string()
}

fn number(s: Option<&String>) -> f64 {
    s.map_or(0., |s| s.parse().unwrap())
}

fn listed(run: &Run, at: usize) -> Lines {
    let mut rows = run.values.iter().map(|(k, x)| (k.clone(), short(*x, 6))).collect::<Lines>();
    rows.insert("steps".into(), (run.frames.len() - 2).to_string());
    rows.insert("save_at".into(), at.to_string());
    rows
}

pub(super) struct Book {
    accept: bool,
    named: BTreeSet<String>,
    seen: BTreeSet<String>,
    numbers: BTreeMap<String, Lines>,
    steps: Lines,
    /// What has changed and nobody has accepted, and what nobody can.
    open: Vec<String>,
    refused: bool,
    changed: usize,
}

impl Book {
    pub(super) fn new(accept: bool, names: &[String]) -> Self {
        let named = names.iter().cloned().collect();
        Self { accept, named, seen: BTreeSet::new(), numbers: numbers(), steps: steps(), open: Vec::new(), refused: false, changed: 0 }
    }

    pub(super) fn review(&mut self, name: &str, run: &Run, back: &Run, at: usize) {
        assert!(self.seen.insert(name.into()), "two scenes are called {name}");
        let apart = run.frames.iter().zip(&back.frames).take(at + 1).position(|(a, b)| a != b);
        assert!(apart.is_none(), "{name} is not the same the second time from step {} on", apart.unwrap());
        let (mut rows, trace) = (listed(run, at), trace(run));
        rows.extend(back.lost.iter().map(|(k, x)| (format!("lost.{k}"), short(*x, 2))));
        let (was, prev) = (self.numbers.entry(name.into()).or_default(), self.steps.entry(name.into()).or_default());
        let changed = *was != rows || *prev != trace;
        println!("{name:16} {:5.0} ms   {}   {}", run.took, if changed { "CHANGED" } else { "ok" }, told(run, back, at));
        if !changed {
            return;
        }
        self.changed += 1;
        let kept = was.get("save_at") == rows.get("save_at") && prev.get(..=at) == trace.get(..=at);
        let mut refused = false;
        if prev.is_empty() {
            println!("    it is new");
        } else if let Some(n) = parts(prev, &trace) {
            println!("    something is not as it was from step {n} on, {:.2} s", n as f32 * STEP);
        } else {
            println!("    every step is as it was");
        }
        for key in was.keys().chain(rows.keys().filter(|k| !was.contains_key(*k))) {
            let (a, b) = (was.get(key), rows.get(key));
            if a == b {
                continue;
            }
            let (none, before, now) = ("-".to_string(), number(a), number(b));
            let more = key.starts_with("lost.") && !prev.is_empty() && now > before && (kept || now > 2. * before + 1.);
            let why = if more { "   A save keeps less of it than before. That is not to be accepted." } else { "" };
            println!("    {key}   {} -> {}{why}", a.unwrap_or(&none), b.unwrap_or(&none));
            refused |= more;
        }
        if *was == rows {
            println!("    every reading is as it was");
        }
        self.refused |= refused;
        if self.accept && !refused {
            (*was, *prev) = (rows, trace);
        } else {
            self.open.push(name.into());
        }
    }

    pub(super) fn finish(mut self, elapsed: Duration) {
        let all = self.named.is_empty();
        for name in self.named.iter().filter(|n| !self.seen.contains(*n)) {
            if self.accept && self.numbers.remove(name).is_some() | self.steps.remove(name).is_some() {
                println!("{name} is gone");
                self.changed += 1;
            } else {
                println!("there is no scene {name}");
                self.refused = true;
            }
        }
        if all {
            let gone = self.numbers.keys().chain(self.steps.keys()).filter(|n| !self.seen.contains(*n)).cloned();
            let gone = gone.collect::<BTreeSet<_>>();
            gone.iter().for_each(|n| println!("{n} is written down, but there is no such scene"));
            self.open.extend(gone);
        }
        println!("{} scenes, {} not as written down, {:.1} s", self.seen.len(), self.changed, elapsed.as_secs_f64());
        if self.accept {
            let text = |(name, rows): (&String, &Lines)| {
                format!("[{name}]\n{}", rows.iter().map(|(k, v)| format!("{k} = {v}\n")).collect::<String>())
            };
            fs::write(path("numbers.txt"), self.numbers.iter().filter(|n| !n.1.is_empty()).map(text).collect::<Vec<_>>().join("\n")).unwrap();
            let text = |(name, s): (&String, &String)| format!("{name} = {s}\n");
            fs::write(path("steps.txt"), self.steps.iter().filter(|n| !n.1.is_empty()).map(text).collect::<String>()).unwrap();
        } else if !self.open.is_empty() {
            println!("If that is as it should be:\ncargo run -q -p world --example scenes -- --accept {}", self.open.join(" "));
        }
        if self.refused || !self.open.is_empty() {
            std::process::exit(1);
        }
    }
}

/// What a save lost, the most first, and how far off the scene ends after it.
fn told(run: &Run, back: &Run, at: usize) -> String {
    let mut lost = back.lost.iter().collect::<Vec<_>>();
    lost.sort_by(|a, b| b.1.total_cmp(a.1));
    let most = lost.iter().take(3).map(|(k, x)| format!("{k} {}%", short(**x, 2))).collect::<Vec<_>>().join(", ");
    let keys = run.values.keys().chain(back.values.keys()).collect::<BTreeSet<_>>();
    let of = |r: &Run, k: &str| r.values.get(k).copied().unwrap_or(0.);
    let off = keys.into_iter().map(|k| (k, of(run, k), of(back, k))).filter(|(_, a, b)| short(*a, 3) != short(*b, 3));
    let mut off = off.map(|(k, a, b)| (k, a, b, (a - b).abs() / a.abs().max(b.abs()))).collect::<Vec<_>>();
    off.sort_by(|a, b| b.3.total_cmp(&a.3));
    let far = off.first().map_or(String::new(), |(k, a, b, _)| format!(", {k} {} for {}", short(*b, 3), short(*a, 3)));
    format!("save at {at}: {} lost {most}; after it {} of {} end off{far}", lost.len(), off.len(), run.values.len())
}
