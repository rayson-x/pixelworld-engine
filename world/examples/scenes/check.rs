//! Baseline changes are opt-in, by name. Re-recording a scene cannot
//! excuse a thread disagreement or raise a recorded save error.
use super::*;
use std::{collections::BTreeSet, fs, path::PathBuf, time::Duration};

type Lines = BTreeMap<String, String>;
type File = BTreeMap<String, Lines>;

fn path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/scenes").join(name)
}

fn read(name: &str) -> File {
    let mut data = File::new();
    let mut section = None;
    let src = fs::read_to_string(path(name)).unwrap();
    for line in src.lines().filter(|l| !l.is_empty()) {
        if let Some(id) = line.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            assert!(data.insert(id.into(), Lines::new()).is_none(), "duplicate scene {id}");
            section = data.get_mut(id);
        } else {
            let (key, value) = line.split_once(" = ").expect("expected name = value");
            assert!(section.as_deref_mut().unwrap().insert(key.into(), value.into()).is_none(), "duplicate {line}");
        }
    }
    data
}

fn write(name: &str, rows: &File) {
    let mut text = String::new();
    for (id, lines) in rows {
        text.push_str(&format!("[{id}]\n"));
        for (k, v) in lines {
            text.push_str(&format!("{k} = {v}\n"));
        }
        text.push('\n');
    }
    text.pop();
    fs::write(path(name), text).unwrap();
}

// One short row per 8 steps. Outputs group by step, so length changes
// do not renumber any following scene.
fn trace(straight: &Run, back: &Run) -> Lines {
    let mut out = Lines::new();
    for (p, frames) in [("run", &straight.frames), ("load", &back.frames)] {
        for (k, row) in frames.chunks(8).enumerate() {
            let words = row.iter().map(|v| format!("{v:016x}")).collect::<Vec<_>>().join(" ");
            out.insert(format!("{p}.{:05}", 8 * k), words);
        }
    }
    out
}

fn first(old: &Lines, new: &Lines, pass: &str) -> Option<usize> {
    let words = |table: &Lines| {
        table
            .iter()
            .filter(|(k, _)| k.starts_with(pass))
            .flat_map(|(_, v)| v.split_whitespace())
            .map(|v| u64::from_str_radix(v, 16).unwrap())
            .collect::<Vec<_>>()
    };
    let (a, b) = (words(old), words(new));
    a.iter().zip(&b).position(|(x, y)| x != y).or_else(|| (a.len() != b.len()).then_some(a.len().min(b.len())))
}

fn score(run: &Run, back: &Run, at: usize) -> Lines {
    let mut rows = Lines::new();
    assert_eq!(
        run.values.keys().filter(|k| !k.contains('.')).collect::<Vec<_>>(),
        back.values.keys().filter(|k| !k.contains('.')).collect::<Vec<_>>(),
        "read the same measures after a save"
    );
    for k in run.values.keys().chain(back.values.keys()) {
        let a = run.values.get(k).copied().unwrap_or(0.);
        let b = back.values.get(k).copied().unwrap_or(0.);
        assert!(a.is_finite() && b.is_finite(), "{k} is not finite");
        rows.insert(k.clone(), a.to_string());
        if a.to_bits() != b.to_bits() {
            rows.insert(format!("delta.{k}"), (b - a).to_string());
        }
    }
    rows.insert("save_at".into(), at.to_string());
    rows.insert("steps".into(), (run.frames.len() - 1).to_string());
    rows.insert("state".into(), format!("{:016x}", run.state));
    rows.insert("read_state".into(), format!("{:016x}", back.state));
    rows
}

pub(super) struct Book {
    accept: BTreeSet<String>,
    seen: BTreeSet<String>,
    scores: File,
    steps: File,
    failed: bool,
    changed: usize,
    drift: usize,
}

impl Book {
    pub(super) fn new(names: &[String]) -> Self {
        Self {
            accept: names.iter().cloned().collect(),
            seen: BTreeSet::new(),
            scores: read("numbers.txt"),
            steps: read("steps.txt"),
            failed: false,
            changed: 0,
            drift: 0,
        }
    }

    pub(super) fn review(&mut self, id: &str, one: &Run, back: &Run, at: usize, elapsed: Duration) {
        assert!(self.seen.insert(id.into()), "duplicate case {id}");
        assert_eq!(&one.frames[..=at], &back.frames[..=at], "different input before the save in {id}");
        assert_eq!(one.frames.len(), back.frames.len(), "different duration in {id}");
        let scores = score(one, back, at);
        let trace = trace(one, back);
        let prior = self.scores.entry(id.into()).or_default();
        let prev = self.steps.entry(id.into()).or_default();
        let accepted = self.accept.contains(id);
        let count = scores.keys().filter(|k| k.starts_with("delta.")).count();
        self.drift += usize::from(count > 0);
        let changed = *prior != scores || *prev != trace;
        println!(
            "{id:20} {:>5.0} ms   save {at:4}   {count:2} changed measures after load   {}",
            elapsed.as_secs_f64() * 1000.,
            if changed { "changed" } else { "ok" }
        );
        if !changed {
            return;
        }
        self.changed += 1;
        self.failed |= !accepted;
        if !prior.is_empty() {
            if *prev == trace {
                eprintln!("  {id} final reading differs at step {}", one.frames.len() - 1);
            }
            for pass in ["run", "load"] {
                if let Some(n) = first(prev, &trace, pass) {
                    eprintln!("  {id} {pass} first differs at step {n}");
                }
            }
            let keys: BTreeSet<_> = prior.keys().chain(scores.keys()).collect();
            for key in keys {
                if scores.get(key) == prior.get(key) {
                    continue;
                }
                let before = prior.get(key).map_or("-", String::as_str);
                let after = scores.get(key).map_or("-", String::as_str);
                eprintln!("  {id} {key}   {before} -> {after}");
                if key.starts_with("delta.") {
                    let error = |s: &str| if s == "-" { 0. } else { s.parse::<f64>().unwrap().abs() };
                    if error(after) > error(before) {
                        eprintln!("  {id} {key} grew after reload");
                        self.failed = true;
                    }
                }
            }
        } else {
            eprintln!("  {id} has no baseline");
        }
        if accepted {
            *prior = scores;
            *prev = trace;
        }
    }

    pub(super) fn finish(self, elapsed: Duration) {
        let mut failed = self.failed;
        for id in self.accept.iter().chain(self.scores.keys()).chain(self.steps.keys()) {
            if !self.seen.contains(id) {
                eprintln!("unknown or removed scene {id}");
                failed = true;
            }
        }
        println!(
            "{} scenes, {} changed, {} with measured save differences, {:.2} s",
            self.seen.len(),
            self.changed,
            self.drift,
            elapsed.as_secs_f64()
        );
        if failed {
            std::process::exit(1);
        }
        if self.changed > 0 {
            write("numbers.txt", &self.scores);
            write("steps.txt", &self.steps);
        }
    }
}
