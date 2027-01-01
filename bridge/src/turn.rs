//! One fixed physics step between publishing a picture and the next
//! physics callback. Godot objects never leave the main thread. Sending
//! the World itself gives the worker exclusive access to all its state.
use std::sync::mpsc::{channel, Receiver, Sender};
use std::thread::{Builder, JoinHandle};
use std::time::Instant;

pub struct Finished {
    pub before: world::Spent,
    pub millis: f64,
    pub work: Option<i64>,
    /// Milliseconds of `millis` in which the thread truly worked.
    pub worked: f64,
}

struct Job(Box<world::World>, bool);

pub struct Turn {
    send: Option<Sender<Job>>,
    result: Receiver<(Box<world::World>, Finished)>,
    worker: Option<JoinHandle<()>>,
    pending: bool,
}

impl Turn {
    pub fn new() -> Option<Self> {
        let (send, input) = channel::<Job>();
        let (reply, result) = channel();
        let worker = Builder::new().name("world step".into()).spawn(move || {
            // Like a mesh job or a solver worker, this thread is on the
            // critical path for the next displayed frame.
            super::carve::keen();
            while let Ok(Job(mut sim, count)) = input.recv() {
                let before = sim.spent;
                let measured = count.then(super::work::instructions);
                let (began, ran) = (Instant::now(), world::trace::worked());
                sim.step(world::bodies::STEP);
                let millis = began.elapsed().as_secs_f64() * 1000.;
                let work = measured.map(|n| (super::work::instructions() - n).max(0));
                let worked = world::trace::worked() - ran;
                if reply.send((sim, Finished { before, millis, work, worked })).is_err() { break; }
            }
        }).ok()?;
        Some(Self { send: Some(send), result, worker: Some(worker), pending: false })
    }

    pub fn start(&mut self, sim: world::World, count: bool) {
        assert!(!self.pending);
        self.send.as_ref().unwrap().send(Job(Box::new(sim), count)).unwrap();
        self.pending = true;
    }

    pub fn finish(&mut self) -> Option<(Box<world::World>, Finished)> {
        if !std::mem::take(&mut self.pending) { return None; }
        Some(self.result.recv().expect("World worker exited"))
    }

    pub fn pending(&self) -> bool { self.pending }
}

impl Drop for Turn {
    fn drop(&mut self) {
        // Do not leave the library running on another thread when the
        // level is removed or the GDExtension is unloaded.
        drop(self.send.take());
        if let Some(thread) = self.worker.take() { let _ = thread.join(); }
    }
}
