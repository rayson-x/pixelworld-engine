//! Whether a step of motion is shared out to the crew (`bodies::crew`). Within one step the library hands work on and
//! waits for the slowest some fifty times over. That pays when there is much to do and the helpers are free. With little
//! to do, or on a computer that has other things to do as well, the waiting takes longer than the work. The outcome is
//! the same to the last bit either way, so it goes by the clock.

use std::time::Instant;

/// Milliseconds a step may take one thread before it is worth asking whether several are faster.
const LIGHT: f32 = 4.;
/// Steps from one try of the slower way to the next, once a step is no longer light.
const RETRY: u64 = 90;
/// How much the last step counts in what is known of a way.
const NEW: f32 = 0.2;

/// Milliseconds for each thing that moves or touches, by either way, as far as they are known.
#[derive(Clone, Copy, Default)]
pub(crate) struct Sharing {
    alone: Option<f32>,
    shared: Option<f32>,
    tried: u64,
}

impl Sharing {
    /// Do a step of `size` things that move or touch.
    pub fn go(&mut self, step: u64, size: usize, work: impl FnOnce() + Send) {
        let size = size.max(20) as f32;
        let alone = self.alone.map_or(0., |a| a * size);
        let share = if alone < LIGHT {
            false
        } else if step >= self.tried + RETRY {
            // The one that has not been used lately.
            self.tried = step;
            self.shared.is_none_or(|s| s * size >= alone)
        } else {
            self.shared.is_some_and(|s| s * size < alone)
        };
        let began = Instant::now();
        if share { together(work) } else { by_itself(work) }
        let each = began.elapsed().as_secs_f32() * 1000. / size;
        let known = if share { &mut self.shared } else { &mut self.alone };
        *known = Some(known.map_or(each, |k| k + (each - k) * NEW));
    }
}

/// Here and now. A thread that takes steps is a crew of one from then on: the library has nobody to hand anything to.
fn by_itself(work: impl FnOnce()) {
    thread_local! {
        static ONE: () = {
            let _ = rayon::ThreadPoolBuilder::new().num_threads(1).use_current_thread().build().map(std::mem::forget);
        };
    }
    ONE.with(|_| work());
}

/// Work to be shared out goes to the crew from a thread that belongs to none (`bodies::crew` says why). Making one takes
/// a small part of what is worth sharing.
pub(crate) fn together(work: impl FnOnce() + Send) {
    std::thread::scope(|s| {
        s.spawn(|| {
            if let Some(first) = crate::sums::FIRST.get() { first(); }
            work();
            crate::trace::elsewhere();
        });
    });
}
