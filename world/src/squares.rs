//! The ground in squares of so many columns: what is worked out, falls asleep and is drawn anew together. And the sheets:
//! one value for every column, that tell where somebody has changed one.
use std::ops::{Deref, DerefMut, Index, IndexMut, Range};

/// Columns along one side of a square.
pub const SQUARE: usize = 16;
/// Columns that leave one mark together: a square is so wide that they mostly lie in one.
pub(crate) const RUN: usize = SQUARE;

/// So many columns along x and along z.
#[derive(Clone, Copy)]
pub(crate) struct Squares {
    pub w: usize,
    pub h: usize,
}

impl Squares {
    /// How many there are along x and along z.
    pub fn many(self) -> [usize; 2] {
        [self.w.div_ceil(SQUARE), self.h.div_ceil(SQUARE)]
    }

    pub fn all(self) -> usize {
        let [n, m] = self.many();
        n * m
    }

    /// The one a column is in.
    pub fn of(self, i: usize) -> usize {
        i / self.w / SQUARE * self.many()[0] + i % self.w / SQUARE
    }

    /// Its columns, the first and past the last, along x and along z.
    pub fn span(self, at: usize) -> [Range<usize>; 2] {
        let [n, _] = self.many();
        let side = |k: usize, most: usize| k * SQUARE..((k + 1) * SQUARE).min(most);
        [side(at % n, self.w), side(at / n, self.h)]
    }

    /// Its columns, row by row.
    pub fn rows(self, at: usize) -> impl Iterator<Item = Range<usize>> {
        let [x, z] = self.span(at);
        z.map(move |z| z * self.w + x.start..z * self.w + x.end)
    }
}

/// What is nothing when all of it is noughts.
///
/// # Safety
/// All bytes nought has to be a proper value.
pub(crate) unsafe trait Nought: Copy {}
unsafe impl Nought for f32 {}
unsafe impl Nought for u32 {}
unsafe impl Nought for usize {}
unsafe impl Nought for u16 {}
unsafe impl Nought for bool {}
unsafe impl Nought for crate::place::Place {}
unsafe impl Nought for crate::drift::Lies {}
unsafe impl<T: Nought, const N: usize> Nought for [T; N] {}
unsafe impl<A: Nought, B: Nought> Nought for (A, B) {}

/// So many nothings. However many, they take no room before something is written there.
pub(crate) fn blank<T: Nought>(n: usize) -> Vec<T> {
    let all = std::alloc::Layout::array::<T>(n).expect("so many fit");
    if all.size() == 0 { return Vec::new(); }
    // SAFETY: as much as such a vector has, from where it has it, and nought is a proper value.
    unsafe {
        let at = std::alloc::alloc_zeroed(all);
        if at.is_null() { std::alloc::handle_alloc_error(all); }
        Vec::from_raw_parts(at.cast(), n, n)
    }
}

/// One value for every column. Whoever changes one through `[i]` leaves a mark: there is something new there. With
/// `quiet` it leaves none.
#[derive(Clone, Default)]
pub struct Sheet<T> {
    all: Vec<T>,
    marks: Vec<u64>,
}

impl<T> Sheet<T> {
    pub(crate) fn of(all: Vec<T>) -> Sheet<T> {
        let runs = all.len().div_ceil(RUN);
        Sheet { all, marks: vec![0; runs.div_ceil(64)] }
    }

    #[inline]
    pub(crate) fn quiet(&mut self, i: usize) -> &mut T {
        &mut self.all[i]
    }

    /// Write a run already covered by the square's stamp.
    #[inline]
    pub(crate) fn row(&mut self, first: usize, count: usize) -> &mut [T] {
        &mut self.all[first..first + count]
    }

    #[inline]
    pub(crate) fn mark(&mut self, i: usize) {
        let run = i / RUN;
        self.marks[run / 64] |= 1 << (run % 64);
    }

    /// Take the marks away, and name every square there was one in: some more than once.
    pub(crate) fn marked(&mut self, squares: Squares, mut there: impl FnMut(usize)) {
        for (k, bits) in self.marks.iter_mut().enumerate() {
            let mut left = std::mem::take(bits);
            while left != 0 {
                let first = (k * 64 + left.trailing_zeros() as usize) * RUN;
                left &= left - 1;
                there(squares.of(first));
                // Where the ground is not whole squares wide the run lies in some more.
                if squares.w % RUN != 0 {
                    (first + 1..(first + RUN).min(self.all.len())).filter(|&i| squares.of(i) != squares.of(i - 1)).for_each(|i| there(squares.of(i)));
                }
            }
        }
    }
}

impl<T> Deref for Sheet<T> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.all
    }
}

/// All of it at once: that marks all of it.
impl<T> DerefMut for Sheet<T> {
    fn deref_mut(&mut self) -> &mut [T] {
        self.marks.fill(0);
        for run in 0..self.all.len().div_ceil(RUN) {
            self.marks[run / 64] |= 1 << (run % 64);
        }
        &mut self.all
    }
}

impl<T> Index<std::ops::RangeTo<usize>> for Sheet<T> {
    type Output = [T];
    fn index(&self, range: std::ops::RangeTo<usize>) -> &[T] {
        &self.all[range]
    }
}

impl<T> IndexMut<std::ops::RangeTo<usize>> for Sheet<T> {
    fn index_mut(&mut self, range: std::ops::RangeTo<usize>) -> &mut [T] {
        &mut self.deref_mut()[range]
    }
}

impl<T> Index<usize> for Sheet<T> {
    type Output = T;
    #[inline]
    fn index(&self, i: usize) -> &T {
        &self.all[i]
    }
}

impl<T> IndexMut<usize> for Sheet<T> {
    #[inline]
    fn index_mut(&mut self, i: usize) -> &mut T {
        self.mark(i);
        &mut self.all[i]
    }
}

impl<'a, T> IntoIterator for &'a Sheet<T> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.all.iter()
    }
}

impl<'a, T> IntoIterator for &'a mut Sheet<T> {
    type Item = &'a mut T;
    type IntoIter = std::slice::IterMut<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter_mut()
    }
}
