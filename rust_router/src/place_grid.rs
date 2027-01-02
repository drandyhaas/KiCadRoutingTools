//! The grid of routing demand of a placement (place_model.rs): what each cell
//! carries, what it can carry beside the pads in it, and the overflow squared,
//! all in whole numbers, so that what a move adds and another takes away leaves
//! nothing behind.
//!
//! A net's length is spread evenly over its box. So of the blocks of `BL` x `BL`
//! cells a move touches, one wholly inside a share changes by one and the same
//! number in all its cells, and is reckoned from five numbers kept for it. Only
//! the blocks at a share's rim, under a moved pad or with a cell that crosses the
//! line are gone through cell by cell. The cells lie block by block, so that the
//! compiler takes a block's many at a time.

type R4 = [f64; 4];

/// Cells a side of a block, and in it.
const BL: usize = 8;
const N: usize = BL * BL;
/// A number for each cell of a block, row by row.
type Cells = [i32; N];
/// The whole numbers' unit.
const FP: f64 = 1048576.0;
/// What a cell past the board's edge can carry; and how far that is below the line.
const OUT: i32 = i32::MAX / 2;
const FAR: i32 = -OUT / 2;

/// A box on the grid: the cells it touches (rows, columns) and its density.
#[derive(Clone, Copy, Default)]
pub struct Cover {
    i0: u32,
    i1: u32,
    j0: u32,
    j1: u32,
    b: R4,
    s: f64,
}

/// Blocks: rows from, to, columns from, to.
type Span = [usize; 4];

impl Cover {
    fn blocks(&self) -> Span {
        let (a, z) = (|v: u32| v as usize / BL, |v: u32| (v as usize - 1) / BL + 1);
        [a(self.i0), z(self.i1), a(self.j0), z(self.j1)]
    }
}

/// The blocks of `q` but for those at its rim: wholly inside the box.
#[inline]
fn inner(q: &Span) -> Span {
    [q[0] + 1, q[1] - 1, q[2] + 1, q[3] - 1]
}

#[inline]
fn holds(q: &Span, r: usize, c: usize) -> bool {
    q[0] <= r && r < q[1] && q[2] <= c && c < q[3]
}

/// One share of a change: put on or taken off, the layers of a pad (0: a net's),
/// its blocks, and where its rows' and columns' parts begin.
#[derive(Clone)]
struct Share {
    sign: i32,
    on: u32,
    q: Span,
    at: usize,
}

/// The change being weighed.
#[derive(Clone, Default)]
struct Change {
    shares: Vec<Share>,
    f: Vec<f32>,
    /// what all the cells of a block change by, and the blocks it is not 0 for
    du: Vec<i32>,
    span: Span,
    /// the blocks gone through cell by cell, each with what all its cells change
    /// by, and the most a cell of it may get on top of that
    rough: Vec<(u32, i32)>,
    gain: Vec<i64>,
    stamp: Vec<u32>,
    tick: u32,
    used: Vec<Cells>,
}

#[derive(Clone)]
pub struct Grid {
    nx: usize,
    ny: usize,
    x0: f64,
    y0: f64,
    cell: f64,
    pitch: f64,
    nl: usize,
    bw: usize,
    /// by blocks, the track asked for in a cell: its own number and its block's;
    /// the pads' copper on each layer, one layer's blocks after the other's; the
    /// track a cell can carry beside that
    d: Vec<Cells>,
    even: Vec<i32>,
    u: Vec<Cells>,
    k: Vec<Cells>,
    /// per block, of the cells past what they can carry: how many, by how much
    /// together, by how much at least; of the others, how near the nearest is
    /// (0 or below); and the overflow squared
    n: Vec<f64>,
    s: Vec<f64>,
    lo: Vec<i32>,
    hi: Vec<i32>,
    sq: Vec<i64>,
    sum: i64,
    w: Change,
}

impl Grid {
    pub fn new(g: &(f64, f64, f64, usize, usize, f64, usize)) -> Grid {
        let (x0, y0, cell, nx, ny, pitch, nl) = *g;
        let (bw, bh) = (nx.div_ceil(BL), ny.div_ceil(BL));
        let b = bw * bh;
        Grid {
            nx,
            ny,
            x0,
            y0,
            cell,
            pitch,
            nl,
            bw,
            d: vec![[0; N]; b],
            even: vec![0; b],
            u: vec![[0; N]; b * nl],
            k: (0..b)
                .map(|k| {
                    let (i, j) = (k / bw * BL, k % bw * BL);
                    std::array::from_fn(|n| if i + n / BL < ny && j + n % BL < nx { 0 } else { OUT })
                })
                .collect(),
            n: vec![0.0; b],
            s: vec![0.0; b],
            lo: vec![i32::MAX; b],
            hi: vec![FAR; b],
            sq: vec![0; b],
            sum: 0,
            w: Change { du: vec![0; b], gain: vec![0; b], stamp: vec![0; b], used: vec![[0; N]; nl], ..Default::default() },
        }
    }

    /// The overflow squared of the whole grid.
    pub fn sum(&self) -> f64 {
        self.sum as f64 / (FP * FP)
    }

    /// A net's share from its tree: its length spread over its box.
    pub fn share(&self, len: f64, bx: &R4) -> Option<Cover> {
        let h = self.pitch / 2.0;
        let g = [bx[0] - h, bx[1] - h, bx[2] + h, bx[3] + h];
        self.cover(g, len / ((g[2] - g[0]) * (g[3] - g[1])))
    }

    /// The cells box `b` touches, with density `s`; None outside the grid.
    pub fn cover(&self, b: R4, s: f64) -> Option<Cover> {
        let f = |v: f64, o: f64, n: usize, up: f64| (((v - o) / self.cell).floor() + up).clamp(0.0, n as f64) as u32;
        let c = Cover {
            i0: f(b[1], self.y0, self.ny, 0.0),
            i1: f(b[3], self.y0, self.ny, 1.0),
            j0: f(b[0], self.x0, self.nx, 0.0),
            j1: f(b[2], self.x0, self.nx, 1.0),
            b,
            s,
        };
        if c.i1 <= c.i0 || c.j1 <= c.j0 {
            None
        } else {
            Some(c)
        }
    }

    /// Each row's part of `c`'s box times its density, then each column's, added to
    /// `f`: of all the rows and columns of its blocks, 0 for those the box does not
    /// touch; those between its first and its last are whole.
    fn spread(&self, c: &Cover, q: &Span, f: &mut Vec<f32>) {
        let part = |k: usize, first: usize, last: usize, o: f64, lo: f64, hi: f64| {
            if first < k && k < last {
                return self.cell;
            }
            if k < first || k > last {
                return 0.0;
            }
            let a = o + self.cell * k as f64;
            ((a + self.cell).min(hi) - a.max(lo)).max(0.0)
        };
        let (i0, i1, j0, j1) = (c.i0 as usize, c.i1 as usize - 1, c.j0 as usize, c.j1 as usize - 1);
        f.extend((q[0] * BL..q[1] * BL).map(|i| (part(i, i0, i1, self.y0, c.b[1], c.b[3]) * c.s * FP) as f32));
        f.extend((q[2] * BL..q[3] * BL).map(|j| part(j, j0, j1, self.x0, c.b[0], c.b[2]) as f32));
    }

    /// What `c` puts in a cell wholly inside it.
    fn whole(&self, c: &Cover) -> i32 {
        ((self.cell * c.s * FP) as f32 * self.cell as f32 + 0.5) as i32
    }

    /// The most `c` puts in one cell.
    fn most(&self, c: &Cover) -> i64 {
        let w = (c.b[2] - c.b[0]).min(self.cell);
        let h = (c.b[3] - c.b[1]).min(self.cell);
        (w * h * c.s * FP) as i64 + 2
    }

    /// The track the cells of block `b` can carry with the pads' copper on them and,
    /// on each layer, `more` of it.
    #[inline]
    fn room(&self, b: usize, more: Option<&[Cells]>) -> Cells {
        let whole = (self.cell * self.cell * FP) as i32;
        let blocks = self.sq.len();
        let mut left = [0i32; N];
        for l in 0..self.nl {
            let u = &self.u[l * blocks + b];
            match more {
                Some(m) => left.iter_mut().zip(u).zip(&m[l]).for_each(|((v, u), m)| *v += (whole - u - m).max(0)),
                None => left.iter_mut().zip(u).for_each(|(v, u)| *v += (whole - u).max(0)),
            }
        }
        let mut o = [0i32; N];
        for ((o, &v), &k) in o.iter_mut().zip(&left).zip(&self.k[b]) {
            let room = (v as f64 / self.pitch) as i32;
            *o = if k == OUT { OUT } else { room };
        }
        o
    }

    /// By how much each cell of block `b`, with `more` in all of them, is past what
    /// it can carry, below 0 where it is not.
    #[inline]
    fn past(&self, b: usize, more: i32) -> Cells {
        let e = self.even[b] + more;
        let mut o = [0; N];
        for ((o, d), k) in o.iter_mut().zip(&self.d[b]).zip(&self.k[b]) {
            *o = d + e - k;
        }
        o
    }

    /// Block `b`'s numbers from its cells.
    fn block(&mut self, b: usize) {
        let o = self.past(b, 0);
        let n: i32 = o.iter().map(|&v| (v > 0) as i32).sum();
        let s: i64 = o.iter().map(|&v| v.max(0) as i64).sum();
        let lo = o.iter().fold(i32::MAX, |m, &v| m.min(if v > 0 { v } else { i32::MAX }));
        let hi = o.iter().fold(FAR, |m, &v| m.max(if v > 0 { FAR } else { v }));
        (self.n[b], self.s[b], self.lo[b], self.hi[b]) = (n as f64, s as f64, lo, hi);
        let sq = squared(&o);
        self.sum += sq - self.sq[b];
        self.sq[b] = sq;
    }

    // -- a change ---------------------------------------------------------------
    /// A new change, of nothing yet.
    pub fn begin(&mut self) {
        let w = &mut self.w;
        for r in w.span[0]..w.span[1] {
            w.du[r * self.bw + w.span[2]..r * self.bw + w.span[3]].fill(0);
        }
        w.span = [usize::MAX, 0, usize::MAX, 0];
        w.shares.clear();
        w.f.clear();
        w.rough.clear();
        w.tick = w.tick.wrapping_add(1);
    }

    /// ... and a net's share (`on` 0) or a pad's copper on the layers `on`, put
    /// there or, `sign` below 0, taken away.
    pub fn add(&mut self, c: &Cover, sign: i32, on: u32) {
        let mut w = std::mem::take(&mut self.w);
        let q = c.blocks();
        w.shares.push(Share { sign, on, q, at: w.f.len() });
        self.spread(c, &q, &mut w.f);
        let mut rough = |k: usize, gain: i64| {
            if w.stamp[k] != w.tick {
                w.stamp[k] = w.tick;
                w.gain[k] = 0;
                w.rough.push((k as u32, 0));
            }
            w.gain[k] += gain;
        };
        let most = if on != 0 { i32::MAX as i64 } else if sign > 0 { self.most(c) } else { 0 };
        let t = inner(&q);
        let whole = on == 0 && t[0] < t[1] && t[2] < t[3];
        for r in q[0]..q[1] {
            let row = r * self.bw;
            if whole && t[0] <= r && r < t[1] {
                rough(row + q[2], most);
                rough(row + q[3] - 1, most);
            } else {
                (row + q[2]..row + q[3]).for_each(|k| rough(k, most));
            }
        }
        if whole {
            let e = sign * self.whole(c);
            for r in t[0]..t[1] {
                w.du[r * self.bw + t[2]..r * self.bw + t[3]].iter_mut().for_each(|d| *d += e);
            }
            let s = &w.span;
            w.span = [s[0].min(t[0]), s[1].max(t[1]), s[2].min(t[2]), s[3].max(t[3])];
        }
        self.w = w;
    }

    /// What it changes the overflow squared by.
    pub fn change(&mut self) -> f64 {
        let mut w = std::mem::take(&mut self.w);
        for q in w.rough.iter_mut() {
            q.1 = std::mem::take(&mut w.du[q.0 as usize]);
        }
        let mut even = 0.0f64;
        for r in w.span[0]..w.span[1] {
            let at = r * self.bw + w.span[2]..r * self.bw + w.span[3];
            let (mut v, mut over) = (0.0f64, false);
            let (du, n, s) = (&w.du[at.clone()], &self.n[at.clone()], &self.s[at.clone()]);
            let (lo, hi) = (&self.lo[at.clone()], &self.hi[at.clone()]);
            for ((((&e, &n), &s), &lo), &hi) in du.iter().zip(n).zip(s).zip(lo).zip(hi) {
                let x = e as f64;
                v += x * (2.0 * s + n * x);
                over |= ((e > 0) & (hi.wrapping_add(e) > 0)) | ((e < 0) & (lo.wrapping_add(e) < 0));
            }
            if over {
                for k in at {
                    let (e, x) = (w.du[k], w.du[k] as f64);
                    if (e > 0 && self.hi[k] + e > 0) || (e < 0 && self.lo[k] + e < 0) {
                        v -= x * (2.0 * self.s[k] + self.n[k] * x);
                        w.du[k] = 0;
                        w.stamp[k] = w.tick;
                        w.gain[k] = 0;
                        w.rough.push((k as u32, e));
                    }
                }
            }
            even += v;
        }
        let mut change = even as i64;
        for &(k, e) in &w.rough {
            let k = k as usize;
            if self.n[k] > 0.0 || self.hi[k] as i64 + e as i64 + w.gain[k] > 0 {
                change += self.by_cells(&w.shares, &w.f, &mut w.used, k, e) - self.sq[k];
            }
        }
        self.w = w;
        change as f64 / (FP * FP)
    }

    /// Block `k`'s overflow squared after the change, `e` in all its cells and
    /// the shares whose rim it is at, cell by cell.
    fn by_cells(&self, shares: &[Share], f: &[f32], used: &mut [Cells], k: usize, e: i32) -> i64 {
        let (r, c) = (k / self.bw, k % self.bw);
        let mut o = self.past(k, e);
        let mut under = false;
        for h in shares {
            if !holds(&h.q, r, c) || (h.on == 0 && holds(&inner(&h.q), r, c)) {
                continue;
            }
            let (rows, cols) = h.parts(f, r, c);
            if h.on == 0 {
                put(&mut o, rows, cols, h.sign);
                continue;
            }
            if !under {
                under = true;
                used.fill([0; N]);
            }
            for l in (0..self.nl).filter(|l| h.on >> l & 1 == 1) {
                put(&mut used[l], rows, cols, h.sign);
            }
        }
        if under {
            // a cell with other pads on it has other room
            let room = self.room(k, Some(used));
            for ((o, k), room) in o.iter_mut().zip(&self.k[k]).zip(&room) {
                *o += k - room;
            }
        }
        squared(&o)
    }

    /// The change weighed last, made.
    pub fn take(&mut self) {
        let w = std::mem::take(&mut self.w);
        for r in w.span[0]..w.span[1] {
            for k in r * self.bw + w.span[2]..r * self.bw + w.span[3] {
                let e = w.du[k];
                if e == 0 {
                    continue;
                }
                let x = e as f64;
                let v = (x * (2.0 * self.s[k] + self.n[k] * x)) as i64;
                self.even[k] += e;
                self.sq[k] += v;
                self.sum += v;
                self.s[k] += self.n[k] * x;
                if self.n[k] > 0.0 {
                    self.lo[k] += e;
                }
                if self.hi[k] > FAR {
                    self.hi[k] += e;
                }
            }
        }
        for &(k, e) in &w.rough {
            self.even[k as usize] += e;
        }
        for h in &w.shares {
            self.lay(h, &w.f);
        }
        for h in w.shares.iter().filter(|h| h.on != 0) {
            self.room_again(&h.q);
        }
        for &(k, _) in &w.rough {
            self.block(k as usize);
        }
        self.w = w;
    }

    /// Share `h` into the cells: a net's at its rim alone (inside, its blocks'
    /// own number holds it), a pad's into its layers.
    fn lay(&mut self, h: &Share, f: &[f32]) {
        let (t, blocks) = (inner(&h.q), self.sq.len());
        for r in h.q[0]..h.q[1] {
            for c in h.q[2]..h.q[3] {
                let k = r * self.bw + c;
                let (rows, cols) = h.parts(f, r, c);
                if h.on == 0 {
                    if !holds(&t, r, c) {
                        put(&mut self.d[k], rows, cols, h.sign);
                    }
                    continue;
                }
                for l in (0..self.nl).filter(|l| h.on >> l & 1 == 1) {
                    put(&mut self.u[l * blocks + k], rows, cols, h.sign);
                }
            }
        }
    }

    /// What the cells of blocks `q` can carry, from the pads now on them.
    fn room_again(&mut self, q: &Span) {
        for r in q[0]..q[1] {
            for k in r * self.bw + q[2]..r * self.bw + q[3] {
                self.k[k] = self.room(k, None);
            }
        }
    }

    /// The grid anew, of the nets' shares and the pads' copper on their layers.
    pub fn fill(&mut self, shares: impl Iterator<Item = Cover>, pads: impl Iterator<Item = (Cover, u32)>) {
        self.d.fill([0; N]);
        self.u.fill([0; N]);
        self.even.fill(0);
        let mut f = vec![];
        for (c, on) in shares.map(|c| (c, 0)).chain(pads) {
            let h = Share { sign: 1, on, q: c.blocks(), at: 0 };
            f.clear();
            self.spread(&c, &h.q, &mut f);
            self.lay(&h, &f);
            let t = inner(&h.q);
            if on == 0 && t[0] < t[1] && t[2] < t[3] {
                let e = self.whole(&c);
                for r in t[0]..t[1] {
                    self.even[r * self.bw + t[2]..r * self.bw + t[3]].iter_mut().for_each(|d| *d += e);
                }
            }
        }
        self.room_again(&[0, self.sq.len() / self.bw, 0, self.bw]);
        (0..self.sq.len()).for_each(|k| self.block(k));
    }
}

impl Share {
    /// Its rows' and its columns' parts in the block of row `r`, column `c`.
    #[inline]
    fn parts<'a>(&self, f: &'a [f32], r: usize, c: usize) -> (&'a [f32; BL], &'a [f32; BL]) {
        let row = self.at + (r - self.q[0]) * BL;
        let col = self.at + (self.q[1] - self.q[0] + c - self.q[2]) * BL;
        let of = |a: usize| <&[f32; BL]>::try_from(&f[a..a + BL]).expect("eight of them");
        (of(row), of(col))
    }
}

/// What a share puts in each cell of a block, by its rows' and columns' parts.
#[inline]
fn put(o: &mut Cells, rows: &[f32; BL], cols: &[f32; BL], sign: i32) {
    for (o, y) in o.chunks_exact_mut(BL).zip(rows) {
        for (o, x) in o.iter_mut().zip(cols) {
            *o += sign * (y * x + 0.5) as i32;
        }
    }
}

/// The overflow squared of a block's cells, `o` past what each can carry.
#[inline]
fn squared(o: &Cells) -> i64 {
    o.iter().map(|&v| v.max(0) as i64 * v.max(0) as i64).sum()
}
