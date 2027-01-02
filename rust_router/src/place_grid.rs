//! The grid of routing demand of a placement (place_model.rs): what each cell
//! carries, what it can carry beside the pads in it, and the overflow squared,
//! all in whole numbers, so that what a move adds and another takes away leaves
//! nothing behind.
//!
//! A net's length is spread evenly over its box. So of the blocks of `BL` x `BL`
//! cells a move touches, one wholly inside a share changes by one and the same
//! number in all its cells, and is reckoned from five numbers kept for it. Only
//! the blocks at a share's rim, under a moved pad or with a cell that crosses the
//! line are gone through cell by cell.

type R4 = [f64; 4];

/// Cells a side of a block.
const BL: usize = 8;
/// The whole numbers' unit.
const FP: f64 = 1048576.0;
/// Far below the line: a cell past the board's edge.
const FAR: i32 = i32::MIN / 2;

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
    c: Cover,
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
    used: Vec<i32>,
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
    /// the track asked for in a cell: its own number and its block's; the pads'
    /// copper on each layer; the track it can carry beside that
    d: Vec<i32>,
    even: Vec<i32>,
    u: Vec<i32>,
    k: Vec<i32>,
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
            d: vec![0; nx * ny],
            even: vec![0; b],
            u: vec![0; nx * ny * nl],
            k: vec![0; nx * ny],
            n: vec![0.0; b],
            s: vec![0.0; b],
            lo: vec![i32::MAX; b],
            hi: vec![FAR; b],
            sq: vec![0; b],
            sum: 0,
            w: Change { du: vec![0; b], gain: vec![0; b], stamp: vec![0; b], used: vec![0; nl * BL * BL], ..Default::default() },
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

    /// Each row's part of `c`'s box times its density, then each column's, added
    /// to `f`; those between the first and the last are whole.
    fn spread(&self, c: &Cover, f: &mut Vec<f32>) {
        let part = |k: u32, first: u32, last: u32, o: f64, lo: f64, hi: f64| {
            if first < k && k < last {
                return self.cell;
            }
            let a = o + self.cell * k as f64;
            ((a + self.cell).min(hi) - a.max(lo)).max(0.0)
        };
        f.extend((c.i0..c.i1).map(|i| (part(i, c.i0, c.i1 - 1, self.y0, c.b[1], c.b[3]) * c.s * FP) as f32));
        f.extend((c.j0..c.j1).map(|j| part(j, c.j0, c.j1 - 1, self.x0, c.b[0], c.b[2]) as f32));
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

    /// The track a cell can carry with its pads' copper `used` on each layer.
    #[inline]
    fn room(&self, used: impl Iterator<Item = i32>) -> i32 {
        let cell = (self.cell * self.cell * FP) as i32;
        let left: i64 = used.map(|u| (cell - u).max(0) as i64).sum();
        (left as f64 / self.pitch) as i32
    }

    /// By how much each cell of block `b` is past what it can carry, below 0
    /// where it is not.
    #[inline]
    fn past(&self, b: usize) -> [i32; BL * BL] {
        let mut o = [FAR; BL * BL];
        let (bi, j0) = (b / self.bw, (b % self.bw) * BL);
        let (w, e) = (BL.min(self.nx - j0), self.even[b]);
        for (i, o) in o.chunks_exact_mut(BL).enumerate().take(self.ny - bi * BL) {
            let row = (bi * BL + i) * self.nx + j0;
            for ((o, d), k) in o.iter_mut().zip(&self.d[row..row + w]).zip(&self.k[row..row + w]) {
                *o = d + e - k;
            }
        }
        o
    }

    /// Block `b`'s numbers from its cells.
    fn block(&mut self, b: usize) {
        let o = self.past(b);
        let (mut n, mut s, mut lo, mut hi) = (0i32, 0i64, i32::MAX, FAR);
        for &v in &o {
            let over = v > 0;
            n += over as i32;
            s += v.max(0) as i64;
            lo = lo.min(if over { v } else { i32::MAX });
            hi = hi.max(if over { FAR } else { v });
        }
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
        w.shares.push(Share { c: *c, sign, on, q, at: w.f.len() });
        self.spread(c, &mut w.f);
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
    fn by_cells(&self, shares: &[Share], f: &[f32], used: &mut [i32], k: usize, e: i32) -> i64 {
        let (r, c) = (k / self.bw, k % self.bw);
        let (i0, j0) = (r * BL, c * BL);
        let (i1, j1) = ((i0 + BL).min(self.ny), (j0 + BL).min(self.nx));
        let mut o = self.past(k);
        o.iter_mut().for_each(|v| *v += e);
        let mut under = false;
        for h in shares {
            if !holds(&h.q, r, c) || (h.on == 0 && holds(&inner(&h.q), r, c)) {
                continue;
            }
            let b = &h.c;
            let (r0, r1) = (i0.max(b.i0 as usize), i1.min(b.i1 as usize));
            let (c0, c1) = (j0.max(b.j0 as usize), j1.min(b.j1 as usize));
            let cols = h.at + (b.i1 - b.i0) as usize;
            let xs = &f[cols + c0 - b.j0 as usize..cols + c1 - b.j0 as usize];
            let rows = &f[h.at + r0 - b.i0 as usize..h.at + r1 - b.i0 as usize];
            if h.on == 0 {
                for (i, &y) in (r0 - i0..).zip(rows) {
                    for (v, &x) in o[i * BL + c0 - j0..].iter_mut().zip(xs) {
                        *v += h.sign * (y * x + 0.5) as i32;
                    }
                }
                continue;
            }
            if !under {
                under = true;
                used.fill(0);
            }
            for l in (0..self.nl).filter(|l| h.on >> l & 1 == 1) {
                for (i, &y) in (r0 - i0..).zip(rows) {
                    for (v, &x) in used[l * BL * BL + i * BL + c0 - j0..].iter_mut().zip(xs) {
                        *v += h.sign * (y * x + 0.5) as i32;
                    }
                }
            }
        }
        if under {
            // a cell with other pads on it has other room
            let size = self.nx * self.ny;
            for i in i0..i1 {
                for j in j0..j1 {
                    let (at, n) = (i * self.nx + j, (i - i0) * BL + j - j0);
                    if (0..self.nl).any(|l| used[l * BL * BL + n] != 0) {
                        let room = self.room((0..self.nl).map(|l| self.u[l * size + at] + used[l * BL * BL + n]));
                        o[n] += self.k[at] - room;
                    }
                }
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
        self.room_again(w.shares.iter().filter(|h| h.on != 0).map(|h| &h.c));
        for &(k, _) in &w.rough {
            self.block(k as usize);
        }
        self.w = w;
    }

    /// Share `h` into the cells: a net's at its rim alone (inside, its blocks'
    /// own number holds it), a pad's into its layers.
    fn lay(&mut self, h: &Share, f: &[f32]) {
        let c = &h.c;
        let (rows, cols) = f[h.at..h.at + (c.i1 - c.i0 + c.j1 - c.j0) as usize].split_at((c.i1 - c.i0) as usize);
        let (j0, j1) = (c.j0 as usize, c.j1 as usize);
        if h.on != 0 {
            for l in (0..self.nl).filter(|l| h.on >> l & 1 == 1) {
                for (i, &y) in (c.i0 as usize..).zip(rows) {
                    let row = (l * self.ny + i) * self.nx;
                    for (d, &x) in self.u[row + j0..row + j1].iter_mut().zip(cols) {
                        *d += h.sign * (y * x + 0.5) as i32;
                    }
                }
            }
            return;
        }
        let t = inner(&h.q);
        let whole = t[0] < t[1] && t[2] < t[3];
        for (i, &y) in (c.i0 as usize..).zip(rows) {
            let row = i * self.nx;
            let mut put = |a: usize, z: usize| {
                for (d, &x) in self.d[row + a..row + z].iter_mut().zip(&cols[a - j0..z - j0]) {
                    *d += h.sign * (y * x + 0.5) as i32;
                }
            };
            if whole && t[0] * BL <= i && i < t[1] * BL {
                put(j0, t[2] * BL);
                put(t[3] * BL, j1);
            } else {
                put(j0, j1);
            }
        }
    }

    /// What the cells of `covers` can carry, from the pads now on them.
    fn room_again<'a>(&mut self, covers: impl Iterator<Item = &'a Cover>) {
        let size = self.nx * self.ny;
        for c in covers {
            for i in c.i0 as usize..c.i1 as usize {
                for j in c.j0 as usize..c.j1 as usize {
                    let at = i * self.nx + j;
                    self.k[at] = self.room((0..self.nl).map(|l| self.u[l * size + at]));
                }
            }
        }
    }

    /// The grid anew, of the nets' shares and the pads' copper on their layers.
    pub fn fill(&mut self, shares: impl Iterator<Item = Cover>, pads: impl Iterator<Item = (Cover, u32)>) {
        for v in [&mut self.d, &mut self.u, &mut self.even] {
            v.fill(0);
        }
        let mut f = vec![];
        for (c, on) in shares.map(|c| (c, 0)).chain(pads) {
            f.clear();
            self.spread(&c, &mut f);
            let h = Share { c, sign: 1, on, q: c.blocks(), at: 0 };
            self.lay(&h, &f);
            let t = inner(&h.q);
            if on == 0 && t[0] < t[1] && t[2] < t[3] {
                let e = self.whole(&c);
                for r in t[0]..t[1] {
                    self.even[r * self.bw + t[2]..r * self.bw + t[3]].iter_mut().for_each(|d| *d += e);
                }
            }
        }
        let all = Cover { i0: 0, i1: self.ny as u32, j0: 0, j1: self.nx as u32, ..Default::default() };
        self.room_again(std::iter::once(&all));
        (0..self.sq.len()).for_each(|k| self.block(k));
    }
}

/// The overflow squared of a block's cells, `o` past what each can carry.
#[inline]
fn squared(o: &[i32; BL * BL]) -> i64 {
    o.iter().map(|&v| v.max(0) as i64 * v.max(0) as i64).sum()
}
