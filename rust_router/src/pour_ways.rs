//! THE COPPER THAT STANDS IN A POUR, AND THE WAYS ROUND IT, for pour_guard.PourSplitCheck.
//!
//! A track that is laid through a pour may divide it, and the check reads the pour in a window round the track to see it. Mostly the parts are joined round the
//! track, farther off than the window shows, or one of them holds nothing of the net, and the whole board was read to see that. `PourGround.joined` floods the pour
//! from the parts the window shows instead, over cells of 0.05 mm, in two ways. To see two parts joined, a cell counts only where the middle of a disk as broad as
//! the pour's least width has room there and half a cell to spare, so that what the flood joins is joined. To see that a part holds nothing, every cell counts that
//! such a disk may come to at all: what this flood does not reach, the part does not. What neither settles is read as before.
//!
//! `PourCopper` is the copper itself: the tracks, vias and pads of a layer by place, each a rectangle with round corners (a track has no height but its round
//! corners), to which tracks come and from which they go while a pass moves them.

use numpy::PyReadonlyArray2;
use pyo3::prelude::*;
use rustc_hash::FxHashMap;
use std::collections::VecDeque;

/// (mm) the side of a cell of the flood
const STEP: f64 = 0.05;
/// cells along the side of a tile, in which the map is made where the flood comes
const SIDE: usize = 32;
/// (mm) the side of a place of the index
const PLACE: f64 = 2.0;
/// (mm) what the flood keeps to spare, beyond the last digits
const SPARE: f64 = 0.002;
/// of a circle's radius what a polygon of 16 corners in it holds at the least
const INNER: f64 = 0.98;
/// how many cells are flooded at the most, before the question is left to the one who asks
const CELLS: usize = 200_000;
/// ...and of a part that may hold nothing of the net: a pocket is small, and the flood of any other soon meets some
const POCKET: usize = 30_000;

/// A rectangle with round corners: its middle, half its sides less the corners' radius, the cosine and sine of its turn, and that radius
#[derive(Clone, Copy)]
struct Round {
    x: f64,
    y: f64,
    hx: f64,
    hy: f64,
    cos: f64,
    sin: f64,
    r: f64,
}

impl Round {
    fn of(v: &[f64]) -> Round {
        Round { x: v[0], y: v[1], hx: v[2], hy: v[3], cos: v[4], sin: v[5], r: v[6] }
    }

    /// From a point to its edge, below 0 inside
    #[inline]
    fn off(&self, x: f64, y: f64) -> f64 {
        let (dx, dy) = (x - self.x, y - self.y);
        let (u, v) = ((dx * self.cos + dy * self.sin).abs() - self.hx, (dy * self.cos - dx * self.sin).abs() - self.hy);
        (u.max(0.0) * u.max(0.0) + v.max(0.0) * v.max(0.0)).sqrt() + u.max(v).min(0.0) - self.r
    }

    /// half the sides of the box round it
    fn half(&self) -> (f64, f64) {
        (self.hx * self.cos.abs() + self.hy * self.sin.abs() + self.r, self.hx * self.sin.abs() + self.hy * self.cos.abs() + self.r)
    }
}

struct Row {
    its: Round,
    net: i64,
    /// the clearance its net keeps on the layer
    clearance: f64,
    /// the box round a pad with an outline of its own
    box_: bool,
    stands: bool,
}

/// The copper of a layer by place
#[pyclass]
pub struct PourCopper {
    rows: Vec<Row>,
    at: FxHashMap<(i32, i32), Vec<u32>>,
    /// the most a row's box grows by its net's clearance
    most: f64,
}

impl PourCopper {
    fn put(&mut self, its: Round, box_: bool, net: i64, clearance: f64) -> usize {
        let (k, (w, h)) = (self.rows.len(), its.half());
        for i in place(its.x - w)..=place(its.x + w) {
            for j in place(its.y - h)..=place(its.y + h) {
                self.at.entry((i, j)).or_default().push(k as u32);
            }
        }
        self.most = self.most.max(clearance);
        self.rows.push(Row { its, net, clearance, box_, stands: true });
        k
    }

    /// The rows that stand in a box with the clearance round them, rising: those of the net NET and those of `but` left out. A piece keeps the larger of its net's
    /// clearance and `clearance`.
    fn within(&self, net: i64, lo: (f64, f64), hi: (f64, f64), clearance: f64, but: &[usize]) -> Vec<usize> {
        let most = self.most.max(clearance);
        let mut got = Vec::new();
        let mut take = |k: u32| {
            let row = &self.rows[k as usize];
            let (c, (w, h)) = (row.clearance.max(clearance), row.its.half());
            if row.stands && row.net != net && row.its.x - w - c <= hi.0 && row.its.x + w + c >= lo.0 && row.its.y - h - c <= hi.1 && row.its.y + h + c >= lo.1 {
                got.push(k as usize);
            }
        };
        let (i0, i1, j0, j1) = (place(lo.0 - most), place(hi.0 + most), place(lo.1 - most), place(hi.1 + most));
        if (i1 - i0 + 1) as usize * (j1 - j0 + 1) as usize >= self.rows.len() {
            (0..self.rows.len() as u32).for_each(&mut take);
        } else {
            for i in i0..=i1 {
                for j in j0..=j1 {
                    self.at.get(&(i, j)).into_iter().flatten().for_each(|&k| take(k));
                }
            }
        }
        got.sort_unstable();
        got.dedup();
        got.retain(|k| !but.contains(k));
        got
    }
}

fn place(v: f64) -> i32 {
    (v / PLACE).floor() as i32
}

#[pymethods]
impl PourCopper {
    #[new]
    fn new() -> Self {
        PourCopper { rows: vec![], at: FxHashMap::default(), most: 0.0 }
    }

    /// A track, a via or a pad, as `Round` has it (`box_`: no more than the box round it, not 0): its row
    #[allow(clippy::too_many_arguments)]
    fn add(&mut self, net: i64, x: f64, y: f64, hx: f64, hy: f64, cos: f64, sin: f64, r: f64, box_: f64, clearance: f64) -> usize {
        self.put(Round { x, y, hx: hx.max(0.0), hy: hy.max(0.0), cos, sin, r }, box_ != 0.0, net, clearance)
    }

    /// The row `k` stands, or is gone
    fn set(&mut self, k: usize, stands: bool) {
        self.rows[k].stands = stands;
    }

    fn stands(&self, k: usize) -> bool {
        self.rows[k].stands
    }

    /// The rows, rising, that stand in the box with the clearance round them, but those of the net itself and the rows `but`
    fn near(&self, net: i64, x0: f64, y0: f64, x1: f64, y1: f64, clearance: f64, but: Vec<usize>) -> Vec<usize> {
        self.within(net, (x0, y0), (x1, y1), clearance, &but)
    }
}

/// A tile of a flood: how far each cell's middle is from what stands there, and which part has come to it
struct Tile {
    far: Box<[u8; SIDE * SIDE]>,
    label: Box<[u32; SIDE * SIDE]>,
    /// the cells that touch some of the net's own copper
    touches: Box<[bool; SIDE * SIDE]>,
}

/// Rows by tile: where each tile's run begins, and the rows
struct ByTile {
    its: Vec<Round>,
    from: Vec<u32>,
    rows: Vec<u32>,
}

impl ByTile {
    fn at(&self, t: usize) -> &[u32] {
        &self.rows[self.from[t] as usize..self.from[t + 1] as usize]
    }
}

/// What a flood goes round and what it looks for, and the tiles it has come to
struct Flood {
    copper: ByTile,
    own: ByTile,
    /// where copper stood when the piece was filled and stands no longer: ground, whatever the piece says
    gone: ByTile,
    tiles: Vec<Option<Tile>>,
    /// the counts of a cell it may enter
    least: u8,
}

/// One piece of a pour as it was filled, and how far each place in it is from its edge
#[pyclass]
pub struct PourGround {
    x0: f64,
    y0: f64,
    /// tiles along and across
    tx: usize,
    ty: usize,
    /// (mm) the largest distance that is told from a larger one, and what a count in the map stands for
    most: f64,
    unit: f64,
    sides: Vec<(f64, f64, f64, f64)>,
    /// of each tile the sides of the piece that come near it: where its run begins in `near`
    from: Vec<u32>,
    near: Vec<u32>,
    /// a bit for each cell, row by row: is its middle in the piece
    inside: Vec<u64>,
    made: FxHashMap<u32, Box<[u8; SIDE * SIDE]>>,
}

/// Who is joined to whom
struct Joined(Vec<u32>);

impl Joined {
    fn find(&mut self, mut a: u32) -> u32 {
        while self.0[a as usize] != a {
            self.0[a as usize] = self.0[self.0[a as usize] as usize];
            a = self.0[a as usize];
        }
        a
    }

    /// (the root of both, the one that was the other's), None where they were joined
    fn join(&mut self, a: u32, b: u32) -> Option<(u32, u32)> {
        let (a, b) = (self.find(a), self.find(b));
        if a == b {
            return None;
        }
        self.0[b as usize] = a;
        Some((a, b))
    }

    fn all_one(&mut self, its: &[u32]) -> bool {
        its.windows(2).all(|w| self.find(w[0]) == self.find(w[1]))
    }
}

/// The cells of a row whose middles lie in a polygon of these rings, as runs: `cross` is filled with where the row crosses them
fn runs(cross: &mut [f64], x0: f64, n: usize, mut f: impl FnMut(usize, usize)) {
    cross.sort_unstable_by(f64::total_cmp);
    for pair in cross.chunks_exact(2) {
        let a = ((pair[0] - x0) / STEP - 0.5).ceil().max(0.0) as usize;
        let b = ((pair[1] - x0) / STEP - 0.5).floor().min(n as f64 - 1.0);
        if b >= a as f64 {
            f(a, b as usize);
        }
    }
}

/// The rows of cells that a side crosses, and where: a side stands in the rows from its lower end on, and not in that of its upper end
fn crossings(s: &(f64, f64, f64, f64), y0: f64, rows: usize, mut f: impl FnMut(usize, f64)) {
    let &(x1, y1, x2, y2) = s;
    let (lo, hi) = (y1.min(y2), y1.max(y2));
    let (a, b) = (((lo - y0) / STEP - 0.5).ceil().max(0.0), ((hi - y0) / STEP - 0.5).ceil().min(rows as f64));
    for j in a as usize..b.max(0.0) as usize {
        let y = y0 + (j as f64 + 0.5) * STEP;
        if (y1 <= y) != (y2 <= y) {
            f(j, x1 + (y - y1) / (y2 - y1) * (x2 - x1));
        }
    }
}

/// each side of some rings (a ring may say its first corner again at its end)
fn sides_of(rings: &[PyReadonlyArray2<f64>]) -> Vec<(f64, f64, f64, f64)> {
    let mut sides = Vec::new();
    for ring in rings {
        let ring = ring.as_array();
        let n = ring.nrows();
        for k in 0..n {
            let (a, b) = (ring.row(k), ring.row((k + 1) % n));
            if a[0] != b[0] || a[1] != b[1] {
                sides.push((a[0], a[1], b[0], b[1]));
            }
        }
    }
    sides
}

/// rows of `Round`, each `by` broader at its corners
fn rounds(its: &PyReadonlyArray2<f64>, by: f64) -> Vec<Round> {
    its.as_array().rows().into_iter().map(|v| { let its = Round::of(&v.to_vec()); Round { r: its.r + by, ..its } }).collect()
}

impl PourGround {
    /// the tile's cells that a box reaches: columns from, past, rows from, past
    fn reach(&self, t: usize, lo: (f64, f64), hi: (f64, f64)) -> (usize, usize, usize, usize) {
        let (x, y) = (self.x0 + (t % self.tx * SIDE) as f64 * STEP, self.y0 + (t / self.tx * SIDE) as f64 * STEP);
        let cell = |v: f64| v.clamp(0.0, SIDE as f64) as usize;
        (cell(((lo.0 - x) / STEP - 0.5).ceil()), cell(((hi.0 - x) / STEP - 0.5).floor() + 1.0), cell(((lo.1 - y) / STEP - 0.5).ceil()), cell(((hi.1 - y) / STEP - 0.5).floor() + 1.0))
    }

    fn middle(&self, t: usize, i: usize, j: usize) -> (f64, f64) {
        (self.x0 + ((t % self.tx * SIDE + i) as f64 + 0.5) * STEP, self.y0 + ((t / self.tx * SIDE + j) as f64 + 0.5) * STEP)
    }

    /// how many counts a distance is worth at least
    fn counts(&self, d: f64) -> u8 {
        (d / self.unit).clamp(0.0, 255.0) as u8
    }

    /// the cells of a tile whose middles are within `far` of a piece of copper, and how far each is
    fn beside(&self, t: usize, its: &Round, far: f64, mut f: impl FnMut(usize, f64)) {
        let (w, h) = its.half();
        let (i0, i1, j0, j1) = self.reach(t, (its.x - w - far, its.y - h - far), (its.x + w + far, its.y + h + far));
        for j in j0..j1 {
            for i in i0..i1 {
                let (x, y) = self.middle(t, i, j);
                let off = its.off(x, y);
                if off <= far {
                    f(j * SIDE + i, off);
                }
            }
        }
    }

    /// A tile of the piece as it was filled
    fn bare(&mut self, t: usize) -> Box<[u8; SIDE * SIDE]> {
        if let Some(had) = self.made.get(&(t as u32)) {
            return had.clone();
        }
        let mut d2 = vec![f64::INFINITY; SIDE * SIDE];
        for &k in &self.near[self.from[t] as usize..self.from[t + 1] as usize] {
            let (x1, y1, x2, y2) = self.sides[k as usize];
            let (dx, dy) = (x2 - x1, y2 - y1);
            let l2 = dx * dx + dy * dy;
            let (i0, i1, j0, j1) = self.reach(t, (x1.min(x2) - self.most, y1.min(y2) - self.most), (x1.max(x2) + self.most, y1.max(y2) + self.most));
            for j in j0..j1 {
                for i in i0..i1 {
                    let (x, y) = self.middle(t, i, j);
                    let s = (((x - x1) * dx + (y - y1) * dy) / l2).clamp(0.0, 1.0);
                    let (u, v) = (x - x1 - s * dx, y - y1 - s * dy);
                    let at = &mut d2[j * SIDE + i];
                    *at = at.min(u * u + v * v);
                }
            }
        }
        let mut made = Box::new([0u8; SIDE * SIDE]);
        let (wide, first) = (self.tx * SIDE, (t % self.tx * SIDE, t / self.tx * SIDE));
        for j in 0..SIDE {
            for i in 0..SIDE {
                let bit = (first.1 + j) * wide + first.0 + i;
                if self.inside[bit / 64] >> (bit % 64) & 1 == 1 {
                    made[j * SIDE + i] = self.counts(d2[j * SIDE + i].sqrt());
                }
            }
        }
        self.made.insert(t as u32, made.clone());
        made
    }

    /// Pieces of copper by the tiles that they come within `far` of
    fn sorted(&self, its: Vec<Round>, far: f64) -> ByTile {
        let tile = SIDE as f64 * STEP;
        let over = |c: &Round| {
            let ((w, h), at) = (c.half(), |v: f64, n: usize| (v / tile).floor().clamp(-1.0, n as f64) as i64);
            let (a, b) = (at(c.x - w - far - self.x0, self.tx), at(c.x + w + far - self.x0, self.tx));
            let (d, e) = (at(c.y - h - far - self.y0, self.ty), at(c.y + h + far - self.y0, self.ty));
            (a.max(0), b.min(self.tx as i64 - 1), d.max(0), e.min(self.ty as i64 - 1))
        };
        let mut from = vec![0u32; self.tx * self.ty + 1];
        for c in &its {
            let (a, b, d, e) = over(c);
            (d..=e).for_each(|j| (a..=b).for_each(|i| from[j as usize * self.tx + i as usize + 1] += 1));
        }
        for t in 0..self.tx * self.ty {
            from[t + 1] += from[t];
        }
        let (mut at, mut rows) = (from.clone(), vec![0u32; from[self.tx * self.ty] as usize]);
        for (k, c) in its.iter().enumerate() {
            let (a, b, d, e) = over(c);
            for j in d..=e {
                for i in a..=b {
                    let t = j as usize * self.tx + i as usize;
                    rows[at[t] as usize] = k as u32;
                    at[t] += 1;
                }
            }
        }
        ByTile { its, from, rows }
    }

    fn flood(&self, copper: Vec<Round>, own: Vec<Round>, gone: Vec<Round>, least: u8) -> Flood {
        Flood { copper: self.sorted(copper, self.most), own: self.sorted(own, 0.0), gone: self.sorted(gone, self.most), tiles: (0..self.tx * self.ty).map(|_| None).collect(), least }
    }

    /// The tile `t` of a flood, made when it is first come to: the piece less the copper that stands there
    fn tile<'a>(&mut self, flood: &'a mut Flood, t: usize) -> &'a mut Tile {
        if flood.tiles[t].is_none() {
            let (mut far, mut touches) = (self.bare(t), Box::new([false; SIDE * SIDE]));
            for &k in flood.gone.at(t) {
                self.beside(t, &flood.gone.its[k as usize], self.most, |c, _off| far[c] = 255);
            }
            for &k in flood.copper.at(t) {
                self.beside(t, &flood.copper.its[k as usize], self.most, |c, off| far[c] = far[c].min(self.counts(off)));
            }
            for &k in flood.own.at(t) {
                self.beside(t, &flood.own.its[k as usize], 0.0, |c, _off| touches[c] = true);
            }
            flood.tiles[t] = Some(Tile { far, label: Box::new([u32::MAX; SIDE * SIDE]), touches });
        }
        flood.tiles[t].as_mut().unwrap()
    }

    /// The cell beside the cell `c` of the tile `t`, None beyond the map
    #[inline]
    fn step(&self, t: usize, c: usize, di: i32, dj: i32) -> Option<(usize, usize)> {
        let (mut t, mut i, mut j) = (t, (c % SIDE) as i32 + di, (c / SIDE) as i32 + dj);
        if i < 0 {
            if t % self.tx == 0 { return None; }
            (t, i) = (t - 1, SIDE as i32 - 1);
        } else if i == SIDE as i32 {
            if t % self.tx == self.tx - 1 { return None; }
            (t, i) = (t + 1, 0);
        }
        if j < 0 {
            if t < self.tx { return None; }
            (t, j) = (t - self.tx, SIDE as i32 - 1);
        } else if j == SIDE as i32 {
            if t / self.tx == self.ty - 1 { return None; }
            (t, j) = (t + self.tx, 0);
        }
        Some((t, j as usize * SIDE + i as usize))
    }

    /// The cells (tile, cell) whose middles lie in a part of the fill, and that the flood may enter, LABEL put on each
    fn begin(&mut self, flood: &mut Flood, rings: &[PyReadonlyArray2<f64>], label: u32) -> Vec<(u32, u16)> {
        let sides = sides_of(rings);
        let (lo, hi) = sides.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), s| (a.min(s.1), b.max(s.1)));
        let first = ((lo - self.y0) / STEP - 0.5).floor().max(0.0) as usize;
        let rows = (((hi - self.y0) / STEP).ceil().max(0.0) as usize + 1).min(self.ty * SIDE).saturating_sub(first);
        let mut cross = vec![Vec::new(); rows];
        for s in &sides {
            crossings(s, self.y0 + first as f64 * STEP, rows, |j, x| cross[j].push(x));
        }
        let (mut cells, mut out) = (Vec::new(), Vec::new());
        for (j, its) in cross.iter_mut().enumerate() {
            runs(its, self.x0, self.tx * SIDE, |a, b| cells.extend((a..=b).map(|i| (i, first + j))));
        }
        for (i, j) in cells {
            let (t, c, least) = (j / SIDE * self.tx + i / SIDE, j % SIDE * SIDE + i % SIDE, flood.least);
            let tile = self.tile(flood, t);
            if tile.far[c] >= least && tile.label[c] == u32::MAX {
                tile.label[c] = label;
                out.push((t as u32, c as u16));
            }
        }
        out
    }

    /// Whether the part `rings` of the fill, and all that it reaches, touches none of the net's own copper: the flood comes to its end and has met none, or to the
    /// ground of one that was found so `before`
    fn idle(&mut self, flood: &mut Flood, rings: &[PyReadonlyArray2<f64>], label: u32, before: &[u32]) -> bool {
        let mut stack = self.begin(flood, rings, label);
        let (mut seen, least) = (0, flood.least);
        if stack.is_empty() {
            return false;                   // (too narrow for the cells, or on the ground of another: nothing is known of it)
        }
        while let Some((t, c)) = stack.pop() {
            let (t, c) = (t as usize, c as usize);
            seen += 1;
            if flood.tiles[t].as_ref().unwrap().touches[c] || seen > POCKET {
                return false;
            }
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let Some((nt, nc)) = self.step(t, c, di, dj) else { continue };
                let tile = if nt == t { flood.tiles[t].as_mut().unwrap() } else { self.tile(flood, nt) };
                if tile.far[nc] >= least {
                    if tile.label[nc] == u32::MAX {
                        tile.label[nc] = label;
                        stack.push((nt as u32, nc as u16));
                    } else if tile.label[nc] != label {
                        return before.contains(&tile.label[nc]);
                    }
                }
            }
        }
        true
    }
}

#[pymethods]
impl PourGround {
    /// `rings`: the piece's outline and the holes in it; `widest`: the largest radius that is asked about
    #[new]
    fn new(rings: Vec<PyReadonlyArray2<f64>>, widest: f64) -> Self {
        let (sides, most) = (sides_of(&rings), widest + STEP / 2.0 + 2.0 * SPARE);
        let (mut lo, mut hi) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
        for s in &sides {
            lo = (lo.0.min(s.0), lo.1.min(s.1));
            hi = (hi.0.max(s.0), hi.1.max(s.1));
        }
        if sides.is_empty() {
            (lo, hi) = ((0.0, 0.0), (0.0, 0.0));
        }
        let tile = SIDE as f64 * STEP;
        let (tx, ty) = (((hi.0 - lo.0) / tile) as usize + 1, ((hi.1 - lo.1) / tile) as usize + 1);
        let mut ground = PourGround { x0: lo.0, y0: lo.1, tx, ty, most, unit: most / 250.0, sides, from: vec![0; tx * ty + 1], near: vec![], inside: vec![0; (tx * ty * SIDE * SIDE).div_ceil(64)],
                                      made: FxHashMap::default() };
        let (wide, rows) = (tx * SIDE, ty * SIDE);
        let mut cross = vec![Vec::new(); rows];
        for s in &ground.sides {
            crossings(s, lo.1, rows, |j, x| cross[j].push(x));
        }
        for (j, its) in cross.iter_mut().enumerate() {
            runs(its, lo.0, wide, |a, b| (a..=b).for_each(|i| ground.inside[(j * wide + i) / 64] |= 1 << ((j * wide + i) % 64)));
        }
        let over = |s: &(f64, f64, f64, f64)| {
            let at = |v: f64, n: usize| ((v / tile).floor().max(0.0) as usize).min(n - 1);
            (at(s.0.min(s.2) - most - lo.0, tx), at(s.0.max(s.2) + most - lo.0, tx), at(s.1.min(s.3) - most - lo.1, ty), at(s.1.max(s.3) + most - lo.1, ty))
        };
        for s in &ground.sides {
            let (a, b, c, d) = over(s);
            (c..=d).for_each(|j| (a..=b).for_each(|i| ground.from[j * tx + i + 1] += 1));
        }
        for t in 0..tx * ty {
            ground.from[t + 1] += ground.from[t];
        }
        let mut at = ground.from.clone();
        ground.near = vec![0; ground.from[tx * ty] as usize];
        for (k, s) in ground.sides.iter().enumerate() {
            let (a, b, c, d) = over(s);
            for j in c..=d {
                for i in a..=b {
                    ground.near[at[j * tx + i] as usize] = k as u32;
                    at[j * tx + i] += 1;
                }
            }
        }
        ground
    }

    /// Whether what a change divided joins all the same. `parts`: the parts of the fill after it, each its rings; `asks`: groups of them and of the net's own copper
    /// that have to be joined in one, by number: the parts, and after them the `groups` of copper (`own`: its rows as `Round`, `of`: the group of each). Joined are two
    /// that a disk of the radius `half` comes from one to the other in the piece, clear of the copper in `standing` but of the net `net` itself and the rows `but`,
    /// each grown by the larger of its clearance and `clearance`, and of `more`, grown already; a part and the copper it touches; and those of `tied`. Left out is one
    /// of the parts `bare` that, with all it reaches, touches none of the net's copper (`all_own`, each a little broader than it is), at the widest reading: on the
    /// ground of copper that is `gone` too. `touch`: how near to copper the fill touches it.
    #[allow(clippy::too_many_arguments)]
    fn joined(&mut self, half: f64, standing: &PourCopper, net: i64, clearance: f64, but: Vec<usize>, more: PyReadonlyArray2<f64>, parts: Vec<Vec<PyReadonlyArray2<f64>>>,
              own: PyReadonlyArray2<f64>, of: Vec<u32>, groups: usize, tied: Vec<(u32, u32)>, mut asks: Vec<Vec<u32>>, bare: Vec<u32>, all_own: PyReadonlyArray2<f64>,
              gone: PyReadonlyArray2<f64>, touch: f64) -> bool {
        let mut all = Joined((0..(parts.len() + groups) as u32).collect());
        for (a, b) in tied {
            all.join(a, b);
        }
        let room = half + STEP / 2.0 + SPARE;
        if room > self.most {
            return false;
        }
        let (mut copper, mut less) = (rounds(&more, 0.0), rounds(&more, 0.0));
        for k in standing.within(net, (self.x0, self.y0), (self.x0 + (self.tx * SIDE) as f64 * STEP, self.y0 + (self.ty * SIDE) as f64 * STEP), clearance, &but) {
            let row = &standing.rows[k];
            copper.push(Round { r: row.its.r + row.clearance.max(clearance), ..row.its });
            if !row.box_ {
                less.push(copper[copper.len() - 1]);
            }
        }
        if !bare.is_empty() && !asks.iter().all(|its| all.all_one(its)) {
            // (a disk's middle is within half a cell's diagonal of the middle of a cell; and round copper is a polygon within the true circle to the one who asks)
            let slack = STEP * std::f64::consts::FRAC_1_SQRT_2 + SPARE;
            less.iter_mut().for_each(|c| c.r *= INNER);
            let mut flood = self.flood(less, rounds(&all_own, half + touch + slack), rounds(&gone, 0.0), ((half - slack).max(0.0) / self.unit) as u8);
            flood.least = flood.least.max(1);
            let mut idle: Vec<u32> = Vec::new();
            for k in bare {
                if self.idle(&mut flood, &parts[k as usize], k, &idle) {
                    idle.push(k);
                }
            }
            asks.iter_mut().for_each(|its| its.retain(|k| !idle.contains(k)));
        }
        let done = |all: &mut Joined| asks.iter().all(|its| all.all_one(its));
        if done(&mut all) {
            return true;
        }
        let mut flood = self.flood(copper, rounds(&own, half), vec![], (room / self.unit).ceil() as u8);
        let mut live: Vec<usize> = vec![0; all.0.len()];
        let mut groups_in = vec![false; all.0.len()];
        for k in parts.len()..all.0.len() {
            groups_in[all.find(k as u32) as usize] = true;
        }
        // a part whose flood has come to its end, and which holds none of the net's copper, is joined to nothing more
        let over = |all: &mut Joined, root: u32| asks.iter().any(|its| its.iter().any(|&k| all.find(k) == root) && its.iter().any(|&k| all.find(k) != root));
        let (mut queue, mut seen): (VecDeque<(u32, u16)>, usize) = (VecDeque::new(), 0);
        for (k, rings) in parts.iter().enumerate() {
            let root = all.find(k as u32);
            let cells = self.begin(&mut flood, rings, root);
            live[root as usize] += cells.len();
            queue.extend(cells);
        }
        for k in 0..parts.len() as u32 {
            let root = all.find(k);
            if live[root as usize] == 0 && !groups_in[root as usize] && over(&mut all, root) {
                return false;
            }
        }
        while let Some((t, c)) = queue.pop_front() {
            let (t, c) = (t as usize, c as usize);
            let tile = flood.tiles[t].as_ref().unwrap();
            let mut mine = all.find(tile.label[c]);
            live[mine as usize] -= 1;
            seen += 1;
            let mut met: Vec<u32> = Vec::new();
            if tile.touches[c] {
                let (x, y) = self.middle(t, c % SIDE, c / SIDE);
                met.extend(flood.own.at(t).iter().filter(|&&k| flood.own.its[k as usize].off(x, y) <= 0.0).map(|&k| parts.len() as u32 + of[k as usize]));
            }
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let Some((nt, nc)) = self.step(t, c, di, dj) else { continue };
                let least = flood.least;
                let tile = if nt == t { flood.tiles[t].as_mut().unwrap() } else { self.tile(&mut flood, nt) };
                if tile.far[nc] < least {
                    continue;
                }
                if tile.label[nc] == u32::MAX {
                    tile.label[nc] = mine;
                    queue.push_back((nt as u32, nc as u16));
                    live[mine as usize] += 1;
                } else if tile.label[nc] != mine {
                    met.push(tile.label[nc]);
                }
            }
            for its in met {
                if let Some((a, b)) = all.join(mine, its) {
                    live[a as usize] += live[b as usize];
                    groups_in[a as usize] |= groups_in[b as usize];
                    mine = a;
                    if done(&mut all) {
                        return true;
                    }
                }
            }
            if seen > CELLS || live[mine as usize] == 0 && !groups_in[mine as usize] && over(&mut all, mine) {
                return false;
            }
        }
        false
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PourCopper>()?;
    m.add_class::<PourGround>()?;
    Ok(())
}
