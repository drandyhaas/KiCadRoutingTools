//! The search of the routes planned together (py_router/plan_together.py, plan_routes -> search_leg).
//!
//! One net's way over the board's cells, layer by layer, from any cell of its own copper to any cell of the pads it
//! has yet to reach: eight moves a layer (a diagonal only between two cells free to the net), each paying its length
//! times its layer's cost, times (1 + the cell's history), times (1 + PF x the other nets' ways standing on the
//! cell); a change of layer where a via fits, paying the via's cost times (1 + the site's history) times (1 + PF x
//! the other ways within the via's reach). The estimate to go is the octile distance to the nearest pad.
//!
//! EXACT: every cost is formed from the same operations in the same order as the Python, so the same doubles; what is
//! taken out next is the least (estimate, cost, cell) as Python's heapq gives it, so the same cells are expanded in
//! the same order and the same way comes back.
//!
//! `plain` is that search as written. Its estimate knows an empty board's prices alone, and on a crowded one the ground
//! round the pads is dear: it asks every cell round the sources, the whole window often, before it pays for the last mm;
//! and for a net shut in at its pads it does so again at every step of the ladder. `quick` is what runs:
//! 1. A way found within SOON cells is found as `plain` finds it (`along`).
//! 2. WHAT THE LEAST WAY COSTS is asked from the sources and from the targets (`both`), of the side at a time that has less
//!    to ask before it is through. It is through when no cell is left that a way for no more than the least known can lead
//!    through; the other side then asks those cells alone that the first has left a way through. A net shut in at either end
//!    is known to have no way as soon as the pocket there is asked out.
//! 3. THE WAY is then found as `plain` finds it (`along` once more), the cells left out through which every way costs more
//!    than that least and a hair: a few cells beside the way itself.
//!
//! WHY IT IS THE SAME WAY. A cell is left out where its cost and what it has to go from there are more than `cut`. A cell
//! that is kept was come to, at the cost that keeps it, from one that is kept as well, so every cost up to `cut` stands as
//! `plain` has it; and what `plain` takes out next is the least that waits, so of the cells kept it takes the same ones in
//! the same order, whatever it takes in between, up to the target. The costs of the two sides are the same prices added in
//! another order: `cut` is a HAIR more than their least for it. That holds for as long as nothing taken out has an
//! estimate over `cut` -- on ground cheaper than an empty board's (`least`) an estimate can be more than the way costs --:
//! where something has, the whole is asked again with a greater `cut`.
//!
//! LAID OUT FOR SPEED. The ground is read a tile at a time, when the search first comes to it: a byte a cell says whether the
//! net may enter it, whether it is free or the net's own, whether it has a price of its own. The tables hold those tiles
//! alone. The two sides' queues stand in bands of the estimate, a band's cells taken as they come: no order within it is
//! needed for what a way costs. Not asked is what cannot gain: the neighbours the cell before has reached at no more cost,
//! and a via at a place already left by one from another layer at no more.
//!
//! What `quick` does not take on -- a pad outside the search's box, a board open to its very rim, prices of nothing or
//! less, via offsets -- `plain` does.

use numpy::PyReadonlyArray1;
use pyo3::prelude::*;
use rustc_hash::{FxHashMap, FxHashSet};
use std::cell::RefCell;
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

#[derive(Clone, Copy)]
struct Entry {
    f: f64,
    g: f64,
    u: i64,
}

impl PartialEq for Entry {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Entry {
    // reversed: BinaryHeap is a max-heap, the search pops the least (f, g, cell) as Python's heapq does
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.partial_cmp(&self.f)
            .unwrap_or(Ordering::Equal)
            .then_with(|| o.g.partial_cmp(&self.g).unwrap_or(Ordering::Equal))
            .then_with(|| o.u.cmp(&self.u))
    }
}

/// THE COSTS FOUND SO FAR and each cell's way in (the search's `g` and `par`): arrays over a box of the board -- the
/// window and the cells beside it, every layer -- and a map for any cell outside it. A cell outside the window's box
/// and not beside it is never stepped to (every step lands on a cell inside the window, `inz`), so outside the box
/// stand only sources and the vias they change layer by.
struct Costs {
    i0: i64,
    j0: i64,
    bw: i64,
    bh: i64,
    m: i64,
    n: i64,
    w: i64,
    g: Vec<f64>,
    // (0: no cost yet; u32::MAX: a source, no way in; else the box index of the cell it came from, plus one)
    from: Vec<u32>,
    far: FxHashMap<i64, (f64, i64)>,
}

impl Costs {
    fn new(win: Option<(i64, i64, i64, i64)>, w: i64, n: i64, nl: i64) -> Costs {
        let hgt = n / w;
        let (wi0, wj0, wi1, wj1) = win.unwrap_or((0, 0, w - 1, hgt - 1));
        let (i0, j0) = ((wi0 - 1).max(0), (wj0 - 1).max(0));
        let (i1, j1) = ((wi1 + 1).min(w - 1), (wj1 + 1).min(hgt - 1));
        let (bw, bh) = ((i1 - i0 + 1).max(0), (j1 - j0 + 1).max(0));
        let m = bw * bh;
        let cells = (m * nl) as usize;
        Costs { i0, j0, bw, bh, m, n, w, g: vec![0.0; cells], from: vec![0; cells], far: FxHashMap::default() }
    }

    #[inline]
    fn at(&self, u: i64) -> Option<usize> {
        let (li, idx) = (u / self.n, u % self.n);
        let (j, i) = (idx / self.w - self.j0, idx % self.w - self.i0);
        if i < 0 || j < 0 || i >= self.bw || j >= self.bh {
            return None;
        }
        Some((li * self.m + j * self.bw + i) as usize)
    }

    #[inline]
    fn cell(&self, k: usize) -> i64 {
        let k = k as i64;
        let (li, r) = (k / self.m, k % self.m);
        li * self.n + (r / self.bw + self.j0) * self.w + (r % self.bw + self.i0)
    }

    #[inline]
    fn g(&self, u: i64) -> f64 {
        match self.at(u) {
            Some(k) if self.from[k] != 0 => self.g[k],
            Some(_) => f64::INFINITY,
            None => self.far.get(&u).map_or(f64::INFINITY, |e| e.0),
        }
    }

    #[inline]
    fn set(&mut self, u: i64, gv: f64, p: Option<i64>) {
        match self.at(u) {
            Some(k) => {
                self.g[k] = gv;
                self.from[k] = match p.map(|q| self.at(q)) {
                    None => u32::MAX,
                    Some(Some(kq)) => kq as u32 + 1,
                    // (a way in from a cell outside the box: kept in the map, as that cell is)
                    Some(None) => {
                        self.far.insert(u, (gv, p.unwrap()));
                        u32::MAX - 1
                    }
                };
            }
            None => {
                self.far.insert(u, (gv, p.unwrap_or(-1)));
            }
        }
    }

    #[inline]
    fn par(&self, u: i64) -> Option<i64> {
        match self.at(u) {
            Some(k) => match self.from[k] {
                0 | u32::MAX => None,
                f if f == u32::MAX - 1 => self.far.get(&u).map(|e| e.1),
                f => Some(self.cell(f as usize - 1)),
            },
            None => self.far.get(&u).and_then(|e| if e.1 < 0 { None } else { Some(e.1) }),
        }
    }
}

/// WHAT A SEARCH IS ASKED: plan_search's arguments.
struct Ask<'a> {
    own: &'a [i32],
    vown: &'a [i32],
    used: &'a [i32],
    vused: &'a [i32],
    hist: &'a [f64],
    vhist: &'a [f64],
    inz: &'a [u8],
    lc: &'a [f64],
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: &'a [i64],
    targets: &'a [i64],
    txy: &'a [(i64, i64)],
    win: (i64, i64, i64, i64),
    room: Option<Dear<'a>>,
    tight: Option<Tight<'a>>,
    small: Option<Small<'a>>,
    /// no history in the window is below this
    least: f64,
}

/// THE ROOM OF WIDE NETS: a step on a cell some of it lies on costs `neck` more of a step, a via at a place of it `via_neck`
struct Dear<'a> {
    cells: &'a [i32],
    neck: f64,
    places: &'a [i32],
    via_neck: f64,
}

/// A NET OF A WIDTH OF ITS OWN: a step costs `neck` more where that width has no room -- `near` a wall, on ground another
/// net's copper keeps (`theirs`), or as near to another's way or room, within the window, as a row of `reach` says
struct Tight<'a> {
    near: &'a [bool],
    theirs: &'a [i32],
    reach: Vec<i64>,
}

/// THE FLOOR'S VIA BESIDE THE RUN'S: each place at the cheaper of the two, the run's where it fits (`own`), the other for
/// `more` of a via more, each at the price of the ways in its own reach (`used`: the other's)
struct Small<'a> {
    own: &'a [i32],
    used: &'a [i32],
    more: f64,
}

impl Ask<'_> {
    /// Which cells of a layer's rectangle (board rows j0..j1, columns i0..i1) are dear to the net: a byte each, row by row
    fn dear(&self, li: usize, (j0, j1): (i64, i64), (i0, i1): (i64, i64), out: &mut Vec<bool>, far: &mut Vec<u8>) {
        out.clear();
        let (wide, n) = ((i1 - i0) as usize, self.inz.len());
        let Some(room) = &self.room else {
            out.resize(wide * (j1 - j0) as usize, false);
            return;
        };
        let at = |j: i64, i: i64| li * n + (j * self.w + i) as usize;
        let Some(t) = &self.tight else {
            for j in j0..j1 {
                out.extend(room.cells[at(j, i0)..at(j, i0) + wide].iter().map(|&x| x > 0));
            }
            return;
        };
        // (how far along its row each cell has another's way or room, as far as the reach goes: of the window alone)
        let k = t.reach.len() as i64 - 1;
        let (wi0, wj0, wi1, wj1) = self.win;
        let (y0, y1) = ((j0 - k).max(wj0), (j1 + k).min(wj1 + 1));
        let (x0, x1) = ((i0 - k).max(wi0), (i1 + k).min(wi1 + 1));
        far.clear();
        far.resize(wide * (y1 - y0).max(0) as usize, u8::MAX);
        for y in y0..y1 {
            let row = &mut far[(y - y0) as usize * wide..][..wide];
            let taken = |x: i64| room.cells[at(y, x)] > 0 || self.used[at(y, x)] > 0;
            let mut last = i64::MIN / 2;
            for x in x0..x1 {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    row[(x - i0) as usize] = (x - last).min(255) as u8;
                }
            }
            last = i64::MAX / 2;
            for x in (x0..x1).rev() {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    let d = &mut row[(x - i0) as usize];
                    *d = (*d).min((last - x).min(255) as u8);
                }
            }
        }
        for j in j0..j1 {
            let a = at(j, i0);
            let from = out.len();
            out.extend((a..a + wide).map(|v| t.near[v] || t.theirs[v] != 0 && t.theirs[v] != self.nid));
            for y in (j - k).max(y0)..(j + k + 1).min(y1) {
                let r = t.reach[(y - j).unsigned_abs() as usize].min(254) as u8;
                for (o, &d) in out[from..].iter_mut().zip(&far[(y - y0) as usize * wide..][..wide]) {
                    *o |= d <= r;
                }
            }
        }
    }

    /// what a via at a place costs the net, `beside` the other ways within its reach
    #[inline]
    fn via_price(&self, idx: usize, beside: i64) -> f64 {
        let v = self.vhist[idx] + self.room.as_ref().map_or(0.0, |r| if r.places[idx] > 0 { r.via_neck } else { 0.0 });
        let Some(s) = &self.small else {
            return self.via_cost * (1.0 + v) * (1.0 + self.pf * (beside as f64));
        };
        let run = if s.own[idx] == 0 || s.own[idx] == self.nid { (1.0 + v) * (1.0 + self.pf * (beside as f64)) } else { f64::INFINITY };
        let less = (1.0 + v + s.more) * (1.0 + self.pf * (s.used[idx] as f64));
        self.via_cost * (1.0 + (run.min(less) - 1.0))
    }
}

/// The search as written (the module's text): one heap, every table read where it is asked.
fn plain(ask: &Ask, v_off: &[i64]) -> Option<Vec<i64>> {
    let Ask { own, vown, used, vused, hist, inz, lc, w, nid, h, cmin, pf, sources, targets, txy, win, .. } = *ask;
    let (wi0, wj0, wi1, wj1) = win;
    let (mut dear, mut far) = (Vec::new(), Vec::new());
    let n = inz.len() as i64;
    let nl = lc.len() as i64;
    let total = n * nl;
    let sq2 = std::f64::consts::SQRT_2;
    let tgt: FxHashSet<i64> = targets.iter().copied().collect();
    let hf = |idx: i64| -> f64 {
        let (j, i) = (idx / w, idx % w);
        let mut d = 1.0e9_f64;
        for &(ti, tj) in txy {
            let (di, dj) = ((ti - i).abs(), (tj - j).abs());
            let e = (di.max(dj) as f64) + (sq2 - 1.0) * (di.min(dj) as f64);
            if e < d {
                d = e;
            }
        }
        d * h * cmin
    };
    // (the step, its length, the two cells a diagonal passes between)
    let moves: [(i64, f64, i64, i64); 8] = [
        (1, h, 0, 0),
        (-1, h, 0, 0),
        (w, h, 0, 0),
        (-w, h, 0, 0),
        (w + 1, h * sq2, 1, w),
        (w - 1, h * sq2, -1, w),
        (-w + 1, h * sq2, 1, -w),
        (-w - 1, h * sq2, -1, -w),
    ];
    let free = |o: i32| o == 0 || o == nid;
    let mut tab = Costs::new(Some(win), w, n, nl);
    let mut heap = BinaryHeap::new();
    for &u in sources {
        if u < 0 || u >= total {
            continue;
        }
        tab.set(u, 0.0, None);
        heap.push(Entry { f: hf(u % n), g: 0.0, u });
    }
    let mut best = f64::INFINITY;
    let mut best_end: Option<i64> = None;
    while let Some(Entry { f, g: gu, u }) = heap.pop() {
        if f >= best {
            break;
        }
        if gu > tab.g(u) {
            continue;
        }
        if tgt.contains(&u) {
            best = gu;
            best_end = Some(u);
            continue;
        }
        let (li, idx) = (u / n, u % n);
        let lcu = lc[li as usize];
        for &(d, sl, o1, o2) in &moves {
            let v = u + d;
            let vi = idx + d;
            if vi < 0 || vi >= n {
                continue;
            }
            let o = own[v as usize];
            if !free(o) && !tgt.contains(&v) {
                continue;
            }
            if o1 != 0 {
                let (a, b) = (idx + o1, idx + o2);
                if a < 0 || a >= n || b < 0 || b >= n {
                    continue;
                }
                if !free(own[(u + o1) as usize]) || !free(own[(u + o2) as usize]) {
                    continue;
                }
            }
            let (j, i) = (vi / w, vi % w);
            if inz[vi as usize] == 0 || i < wi0 || i > wi1 || j < wj0 || j > wj1 {
                continue;
            }
            ask.dear(li as usize, (j, j + 1), (i, i + 1), &mut dear, &mut far);
            let neck = if dear[0] { ask.room.as_ref().unwrap().neck } else { 0.0 };
            let gv = gu + sl * lcu * (1.0 + (hist[v as usize] + neck)) * (1.0 + pf * (used[v as usize] as f64));
            if gv < tab.g(v) {
                tab.set(v, gv, Some(u));
                heap.push(Entry { f: gv + hf(vi), g: gv, u: v });
            }
        }
        if free(vown[idx as usize]) {
            let mut share: i64 = 0;
            if pf != 0.0 {
                for k in 0..nl {
                    for &o in v_off {
                        let c = k * n + idx + o;
                        if c >= 0 && c < total {
                            share += used[c as usize] as i64;
                        }
                    }
                }
                share += vused[idx as usize] as i64;
            }
            let gv = gu + ask.via_price(idx as usize, share);
            let hv = hf(idx);
            for k in 0..nl {
                if k == li || lc[k as usize] <= 0.0 {
                    continue;
                }
                let v = k * n + idx;
                if gv < tab.g(v) && free(own[v as usize]) {
                    tab.set(v, gv, Some(u));
                    heap.push(Entry { f: gv + hv, g: gv, u: v });
                }
            }
        }
    }
    let end = match best_end {
        Some(e) => e,
        None => return None,
    };
    let mut path = vec![end];
    let mut u = end;
    while let Some(p) = tab.par(u) {
        path.push(p);
        u = p;
    }
    path.reverse();
    Some(path)
}

/// AN ENTRY OF THE QUEUE of the search as written: ordered by its estimate, then its cost, then its cell. (Costs and estimates
/// are never negative, so their bits are ordered as they are)
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Next {
    f: u64,
    g: u64,
    u: u64,
}

/// WHERE A CELL LIES in the box -- its layer, row and column -- in one number, ordered as the board's own numbers
#[inline(always)]
fn pack((li, j, i): (i64, i64, i64)) -> u64 {
    (li as u64) << 48 | (j as u64) << 24 | i as u64
}

#[inline(always)]
fn unpack(u: u64) -> (i64, i64, i64) {
    ((u >> 48) as i64, (u >> 24 & 0xffffff) as i64, (u & 0xffffff) as i64)
}

/// an entry of a side's queue: a cell, and what its way cost when it was put there (more than the cell's cost: out of date)
#[derive(Clone, Copy, Default)]
struct Late {
    c: f64,
    u: u64,
}

const NIL: u32 = u32::MAX;

/// a band's entries stand in blocks of the one pool, the last block first: a search holds what it has pushed and no more
struct Block {
    e: [Late; 31],
    n: u32,
    before: u32,
}

/// THE QUEUE OF A SIDE, in bands of the estimate: a band's cells are taken as they come. What lies past the last band waits, the least
/// first, until the bands are laid out from there: a price can be a million steps, that of ground a way may not take
#[derive(Default)]
struct Bands {
    head: Vec<u32>,
    pool: Vec<Block>,
    spare: Vec<u32>,
    past: BinaryHeap<Reverse<Next>>,
    last: usize,
    now: usize,
    held: usize,
    from: f64,
    per: f64,
}

impl Bands {
    const MANY: usize = 1 << 14;
    /// bands to the least price of a step
    const FINE: f64 = 4.0;

    /// empty, for estimates of `from` and more; `step`: the least price of a step
    fn start(&mut self, from: f64, step: f64) {
        if self.head.is_empty() {
            self.head = vec![NIL; Self::MANY];
        }
        self.head[..=self.last].fill(NIL);
        self.pool.clear();
        self.spare.clear();
        self.past.clear();
        (self.last, self.now, self.held) = (0, 0, 0);
        (self.from, self.per) = (from, Self::FINE / step);
    }

    #[inline(always)]
    fn push(&mut self, f: f64, e: Late) {
        self.held += 1;
        let b = (((f - self.from) * self.per) as usize).max(self.now);
        if b >= Self::MANY {
            self.past.push(Reverse(Next { f: f.to_bits(), g: e.c.to_bits(), u: e.u }));
            return;
        }
        let mut at = self.head[b];
        if at == NIL || self.pool[at as usize].n == 31 {
            let before = at;
            at = match self.spare.pop() {
                Some(s) => {
                    (self.pool[s as usize].n, self.pool[s as usize].before) = (0, before);
                    s
                }
                None => {
                    self.pool.push(Block { e: [Late::default(); 31], n: 0, before });
                    self.pool.len() as u32 - 1
                }
            };
            self.head[b] = at;
            self.last = self.last.max(b);
        }
        let k = &mut self.pool[at as usize];
        k.e[k.n as usize] = e;
        k.n += 1;
    }

    /// an entry of the band being worked on
    #[inline(always)]
    fn take(&mut self) -> Option<Late> {
        let at = self.head[self.now];
        if at == NIL {
            return None;
        }
        let k = &mut self.pool[at as usize];
        k.n -= 1;
        self.held -= 1;
        let e = k.e[k.n as usize];
        if k.n == 0 {
            self.head[self.now] = k.before;
            self.spare.push(at);
        }
        Some(e)
    }

    /// on to the next band that holds anything -> the least estimate of its entries; None: nothing is held
    fn next(&mut self) -> Option<f64> {
        while self.now < self.last && self.head[self.now] == NIL {
            self.now += 1;
        }
        if self.head[self.now] == NIL {
            // (the bands laid out anew, from the least of what lies past them)
            self.from = f64::from_bits(self.past.peek()?.0.f);
            (self.last, self.now) = (0, 0);
            while let Some(&Reverse(e)) = self.past.peek() {
                if (f64::from_bits(e.f) - self.from) * self.per >= Self::MANY as f64 {
                    break;
                }
                self.past.pop();
                self.held -= 1;
                self.push(f64::from_bits(e.f), Late { c: f64::from_bits(e.g), u: e.u });
            }
        }
        Some(self.from + self.now as f64 / self.per)
    }
}

// a cell's byte: a step may end on it; it is free or the net's own copper (a diagonal may pass beside it); it is a target; the
// search begins on it; it has a price of its own (a history, another way, NARROW); it is dear to the net (Ask::dear)
const ENTER: u8 = 1;
const OURS: u8 = 2;
const TARGET: u8 = 4;
const SOURCE: u8 = 8;
const PRICED: u8 = 16;
const NARROW: u8 = 32;
// the way into a cell: 0 to 7 the step, 8 and up the layer a via came from, or none (a source)
const NONE: u8 = 0xff;

/// THE EIGHT STEPS: the rows, the columns
const STEPS: [(i64, i64); 8] = [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)];
/// THE STEPS A CELL IS LEFT BY, by the step it was reached by: not back to the cell before it, nor to the two that one reaches
/// along an axis, a step no longer than the one from here -- these have its cost already, or less
const ON: [[usize; 5]; 8] = [
    [0, 2, 3, 4, 6],
    [1, 2, 3, 5, 7],
    [0, 1, 2, 4, 5],
    [0, 1, 3, 6, 7],
    [0, 2, 4, 5, 6],
    [1, 2, 4, 5, 7],
    [0, 3, 4, 6, 7],
    [1, 3, 5, 6, 7],
];
const ALL: [usize; 8] = [0, 1, 2, 3, 4, 5, 6, 7];

/// a tile is WIDE cells wide, and has TILE of them
const LOG: i64 = 5;
const WIDE: i64 = 1 << LOG;
const TILE: usize = (WIDE * WIDE) as usize;
/// the sources are taken together in boxes so many cells wide
const BOX: i64 = 16;

/// a way found in so many cells is not worth asking what it costs
const SOON: usize = 256;
/// over how much way a side's pace is taken (Search::pace)
const PACE: f64 = 1.0;
/// and how much farther than it has come a search with no way yet is taken to go
const AGAIN: f64 = 0.5;
/// A HAIR OF A COST: more than adding the same prices in another order makes of it, and than SAME can over fifty thousand cells. And not
/// much more: a net shut in where every step out costs a million has a way of 4e8, and a millionth of that is the whole board round it
const HAIR: f64 = 1.0e-9;
/// a way cheaper by less than this is taken for the same, or one of the same cost would run through all the cells of the other again
const SAME: f64 = 1.0 + 2.0e-14;

const SQ2: f64 = std::f64::consts::SQRT_2;

#[inline(always)]
fn octile(a: f64, b: f64) -> f64 {
    (if a > b { a } else { b }) + (SQ2 - 1.0) * (if a > b { b } else { a })
}

/// A CELL OF THE TABLES: what the least way to it from the sources costs, and from it to the targets; the price of its ground
/// (an empty board's is 1) and its byte; the step into it from either side
#[derive(Clone, Copy)]
struct Cell {
    cost: [f64; 2],
    price: f64,
    byte: u8,
    way: [u8; 2],
}

/// A PLACE, once for all its layers: the estimate to the targets, and what lies between it and the sources at least (a cell is ruled out by
/// the difference of two such, so no rounded number will do); what a via costs there, infinite where none fits; the least cost a via has left
/// it at, from either side, or a little more
#[derive(Clone, Copy)]
struct Place {
    to: f64,
    from: f64,
    via: f64,
    left: [f32; 2],
}

const NO_CELL: Cell = Cell { cost: [f64::INFINITY; 2], price: 1.0, byte: 0, way: [NONE; 2] };
const NO_PLACE: Place = Place { to: 0.0, from: 0.0, via: f64::INFINITY, left: [f32::INFINITY; 2] };

/// the tables, kept from one search to the next: tile by tile, so that a cell's neighbours lie near it, and those tiles alone
/// that the search has come to, in the order it came
#[derive(Default)]
struct Room {
    cells: Vec<Cell>,
    places: Vec<Place>,
    cells_of: Vec<u32>,
    places_of: Vec<u32>,
    queues: [Bands; 2],
}

thread_local! {
    static ROOM: RefCell<Room> = RefCell::new(Room::default());
}

/// empty, and of so many at the most (memory is taken as it is written to)
fn empty<X>(v: &mut Vec<X>, most: usize) {
    v.clear();
    if v.capacity() < most {
        *v = Vec::new(); // (the old one goes first: the two are never held together)
        v.reserve_exact(most);
    }
}

/// the two sides of a search
const SOURCES: usize = 0;
const TARGETS: usize = 1;

/// A SEARCH over its box: the window and the cells beside it, every layer
struct Search<'a> {
    ask: &'a Ask<'a>,
    /// the box's first row and column on the board, and its size
    j0: i64,
    i0: i64,
    bh: i64,
    bw: i64,
    /// its tiles, down and across
    down: i64,
    across: i64,
    cells: &'a mut Vec<Cell>,
    places: &'a mut Vec<Place>,
    /// where a tile stands in `cells` -- its ground is read when a cell of it is first asked -- and where its places stand; NIL: not yet
    cells_of: &'a mut [u32],
    places_of: &'a mut [u32],
    /// the points the estimate is measured to; and those of them without all eight neighbours, for each other is the nearest of itself alone
    pts: FxHashSet<(i64, i64)>,
    edge: Vec<(i64, i64)>,
    /// where it begins; where it ends, and what a way that ends there is taken to cost beside its own
    start: Vec<u64>,
    ends: Vec<(f64, u64)>,
    /// the sources in small boxes (rows, columns), once they are asked for
    boxes: Vec<[i64; 4]>,
    /// no ground and no place in the window costs less than this, where an empty board's costs 1; and whether one did
    least: f64,
    odd: bool,
    /// WHAT AN EMPTY BOARD ASKS from a layer to the targets' layers, the least of three: (vias, times the estimate)
    lines: Vec<[(f64, f64); 3]>,
    /// how far from the points of the estimate a target lies at most
    slack: f64,
    /// each side's cells of a lesser estimate than this have their cost for good
    level: [f64; 2],
    /// how many cells a side has lately asked to get so much further
    pace: [f64; 2],
    /// the least cost of a whole way known; and a hair more, `floor` at least
    most: f64,
    cut: f64,
    floor: f64,
}

impl Search<'_> {
    /// the number of a cell in `cells`, its tile having been read
    #[inline(always)]
    fn at(&self, (li, j, i): (i64, i64, i64)) -> usize {
        let tile = (li * self.down + (j >> LOG)) * self.across + (i >> LOG);
        (self.cells_of[tile as usize] as usize) << 2 * LOG | ((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize
    }

    /// and that of its place in `places`
    #[inline(always)]
    fn place(&self, j: i64, i: i64) -> usize {
        let spot = (j >> LOG) * self.across + (i >> LOG);
        (self.places_of[spot as usize] as usize) << 2 * LOG | ((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize
    }

    /// the number of a cell in `cells`, its tile read where it is not yet
    #[inline(always)]
    fn see(&mut self, (li, j, i): (i64, i64, i64)) -> usize {
        let tile = (li * self.down + (j >> LOG)) * self.across + (i >> LOG);
        if self.cells_of[tile as usize] == NIL {
            self.read_tile(tile as usize);
        }
        self.at((li, j, i))
    }

    /// the board's number of a place
    #[inline(always)]
    fn board(&self, j: i64, i: i64) -> i64 {
        (j + self.j0) * self.ask.w + i + self.i0
    }

    /// the tiles of a layer
    fn layer(&self) -> usize {
        (self.down * self.across) as usize
    }

    #[cold]
    fn read_tile(&mut self, t: usize) {
        let (ask, one) = (self.ask, self.layer());
        let (li, spot) = (t / one, t % one);
        let first = self.places_of[spot] == NIL;
        let its = self.cells.len();
        self.cells_of[t] = (its / TILE) as u32;
        self.cells.resize(its + TILE, NO_CELL);
        if first {
            self.places_of[spot] = (self.places.len() / TILE) as u32;
            self.places.resize(self.places.len() + TILE, NO_PLACE);
        }
        let (j0, i0) = (spot as i64 / self.across * WIDE, spot as i64 % self.across * WIDE);
        let (rows, cols) = ((self.bh - j0).clamp(0, WIDE), (self.bw - i0).clamp(0, WIDE));
        if rows * cols == 0 {
            return;
        }
        let mut dear = Vec::new();
        if ask.room.is_some() {
            ask.dear(li, (j0 + self.j0, j0 + self.j0 + rows), (i0 + self.i0, i0 + self.i0 + cols), &mut dear, &mut Vec::new());
        }
        let neck = ask.room.as_ref().map_or(0.0, |r| r.neck);
        // (its columns in the window)
        let win = (ask.win.0 - self.i0 - i0, ask.win.2 - self.i0 - i0);
        for y in 0..rows {
            let v = self.board(j0 + y, i0) as usize;
            let on = li * ask.inz.len() + v..li * ask.inz.len() + v + cols as usize;
            let inside = j0 + y + self.j0 >= ask.win.1 && j0 + y + self.j0 <= ask.win.3;
            let (own, used, hist, inz) = (&ask.own[on.clone()], &ask.used[on.clone()], &ask.hist[on], &ask.inz[v..]);
            let its = &mut self.cells[its + (y * WIDE) as usize..][..cols as usize];
            for (q, c) in its.iter_mut().enumerate() {
                let ours = own[q] == 0 || own[q] == ask.nid;
                let narrow = !dear.is_empty() && dear[y as usize * cols as usize + q];
                let priced = used[q] != 0 || hist[q] != 0.0 || narrow;
                c.byte = (ours && inz[q] != 0 && inside && q as i64 >= win.0 && q as i64 <= win.1) as u8 * ENTER
                    | ours as u8 * OURS
                    | priced as u8 * PRICED
                    | narrow as u8 * NARROW;
                if priced {
                    let price = (1.0 + (hist[q] + if narrow { neck } else { 0.0 })) * (1.0 + ask.pf * (used[q] as f64));
                    c.price = price;
                    self.odd |= price < self.least;
                }
            }
        }
        if first {
            // (of the points, those that are the nearest of some cell of the tile, by its middle's distance and its width)
            let mid = (i0 + self.i0 + WIDE / 2, j0 + self.j0 + WIDE / 2);
            let far: Vec<f64> = self.edge.iter().map(|p| octile((p.0 - mid.0).abs() as f64, (p.1 - mid.1).abs() as f64)).collect();
            let near = far.iter().copied().fold(f64::INFINITY, f64::min) + 2.0 * octile(WIDE as f64, WIDE as f64);
            let by: Vec<(i64, i64)> = self.edge.iter().zip(&far).filter(|(_, &d)| d <= near).map(|(&p, _)| p).collect();
            for y in 0..rows {
                let mut to = [1.0e9_f64; WIDE as usize];
                for &(ti, tj) in &by {
                    let (ti, dj) = ((ti - self.i0 - i0) as i32, (tj - self.j0 - j0 - y).abs() as f64);
                    for (q, e) in to.iter_mut().enumerate() {
                        let d = octile((ti - q as i32).abs() as f64, dj);
                        *e = if d < *e { d } else { *e };
                    }
                }
                let v = self.board(j0 + y, i0) as usize;
                let its = self.places_of[spot] as usize * TILE + (y * WIDE) as usize;
                for (q, p) in self.places[its..][..cols as usize].iter_mut().enumerate() {
                    let one_of_them = self.edge.len() < self.pts.len() && self.pts.contains(&(i0 + self.i0 + q as i64, j0 + self.j0 + y));
                    p.to = (if one_of_them { 0.0 } else { to[q] }) * ask.h * ask.cmin;
                    if ask.vown[v + q] == 0 || ask.vown[v + q] == ask.nid {
                        let c = ask.via_price(v + q, ask.vused[v + q] as i64);
                        p.via = c;
                        self.odd |= c < ask.via_cost * self.least * (1.0 - HAIR);
                    }
                }
            }
            self.measure(spot);
        }
    }

    /// how far the places of a tile are from the sources, by the boxes these lie in
    fn measure(&mut self, spot: usize) {
        let (j0, i0) = (spot as i64 / self.across * WIDE, spot as i64 % self.across * WIDE);
        let gap = |b: &[i64; 4]| octile((b[0] - j0 - WIDE + 1).max(j0 - b[1]).max(0) as f64, (b[2] - i0 - WIDE + 1).max(i0 - b[3]).max(0) as f64);
        let near = self.boxes.iter().map(gap).fold(f64::INFINITY, f64::min) + octile((WIDE + BOX) as f64, (WIDE + BOX) as f64);
        let by: Vec<_> = self.boxes.iter().filter(|b| gap(b) <= near).collect();
        let unit = self.ask.h * self.ask.cmin * self.least;
        for y in 0..if by.is_empty() { 0 } else { WIDE } {
            let mut from = [f64::INFINITY; WIDE as usize];
            for b in &by {
                let dj = (b[0] - j0 - y).max(j0 + y - b[1]).max(0) as f64;
                let (lo, hi) = ((b[2] - i0) as i32, (b[3] - i0) as i32);
                for (q, e) in from.iter_mut().enumerate() {
                    let d = octile((lo - q as i32).max(q as i32 - hi).max(0) as f64, dj);
                    *e = if d < *e { d } else { *e };
                }
            }
            let its = self.places_of[spot] as usize * TILE + (y * WIDE) as usize;
            for (p, d) in self.places[its..].iter_mut().zip(from) {
                p.from = d * unit;
            }
        }
    }

    /// no way to a cell known, of `side`
    fn blank(&mut self, side: usize) {
        self.cells.iter_mut().for_each(|c| c.cost[side] = f64::INFINITY);
        self.places.iter_mut().for_each(|p| p.left[side] = f32::INFINITY);
    }

    /// what a way costs at least from a cell to the targets, or (`ME` the targets' side) from the sources to it
    #[inline(always)]
    fn guess<const ME: usize>(&self, li: i64, p: &Place) -> f64 {
        if ME == TARGETS {
            return p.from;
        }
        let (d, a) = ((p.to - self.slack).max(0.0), &self.lines[li as usize]);
        let x = (a[0].0 + a[0].1 * d).min(a[1].0 + a[1].1 * d).min(a[2].0 + a[2].1 * d);
        p.to.min(self.slack) * self.least + x
    }

    /// THE NEXT BAND of a side's cells, each grown to its neighbours. false: none is left that a way for no more than the least
    /// known can lead through
    fn grow<const ME: usize>(&mut self, queue: &mut Bands) -> bool {
        let Some(level) = queue.next().filter(|&f| f <= self.cut) else { return false };
        let its_all = self.level[1 - ME] == f64::INFINITY;
        let mut asked = 0.0;
        let on = level - std::mem::replace(&mut self.level[ME], level) + 1.0 / queue.per;
        while let Some(e) = queue.take() {
            asked += 1.0;
            let (li, j, i) = unpack(e.u);
            let r = self.place(j, i);
            let k = (self.cells_of[(li * self.layer() as i64 + (j >> LOG) * self.across + (i >> LOG)) as usize] as usize) << 2 * LOG | r & (TILE - 1);
            let (x, p) = (self.cells[k], self.places[r]);
            let c = x.cost[ME];
            if e.c > c {
                continue;
            }
            // (what is left of a whole way through the cell: as the other side has found it, or more than that has asked for yet)
            let left = if ME == TARGETS { self.guess::<SOURCES>(li, &p) } else { self.guess::<TARGETS>(li, &p) };
            if c + x.cost[1 - ME].min(self.level[1 - ME] - left) > self.cut || ME == SOURCES && x.byte & TARGET != 0 {
                continue;
            }
            // (the cell and its eight neighbours, row by row, where they do not all lie in one tile)
            let rim = (i + 1) & (WIDE - 1) < 2 || (j + 1) & (WIDE - 1) < 2;
            let mut near = [(0, 0); 9];
            if rim {
                for (q, its) in near.iter_mut().enumerate() {
                    let (y, x) = (j - 1 + q as i64 / 3, i - 1 + q as i64 % 3);
                    if y >= 0 && x >= 0 {
                        *its = (self.see((li, y, x)), self.place(y, x));
                    }
                }
                if self.odd {
                    return true;
                }
            }
            let lc = self.ask.h * self.ask.lc[li as usize];
            // (a step costs by the ground of the cell it ends on: seen from the targets, of the one the way comes from here)
            let round = if ME == TARGETS && x.byte & ENTER == 0 { &[][..] } else { ON.get(x.way[ME] as usize).map_or(&ALL[..], |a| &a[..]) };
            for &q in round {
                let (dj, di) = STEPS[q];
                let (jv, iv) = (j + dj, i + di);
                let (kv, rv, beside) = if !rim {
                    let by = |k: usize, d: i64| (k as i64 + d) as usize;
                    (by(k, dj * WIDE + di), by(r, dj * WIDE + di), (by(k, di), by(k, dj * WIDE)))
                } else if jv < 0 || iv < 0 {
                    continue;
                } else {
                    let by = |dj: i64, di: i64| near[(dj * 3 + di + 4) as usize];
                    (by(dj, di).0, by(dj, di).1, (by(0, di).0, by(dj, 0).0))
                };
                let to = &self.cells[kv];
                if to.byte & (if ME == TARGETS { ENTER | OURS | SOURCE } else { ENTER }) == 0
                    || q >= 4 && self.cells[beside.0].byte & self.cells[beside.1].byte & OURS == 0
                {
                    continue;
                }
                let price = if ME == TARGETS { x.price } else { to.price };
                let cv = c + lc * (if q < 4 { 1.0 } else { SQ2 }) * price;
                self.reach::<ME>(queue, its_all, cv, (li, jv, iv), kv, rv, q as u8);
            }
            // (a place is left by a via once: from another layer of it, at no less cost, a via leads nowhere cheaper)
            if p.via < f64::INFINITY && c < p.left[ME] as f64 && (ME == SOURCES || x.byte & OURS != 0) {
                let (near, up) = (c as f32, (c * (1.0 + 1.0e-7)) as f32);
                self.places[r].left[ME] = if near as f64 >= c { near } else { up };
                for o in (0..self.ask.lc.len() as i64).filter(|&o| o != li) {
                    if self.ask.lc[o as usize] > 0.0 {
                        let kv = self.see((o, j, i));
                        if self.cells[kv].byte & (if ME == TARGETS { ENTER | OURS | SOURCE } else { OURS }) != 0 {
                            self.reach::<ME>(queue, its_all, c + p.via, (o, j, i), kv, r, 8 + li as u8);
                        }
                    }
                }
            }
        }
        let old = (-on / PACE).exp();
        self.pace[ME] = self.pace[ME] * old + asked / on * (1.0 - old);
        true
    }

    /// a way of the cost `c` to a cell: kept where it is cheaper than the one known, and the cell asked in its turn. `its_all`: the
    /// other side has every cost it will have
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn reach<const ME: usize>(&mut self, queue: &mut Bands, its_all: bool, c: f64, at: (i64, i64, i64), k: usize, r: usize, by: u8) {
        let x = &mut self.cells[k];
        let whole = c + x.cost[1 - ME];
        if c * SAME >= x.cost[ME] || its_all && whole > self.cut {
            return;
        }
        x.cost[ME] = c;
        x.way[ME] = by;
        if whole < self.most {
            self.most = whole;
            self.cut = (whole * (1.0 + HAIR)).max(self.floor);
        }
        let f = c + self.guess::<ME>(at.0, &self.places[r]);
        if f <= self.cut {
            queue.push(f, Late { c, u: pack(at) });
        }
    }

    /// WHAT THE LEAST WAY COSTS, asked from both sides (the module's text): None, there is none. After it a cell that a way for no
    /// more than `cut` can lead through has for good what it has to go (`cost[TARGETS]`), and any other more than such a way has
    /// left. `floor`: that much at least
    fn both(&mut self, queues: &mut [Bands; 2], floor: f64) -> Option<f64> {
        let (ask, least) = (self.ask, self.least);
        let to: Vec<bool> = (0..ask.lc.len()).map(|l| self.ends.iter().any(|&(_, u)| unpack(u).0 as usize == l)).collect();
        let line = |l: usize| {
            let mut a = [(2.0 * ask.via_cost * least, least); 3]; // (two vias and the cheapest layer between; none; one)
            if to[l] {
                a[1] = (0.0, least * ask.lc[l] / ask.cmin);
            }
            let other = (0..to.len()).filter(|&t| to[t] && t != l).map(|t| ask.lc[t].min(ask.lc[l])).fold(f64::INFINITY, f64::min);
            if other < f64::INFINITY {
                a[2] = (ask.via_cost * least, least * other / ask.cmin);
            }
            a
        };
        self.lines = (0..to.len()).map(line).collect();
        self.slack = self.ends.iter().fold(0.0, |a, e| a.max(e.0));
        (self.most, self.cut, self.floor) = (f64::INFINITY, f64::INFINITY, floor);
        for spot in 0..self.layer() {
            if self.places_of[spot] != NIL {
                self.measure(spot);
            }
        }
        self.blank(SOURCES);
        self.blank(TARGETS);
        for side in [SOURCES, TARGETS] {
            let seeds: Vec<(f64, u64)> = if side == TARGETS { self.ends.clone() } else { self.start.iter().map(|&u| (0.0, u)).collect() };
            let all = |s: &Self, (c, u): (f64, u64)| {
                let (li, j, i) = unpack(u);
                let p = &s.places[s.place(j, i)];
                c + if side == TARGETS { s.guess::<TARGETS>(li, p) } else { s.guess::<SOURCES>(li, p) }
            };
            self.level[side] = seeds.iter().map(|&e| all(self, e)).fold(f64::INFINITY, f64::min);
            self.pace[side] = 0.0;
            queues[side].start(self.level[side], ask.h * ask.cmin);
            for (c, u) in seeds {
                let at = unpack(u);
                let (k, r) = (self.at(at), self.place(at.1, at.2));
                if side == TARGETS {
                    self.reach::<TARGETS>(&mut queues[side], false, c, at, k, r, NONE);
                } else {
                    self.reach::<SOURCES>(&mut queues[side], false, c, at, k, r, NONE);
                }
            }
        }
        let begun = self.level[SOURCES].min(self.level[TARGETS]);
        while !self.odd {
            // (the side with less to ask up to what the least way known costs, at the pace of its last cells; until one is known, up to half as far
            // again as the farther of the two has come: a pocket is asked out before the open ground round it is)
            let far = self.level[SOURCES].max(self.level[TARGETS]);
            let goal = if self.most < f64::INFINITY { self.most } else { far + AGAIN * (far - begun) };
            let less = |side: usize| (goal - self.level[side]) * self.pace[side];
            let side = if self.level[SOURCES] == f64::INFINITY || less(TARGETS) < less(SOURCES) { TARGETS } else { SOURCES };
            let more = if side == TARGETS { self.grow::<TARGETS>(&mut queues[side]) } else { self.grow::<SOURCES>(&mut queues[side]) };
            if !more {
                if self.most == f64::INFINITY {
                    return None;
                }
                if side == TARGETS {
                    return Some(self.cut);
                }
                self.level[SOURCES] = f64::INFINITY;
            }
        }
        None
    }

    /// THE SEARCH AS WRITTEN (`plain`), the cells no way of more than `cut` leads through left out, over `upto` of them at the most ->
    /// (the way or none, the greatest estimate it came to); None: it was not through
    fn along(&mut self, cut: f64, upto: usize) -> Option<(Option<Vec<i64>>, f64)> {
        let ask = self.ask;
        let neck = ask.room.as_ref().map_or(0.0, |r| r.neck);
        let mut heap = BinaryHeap::new();
        for &u in &self.start {
            let (li, j, i) = unpack(u);
            let k = self.at((li, j, i));
            (self.cells[k].cost[SOURCES], self.cells[k].way[SOURCES]) = (0.0, NONE);
            heap.push(Reverse(Next { f: self.places[self.place(j, i)].to.to_bits(), g: 0.0_f64.to_bits(), u }));
        }
        let (mut top, mut asked) = (0.0_f64, 0);
        while let Some(Reverse(e)) = heap.pop() {
            let (li, j, i) = unpack(e.u);
            let (x, c) = (self.cells[self.at((li, j, i))], f64::from_bits(e.g));
            if c > x.cost[SOURCES] {
                continue;
            }
            top = top.max(f64::from_bits(e.f));
            if x.byte & TARGET != 0 {
                return Some((Some(self.way((li, j, i))), top));
            }
            asked += 1;
            if asked > upto || self.odd {
                return None;
            }
            let mut go = |s: &mut Self, c: f64, at: (i64, i64, i64), k: usize, by: u8| {
                let x = &mut s.cells[k];
                if c < x.cost[SOURCES] && (cut == f64::INFINITY || c + x.cost[TARGETS] <= cut) {
                    x.cost[SOURCES] = c;
                    x.way[SOURCES] = by;
                    heap.push(Reverse(Next { f: (c + s.places[s.place(at.1, at.2)].to).to_bits(), g: c.to_bits(), u: pack(at) }));
                }
            };
            for &q in ON.get(x.way[SOURCES] as usize).map_or(&ALL[..], |a| &a[..]) {
                let (dj, di) = STEPS[q];
                let (jv, iv) = (j + dj, i + di);
                // (a source on the box's rim has neighbours beyond it)
                if jv < 0 || iv < 0 {
                    continue;
                }
                let kv = self.see((li, jv, iv));
                let byte = self.cells[kv].byte;
                if byte & ENTER == 0 || q >= 4 && {
                    let (a, b) = (self.see((li, j, iv)), self.see((li, jv, i)));
                    self.cells[a].byte & self.cells[b].byte & OURS == 0
                } {
                    continue;
                }
                let mut cv = ask.h * (if q < 4 { 1.0 } else { SQ2 }) * ask.lc[li as usize];
                if byte & PRICED != 0 {
                    let v = (li * ask.inz.len() as i64 + self.board(jv, iv)) as usize;
                    cv = cv * (1.0 + (ask.hist[v] + if byte & NARROW != 0 { neck } else { 0.0 })) * (1.0 + ask.pf * (ask.used[v] as f64));
                }
                go(self, c + cv, (li, jv, iv), kv, q as u8);
            }
            if self.places[self.place(j, i)].via < f64::INFINITY {
                let v = self.board(j, i) as usize;
                let cv = c + ask.via_price(v, ask.vused[v] as i64);
                for o in (0..ask.lc.len() as i64).filter(|&o| o != li) {
                    if ask.lc[o as usize] > 0.0 {
                        let kv = self.see((o, j, i));
                        if self.cells[kv].byte & OURS != 0 {
                            go(self, cv, (o, j, i), kv, 8 + li as u8);
                        }
                    }
                }
            }
        }
        Some((None, top))
    }

    /// the way to a cell, from its source on, as the board's cells
    fn way(&self, (mut li, mut j, mut i): (i64, i64, i64)) -> Vec<i64> {
        let mut path = vec![];
        loop {
            path.push(li * self.ask.inz.len() as i64 + self.board(j, i));
            match self.cells[self.at((li, j, i))].way[SOURCES] {
                NONE => break,
                q if q < 8 => (j, i) = (j - STEPS[q as usize].0, i - STEPS[q as usize].1),
                q => li = q as i64 - 8,
            }
        }
        path.reverse();
        path
    }
}

/// `plain`, laid out for speed (the module's text). Err: not a search for it, or one it met an odd price in
fn quick(ask: &Ask) -> Result<Option<Vec<i64>>, ()> {
    let Ask { inz, lc, w, h, cmin, sources, targets, txy, win, .. } = *ask;
    let (n, nl) = (inz.len() as i64, lc.len() as i64);
    let (j0, i0) = ((win.1 - 1).max(0), (win.0 - 1).max(0));
    let (bh, bw) = (((win.3 + 1).min(n / w - 1) - j0 + 1).max(0), ((win.2 + 1).min(w - 1) - i0 + 1).max(0));
    // where a cell of the board lies in the box
    let find = |u: i64| {
        let (j, i) = (u % n / w - j0, u % n % w - i0);
        (u >= 0 && u < n * nl && j >= 0 && i >= 0 && j < bh && i < bw).then_some((u / n, j, i))
    };
    // (every cell a step lands on is `inz` and in the window, so within the box, and none of the box's rim is)
    let open = |j: i64, i: i64| {
        let (y, x) = (j + j0, i + i0);
        x >= win.0 && x <= win.2 && y >= win.1 && y <= win.3 && inz[(y * w + x) as usize] != 0
    };
    if bw * bh == 0
        || nl > 100
        || bw >= 1 << 24
        || bh >= 1 << 24
        || h * cmin * (1.0 + ask.least) <= 0.0
        || (0..bw).any(|i| open(0, i) || open(bh - 1, i))
        || (0..bh).any(|j| open(j, 0) || open(j, bw - 1))
        || targets.iter().any(|&t| find(t).is_none())
        || sources.iter().any(|&u| u >= 0 && u < n * nl && lc[(u / n) as usize] <= 0.0)
    {
        return Err(());
    }
    ROOM.with(|room| {
        let room = &mut *room.borrow_mut();
        // (a row and a column more than the box has: a cell of its rim has neighbours, on ground no way enters)
        let (down, across) = (bh / WIDE + 1, bw / WIDE + 1);
        let tiles = (nl * down * across) as usize;
        empty(&mut room.cells, tiles * TILE);
        empty(&mut room.places, (down * across) as usize * TILE);
        for (of, n) in [(&mut room.cells_of, tiles), (&mut room.places_of, (down * across) as usize)] {
            of.clear();
            of.resize(n, NIL);
        }
        let pts: FxHashSet<(i64, i64)> = txy.iter().copied().collect();
        let inner = |&(a, b): &(i64, i64)| (-1..=1).all(|x| (-1..=1).all(|y| pts.contains(&(a + x, b + y))));
        let edge = pts.iter().copied().filter(|p| !inner(p)).collect();
        let mut s = Search {
            ask,
            j0,
            i0,
            bh,
            bw,
            down,
            across,
            cells: &mut room.cells,
            places: &mut room.places,
            cells_of: &mut room.cells_of,
            places_of: &mut room.places_of,
            pts,
            edge,
            start: vec![],
            ends: vec![],
            boxes: vec![],
            least: 1.0 + ask.least,
            odd: false,
            lines: vec![],
            slack: 0.0,
            level: [0.0; 2],
            pace: [0.0; 2],
            most: f64::INFINITY,
            cut: f64::INFINITY,
            floor: 0.0,
        };
        for at in targets.iter().map(|&t| find(t).unwrap()) {
            // (a target is stepped on whatever stands there)
            let k = s.see(at);
            s.cells[k].byte |= TARGET | open(at.1, at.2) as u8 * ENTER;
            if lc[at.0 as usize] > 0.0 {
                s.ends.push((s.places[s.place(at.1, at.2)].to, pack(at)));
            }
        }
        // (a source outside the box steps into nothing: every step lands inside the window)
        for at in sources.iter().filter_map(|&u| find(u)) {
            let k = s.see(at);
            s.cells[k].byte |= SOURCE;
            s.start.push(pack(at));
        }
        // a way not found soon is asked what it costs
        if let Some((way, _)) = s.along(f64::INFINITY, SOON) {
            return Ok(way);
        }
        let mut boxes: FxHashMap<(i64, i64), [i64; 4]> = FxHashMap::default();
        for &u in &s.start {
            let (_, j, i) = unpack(u);
            let b = boxes.entry((j / BOX, i / BOX)).or_insert([j, j, i, i]);
            *b = [b[0].min(j), b[1].max(j), b[2].min(i), b[3].max(i)];
        }
        s.boxes = boxes.into_values().collect();
        let mut floor = 0.0;
        loop {
            let Some(cut) = s.both(&mut room.queues, floor) else {
                return if s.odd { Err(()) } else { Ok(None) };
            };
            s.blank(SOURCES);
            match s.along(cut, usize::MAX) {
                Some((way, top)) if top <= cut => return Ok(way),
                // (a cell whose estimate is more than the way from it costs, ground cheaper than an empty board's being near, waits for
                // others of an estimate up to its own: they are asked for too)
                Some((_, top)) => floor = 1.02 * top,
                None => return Err(()),
            }
        }
    })
}

/// The plan is made: the tables its searches kept from one to the next are given back
#[pyfunction]
pub fn plan_search_over() {
    ROOM.with(|room| *room.borrow_mut() = Room::default());
}

/// own[layer * N + cell]: 0 free, a net's id (its copper: free to that net alone), -1 blocked. vown[cell]: the same
/// for a via's barrel. used / vused: the other ways standing on a cell / within a via's spacing of a cell. hist /
/// vhist: the cells' and the via sites' history. inz[cell]: 1 inside the board. lc[layer]: the layer's cost (<= 0: not
/// routed on). Cells are layer * N + j * w + i. -> the way's cells from a source to a target, or None.
///
/// `win` (i0, j0, i1, j1): the search's window, or None for the whole board. No step leaves it.
///
/// `room` (cells, neck, places, via neck), `tight` (near a wall, others' ground, reach in cells), `small` (the run's via's
/// places, used by the floor's via, what it costs more): what is dear to the net (Dear, Tight), and the two sizes of via
/// (Small). Each is a table of the board; a search reads what lies on its way.
///
/// `least`: no history of a cell or a place in the window is below it (None, or 0: no ground there is cheaper than an empty board's).
#[pyfunction]
#[pyo3(signature = (own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None,
                    room=None, tight=None, small=None, least=None))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn plan_search(
    own: PyReadonlyArray1<i32>,
    vown: PyReadonlyArray1<i32>,
    used: PyReadonlyArray1<i32>,
    vused: PyReadonlyArray1<i32>,
    hist: PyReadonlyArray1<f64>,
    vhist: PyReadonlyArray1<f64>,
    inz: PyReadonlyArray1<u8>,
    lc: Vec<f64>,
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: Vec<i64>,
    targets: Vec<i64>,
    txy: Vec<(i64, i64)>,
    v_off: Vec<i64>,
    win: Option<(i64, i64, i64, i64)>,
    room: Option<(PyReadonlyArray1<i32>, f64, PyReadonlyArray1<i32>, f64)>,
    tight: Option<(PyReadonlyArray1<bool>, PyReadonlyArray1<i32>, f64)>,
    small: Option<(PyReadonlyArray1<i32>, PyReadonlyArray1<i32>, f64)>,
    least: Option<f64>,
) -> PyResult<Option<Vec<i64>>> {
    let inz = inz.as_slice()?;
    let ask = Ask {
        own: own.as_slice()?,
        vown: vown.as_slice()?,
        used: used.as_slice()?,
        vused: vused.as_slice()?,
        hist: hist.as_slice()?,
        vhist: vhist.as_slice()?,
        inz,
        lc: &lc,
        w,
        nid,
        h,
        cmin,
        via_cost,
        pf,
        sources: &sources,
        targets: &targets,
        txy: &txy,
        win: win.unwrap_or((0, 0, w - 1, inz.len() as i64 / w - 1)),
        room: match &room {
            None => None,
            Some((cells, neck, places, via_neck)) => Some(Dear { cells: cells.as_slice()?, neck: *neck, places: places.as_slice()?, via_neck: *via_neck }),
        },
        tight: match &tight {
            None => None,
            Some((near, theirs, r)) => {
                // (a row's reach, so many rows off: the cells of the disc of r cells)
                let inside = |j: i64, i: i64| (j * j + i * i) as f64 <= r * r + 1e-9;
                let reach = (0..).take_while(|&j| inside(j, 0)).map(|j| (0..).take_while(|&i| inside(j, i)).count() as i64 - 1).collect();
                Some(Tight { near: near.as_slice()?, theirs: theirs.as_slice()?, reach })
            }
        },
        small: match &small {
            None => None,
            Some((own, used, more)) => Some(Small { own: own.as_slice()?, used: used.as_slice()?, more: *more }),
        },
        least: least.unwrap_or(0.0).min(0.0),
    };
    if v_off.is_empty() {
        if let Ok(way) = quick(&ask) {
            return Ok(way);
        }
    }
    Ok(plain(&ask, &v_off))
}
