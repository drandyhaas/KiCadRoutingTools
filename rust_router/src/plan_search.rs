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
//! LAID OUT FOR SPEED AND FOR MEMORY. The ground is read a tile of the board's tables (cell_table) at a time, when the search first
//! comes to it: a byte a cell says whether the net may enter it, whether it is free or the net's own, whether it has a price of its
//! own. The prices stand apart, for the tiles that have any, and so do the costs of each side, for the tiles that side has come to:
//! on a large board nine in ten are one side's alone. The two sides' queues stand in bands of the estimate, a band's cells taken as
//! they come: no order within it is needed for what a way costs. Not asked is what cannot gain: the neighbours the cell before has
//! reached at no more cost, on free ground those besides that the cell before makes for by another bend at no more, and a via at a
//! place already left by one from another layer at no more. A via waits in the queue as one entry, at the least it may come to from
//! any layer it leads to, and the layers are asked when its turn comes: most are never, or a cheaper one has left the place by then.
//!
//! What `quick` does not take on -- a pad outside the search's box, a board open to its very rim, prices of nothing or
//! less, via offsets -- `plain` does.

use crate::cell_table::{CellMask, CellTable, Cells, Tile, LOG, TILE, WIDE};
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

/// THE HISTORY: for each cell and each place a number, that of its price in `price`. `more`: ground the net pays for besides, the numbers of
/// the prices `cell` of a step there and `via` of a via
#[derive(Clone, Copy)]
struct History<'a> {
    cells: &'a CellTable,
    places: &'a CellTable,
    price: &'a [f64],
    more: Option<Besides<'a>>,
}

#[derive(Clone, Copy)]
struct Besides<'a> {
    cells: &'a CellTable,
    cell: &'a [f64],
    places: &'a CellTable,
    via: &'a [f64],
}

impl History<'_> {
    #[inline(always)]
    fn cell(&self, li: i64, j: i64, i: i64) -> f64 {
        let p = self.price[self.cells.at(li, j, i) as usize];
        self.more.map_or(p, |m| p + m.cell[m.cells.at(li, j, i) as usize])
    }

    #[inline(always)]
    fn place(&self, idx: i64) -> f64 {
        let p = self.price[self.places.num(idx) as usize];
        self.more.map_or(p, |m| p + m.via[m.places.num(idx) as usize])
    }
}

/// WHAT A SEARCH IS ASKED: plan_search's arguments.
struct Ask<'a> {
    own: &'a CellTable,
    vown: &'a CellTable,
    /// what is closed to the net besides, of cells and of places
    shut: Option<(&'a CellMask, &'a CellMask)>,
    used: &'a CellTable,
    vused: &'a CellTable,
    hist: History<'a>,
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
    cells: &'a CellTable,
    neck: f64,
    places: &'a CellTable,
    via_neck: f64,
}

/// A NET OF A WIDTH OF ITS OWN: a step costs `neck` more where that width has no room -- `near` a wall, on ground another
/// net's copper keeps (`theirs`), or as near to another's way or room, within the window, as a row of `reach` says
struct Tight<'a> {
    theirs: &'a CellTable,
    who: &'a [i32],
    reach: Vec<i64>,
}

/// THE FLOOR'S VIA BESIDE THE RUN'S: each place at the cheaper of the two, the run's where it fits (`own`), the other for
/// `more` of a via more, each at the price of the ways in its own reach (`used`: the other's)
struct Small<'a> {
    own: &'a CellTable,
    used: &'a CellTable,
    more: f64,
}

impl Ask<'_> {
    /// Which cells of a layer's rectangle (board rows j0..j1, columns i0..i1) are dear to the net: a byte each, row by row
    fn dear(&self, li: i64, (j0, j1): (i64, i64), (i0, i1): (i64, i64), out: &mut Vec<bool>, far: &mut Vec<u8>) {
        out.clear();
        let wide = (i1 - i0) as usize;
        let Some(room) = &self.room else {
            out.resize(wide * (j1 - j0) as usize, false);
            return;
        };
        let Some(t) = &self.tight else {
            for j in j0..j1 {
                out.extend((i0..i1).map(|i| room.cells.at(li, j, i) > 0));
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
            let taken = |x: i64| room.cells.at(li, y, x) > 0 || self.used.at(li, y, x) > 0;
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
            let from = out.len();
            out.extend((i0..i1).map(|i| {
                let its = t.who[t.theirs.at(li, j, i) as usize];
                its != 0 && its != self.nid
            }));
            for y in (j - k).max(y0)..(j + k + 1).min(y1) {
                let r = t.reach[(y - j).unsigned_abs() as usize].min(254) as u8;
                for (o, &d) in out[from..].iter_mut().zip(&far[(y - y0) as usize * wide..][..wide]) {
                    *o |= d <= r;
                }
            }
        }
    }

    /// whether what is free or the net's own
    #[inline(always)]
    fn free(&self, its: i32) -> bool {
        its == 0 || its == self.nid
    }

    /// whether the net may have a track on a cell, or a via at a place
    fn open(&self, u: i64) -> bool {
        self.free(self.own.num(u)) && !self.shut.is_some_and(|(cells, _)| cells.num(u))
    }

    fn via_open(&self, idx: i64) -> bool {
        self.free(self.vown.num(idx)) && !self.shut.is_some_and(|(_, places)| places.num(idx))
    }

    /// what a via at a place costs the net, `beside` the other ways within its reach
    #[inline]
    fn via_price(&self, idx: i64, beside: i64) -> f64 {
        let v = self.hist.place(idx) + self.room.as_ref().map_or(0.0, |r| if r.places.num(idx) > 0 { r.via_neck } else { 0.0 });
        let Some(s) = &self.small else {
            return self.via_cost * (1.0 + v) * (1.0 + self.pf * (beside as f64));
        };
        let run = if self.free(s.own.num(idx)) { (1.0 + v) * (1.0 + self.pf * (beside as f64)) } else { f64::INFINITY };
        let less = (1.0 + v + s.more) * (1.0 + self.pf * (s.used.num(idx) as f64));
        self.via_cost * (1.0 + (run.min(less) - 1.0))
    }
}

/// The search as written (the module's text): one heap, every table read where it is asked.
fn plain(ask: &Ask, v_off: &[i64]) -> Option<Vec<i64>> {
    let Ask { used, vused, hist, inz, lc, w, h, cmin, pf, sources, targets, txy, win, .. } = *ask;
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
            if !ask.open(v) && !tgt.contains(&v) {
                continue;
            }
            if o1 != 0 {
                let (a, b) = (idx + o1, idx + o2);
                if a < 0 || a >= n || b < 0 || b >= n {
                    continue;
                }
                if !ask.open(u + o1) || !ask.open(u + o2) {
                    continue;
                }
            }
            let (j, i) = (vi / w, vi % w);
            if inz[vi as usize] == 0 || i < wi0 || i > wi1 || j < wj0 || j > wj1 {
                continue;
            }
            ask.dear(li, (j, j + 1), (i, i + 1), &mut dear, &mut far);
            let neck = if dear[0] { ask.room.as_ref().unwrap().neck } else { 0.0 };
            let gv = gu + sl * lcu * (1.0 + (hist.cell(li, j, i) + neck)) * (1.0 + pf * (used.num(v) as f64));
            if gv < tab.g(v) {
                tab.set(v, gv, Some(u));
                heap.push(Entry { f: gv + hf(vi), g: gv, u: v });
            }
        }
        if ask.via_open(idx) {
            let mut share: i64 = 0;
            if pf != 0.0 {
                for k in 0..nl {
                    for &o in v_off {
                        let c = k * n + idx + o;
                        if c >= 0 && c < total {
                            share += used.num(c) as i64;
                        }
                    }
                }
                share += vused.num(idx) as i64;
            }
            let gv = gu + ask.via_price(idx, share);
            let hv = hf(idx);
            for k in 0..nl {
                if k == li || lc[k as usize] <= 0.0 {
                    continue;
                }
                let v = k * n + idx;
                if gv < tab.g(v) && ask.open(v) {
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
/// an entry that is a via waiting to leave its cell, not a cell (`pack` leaves the bit free)
const VIA: u64 = 1 << 63;
// the way into a cell: 0 to 7 the step, 8 and up the layer a via came from, or none (a source)
const NONE: u8 = 0xff;

/// THE EIGHT STEPS: the rows, the columns
const STEPS: [(i64, i64); 8] = [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)];
/// ...and by how much each moves a cell's number in its tile, and the one `pack` gives it
const IN_TILE: [isize; 8] = {
    let (mut a, mut q) = ([0; 8], 0);
    while q < 8 {
        a[q] = (STEPS[q].0 * WIDE + STEPS[q].1) as isize;
        q += 1;
    }
    a
};
const PACKED: [i64; 8] = {
    let (mut a, mut q) = ([0; 8], 0);
    while q < 8 {
        a[q] = (STEPS[q].0 << 24) + STEPS[q].1;
        q += 1;
    }
    a
};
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
/// ...and where the ground about is free and costs what an empty board's does, by the step a cell was reached by: (a cell beside it, one that
/// has to be open to the net besides, the steps the cell before it makes for no more by the former), on either side
const SPARED: [[(isize, isize, u32); 2]; 8] = {
    const fn two(w: usize, a: (usize, usize), b: (usize, usize)) -> [(isize, isize, u32); 2] {
        // (an axis: the diagonal is as well made first; a diagonal: two steps along an axis are shorter than two across)
        if w < 4 {
            [(IN_TILE[a.0], IN_TILE[a.0] - IN_TILE[w], 1 << a.0 | 1 << a.1), (IN_TILE[b.0], IN_TILE[b.0] - IN_TILE[w], 1 << b.0 | 1 << b.1)]
        } else {
            [(IN_TILE[a.0], IN_TILE[a.0], 1 << a.1), (IN_TILE[b.0], IN_TILE[b.0], 1 << b.1)]
        }
    }
    [
        two(0, (2, 4), (3, 6)),
        two(1, (2, 5), (3, 7)),
        two(2, (0, 4), (1, 5)),
        two(3, (0, 6), (1, 7)),
        two(4, (1, 5), (3, 6)),
        two(5, (0, 4), (3, 7)),
        two(6, (2, 4), (1, 7)),
        two(7, (2, 5), (0, 6)),
    ]
};
const ALL: [usize; 8] = [0, 1, 2, 3, 4, 5, 6, 7];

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

const NO_PLACE: Place = Place { to: 0.0, from: 0.0, via: f64::INFINITY, left: [f32::INFINITY; 2] };

/// WHERE A TILE OF THE BOX STANDS in each of the tables of `Room`: its ground (0: not read yet), its prices (0: every cell's is 1, an empty
/// board's), the costs of either side (0: that side has come to none of its cells)
#[derive(Clone, Copy, Default)]
struct Spot {
    ground: u32,
    price: u32,
    cost: [u32; 2],
}

/// the tables, kept from one search to the next: those tiles alone that the search has come to, in the order it came, the first of each table
/// standing for all it holds nothing of. `ground` a byte a cell; `price` that of its ground; `cost` what the least way to it from the sources
/// costs, and from it to the targets, `way` the step into it from either side
#[derive(Default)]
struct Room {
    spots: Vec<Spot>,
    ground: Vec<u8>,
    price: Vec<f64>,
    cost: [Vec<f64>; 2],
    way: [Vec<u8>; 2],
    places: Vec<Place>,
    places_of: Vec<u32>,
    queues: [Bands; 2],
}

thread_local! {
    static ROOM: RefCell<Room> = RefCell::new(Room::default());
}

/// one tile of `x`, and of so many at the most (memory is taken as it is written to)
fn empty<X: Clone>(v: &mut Vec<X>, most: usize, x: X) {
    v.clear();
    if v.capacity() < most {
        *v = Vec::new(); // (the old one goes first: the two are never held together)
        v.reserve_exact(most);
    }
    v.resize(TILE, x);
}

/// one tile more of `x` -> its number
#[inline]
fn another<X: Clone>(v: &mut Vec<X>, x: X) -> u32 {
    let k = v.len() / TILE;
    v.resize((k + 1) * TILE, x);
    k as u32
}

/// the cell `k` of the tile `t` of a table
#[inline(always)]
fn of(t: u32, k: usize) -> usize {
    (t as usize) << (2 * LOG) | k
}

/// the tile `t` of a table
#[inline(always)]
fn whole<X>(v: &[X], t: u32) -> &[X; TILE] {
    v[of(t, 0)..][..TILE].try_into().unwrap()
}

#[inline(always)]
fn whole_mut<X>(v: &mut [X], t: u32) -> &mut [X; TILE] {
    (&mut v[of(t, 0)..][..TILE]).try_into().unwrap()
}

/// a cell's number in its tile
#[inline(always)]
fn inside(j: i64, i: i64) -> usize {
    ((j & (WIDE - 1)) << LOG | i & (WIDE - 1)) as usize
}

/// the two sides of a search
const SOURCES: usize = 0;
const TARGETS: usize = 1;

/// A SEARCH over its box, every layer: the window and the cells beside it. Its rows and columns are counted from the corner of the board's tile
/// that its first cell lies in, so that its tiles are the board's
struct Search<'a> {
    ask: &'a Ask<'a>,
    /// that corner on the board, and the box: its first row and column on the board, and the ones past its last
    j0: i64,
    i0: i64,
    rows: (i64, i64),
    cols: (i64, i64),
    /// its tiles, down and across
    down: i64,
    across: i64,
    room: &'a mut Room,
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
    /// ...and from the layer of those beside it that asks the least
    beside: Vec<[(f64, f64); 3]>,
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
    /// what `dear` writes into
    near: (Vec<bool>, Vec<u8>),
}

impl Search<'_> {
    /// the tile of a cell
    #[inline(always)]
    fn tile(&self, li: i64, j: i64, i: i64) -> usize {
        ((li * self.down + (j >> LOG)) * self.across + (i >> LOG)) as usize
    }

    /// ...its ground read where it is not yet
    #[inline(always)]
    fn see(&mut self, li: i64, j: i64, i: i64) -> usize {
        let t = self.tile(li, j, i);
        if self.room.spots[t].ground == 0 {
            self.read_tile(t);
        }
        t
    }

    /// where a place stands in `places`
    #[inline(always)]
    fn place(&self, j: i64, i: i64) -> usize {
        of(self.room.places_of[((j >> LOG) * self.across + (i >> LOG)) as usize], inside(j, i))
    }

    #[inline(always)]
    fn byte(&self, t: usize, k: usize) -> u8 {
        self.room.ground[of(self.room.spots[t].ground, k)]
    }

    #[inline(always)]
    fn cost(&self, side: usize, t: usize, k: usize) -> f64 {
        self.room.cost[side][of(self.room.spots[t].cost[side], k)]
    }

    /// what the way to a cell from a side costs from now on, and its last step
    #[inline(always)]
    fn set(&mut self, side: usize, t: usize, k: usize, c: f64, by: u8) {
        let mut s = self.room.spots[t].cost[side];
        if s == 0 {
            s = another(&mut self.room.cost[side], f64::INFINITY);
            another(&mut self.room.way[side], NONE);
            self.room.spots[t].cost[side] = s;
        }
        self.room.cost[side][of(s, k)] = c;
        self.room.way[side][of(s, k)] = by;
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

    /// what a step on a cell costs over an empty board's
    fn price(&self, li: i64, j: i64, i: i64, narrow: bool) -> f64 {
        let (ask, j, i) = (self.ask, j + self.j0, i + self.i0);
        let neck = if narrow { ask.room.as_ref().map_or(0.0, |r| r.neck) } else { 0.0 };
        (1.0 + (ask.hist.cell(li, j, i) + neck)) * (1.0 + ask.pf * (ask.used.at(li, j, i) as f64))
    }

    #[cold]
    fn read_tile(&mut self, t: usize) {
        let (ask, one) = (self.ask, self.layer());
        let (li, spot) = ((t / one) as i64, t % one);
        self.room.spots[t].ground = another(&mut self.room.ground, 0);
        if self.room.places_of[spot] == NIL {
            self.read_places(spot);
        }
        // (its cells in the box, on the board)
        let (y, x) = ((self.j0 >> LOG) + spot as i64 / self.across, (self.i0 >> LOG) + spot as i64 % self.across);
        let (j0, i0) = (y * WIDE, x * WIDE);
        let (rows, cols) = ((self.rows.0.max(j0), self.rows.1.min(j0 + WIDE)), (self.cols.0.max(i0), self.cols.1.min(i0 + WIDE)));
        if rows.0 >= rows.1 || cols.0 >= cols.1 {
            return;
        }
        let mut ours = [0u8; TILE];
        match ask.own.tile(li, y, x) {
            None => return,
            Some(Tile::One(v)) => ours.fill(ask.free(*v) as u8),
            Some(Tile::Byte(t)) => ours.iter_mut().zip(t.iter()).for_each(|(o, &v)| *o = (v == 0) as u8 | (v as i32 == ask.nid) as u8),
            Some(Tile::Short(t)) => ours.iter_mut().zip(t.iter()).for_each(|(o, &v)| *o = (v == 0) as u8 | (v as i32 == ask.nid) as u8),
            Some(Tile::Long(t)) => ours.iter_mut().zip(t.iter()).for_each(|(o, &v)| *o = (v == 0) as u8 | (v == ask.nid) as u8),
        }
        if let Some(t) = ask.shut.and_then(|(cells, _)| cells.tile(li, y, x)) {
            for (row, &m) in ours.chunks_exact_mut(WIDE as usize).zip(t).filter(|(_, &m)| m != 0) {
                row.iter_mut().enumerate().for_each(|(q, o)| *o &= !(m >> q) as u8 & 1);
            }
        }
        let its = of(self.room.spots[t].ground, 0);
        let (w, win) = (ask.w, ask.win);
        let mut any = 0;
        for j in rows.0..rows.1 {
            let k = inside(j, cols.0);
            let row = &mut self.room.ground[its + k..][..(cols.1 - cols.0) as usize];
            let open = j >= win.1 && j <= win.3;
            let inz = &ask.inz[(j * w + cols.0) as usize..];
            for (q, (to, &o)) in row.iter_mut().zip(&ours[k..]).enumerate() {
                let i = cols.0 + q as i64;
                *to = o * OURS | (o != 0 && open && inz[q] != 0 && i >= win.0 && i <= win.2) as u8 * ENTER;
                any |= o;
            }
        }
        if any == 0 {
            return;
        }
        // WHAT ITS GROUND COSTS, where that is not an empty board's
        let nothing = |t: Option<&Tile>| matches!(t, Some(Tile::One(0)));
        let mut near = std::mem::take(&mut self.near);
        near.0.clear();
        if ask.room.is_some() {
            ask.dear(li, rows, cols, &mut near.0, &mut near.1);
        }
        let dear = near.0.iter().any(|&x| x);
        if dear || !nothing(ask.used.tile(li, y, x)) || !nothing(ask.hist.cells.tile(li, y, x)) || ask.hist.more.is_some_and(|m| !nothing(m.cells.tile(li, y, x))) {
            let mut q = 0;
            for j in rows.0..rows.1 {
                for i in cols.0..cols.1 {
                    let (k, narrow) = (inside(j, i), dear && near.0[q]);
                    q += 1;
                    if ours[k] == 0 {
                        continue;
                    }
                    if narrow || ask.used.at(li, j, i) != 0 || ask.hist.cell(li, j, i) != 0.0 {
                        self.dearer(t, k, li, j - self.j0, i - self.i0, narrow);
                    }
                }
            }
        }
        self.near = near;
    }

    /// a cell with a price of its own
    fn dearer(&mut self, t: usize, k: usize, li: i64, j: i64, i: i64, narrow: bool) {
        let price = self.price(li, j, i, narrow);
        let at = self.room.spots[t];
        self.room.ground[of(at.ground, k)] |= PRICED | narrow as u8 * NARROW;
        let mut p = at.price;
        if p == 0 {
            p = another(&mut self.room.price, 1.0);
            self.room.spots[t].price = p;
        }
        self.room.price[of(p, k)] = price;
        self.odd |= price < self.least;
    }

    fn read_places(&mut self, spot: usize) {
        let ask = self.ask;
        self.room.places_of[spot] = another(&mut self.room.places, NO_PLACE);
        let (j0, i0) = (self.j0 + spot as i64 / self.across * WIDE, self.i0 + spot as i64 % self.across * WIDE);
        // (of the points, those that are the nearest of some cell of the tile, by its middle's distance and its width)
        let mid = (i0 + WIDE / 2, j0 + WIDE / 2);
        let far: Vec<f64> = self.edge.iter().map(|p| octile((p.0 - mid.0).abs() as f64, (p.1 - mid.1).abs() as f64)).collect();
        let near = far.iter().copied().fold(f64::INFINITY, f64::min) + 2.0 * octile(WIDE as f64, WIDE as f64);
        let by: Vec<(i64, i64)> = self.edge.iter().zip(&far).filter(|(_, &d)| d <= near).map(|(&p, _)| p).collect();
        let shut = ask.shut.and_then(|(_, places)| places.tile(0, j0 >> LOG, i0 >> LOG));
        for j in self.rows.0.max(j0)..self.rows.1.min(j0 + WIDE) {
            let shut = shut.map_or(0, |t| t[(j - j0) as usize]);
            let mut to = [1.0e9_f64; WIDE as usize];
            for &(ti, tj) in &by {
                let (ti, dj) = ((ti - i0) as i32, (tj - j).abs() as f64);
                for (q, e) in to.iter_mut().enumerate() {
                    let d = octile((ti - q as i32).abs() as f64, dj);
                    *e = if d < *e { d } else { *e };
                }
            }
            let its = of(self.room.places_of[spot], inside(j, 0));
            for i in self.cols.0.max(i0)..self.cols.1.min(i0 + WIDE) {
                let q = (i - i0) as usize;
                let one_of_them = self.edge.len() < self.pts.len() && self.pts.contains(&(i, j));
                let p = &mut self.room.places[its + q];
                p.to = (if one_of_them { 0.0 } else { to[q] }) * ask.h * ask.cmin;
                if shut >> q & 1 == 0 && ask.free(ask.vown.at(0, j, i)) {
                    let v = j * ask.w + i;
                    let c = ask.via_price(v, ask.vused.at(0, j, i) as i64);
                    p.via = c;
                    self.odd |= c < ask.via_cost * self.least * (1.0 - HAIR);
                }
            }
        }
        self.measure(spot);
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
            let its = of(self.room.places_of[spot], (y * WIDE) as usize);
            for (p, d) in self.room.places[its..].iter_mut().zip(from) {
                p.from = d * unit;
            }
        }
    }

    /// no way to a cell known, of `side`
    fn blank(&mut self, side: usize) {
        self.room.cost[side].truncate(TILE);
        self.room.way[side].truncate(TILE);
        self.room.spots.iter_mut().for_each(|s| s.cost[side] = 0);
        self.room.places.iter_mut().for_each(|p| p.left[side] = f32::INFINITY);
    }

    /// what a way costs at least from a cell to the targets, or (`ME` the targets' side) from the sources to it
    #[inline(always)]
    fn guess<const ME: usize>(&self, li: i64, p: &Place) -> f64 {
        guess::<ME>(p, &self.lines[li as usize], self.slack, self.least)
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
            if e.u & VIA != 0 {
                self.leave::<ME>(queue, its_all, e);
                continue;
            }
            let (li, j, i) = unpack(e.u);
            let (t, k, r) = (self.tile(li, j, i), inside(j, i), self.place(j, i));
            let spot = self.room.spots[t];
            let c = self.room.cost[ME][of(spot.cost[ME], k)];
            if e.c > c {
                continue;
            }
            // (what is left of a whole way through the cell: as the other side has found it, or more than that has asked for yet)
            let (p, byte, other) = (self.room.places[r], self.room.ground[of(spot.ground, k)], self.room.cost[1 - ME][of(spot.cost[1 - ME], k)]);
            let left = if ME == TARGETS { self.guess::<SOURCES>(li, &p) } else { self.guess::<TARGETS>(li, &p) };
            if c + other.min(self.level[1 - ME] - left) > self.cut || ME == SOURCES && byte & TARGET != 0 {
                continue;
            }
            let way = self.room.way[ME][of(spot.cost[ME], k)];
            let lc = self.ask.h * self.ask.lc[li as usize];
            // (a step costs by the ground of the cell it ends on: seen from the targets, of the one the way comes from here)
            let mine = if ME == TARGETS { self.room.price[of(spot.price, k)] } else { 1.0 };
            let round = if ME == TARGETS && byte & ENTER == 0 { &[][..] } else { ON.get(way as usize).map_or(&ALL[..], |a| &a[..]) };
            let into = if ME == TARGETS { ENTER | OURS | SOURCE } else { ENTER };
            if (i + 1) & (WIDE - 1) >= 2 && (j + 1) & (WIDE - 1) >= 2 {
                // (the cell's neighbours lie in its own tile, as four in five do: `reach`, with nothing asked twice)
                let (line, slack, least, floor) = (self.lines[li as usize], self.slack, self.least, self.floor);
                let (mut most, mut cut) = (self.most, self.cut);
                let room = &mut *self.room;
                let (ground, price, places) = (whole(&room.ground, spot.ground), whole(&room.price, spot.price), whole(&room.places, (r >> (2 * LOG)) as u32));
                let (a, b) = room.cost.split_at_mut(1);
                let (its, others) = if ME == SOURCES { (&mut a[0], &b[0]) } else { (&mut b[0], &a[0]) };
                let (its, others) = (whole_mut(its, spot.cost[ME]), whole(others, spot.cost[1 - ME]));
                let ways = whole_mut(&mut room.way[ME], spot.cost[ME]);
                let by = |d: isize| k.wrapping_add_signed(d) & (TILE - 1);
                let free = ENTER | OURS;
                let mut spared = 0;
                if let Some(two) = SPARED.get(way as usize).filter(|_| byte == free && least >= 1.0) {
                    if ME == SOURCES || ground[by(-IN_TILE[way as usize & 7])] == free {
                        for &(side, open, steps) in two {
                            spared |= if (ground[by(side)] == free) & (ground[by(open)] & OURS != 0) { steps } else { 0 };
                        }
                    }
                }
                for &q in round {
                    if spared >> q & 1 != 0 {
                        continue;
                    }
                    let kv = by(IN_TILE[q]);
                    if ground[kv] & into == 0
                        || q >= 4 && ground[by(STEPS[q].1 as isize)] & ground[by((STEPS[q].0 * WIDE) as isize)] & OURS == 0
                    {
                        continue;
                    }
                    let cv = c + lc * (if q < 4 { 1.0 } else { SQ2 }) * (if ME == TARGETS { mine } else { price[kv] });
                    let end = cv + others[kv];
                    if cv * SAME >= its[kv] || its_all && end > cut {
                        continue;
                    }
                    (its[kv], ways[kv]) = (cv, q as u8);
                    if end < most {
                        most = end;
                        cut = (end * (1.0 + HAIR)).max(floor);
                    }
                    let f = cv + guess::<ME>(&places[kv], &line, slack, least);
                    if f <= cut {
                        queue.push(f, Late { c: cv, u: e.u.wrapping_add_signed(PACKED[q]) });
                    }
                }
                (self.most, self.cut) = (most, cut);
            } else {
                // (the cell and its eight neighbours, row by row)
                let mut near = [(0, 0, 0); 9];
                for (q, its) in near.iter_mut().enumerate() {
                    let (y, x) = (j - 1 + q as i64 / 3, i - 1 + q as i64 % 3);
                    if y >= 0 && x >= 0 {
                        *its = (self.see(li, y, x), inside(y, x), self.place(y, x));
                    }
                }
                if self.odd {
                    return true;
                }
                for &q in round {
                    let (dj, di) = STEPS[q];
                    let (jv, iv) = (j + dj, i + di);
                    if jv < 0 || iv < 0 {
                        continue;
                    }
                    let by = |dj: i64, di: i64| near[(dj * 3 + di + 4) as usize];
                    let ((tv, kv, rv), (ta, ka, _), (tb, kb, _)) = (by(dj, di), by(0, di), by(dj, 0));
                    if self.byte(tv, kv) & into == 0 || q >= 4 && self.byte(ta, ka) & self.byte(tb, kb) & OURS == 0 {
                        continue;
                    }
                    let price = if ME == TARGETS { mine } else { self.room.price[of(self.room.spots[tv].price, kv)] };
                    let cv = c + lc * (if q < 4 { 1.0 } else { SQ2 }) * price;
                    self.reach::<ME>(queue, its_all, cv, (li, jv, iv), tv, kv, rv, q as u8);
                }
            }
            // (a place is left by a via once: from another layer of it, at no less cost, a via leads nowhere cheaper)
            if p.via < f64::INFINITY && c < p.left[ME] as f64 && (ME == SOURCES || byte & OURS != 0) {
                // (rounded up, never down: the via that waits must not be found dearer than itself)
                let near = c as f32;
                self.room.places[r].left[ME] = if near as f64 >= c { near } else { near.next_up() };
                let f = c + p.via + guess::<ME>(&p, &self.beside[li as usize], self.slack, self.least);
                if f <= self.cut {
                    queue.push(f, Late { c, u: e.u | VIA });
                }
            }
        }
        let old = (-on / PACE).exp();
        self.pace[ME] = self.pace[ME] * old + asked / on * (1.0 - old);
        true
    }

    /// a via that has waited its turn: to the other layers, unless one has left its place for less since
    #[inline(always)]
    fn leave<const ME: usize>(&mut self, queue: &mut Bands, its_all: bool, e: Late) {
        let (li, j, i) = unpack(e.u & !VIA);
        let (k, r) = (inside(j, i), self.place(j, i));
        let p = self.room.places[r];
        if e.c > p.left[ME] as f64 {
            return;
        }
        for o in (0..self.ask.lc.len() as i64).filter(|&o| o != li) {
            if self.ask.lc[o as usize] > 0.0 {
                let t = self.see(o, j, i);
                if self.byte(t, k) & (if ME == TARGETS { ENTER | OURS | SOURCE } else { OURS }) != 0 {
                    self.reach::<ME>(queue, its_all, e.c + p.via, (o, j, i), t, k, r, 8 + li as u8);
                }
            }
        }
    }

    /// a way of the cost `c` to the cell `at` (its tile `t`, `k` in it, its place `r`): kept where it is cheaper than the one known, and the
    /// cell asked in its turn. `its_all`: the other side has every cost it will have
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn reach<const ME: usize>(&mut self, queue: &mut Bands, its_all: bool, c: f64, at: (i64, i64, i64), t: usize, k: usize, r: usize, by: u8) {
        let whole = c + self.cost(1 - ME, t, k);
        if c * SAME >= self.cost(ME, t, k) || its_all && whole > self.cut {
            return;
        }
        self.set(ME, t, k, c, by);
        if whole < self.most {
            self.most = whole;
            self.cut = (whole * (1.0 + HAIR)).max(self.floor);
        }
        let f = c + self.guess::<ME>(at.0, &self.room.places[r]);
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
        let least_of = |l: usize, n: usize| (0..to.len()).filter(|&o| o != l && ask.lc[o] > 0.0).map(|o| self.lines[o][n]).fold((f64::INFINITY, least), |a, b| if b < a { b } else { a });
        self.beside = (0..to.len()).map(|l| [least_of(l, 0), least_of(l, 1), least_of(l, 2)]).collect();
        self.slack = self.ends.iter().fold(0.0, |a, e| a.max(e.0));
        (self.most, self.cut, self.floor) = (f64::INFINITY, f64::INFINITY, floor);
        for spot in 0..self.layer() {
            if self.room.places_of[spot] != NIL {
                self.measure(spot);
            }
        }
        self.blank(SOURCES);
        self.blank(TARGETS);
        for side in [SOURCES, TARGETS] {
            let seeds: Vec<(f64, u64)> = if side == TARGETS { self.ends.clone() } else { self.start.iter().map(|&u| (0.0, u)).collect() };
            let all = |s: &Self, (c, u): (f64, u64)| {
                let (li, j, i) = unpack(u);
                let p = &s.room.places[s.place(j, i)];
                c + if side == TARGETS { s.guess::<TARGETS>(li, p) } else { s.guess::<SOURCES>(li, p) }
            };
            self.level[side] = seeds.iter().map(|&e| all(self, e)).fold(f64::INFINITY, f64::min);
            self.pace[side] = 0.0;
            queues[side].start(self.level[side], ask.h * ask.cmin);
            for (c, u) in seeds {
                let at = unpack(u);
                let (t, k, r) = (self.tile(at.0, at.1, at.2), inside(at.1, at.2), self.place(at.1, at.2));
                if side == TARGETS {
                    self.reach::<TARGETS>(&mut queues[side], false, c, at, t, k, r, NONE);
                } else {
                    self.reach::<SOURCES>(&mut queues[side], false, c, at, t, k, r, NONE);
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
        for q in 0..self.start.len() {
            let u = self.start[q];
            let (li, j, i) = unpack(u);
            self.set(SOURCES, self.tile(li, j, i), inside(j, i), 0.0, NONE);
            heap.push(Reverse(Next { f: self.room.places[self.place(j, i)].to.to_bits(), g: 0.0_f64.to_bits(), u }));
        }
        let (mut top, mut asked) = (0.0_f64, 0);
        while let Some(Reverse(e)) = heap.pop() {
            let ((li, j, i), c) = (unpack(e.u), f64::from_bits(e.g));
            let (t, k) = (self.tile(li, j, i), inside(j, i));
            if c > self.cost(SOURCES, t, k) {
                continue;
            }
            top = top.max(f64::from_bits(e.f));
            if self.byte(t, k) & TARGET != 0 {
                return Some((Some(self.way((li, j, i))), top));
            }
            asked += 1;
            if asked > upto || self.odd {
                return None;
            }
            let mut go = |s: &mut Self, c: f64, at: (i64, i64, i64), t: usize, k: usize, by: u8| {
                if c < s.cost(SOURCES, t, k) && (cut == f64::INFINITY || c + s.cost(TARGETS, t, k) <= cut) {
                    s.set(SOURCES, t, k, c, by);
                    heap.push(Reverse(Next { f: (c + s.room.places[s.place(at.1, at.2)].to).to_bits(), g: c.to_bits(), u: pack(at) }));
                }
            };
            let way = self.room.way[SOURCES][of(self.room.spots[t].cost[SOURCES], k)];
            for &q in ON.get(way as usize).map_or(&ALL[..], |a| &a[..]) {
                let (dj, di) = STEPS[q];
                let (jv, iv) = (j + dj, i + di);
                // (a source on the box's rim has neighbours beyond it)
                if jv < 0 || iv < 0 {
                    continue;
                }
                let (tv, kv) = (self.see(li, jv, iv), inside(jv, iv));
                let byte = self.byte(tv, kv);
                if byte & ENTER == 0 || q >= 4 && {
                    let (a, b) = (self.see(li, j, iv), self.see(li, jv, i));
                    self.byte(a, inside(j, iv)) & self.byte(b, inside(jv, i)) & OURS == 0
                } {
                    continue;
                }
                let mut cv = ask.h * (if q < 4 { 1.0 } else { SQ2 }) * ask.lc[li as usize];
                if byte & PRICED != 0 {
                    let (y, x) = (jv + self.j0, iv + self.i0);
                    cv = cv * (1.0 + (ask.hist.cell(li, y, x) + if byte & NARROW != 0 { neck } else { 0.0 })) * (1.0 + ask.pf * (ask.used.at(li, y, x) as f64));
                }
                go(self, c + cv, (li, jv, iv), tv, kv, q as u8);
            }
            if self.room.places[self.place(j, i)].via < f64::INFINITY {
                let v = self.board(j, i);
                let cv = c + ask.via_price(v, ask.vused.num(v) as i64);
                for o in (0..ask.lc.len() as i64).filter(|&o| o != li) {
                    if ask.lc[o as usize] > 0.0 {
                        let tv = self.see(o, j, i);
                        if self.byte(tv, k) & OURS != 0 {
                            go(self, cv, (o, j, i), tv, k, 8 + li as u8);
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
            match self.room.way[SOURCES][of(self.room.spots[self.tile(li, j, i)].cost[SOURCES], inside(j, i))] {
                NONE => break,
                q if q < 8 => (j, i) = (j - STEPS[q as usize].0, i - STEPS[q as usize].1),
                q => li = q as i64 - 8,
            }
        }
        path.reverse();
        path
    }
}

#[inline(always)]
fn guess<const ME: usize>(p: &Place, a: &[(f64, f64); 3], slack: f64, least: f64) -> f64 {
    if ME == TARGETS {
        return p.from;
    }
    let d = (p.to - slack).max(0.0);
    let x = (a[0].0 + a[0].1 * d).min(a[1].0 + a[1].1 * d).min(a[2].0 + a[2].1 * d);
    p.to.min(slack) * least + x
}

/// `plain`, laid out for speed (the module's text). Err: not a search for it, or one it met an odd price in
fn quick(ask: &Ask) -> Result<Option<Vec<i64>>, ()> {
    let Ask { inz, lc, h, cmin, sources, targets, txy, win, .. } = *ask;
    let (n, nl, w) = (inz.len() as i64, lc.len() as i64, ask.w);
    // the box on the board, and the corner of the tile it begins in
    let rows = ((win.1 - 1).max(0), (win.3 + 2).min(n / w));
    let cols = ((win.0 - 1).max(0), (win.2 + 2).min(w));
    let (j0, i0) = (rows.0 & !(WIDE - 1), cols.0 & !(WIDE - 1));
    // where a cell of the board lies in the box
    let find = |u: i64| {
        let (j, i) = (u % n / w, u % n % w);
        (u >= 0 && u < n * nl && j >= rows.0 && i >= cols.0 && j < rows.1 && i < cols.1).then_some((u / n, j - j0, i - i0))
    };
    // (every cell a step lands on is `inz` and in the window, so within the box, and none of the box's rim is)
    let open = |y: i64, x: i64| x >= win.0 && x <= win.2 && y >= win.1 && y <= win.3 && inz[(y * w + x) as usize] != 0;
    if rows.0 >= rows.1
        || cols.0 >= cols.1
        || nl > 100
        || cols.1 - i0 >= 1 << 24
        || rows.1 - j0 >= 1 << 24
        || h * cmin * (1.0 + ask.least) <= 0.0
        || (cols.0..cols.1).any(|i| open(rows.0, i) || open(rows.1 - 1, i))
        || (rows.0..rows.1).any(|j| open(j, cols.0) || open(j, cols.1 - 1))
        || targets.iter().any(|&t| find(t).is_none())
        || sources.iter().any(|&u| u >= 0 && u < n * nl && lc[(u / n) as usize] <= 0.0)
    {
        return Err(());
    }
    ROOM.with(|room| {
        let room = &mut *room.borrow_mut();
        // (a row and a column more than the box has: a cell of its rim has neighbours, on ground no way enters)
        let (down, across) = ((rows.1 - j0) / WIDE + 1, (cols.1 - i0) / WIDE + 1);
        let spots = (nl * down * across) as usize;
        room.spots.clear();
        room.spots.resize(spots, Spot::default());
        empty(&mut room.ground, (spots + 1) * TILE, 0);
        empty(&mut room.price, (spots + 1) * TILE, 1.0);
        for side in [SOURCES, TARGETS] {
            empty(&mut room.cost[side], (spots + 1) * TILE, f64::INFINITY);
            empty(&mut room.way[side], (spots + 1) * TILE, NONE);
        }
        empty(&mut room.places, ((down * across) as usize + 1) * TILE, NO_PLACE);
        room.places_of.clear();
        room.places_of.resize((down * across) as usize, NIL);
        let mut queues = std::mem::take(&mut room.queues);
        let pts: FxHashSet<(i64, i64)> = txy.iter().copied().collect();
        let inner = |&(a, b): &(i64, i64)| (-1..=1).all(|x| (-1..=1).all(|y| pts.contains(&(a + x, b + y))));
        let edge = pts.iter().copied().filter(|p| !inner(p)).collect();
        let mut s = Search {
            ask,
            j0,
            i0,
            rows,
            cols,
            down,
            across,
            room,
            pts,
            edge,
            start: vec![],
            ends: vec![],
            boxes: vec![],
            least: 1.0 + ask.least,
            odd: false,
            lines: vec![],
            beside: vec![],
            slack: 0.0,
            level: [0.0; 2],
            pace: [0.0; 2],
            most: f64::INFINITY,
            cut: f64::INFINITY,
            floor: 0.0,
            near: Default::default(),
        };
        let way = s.find(&mut queues, targets.iter().map(|&t| find(t).unwrap()), sources.iter().filter_map(|&u| find(u)), open);
        s.room.queues = queues;
        way
    })
}

impl Search<'_> {
    /// the way from the cells `sources` to one of the cells `targets`
    fn find(
        &mut self,
        queues: &mut [Bands; 2],
        targets: impl Iterator<Item = (i64, i64, i64)>,
        sources: impl Iterator<Item = (i64, i64, i64)>,
        open: impl Fn(i64, i64) -> bool,
    ) -> Result<Option<Vec<i64>>, ()> {
        for (li, j, i) in targets {
            // (a target is stepped on whatever stands there)
            let (t, k) = (self.see(li, j, i), inside(j, i));
            let was = self.byte(t, k);
            self.room.ground[of(self.room.spots[t].ground, k)] |= TARGET | open(j + self.j0, i + self.i0) as u8 * ENTER;
            if was & OURS == 0 {
                // (its price is read here: `read_tile` reads that of the ground open to the net)
                let at = (li, (j + self.j0, j + self.j0 + 1), (i + self.i0, i + self.i0 + 1));
                let mut near = std::mem::take(&mut self.near);
                self.ask.dear(at.0, at.1, at.2, &mut near.0, &mut near.1);
                let narrow = near.0[0];
                self.near = near;
                if narrow || self.price(li, j, i, false) != 1.0 {
                    self.dearer(t, k, li, j, i, narrow);
                }
            }
            if self.ask.lc[li as usize] > 0.0 {
                let to = self.room.places[self.place(j, i)].to;
                self.ends.push((to, pack((li, j, i))));
            }
        }
        // (a source outside the box steps into nothing: every step lands inside the window)
        for (li, j, i) in sources {
            let (t, k) = (self.see(li, j, i), inside(j, i));
            self.room.ground[of(self.room.spots[t].ground, k)] |= SOURCE;
            self.start.push(pack((li, j, i)));
        }
        // a way not found soon is asked what it costs
        if let Some((way, _)) = self.along(f64::INFINITY, SOON) {
            return Ok(way);
        }
        let mut boxes: FxHashMap<(i64, i64), [i64; 4]> = FxHashMap::default();
        for &u in &self.start {
            let (_, j, i) = unpack(u);
            let b = boxes.entry((j / BOX, i / BOX)).or_insert([j, j, i, i]);
            *b = [b[0].min(j), b[1].max(j), b[2].min(i), b[3].max(i)];
        }
        self.boxes = boxes.into_values().collect();
        let mut floor = 0.0;
        loop {
            let Some(cut) = self.both(queues, floor) else {
                return if self.odd { Err(()) } else { Ok(None) };
            };
            self.blank(SOURCES);
            match self.along(cut, usize::MAX) {
                Some((way, top)) if top <= cut => return Ok(way),
                // (a cell whose estimate is more than the way from it costs, ground cheaper than an empty board's being near, waits for
                // others of an estimate up to its own: they are asked for too)
                Some((_, top)) => floor = 1.02 * top,
                None => return Err(()),
            }
        }
    }
}

/// The plan is made: the tables its searches kept from one to the next are given back
#[pyfunction]
pub fn plan_search_over() {
    ROOM.with(|room| *room.borrow_mut() = Room::default());
}

/// The tables are cell_table's, of the board's layers, rows and `w` columns; a cell is layer * N + j * w + i. own: 0 free, a net's
/// id (its copper: free to that net alone), -1 blocked. vown, a layer of the places: the same for a via's barrel. used / vused: the
/// other ways standing on a cell / within a via's spacing of a place. hist (cells, places, prices): the history of a cell and of a
/// place, the number of its price; `besides` (cells, their prices, places, theirs) the ground the net pays for besides. inz[place]:
/// 1 inside the board. lc[layer]: the layer's cost (<= 0: not routed on). -> the way's cells from a source to a target, or None.
///
/// `win` (i0, j0, i1, j1): the search's window, or None for the whole board. No step leaves it. `shut` (cells, places): what is
/// closed to the net besides.
///
/// `room` (cells, neck, places, via neck), `tight` (near a wall, others' ground, reach in cells), `small` (the run's via's
/// places, used by the floor's via, what it costs more): what is dear to the net (Dear, Tight), and the two sizes of via
/// (Small). Each is a table of the board; a search reads what lies on its way.
///
/// `least`: no history of a cell or a place in the window is below it (None, or 0: no ground there is cheaper than an empty board's).
#[pyfunction]
#[pyo3(signature = (own, vown, used, vused, hist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None,
                    shut=None, besides=None, room=None, tight=None, small=None, least=None))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn plan_search(
    own: PyRef<CellTable>,
    vown: PyRef<CellTable>,
    used: PyRef<CellTable>,
    vused: PyRef<CellTable>,
    hist: (PyRef<CellTable>, PyRef<CellTable>, PyReadonlyArray1<f64>),
    inz: PyReadonlyArray1<u8>,
    lc: Vec<f64>,
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: Cells,
    targets: Cells,
    txy: Vec<(i64, i64)>,
    v_off: Vec<i64>,
    win: Option<(i64, i64, i64, i64)>,
    shut: Option<(PyRef<CellMask>, PyRef<CellMask>)>,
    besides: Option<(PyRef<CellTable>, PyReadonlyArray1<f64>, PyRef<CellTable>, PyReadonlyArray1<f64>)>,
    room: Option<(PyRef<CellTable>, f64, PyRef<CellTable>, f64)>,
    tight: Option<(PyRef<CellTable>, PyReadonlyArray1<i32>, f64)>,
    small: Option<(PyRef<CellTable>, PyRef<CellTable>, f64)>,
    least: Option<f64>,
) -> PyResult<Option<Vec<i64>>> {
    let inz = inz.as_slice()?;
    let (sources, targets) = (sources.numbers(), targets.numbers());
    let (h_, nl) = (inz.len() as i64 / w.max(1), lc.len() as i64);
    if [&own, &used, &hist.0].iter().any(|t| t.size() != (nl, h_, w)) || [&vown, &vused, &hist.1].iter().any(|t| t.size() != (1, h_, w)) {
        return Err(pyo3::exceptions::PyValueError::new_err("the tables are not of one board"));
    }
    let ask = Ask {
        own: &own,
        vown: &vown,
        shut: shut.as_ref().map(|(cells, places)| (&**cells, &**places)),
        used: &used,
        vused: &vused,
        hist: History {
            cells: &hist.0,
            places: &hist.1,
            price: hist.2.as_slice()?,
            more: match &besides {
                None => None,
                Some((cells, cell, places, via)) => Some(Besides { cells, cell: cell.as_slice()?, places, via: via.as_slice()? }),
            },
        },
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
        room: room.as_ref().map(|(cells, neck, places, via_neck)| Dear { cells, neck: *neck, places, via_neck: *via_neck }),
        tight: match &tight {
            None => None,
            Some((theirs, who, r)) => {
                // (a row's reach, so many rows off: the cells of the disc of r cells)
                let inside = |j: i64, i: i64| (j * j + i * i) as f64 <= r * r + 1e-9;
                let reach = (0..).take_while(|&j| inside(j, 0)).map(|j| (0..).take_while(|&i| inside(j, i)).count() as i64 - 1).collect();
                Some(Tight { theirs, who: who.as_slice()?, reach })
            }
        },
        small: small.as_ref().map(|(own, used, more)| Small { own, used, more: *more }),
        least: least.unwrap_or(0.0).min(0.0),
    };
    if v_off.is_empty() {
        if let Ok(way) = quick(&ask) {
            return Ok(way);
        }
    }
    Ok(plain(&ask, &v_off))
}
