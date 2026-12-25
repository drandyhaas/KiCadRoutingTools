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
//! `plain` is that search as written. `quick` is what runs: the same cells in the same order, with what it reads and
//! writes laid out for speed, some three times as fast.
//! - THE GROUND is read a tile at a time, when the search first comes to it: one byte a cell says whether the net may
//!   enter it, whether it is free or the net's own, and whether it has a price of its own. Four tables of the board
//!   are read once a cell in place of eight times, and only where the search goes.
//! - A CELL is reached by adding a step to its number, never by dividing the board's number back, and THE ESTIMATE to
//!   go is worked out once a cell, not once a push.
//! - THE QUEUE stands in bands of the estimate: a later band waits unsorted, two numbers an entry; when its turn comes
//!   what is out of date is dropped and the rest sorted, and what is pushed into the band being worked on stands in a
//!   small heap beside it. A band holds every entry of its estimates, so the least of the two is the least of all.
//! - WHAT CANNOT GAIN IS NOT ASKED: the neighbours the cell before has reached at no more cost, and a via at a place
//!   already left by one from another layer at no more cost.
//! It keeps its tables from one search to the next. What it does not take on -- a pad outside the search's box, a board
//! open to its very rim, a price below nothing, via offsets -- `plain` does.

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
    cap: f64,
    room: Option<Dear<'a>>,
    tight: Option<Tight<'a>>,
    small: Option<Small<'a>>,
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

    /// whether a via at that place has a price of its own
    #[inline]
    fn via_dear(&self, idx: usize) -> bool {
        self.vused[idx] != 0
            || self.vhist[idx] != 0.0
            || self.room.as_ref().is_some_and(|r| r.places[idx] > 0)
            || self.small.as_ref().is_some_and(|s| s.used[idx] != 0 || s.own[idx] != 0 && s.own[idx] != self.nid)
    }
}

/// The search as written (the module's text): one heap, every table read where it is asked.
fn plain(ask: &Ask, v_off: &[i64]) -> Option<Vec<i64>> {
    let Ask { own, vown, used, vused, hist, inz, lc, w, nid, h, cmin, pf, sources, targets, txy, win, cap, .. } = *ask;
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
    let mut best = cap;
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

/// AN ENTRY OF THE QUEUE: ordered by its estimate, then its cost, then its cell. (Costs and estimates are never negative,
/// so their bits are ordered as they are; `u` is layer << 48 | row << 24 | column in the box, ordered as the board's own
/// numbers)
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Next {
    f: u64,
    g: u64,
    u: u64,
}

/// an entry of a band to come: its cost is its cell's, or it is out of date
#[derive(Clone, Copy, Default)]
struct Late {
    f: u64,
    u: u64,
}

const NIL: u32 = u32::MAX;

/// a band's entries stand in blocks of the one pool, the last block first: a search holds what it has pushed and no more
struct Block {
    e: [Late; 31],
    n: u32,
    before: u32,
}

/// THE BANDS TO COME, by the estimate
#[derive(Default)]
struct Bands {
    head: Vec<u32>,
    pool: Vec<Block>,
    spare: Vec<u32>,
    last: usize,
}

impl Bands {
    const MANY: usize = 1 << 16;
    /// bands to the least price of a step
    const FINE: f64 = 4.0;

    fn start(&mut self) {
        if self.head.is_empty() {
            self.head = vec![NIL; Self::MANY];
        }
        self.last = self.last.min(Self::MANY - 1);
        self.head[..=self.last].fill(NIL);
        self.pool.clear();
        self.spare.clear();
        self.last = 0;
    }

    #[inline]
    fn push(&mut self, b: usize, e: Late) {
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
}

// a cell's byte: a step may end on it; it is free or the net's own copper (a diagonal may pass beside it); it has a price
// of its own (a history, another way, NARROW); it is a target; it is dear to the net (Ask::dear)
const ENTER: u8 = 1;
const OURS: u8 = 2;
const PRICED: u8 = 4;
const TARGET: u8 = 8;
const NARROW: u8 = 16;
// a place's byte: the net's via may stand there; a history or another way is on it
const VIA: u8 = 1;
const DEAR: u8 = 2;
// the way into a cell: 0 to 7 the step, 8 and up the layer a via came from, or none (a source)
const NONE: u8 = 0xff;

/// a tile is 1 << TILE cells wide
const TILE: usize = 5;

/// the tables of a search over its box, kept from one to the next: a cell's cost, way in and byte, a place's estimate, byte
/// and least cost a via has left it at, and the tiles that have been read
#[derive(Default)]
struct Room {
    g: Vec<f64>,
    way: Vec<u8>,
    ground: Vec<u8>,
    est: Vec<f64>,
    vias: Vec<u8>,
    left: Vec<f64>,
    tiles: Vec<bool>,
    bands: Bands,
    near: Vec<Reverse<Next>>,
    now: Vec<Next>,
}

thread_local! {
    static ROOM: RefCell<Room> = RefCell::new(Room::default());
}

fn fit<X: Clone>(v: &mut Vec<X>, n: usize, x: X) {
    if v.len() < n {
        *v = Vec::new(); // (the old one goes first: the two are never held together)
        *v = vec![x; n];
    }
}

/// THE BOX of the search: the window and the cells beside it, every layer
#[derive(Clone, Copy)]
struct Frame {
    i0: i64,
    j0: i64,
    bw: i64,
    bh: i64,
    m: i64,
    n: i64,
    w: i64,
}

impl Frame {
    /// (layer, row, column) in the box of the board's cell `u`
    fn at(&self, u: i64) -> Option<(i64, i64, i64)> {
        let (li, idx) = (u / self.n, u % self.n);
        let (j, i) = (idx / self.w - self.j0, idx % self.w - self.i0);
        if i < 0 || j < 0 || i >= self.bw || j >= self.bh {
            None
        } else {
            Some((li, j, i))
        }
    }

    /// the board's number of the place (row, column) of the box
    #[inline]
    fn place(&self, j: i64, i: i64) -> i64 {
        (j + self.j0) * self.w + i + self.i0
    }
}

/// `plain`, laid out for speed (the module's text). Err: not a search for it, or one it met an odd price in
fn quick(ask: &Ask) -> Result<Option<Vec<i64>>, ()> {
    let Ask { own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, win, cap, .. } = *ask;
    let (n, nl) = (inz.len() as i64, lc.len() as i64);
    let (total, hgt) = (n * nl, n / w);
    let (wi0, wj0, wi1, wj1) = win;
    let (i0, j0) = ((wi0 - 1).max(0), (wj0 - 1).max(0));
    let (i1, j1) = ((wi1 + 1).min(w - 1), (wj1 + 1).min(hgt - 1));
    let (bw, bh) = ((i1 - i0 + 1).max(0), (j1 - j0 + 1).max(0));
    let bx = Frame { i0, j0, bw, bh, m: bw * bh, n, w };
    let m = bx.m;
    // (every cell a step lands on is `inz` and in the window, so within the box, and none of the box's rim is)
    let within = |j: i64, i: i64| i + i0 >= wi0 && i + i0 <= wi1 && j + j0 >= wj0 && j + j0 <= wj1;
    let rim = |j: i64, i: i64| within(j, i) && inz[bx.place(j, i) as usize] != 0;
    if m == 0
        || nl > 100
        || bw >= 1 << 24
        || bh >= 1 << 24
        || h * cmin <= 0.0
        || (0..bw).any(|i| rim(0, i) || rim(bh - 1, i))
        || (0..bh).any(|j| rim(j, 0) || rim(j, bw - 1))
        || targets.iter().any(|&t| t < 0 || t >= total || bx.at(t).is_none())
        || sources.iter().any(|&u| u >= 0 && u < total && lc[(u / n) as usize] <= 0.0)
    {
        return Err(());
    }
    let sq2 = std::f64::consts::SQRT_2;
    let octile = |a: i64, b: i64| (a.max(b) as f64) + (sq2 - 1.0) * (a.min(b) as f64);
    // the points the estimate is measured to. A point with all eight neighbours among them is the nearest of itself alone
    let pts: FxHashSet<(i64, i64)> = txy.iter().copied().collect();
    let inner = |&(a, b): &(i64, i64)| (-1..=1).all(|x| (-1..=1).all(|y| pts.contains(&(a + x, b + y))));
    let edge: Vec<(i64, i64)> = pts.iter().copied().filter(|p| !inner(p)).collect();
    ROOM.with(|room| {
        let room = &mut *room.borrow_mut();
        let (mu, bwu, bhu, nlu) = (m as usize, bw as usize, bh as usize, nl as usize);
        let (tw, th) = ((bwu >> TILE) + 1, (bhu >> TILE) + 1);
        fit(&mut room.g, mu * nlu, 0.0);
        fit(&mut room.way, mu * nlu, 0);
        fit(&mut room.ground, mu * nlu, 0);
        fit(&mut room.est, mu, 0.0);
        fit(&mut room.vias, mu, 0);
        fit(&mut room.left, mu, 0.0);
        room.tiles.clear();
        room.tiles.resize(tw * th * nlu, false);
        room.bands.start();
        room.now.clear();
        room.near.clear();
        let (g, way, ground) = (&mut room.g[..mu * nlu], &mut room.way[..mu * nlu], &mut room.ground[..mu * nlu]);
        let (est, vias, left) = (&mut room.est[..mu], &mut room.vias[..mu], &mut room.left[..mu]);
        let (tiles, bands, now) = (&mut room.tiles[..], &mut room.bands, &mut room.now);
        let mut near = BinaryHeap::from(std::mem::take(&mut room.near));

        // A TILE READ: its cells' bytes, no cost yet; and once for all its layers what is left to go and the vias' places.
        // false: a price below nothing, which the queue cannot hold
        let (mut dear, mut far) = (Vec::new(), Vec::new());
        let mut read = |li: usize, ty: usize, tx: usize, g: &mut [f64], ground: &mut [u8], tiles: &mut [bool], est: &mut [f64], vias: &mut [u8], left: &mut [f64]| {
            let first = (0..nlu).all(|l| !tiles[(l * th + ty) * tw + tx]);
            tiles[(li * th + ty) * tw + tx] = true;
            let (a0, a1) = (tx << TILE, ((tx + 1) << TILE).min(bwu));
            let (b0, b1) = (ty << TILE, ((ty + 1) << TILE).min(bhu));
            let mut sound = true;
            // (of the points, those that are the nearest of some cell of the tile, by its middle's distance and its width)
            let mut near_by: Vec<(i64, i64)> = Vec::new();
            if first {
                let (ci, cj) = (i0 + (a0 + a1) as i64 / 2, j0 + (b0 + b1) as i64 / 2);
                let d: Vec<f64> = edge.iter().map(|&(ti, tj)| octile((ti - ci).abs(), (tj - cj).abs())).collect();
                let least = d.iter().copied().fold(f64::INFINITY, f64::min) + 2.0 * octile(1 << TILE, 1 << TILE);
                near_by.extend(edge.iter().zip(&d).filter(|(_, &d)| d <= least).map(|(&p, _)| p));
            }
            if ask.room.is_some() {
                ask.dear(li, (j0 + b0 as i64, j0 + b1 as i64), (i0 + a0 as i64, i0 + a1 as i64), &mut dear, &mut far);
            }
            // (its columns in the window)
            let (q0, q1) = ((wi0 - i0 - a0 as i64).max(0) as usize, (wi1 + 1 - i0 - a0 as i64).max(0) as usize);
            for j in b0..b1 {
                let (r0, r1) = (j * bwu + a0, j * bwu + a1);
                let seen = j as i64 + j0 >= wj0 && j as i64 + j0 <= wj1;
                let x0 = bx.place(j as i64, a0 as i64) as usize;
                let (x1, v0) = (x0 + a1 - a0, li * n as usize + x0);
                let v1 = v0 + a1 - a0;
                g[li * mu + r0..li * mu + r1].fill(f64::INFINITY);
                let (ow, us, hi, iz) = (&own[v0..v1], &used[v0..v1], &hist[v0..v1], &inz[x0..x1]);
                for (q, c) in ground[li * mu + r0..li * mu + r1].iter_mut().enumerate() {
                    let ours = ow[q] == 0 || ow[q] == nid;
                    *c = (ours && iz[q] != 0 && seen && q >= q0 && q < q1) as u8 * ENTER | ours as u8 * OURS | (us[q] != 0 || hi[q] != 0.0) as u8 * PRICED;
                }
                if ask.room.is_some() {
                    let its = &dear[(j - b0) * (a1 - a0)..][..a1 - a0];
                    for (c, &d) in ground[li * mu + r0..li * mu + r1].iter_mut().zip(its) {
                        *c |= d as u8 * (PRICED | NARROW);
                    }
                }
                sound &= hi.iter().fold(true, |s, &x| s & (x >= -1.0));
                if first {
                    let es = &mut est[r0..r1];
                    es.fill(1.0e9);
                    for &(ti, tj) in &near_by {
                        let (ti, dj) = ((ti - i0) as i32, (tj - j as i64 - j0).abs() as f64);
                        for (q, e) in es.iter_mut().enumerate() {
                            let di = (ti - (a0 + q) as i32).abs() as f64;
                            let d = (if di > dj { di } else { dj }) + (sq2 - 1.0) * (if di > dj { dj } else { di });
                            *e = if d < *e { d } else { *e };
                        }
                    }
                    for (q, e) in es.iter_mut().enumerate() {
                        let own_point = edge.len() < pts.len() && pts.contains(&(i0 + (a0 + q) as i64, j0 + j as i64));
                        *e = (if own_point { 0.0 } else { *e }) * h * cmin;
                    }
                    left[r0..r1].fill(f64::INFINITY);
                    for (x, c) in (x0..x1).zip(vias[r0..r1].iter_mut()) {
                        *c = (vown[x] == 0 || vown[x] == nid) as u8 * VIA | ask.via_dear(x) as u8 * DEAR;
                    }
                    sound &= vhist[x0..x1].iter().fold(true, |s, &x| s & (x >= -1.0));
                }
            }
            sound
        };
        macro_rules! reach {
            ($li:expr, $j:expr, $i:expr) => {{
                let (li, ty, tx) = ($li as usize, $j as usize >> TILE, $i as usize >> TILE);
                if !tiles[(li * th + ty) * tw + tx] && !read(li, ty, tx, g, ground, tiles, est, vias, left) {
                    return Err(());
                }
            }};
        }
        for &t in targets {
            let (li, j, i) = bx.at(t).unwrap();
            reach!(li, j, i);
            // (a target is stepped on whatever stands there)
            ground[(li * m + j * bw + i) as usize] |= TARGET | (within(j, i) && inz[bx.place(j, i) as usize] != 0) as u8 * ENTER;
        }
        let mut f0 = f64::INFINITY;
        let mut start: Vec<Next> = Vec::with_capacity(sources.len());
        for &u in sources {
            // (a source outside the box steps into nothing: every step lands inside the window)
            if let Some((li, j, i)) = (u >= 0 && u < total).then(|| bx.at(u)).flatten() {
                reach!(li, j, i);
                let r = (j * bw + i) as usize;
                (g[li as usize * mu + r], way[li as usize * mu + r]) = (0.0, NONE);
                f0 = f0.min(est[r]);
                start.push(Next { f: est[r].to_bits(), g: 0.0_f64.to_bits(), u: (li as u64) << 48 | (j as u64) << 24 | i as u64 });
            }
        }
        // THE QUEUE: `near` holds what is pushed into the band being worked on, `now` the rest of that band, sorted, the least
        // last, `bands` those to come
        let to_band = Bands::FINE / (h * cmin);
        let mut cur = 0usize;
        macro_rules! push {
            ($f:expr, $g:expr, $u:expr) => {{
                let b = ((($f - f0) * to_band) as usize).min(Bands::MANY - 1);
                if b <= cur {
                    near.push(Reverse(Next { f: $f.to_bits(), g: $g.to_bits(), u: $u }));
                } else {
                    bands.push(b, Late { f: $f.to_bits(), u: $u });
                }
            }};
        }
        for e in start {
            push!(f64::from_bits(e.f), 0.0_f64, e.u);
        }
        // (the step in the box, its row and column, its length, the cells a diagonal passes between)
        let steps: [(i64, i64, i64, f64, i64, i64); 8] = [
            (1, 0, 1, h, 0, 0),
            (-1, 0, -1, h, 0, 0),
            (bw, 1, 0, h, 0, 0),
            (-bw, -1, 0, h, 0, 0),
            (bw + 1, 1, 1, h * sq2, 1, bw),
            (bw - 1, 1, -1, h * sq2, -1, bw),
            (-bw + 1, -1, 1, h * sq2, 1, -bw),
            (-bw - 1, -1, -1, h * sq2, -1, -bw),
        ];
        let neck = ask.room.as_ref().map_or(0.0, |r| r.neck);
        let price: Vec<[f64; 8]> = lc.iter().map(|&c| std::array::from_fn(|q| steps[q].3 * c)).collect();
        // THE STEPS A CELL IS LEFT BY, by the step it was reached by: not back to the cell before it, nor to the two that
        // one reaches along an axis, a step no longer than the one from here -- these have its cost already, or less
        const ALL: [usize; 8] = [0, 1, 2, 3, 4, 5, 6, 7];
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
        let cell = |u: u64| ((u >> 48) as i64, (u >> 24 & 0xffffff) as i64, (u & 0xffffff) as i64);
        let mask = (1i64 << TILE) - 1;
        let mut best = cap;
        let mut end: Option<(i64, i64, i64)> = None;
        'all: loop {
            let from_near = match (near.peek(), now.last()) {
                (Some(Reverse(a)), Some(b)) => a < b,
                (Some(_), None) => true,
                (None, Some(_)) => false,
                (None, None) => {
                    // the next band that holds anything, what is out of date left out
                    loop {
                        if cur >= bands.last {
                            break 'all;
                        }
                        cur += 1;
                        if bands.head[cur] != NIL {
                            break;
                        }
                    }
                    let mut at = std::mem::replace(&mut bands.head[cur], NIL);
                    while at != NIL {
                        let b = &bands.pool[at as usize];
                        for e in &b.e[..b.n as usize] {
                            let (li, j, i) = cell(e.u);
                            let r = j * bw + i;
                            let gu = g[(li * m + r) as usize];
                            if (gu + est[r as usize]).to_bits() == e.f {
                                now.push(Next { f: e.f, g: gu.to_bits(), u: e.u });
                            }
                        }
                        bands.spare.push(at);
                        at = b.before;
                    }
                    now.sort_unstable_by(|a, b| b.cmp(a));
                    continue;
                }
            };
            let e = if from_near { near.pop().unwrap().0 } else { now.pop().unwrap() };
            if f64::from_bits(e.f) >= best {
                break;
            }
            let (li, j, i) = cell(e.u);
            let gu = f64::from_bits(e.g);
            let r = j * bw + i;
            let k = li * m + r;
            if gu > g[k as usize] {
                continue;
            }
            if ground[k as usize] & TARGET != 0 {
                best = gu;
                end = Some((li, j, i));
                continue;
            }
            if i & mask == 0 || i & mask == mask || j & mask == 0 || j & mask == mask {
                for y in (j - 1).max(0)..=(j + 1).min(bh - 1) {
                    for x in (i - 1).max(0)..=(i + 1).min(bw - 1) {
                        reach!(li, y, x);
                    }
                }
            }
            let idx = bx.place(j, i);
            // (a source on the box's rim has neighbours beyond it)
            let inside = i > 0 && j > 0 && i < bw - 1 && j < bh - 1;
            let q_ = way[k as usize] as usize;
            for &q in if q_ < 8 { &ON[q_][..] } else { &ALL[..] } {
                let (d, dj, di, _, o1, o2) = steps[q];
                let (jv, iv) = (j + dj, i + di);
                if !inside && (jv < 0 || iv < 0 || jv >= bh || iv >= bw) {
                    continue;
                }
                let kv = (k + d) as usize;
                let c = ground[kv];
                if c & ENTER == 0 || o1 != 0 && ground[(k + o1) as usize] & ground[(k + o2) as usize] & OURS == 0 {
                    continue;
                }
                let gv = if c & PRICED == 0 {
                    gu + price[li as usize][q]
                } else {
                    let v = (li * n + idx + dj * w + di) as usize;
                    gu + price[li as usize][q] * (1.0 + (hist[v] + if c & NARROW != 0 { neck } else { 0.0 })) * (1.0 + pf * (used[v] as f64))
                };
                if gv < g[kv] {
                    (g[kv], way[kv]) = (gv, q as u8);
                    let f = gv + est[(r + d) as usize];
                    if f < best {
                        push!(f, gv, (li as u64) << 48 | (jv as u64) << 24 | iv as u64);
                    }
                }
            }
            // (a place is left by a via once: from another layer of it, at no less cost, a via leads nowhere cheaper)
            let v = vias[r as usize];
            if v & VIA != 0 && gu < left[r as usize] {
                left[r as usize] = gu;
                let gv = gu + if v & DEAR == 0 { via_cost } else { ask.via_price(idx as usize, vused[idx as usize] as i64) };
                let f = gv + est[r as usize];
                for l in 0..nl {
                    if l == li || lc[l as usize] <= 0.0 {
                        continue;
                    }
                    reach!(l, j, i);
                    let kv = (l * m + r) as usize;
                    if gv < g[kv] && ground[kv] & OURS != 0 {
                        (g[kv], way[kv]) = (gv, 8 + li as u8);
                        if f < best {
                            push!(f, gv, (l as u64) << 48 | (j as u64) << 24 | i as u64);
                        }
                    }
                }
            }
        }
        room.near = near.into_vec();
        let Some((mut li, mut j, mut i)) = end else { return Ok(None) };
        let mut path = vec![];
        loop {
            path.push(li * n + bx.place(j, i));
            match way[(li * m + j * bw + i) as usize] {
                NONE => break,
                q if q < 8 => (j, i) = (j - steps[q as usize].1, i - steps[q as usize].2),
                q => li = q as i64 - 8,
            }
        }
        path.reverse();
        Ok(Some(path))
    })
}

/// own[layer * N + cell]: 0 free, a net's id (its copper: free to that net alone), -1 blocked. vown[cell]: the same
/// for a via's barrel. used / vused: the other ways standing on a cell / within a via's spacing of a cell. hist /
/// vhist: the cells' and the via sites' history. inz[cell]: 1 inside the board. lc[layer]: the layer's cost (<= 0: not
/// routed on). Cells are layer * N + j * w + i. -> the way's cells from a source to a target, or None.
///
/// `win` (i0, j0, i1, j1): the search's window, or None for the whole board. No step leaves it.
///
/// `cap`: only a way that costs less is asked for. The search ends where no estimate is under it any more, and says None.
///
/// `room` (cells, neck, places, via neck), `tight` (near a wall, others' ground, reach in cells), `small` (the run's via's
/// places, used by the floor's via, what it costs more): what is dear to the net (Dear, Tight), and the two sizes of via
/// (Small). Each is a table of the board; a search reads what lies on its way.
#[pyfunction]
#[pyo3(signature = (own, vown, used, vused, hist, vhist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, txy, v_off, win=None,
                    cap=f64::INFINITY, room=None, tight=None, small=None))]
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
    cap: f64,
    room: Option<(PyReadonlyArray1<i32>, f64, PyReadonlyArray1<i32>, f64)>,
    tight: Option<(PyReadonlyArray1<bool>, PyReadonlyArray1<i32>, f64)>,
    small: Option<(PyReadonlyArray1<i32>, PyReadonlyArray1<i32>, f64)>,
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
        cap,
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
    };
    if v_off.is_empty() {
        if let Ok(way) = quick(&ask) {
            return Ok(way);
        }
    }
    Ok(plain(&ask, &v_off))
}
