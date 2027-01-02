//! WHAT THE CHEAPEST WAY TO THE NEAREST OF SOME TARGETS COSTS, from every cell it can lead over, found on one core tile by tile; and the way, read off that map.
//!
//! The ground is asked for a tile of 32 x 32 cells of a layer at a time (`Ground`), when the map first comes to it. A tile's news are the costs its neighbours have found at its
//! rim; the tile that can lead to the cheapest way is worked on next: its news and the least that is left from it to where the way is to begin (`Led`). It is swept down, up, across
//! and back with vector code until nothing in it comes cheaper, and tells its neighbours. Nothing is left to ask once every tile that waits is dearer than the best way known.
//!
//! ALL IN WHOLE NUMBERS, so that no order of working changes a cost: 128 to a straight step at the least price (`UNIT`), a slanting one 1 + 53/128 of that (`slant`), taken only
//! between two open cells. So another engine that asks the same ground has the same numbers, and as the way is read off them by one rule (`read_off`), the same way.

/// a tile is so many cells wide and high
pub(crate) const T: usize = 32;
pub(crate) const CELLS: usize = T * T;
/// no way; two such, or one and a step, still fit in a number
pub(crate) const FAR: u32 = 1 << 30;
/// a straight step at the least price
pub(crate) const UNIT: f64 = 128.0;
/// what a step costs at the most, and a via: 262,144 steps and eight times that
pub(crate) const MOST: u32 = 1 << 25;
pub(crate) const MOST_VIA: u32 = 1 << 28;

/// what a slanting step costs, a straight one costing `p`
#[inline(always)]
pub(crate) const fn slant(p: u32) -> u32 {
    p + ((p * 53 + 64) >> 7)
}

/// A PRICE AS A WHOLE NUMBER, `x` straight steps at the least price, in sixteen figures of two: twelve of the number, as they stand up to 4095, and how many more follow. One at
/// least, `most` at the most
#[inline(always)]
pub(crate) fn code(x: f64, most: u32) -> u16 {
    coded((x * UNIT + 0.5).clamp(1.0, most as f64) as u32)
}

/// ...of a whole number (one of twelve figures keeps them all)
#[inline(always)]
pub(crate) fn coded(p: u32) -> u16 {
    let over = 20u32.saturating_sub(p.leading_zeros());
    if p < 2048 { p as u16 } else { ((over + 1) << 11 | p >> over & 0x7ff) as u16 }
}

/// ...and the price it stands for
#[inline(always)]
pub(crate) fn told(c: u16) -> u32 {
    let (e, m) = (c as u32 >> 11, c as u32 & 0x7ff);
    if e == 0 { m } else { (m | 0x800).wrapping_shl(e - 1) }
}

/// A TILE OF A LAYER AS THE NET HAS IT: a bit for each cell whether it is open, the first of a row in the lowest; what a straight step costs on each, closed ones too: `same` where that is
/// one price, else `same` is 0 and the prices (`code`) stand in `Ground::prices` under `at`
#[derive(Clone, Copy, Default)]
pub(crate) struct Tile {
    pub open: [u32; T],
    pub same: u32,
    pub at: u32,
}

impl Tile {
    /// the price of all its cells, where all are open at one; else 0
    #[inline(always)]
    fn even(&self) -> u32 {
        if self.open == [u32::MAX; T] { self.same } else { 0 }
    }
}

/// A TILE OF PLACES: what a via costs at each, FAR where the net may have none; the least of them
#[derive(Clone)]
pub(crate) struct Over {
    pub v: [u32; CELLS],
    pub least: u32,
}

/// a net's ground in a window of whole tiles
pub(crate) trait Ground {
    fn tile(&mut self, l: usize, y: usize, x: usize) -> Tile;
    fn prices(&self, at: u32) -> &[u16; CELLS];
    fn over(&mut self, y: usize, x: usize, out: &mut Over);
}

/// a cell of the window: layer, row, column
pub(crate) type Cell = (usize, usize, usize);

/// WHERE A WAY MAY BEGIN, and what is known beforehand of the way there
pub(crate) struct Led {
    /// cells of open ground, each with what it costs to get to it from where the way begins
    pub ends: Vec<(Cell, u32)>,
    /// by layer: the least a straight step costs on it, 0 where no way leads over it
    pub steps: Vec<u32>,
    /// the least a via costs anywhere
    pub via: u32,
}

/// a tile with the cells round it
const R: usize = T + 2;
type Rows = [[u32; R]; R];

/// A TILE AS IT IS WORKED ON, its rows in the one and its columns in the other: what a way to each cell costs, what a straight step there costs, and a bit for each whether it is
/// open. Of the cells round it what a way to them costs is not here but `Rim`'s
#[repr(align(64))]
struct Side {
    d: Rows,
    p: Rows,
    open: [u64; R],
}

/// what a way to the cells before the first row and past the last costs, the corners with them
type Rim = [[u32; R]; 2];

#[inline(always)]
fn turned(from: &Rows, to: &mut Rows) {
    for j in (1..T + 1).step_by(4) {
        for i in (1..T + 1).step_by(4) {
            #[cfg(target_arch = "aarch64")]
            unsafe {
                use std::arch::aarch64::*;
                let (a, b) = (vld1q_u32(&from[j][i]), vld1q_u32(&from[j + 1][i]));
                let (c, d) = (vld1q_u32(&from[j + 2][i]), vld1q_u32(&from[j + 3][i]));
                let (x, y, z, w) = (vtrn1q_u32(a, b), vtrn2q_u32(a, b), vtrn1q_u32(c, d), vtrn2q_u32(c, d));
                let wide = |v| vreinterpretq_u64_u32(v);
                let back = |v| vreinterpretq_u32_u64(v);
                vst1q_u32(&mut to[i][j], back(vtrn1q_u64(wide(x), wide(z))));
                vst1q_u32(&mut to[i + 1][j], back(vtrn1q_u64(wide(y), wide(w))));
                vst1q_u32(&mut to[i + 2][j], back(vtrn2q_u64(wide(x), wide(z))));
                vst1q_u32(&mut to[i + 3][j], back(vtrn2q_u64(wide(y), wide(w))));
            }
            #[cfg(not(target_arch = "aarch64"))]
            for a in 0..4 {
                for b in 0..4 {
                    to[i + b][j + a] = from[j + a][i + b];
                }
            }
        }
    }
}

/// the bits of 32 rows turned: bit i of row r to bit r of row i
fn turned_bits(mut a: [u32; T]) -> [u32; T] {
    let (mut s, mut m) = (16, 0xffffu32);
    while s > 0 {
        let mut k = 0;
        while k < T {
            let t = (a[k] >> s ^ a[k + s]) & m;
            a[k] ^= t << s;
            a[k + s] ^= t;
            k = (k + s + 1) & !s;
        }
        s >>= 1;
        m ^= m << s;
    }
    a
}

const BIT: [u32; T] = {
    let (mut a, mut k) = ([0; T], 0);
    while k < T {
        a[k] = 1 << k;
        k += 1;
    }
    a
};

/// all ones where the bit `i` does not stand: a step that may not be taken costs more than any
#[inline(always)]
fn shut(bits: u32, i: usize) -> u32 {
    if bits & BIT[i] == 0 { u32::MAX } else { 0 }
}

/// A ROW FROM THE ONE BEFORE IT: each cell by the step from the cell straight behind it and by the two aslant, where the cells it passes between are open. A step costs the price of the
/// cell a way ends it on: seen from the targets (`BACK_`) of the one it comes from here, `pb`, seen from the sources of its own, `pi`. -> whether any came cheaper; and `which` cells
/// did, in any of the rows asked
#[inline(always)]
fn row<const BACK_: bool>(before: &[u32; R], its: &mut [u32; R], pb: &[u32; R], pi: &[u32; R], ob: u64, oi: u64, which: &mut [u32; T]) -> bool {
    let mut better = 0;
    let (here, left, right) = ((oi >> 1) as u32, ((oi & ob & oi << 1) >> 1) as u32, ((oi & ob & oi >> 1) >> 1) as u32);
    for i in 1..T + 1 {
        let (p, l, r) = if BACK_ { (pb[i], slant(pb[i - 1]), slant(pb[i + 1])) } else { (pi[i], slant(pi[i]), slant(pi[i])) };
        let n = its[i]
            .min((before[i] + p) | shut(here, i - 1))
            .min((before[i - 1] + l) | shut(left, i - 1))
            .min((before[i + 1] + r) | shut(right, i - 1));
        let new = n ^ its[i];
        better |= new;
        which[i - 1] |= new;
        its[i] = n;
    }
    better != 0
}

/// ...where all its cells and those before are open at one price
#[inline(always)]
fn even_row(before: &[u32; R], its: &mut [u32; R], p: u32, q: u32, which: &mut [u32; T]) -> bool {
    let mut better = 0;
    for i in 1..T + 1 {
        let n = its[i].min(before[i] + p).min(before[i - 1].min(before[i + 1]) + q);
        let new = n ^ its[i];
        better |= new;
        which[i - 1] |= new;
        its[i] = n;
    }
    better != 0
}

/// a bit for each of 32 numbers that is not 0
#[inline(always)]
fn any(a: &[u32; T]) -> u32 {
    let mut b = [0u8; T];
    for i in 0..T {
        b[i] = if a[i] != 0 { 1 << (i % 8) } else { 0 };
    }
    u32::from_le_bytes(std::array::from_fn(|k| b[k * 8..][..8].iter().fold(0, |a, &x| a | x)))
}

/// the rows a sweep down, or up, has anything to hand on from
const ON: u32 = u32::MAX >> 1;
const BACK: u32 = !1;

impl Side {
    /// A SWEEP DOWN over its rows, from the first that has news for the next (`told`, a bit each) for as long as anything comes cheaper or has news. -> (the rows in which something
    /// did, the columns)
    #[inline(always)]
    fn down<const BACK_: bool>(&mut self, told: u32, even: u32) -> (u32, u32) {
        let (mut rows, mut which) = (0, [0; T]);
        for j in told.trailing_zeros() as usize + 2..T + 1 {
            let (a, b) = self.d.split_at_mut(j);
            let new = if even > 0 {
                even_row(&a[j - 1], &mut b[0], even, slant(even), &mut which)
            } else {
                row::<BACK_>(&a[j - 1], &mut b[0], &self.p[j - 1], &self.p[j], self.open[j - 1], self.open[j], &mut which)
            };
            rows |= (new as u32) << (j - 1);
            if !new && told >> (j - 1) == 0 {
                break;
            }
        }
        (rows, if rows > 0 { any(&which) } else { 0 })
    }

    /// ...and up
    #[inline(always)]
    fn up<const BACK_: bool>(&mut self, told: u32, even: u32) -> (u32, u32) {
        let (mut rows, mut which) = (0, [0; T]);
        for j in (1..T - told.leading_zeros() as usize).rev() {
            let (a, b) = self.d.split_at_mut(j + 1);
            let new = if even > 0 {
                even_row(&b[0], &mut a[j], even, slant(even), &mut which)
            } else {
                row::<BACK_>(&b[0], &mut a[j], &self.p[j + 1], &self.p[j], self.open[j + 1], self.open[j], &mut which)
            };
            rows |= (new as u32) << (j - 1);
            if !new && told & (2u32 << (j - 1)).wrapping_sub(1) == 0 {
                break;
            }
        }
        (rows, if rows > 0 { any(&which) } else { 0 })
    }
}

/// of a tile's rows or columns, those a sweep has news from: a cell in them came cheaper, and the sweep that way has not been over it since; and the rows that changed at all
#[derive(Default, Clone, Copy)]
struct News {
    down: u32,
    up: u32,
    right: u32,
    left: u32,
    rows: u32,
}

impl News {
    fn all(&mut self, rows: u32, cols: u32) {
        *self = News { down: self.down | rows, up: self.up | rows, right: self.right | cols, left: self.left | cols, rows: self.rows | rows };
    }
}

/// THE TILES THAT WAIT, by what the cheapest way that leads through their news can cost: a ring of buckets so wide
#[derive(Default)]
struct Waiting {
    line: Vec<Vec<u32>>,
    wide: u32,
    b: u32,
    held: usize,
}

impl Waiting {
    fn put(&mut self, k: u32, c: u32) {
        let n = self.line.len() as u32;
        // (farther than the ring reaches: in its last bucket, and put on from there)
        let b = (c / self.wide).max(self.b).min(self.b + n - 1);
        self.line[(b % n) as usize].push(k);
        self.held += 1;
    }
}

const NONE: u32 = u32::MAX;

/// A TILE OF THE WINDOW AS ONE SIDE KNOWS IT: where its costs stand (NONE: no way known to any cell of it), the least of them, and the least that is new to it
#[derive(Clone, Copy)]
struct Spot {
    cost: u32,
    least: u32,
    todo: u32,
}

/// A TILE OF PLACES: where its ways by a via stand; no way to one of its places and a via there costs more than `roof`; the layers that have yet to read it
#[derive(Clone, Copy)]
struct Place {
    by: u32,
    roof: u32,
    news: u32,
}

/// the tables of one side, and those of the ground, kept from one search to the next: a tile is filled when it is taken, and nothing else
#[derive(Default)]
struct Tables {
    spots: Vec<Spot>,
    places: Vec<Place>,
    /// what is left at least from any cell of a tile to where the other side begins
    air: Vec<u32>,
    costs: Vec<[u32; CELLS]>,
    bys: Vec<[u32; CELLS]>,
    queue: Waiting,
    taken: [usize; 2],
}

#[derive(Default)]
struct Grounds {
    at: Vec<u32>,
    places: Vec<u32>,
    tiles: Vec<Tile>,
    overs: Vec<Over>,
    taken: [usize; 2],
}

#[derive(Default)]
pub(crate) struct Kept {
    ground: Grounds,
    sides: [Tables; 2],
    work: Vec<(Side, Side)>,
}

/// one tile more of a table -> its number
fn another<X: Clone>(v: &mut Vec<X>, taken: &mut usize, x: impl FnOnce() -> X) -> u32 {
    if *taken == v.len() {
        let more = (v.len() / 2).max(16);
        v.resize(v.len() + more, x());
    }
    *taken += 1;
    *taken as u32 - 1
}

/// a window's layers, and its tiles down and across
#[derive(Clone, Copy)]
pub(crate) struct Size {
    pub nl: usize,
    pub down: usize,
    pub across: usize,
}

impl Size {
    pub fn one(&self) -> usize {
        self.down * self.across
    }

    /// the tile of a cell, and where in it that lies
    #[inline(always)]
    pub fn of(&self, (l, j, i): Cell) -> (usize, usize) {
        (l * self.one() + j / T * self.across + i / T, j % T * T + i % T)
    }
}

/// THE GROUND, read a tile at a time
struct Read<'a, G: Ground> {
    g: &'a mut G,
    k: &'a mut Grounds,
    size: Size,
}

impl<G: Ground> Read<'_, G> {
    /// a tile's ground, read where it is not yet
    #[inline(always)]
    fn ground(&mut self, t: usize) -> usize {
        if self.k.at[t] == NONE {
            self.fetch(t);
        }
        self.k.at[t] as usize
    }

    #[cold]
    fn fetch(&mut self, t: usize) {
        let (l, k) = (t / self.size.one(), t % self.size.one());
        let n = another(&mut self.k.tiles, &mut self.k.taken[0], Tile::default);
        self.k.tiles[n as usize] = self.g.tile(l, k / self.size.across, k % self.size.across);
        self.k.at[t] = n;
    }

    /// the prices of a via at a tile's places, read where they are not yet
    fn over(&mut self, k: usize) -> usize {
        if self.k.places[k] == NONE {
            let n = another(&mut self.k.overs, &mut self.k.taken[1], || Over { v: [FAR; CELLS], least: FAR });
            self.g.over(k / self.size.across, k % self.size.across, &mut self.k.overs[n as usize]);
            self.k.places[k] = n;
        }
        self.k.places[k] as usize
    }

    /// the open cells of a row of a tile
    #[inline(always)]
    fn bits(&mut self, t: usize, r: usize) -> u32 {
        let g = self.ground(t);
        self.k.tiles[g].open[r]
    }

    /// ...of a column
    #[inline(always)]
    fn column(&mut self, t: usize, c: usize) -> u32 {
        let g = self.ground(t);
        self.k.tiles[g].open.iter().enumerate().fold(0, |b, (r, o)| b | (o >> c & 1) << r)
    }

    /// what a straight step costs on a cell of a tile
    #[inline(always)]
    fn price(&self, g: usize, k: usize) -> u32 {
        let t = &self.k.tiles[g];
        if t.same > 0 { t.same } else { told(self.g.prices(t.at)[k]) }
    }

    /// ...on a row of its cells
    #[inline(always)]
    fn prices(&self, g: usize, r: usize, to: &mut [u32]) {
        let (t, to): (_, &mut [u32; T]) = (&self.k.tiles[g], to.try_into().unwrap());
        if t.same > 0 {
            to.fill(t.same);
        } else {
            let its: &[u16; T] = self.g.prices(t.at)[r * T..][..T].try_into().unwrap();
            for i in 0..T {
                to[i] = told(its[i]);
            }
        }
    }
}

/// where a tile lies, and whether the window has one above it, below, before and past it
#[derive(Clone, Copy)]
struct At {
    t: usize,
    l: usize,
    k: usize,
    up: bool,
    down: bool,
    left: bool,
    right: bool,
}

/// WHAT IS LEFT AT LEAST from any cell of each tile to the nearest of some cells: the way through the air at the least price, by the cheapest of no via, one and two
pub(crate) fn through_air(size: Size, to: impl Iterator<Item = Cell>, led: &Led, out: &mut Vec<u32>) {
    let (one, most) = (size.one(), FAR / 2);
    // (no price is known: nothing is known of any way)
    if led.steps.iter().all(|&p| p == 0) {
        out.clear();
        return out.resize(size.nl * one, 0);
    }
    // (they are taken together in boxes of a quarter of a tile)
    let mut at = vec![[usize::MAX, 0, usize::MAX, 0]; 4 * one];
    let mut on = vec![false; size.nl];
    for (l, j, i) in to {
        on[l] = true;
        let b = &mut at[j / 16 * 2 * size.across + i / 16];
        *b = [b[0].min(j), b[1].max(j), b[2].min(i), b[3].max(i)];
    }
    at.retain(|b| b[0] != usize::MAX);
    // (which box of them is the nearest can hang on the price: a slanting step is rounded)
    let mut prices: Vec<u32> = led.steps.iter().copied().filter(|&p| p > 0).collect();
    prices.sort_unstable();
    prices.dedup();
    let place = |p: u32| prices.iter().position(|&q| q == p).unwrap_or(0);
    let via = led.via.min(most / 4);
    // (by layer: the price of the way without a via, where one of them lies on it; and with one)
    let lines: Vec<(Option<usize>, Option<usize>)> = (0..size.nl)
        .map(|l| {
            let p = led.steps[l];
            let other = (0..size.nl).filter(|&o| o != l && on[o] && led.steps[o] > 0).map(|o| led.steps[o]).min();
            ((p > 0 && on[l]).then(|| place(p)), other.map(|q| place(if p > 0 { q.min(p) } else { q })))
        })
        .collect();
    let mut way = vec![most; prices.len()];
    out.clear();
    out.resize(size.nl * one, 0);
    for k in 0..one {
        let (y, x) = (k / size.across * T, k % size.across * T);
        way.fill(most);
        for b in &at {
            let dj = b[0].saturating_sub(y + T - 1).max(y.saturating_sub(b[1])) as u32;
            let di = b[2].saturating_sub(x + T - 1).max(x.saturating_sub(b[3])) as u32;
            let (lo, hi) = (dj.min(di), dj.max(di));
            for (w, &p) in way.iter_mut().zip(&prices) {
                *w = (*w).min(((hi - lo) * p).saturating_add(lo * slant(p)));
            }
        }
        for (l, (none, other)) in lines.iter().enumerate() {
            let two = 2 * via + way[0];
            out[l * one + k] = two.min(none.map_or(most, |n| way[n])).min(other.map_or(most, |n| via + way[n]));
        }
    }
}

/// A MAP FROM ONE SIDE: from the targets (`BACK_`) what it costs to go to the nearest of them from a cell, from the sources what it costs to come to one from them
struct Map<'a, const BACK_: bool> {
    k: &'a mut Tables,
    size: Size,
    a: &'a mut Side,
    b: &'a mut Side,
    rows: Rim,
    cols: Rim,
    /// the tiles of its seeds, and what stands in them that no sweep has been over
    begun: Vec<(usize, News)>,
    /// how many tiles it has worked on
    tiles: usize,
}

impl<'a, const BACK_: bool> Map<'a, BACK_> {
    fn new(size: Size, k: &'a mut Tables, (a, b): &'a mut (Side, Side), wide: u32) -> Self {
        k.spots.clear();
        k.spots.resize(size.nl * size.one(), Spot { cost: NONE, least: FAR, todo: FAR });
        k.places.clear();
        k.places.resize(size.one(), Place { by: NONE, roof: FAR, news: 0 });
        k.taken = [0; 2];
        if k.queue.line.is_empty() {
            k.queue.line = vec![vec![]; 1 << 12];
        }
        k.queue.line.iter_mut().for_each(|l| l.clear());
        (k.queue.b, k.queue.held, k.queue.wide) = (0, 0, wide);
        Map { k, size, a, b, rows: [[FAR; R]; 2], cols: [[FAR; R]; 2], begun: vec![], tiles: 0 }
    }

    /// what the cheapest way known costs, from a cell or to it
    #[inline(always)]
    fn cost(&self, c: Cell) -> u32 {
        let (t, k) = self.size.of(c);
        let s = self.k.spots[t].cost;
        if s == NONE { FAR } else { self.k.costs[s as usize][k] }
    }

    /// a tile's costs, none known where it has none yet
    fn costs(&mut self, t: usize) -> usize {
        if self.k.spots[t].cost == NONE {
            let n = another(&mut self.k.costs, &mut self.k.taken[0], || [FAR; CELLS]);
            self.k.costs[n as usize].fill(FAR);
            self.k.spots[t].cost = n;
        }
        self.k.spots[t].cost as usize
    }

    /// it begins at these cells, each at no cost
    fn begin(&mut self, seeds: &[Cell]) {
        // (cells of a tile stand together, by their rows: most are of the tile of the one before)
        let (mut tile, mut n) = (usize::MAX, 0);
        for &c in seeds {
            let (t, k) = self.size.of(c);
            if t != tile {
                if self.k.spots[t].cost == NONE {
                    self.costs(t);
                    self.k.spots[t].todo = self.begun.len() as u32;
                    self.begun.push((t, News::default()));
                }
                (tile, n) = (t, self.k.spots[t].cost as usize);
            }
            self.k.costs[n][k] = 0;
            self.begun[self.k.spots[t].todo as usize].1.all(1 << (k / T), 1 << (k % T));
        }
        self.k.queue.b = self.begun.iter().map(|b| self.k.air[b.0]).min().unwrap_or(0) / self.k.queue.wide;
        for (t, _) in &self.begun {
            (self.k.spots[*t].todo, self.k.spots[*t].least) = (0, 0);
            self.k.queue.put(*t as u32, self.k.air[*t]);
        }
    }

    /// no way through any news still waiting costs less than this; `left`: what is left at least from a tile
    fn level(&self) -> u32 {
        if self.k.queue.held == 0 { FAR } else { self.k.queue.b.saturating_mul(self.k.queue.wide) }
    }

    /// THE TILE THAT IS NEXT: the one whose news can lead to the cheapest way; None: none to a way that costs no more than `best`
    fn next(&mut self, best: u32, left: impl Fn(usize) -> u32) -> Option<usize> {
        let ring = self.k.queue.line.len() as u32;
        while self.k.queue.held > 0 {
            let Some(t) = self.k.queue.line[(self.k.queue.b % ring) as usize].pop() else {
                self.k.queue.b += 1;
                if best < FAR && self.level() > best {
                    break;
                }
                continue;
            };
            self.k.queue.held -= 1;
            let t = t as usize;
            let c = self.k.spots[t].todo;
            if c == FAR {
                continue;
            }
            let all = c.saturating_add(left(t));
            if all > best || all >= FAR {
                continue;
            }
            if all / self.k.queue.wide > self.k.queue.b {
                self.k.queue.put(t as u32, all);
                continue;
            }
            self.k.spots[t].todo = FAR;
            return Some(t);
        }
        self.k.queue.held = 0;
        None
    }

    /// a tile's news: the least cost that is new to it
    #[inline(always)]
    fn tell(&mut self, t: usize, c: u32, best: u32) {
        let s = &mut self.k.spots[t];
        if c < s.todo {
            let all = c + self.k.air[t];
            if all <= best {
                s.todo = c;
                self.k.queue.put(t as u32, all);
            }
        }
    }

    /// A TILE WORKED ON. -> whether anything in it came cheaper
    fn work<G: Ground>(&mut self, read: &mut Read<G>, t: usize, best: u32) -> bool {
        let new = match self.begun.iter().position(|b| b.0 == t) {
            Some(n) => self.begun.swap_remove(n).1,
            None => News::default(),
        };
        let (k, z) = (t % self.size.one(), self.size);
        let (y, x) = (k / z.across, k % z.across);
        self.tiles += 1;
        self.visit(read, At { t, l: t / z.one(), k, up: y > 0, down: y + 1 < z.down, left: x > 0, right: x + 1 < z.across }, new, best)
    }

    fn visit<G: Ground>(&mut self, read: &mut Read<G>, s: At, mut new: News, best: u32) -> bool {
        let (t, w) = (s.t, self.size.across);
        let g = read.ground(t);
        let even = read.k.tiles[g].even();
        let mine = self.k.spots[t].cost;
        if mine == NONE {
            for r in 1..T + 1 {
                self.a.d[r][1..T + 1].fill(FAR);
            }
        } else {
            for (r, its) in self.k.costs[mine as usize].chunks_exact(T).enumerate() {
                self.a.d[r + 1][1..T + 1].copy_from_slice(its);
            }
        }
        // ITS OPEN CELLS AND THEIR PRICES
        let own = read.k.tiles[g].open;
        for r in 0..T {
            self.a.open[r + 1] = (own[r] as u64) << 1;
        }
        for (i, c) in turned_bits(own).into_iter().enumerate() {
            self.b.open[i + 1] = (c as u64) << 1;
        }
        for r in 1..T + 1 {
            if even == 0 {
                read.prices(g, r - 1, &mut self.a.p[r][1..T + 1]);
            } else if r == 1 || r == T {
                self.a.p[r][1..T + 1].fill(even);
                self.b.p[r][1..T + 1].fill(even);
            }
        }
        if even == 0 {
            edges(&self.a.p, &mut self.b.p);
        }
        // WHAT THE CELLS ROUND IT COST, where a way to them is known, and what a step does there
        (self.rows, self.cols) = ([[FAR; R]; 2], [[FAR; R]; 2]);
        for r in [0, R - 1] {
            (self.a.open[r], self.b.open[r]) = (0, 0);
        }
        for (q, there, o) in [(0, s.up, t.wrapping_sub(w)), (1, s.down, t + w)] {
            if there && self.k.spots[o].cost != NONE {
                let (r, last) = if q == 0 { (0, T - 1) } else { (R - 1, 0) };
                let (c, g) = (self.k.spots[o].cost as usize, read.ground(o));
                self.rows[q][1..T + 1].copy_from_slice(&self.k.costs[c][last * T..][..T]);
                self.a.open[r] = (read.k.tiles[g].open[last] as u64) << 1;
                read.prices(g, last, &mut self.a.p[r][1..T + 1]);
            }
        }
        for (q, there, o) in [(0, s.left, t.wrapping_sub(1)), (1, s.right, t + 1)] {
            if there && self.k.spots[o].cost != NONE {
                let (r, last) = if q == 0 { (0, T - 1) } else { (R - 1, 0) };
                let (c, g) = (self.k.spots[o].cost as usize, read.ground(o));
                let (c, its) = (&self.k.costs[c], &read.k.tiles[g]);
                let mut open = 0;
                for k in 0..T {
                    self.cols[q][k + 1] = c[k * T + last];
                    self.b.p[r][k + 1] = read.price(g, k * T + last);
                    open |= ((its.open[k] >> last & 1) as u64) << (k + 1);
                }
                self.b.open[r] = open;
            }
        }
        // (a corner leads in between the cells above or below it and beside it: their tiles are asked for that alone)
        for (south, east) in [(false, false), (false, true), (true, false), (true, true)] {
            if !(if south { s.down } else { s.up }) || !(if east { s.right } else { s.left }) {
                continue;
            }
            let (ov, oh) = (if south { t + w } else { t - w }, if east { t + 1 } else { t - 1 });
            let o = if east { ov + 1 } else { ov - 1 };
            if self.k.spots[o].cost == NONE {
                continue;
            }
            let (row_, col) = (if south { 0 } else { T - 1 }, if east { 0 } else { T - 1 });
            let c = self.k.costs[self.k.spots[o].cost as usize][row_ * T + col];
            if c == FAR {
                continue;
            }
            let g = read.ground(o);
            let p = read.price(g, row_ * T + col);
            let (r, i) = (if south { R - 1 } else { 0 }, if east { R - 1 } else { 0 });
            (self.rows[south as usize][i], self.cols[east as usize][r]) = (c, c);
            (self.a.p[r][i], self.b.p[i][r]) = (p, p);
            let above = read.bits(ov, row_) >> (T - 1 - col) & 1;
            let beside = read.bits(oh, T - 1 - row_) >> col & 1;
            self.a.open[r] |= (above as u64) << (if east { T } else { 1 });
            self.b.open[i] |= (beside as u64) << (if south { T } else { 1 });
        }
        // (each row with the cells beside it, each column with those above and below)
        for r in 1..T + 1 {
            self.a.open[r] |= (self.b.open[0] >> r & 1) | (self.b.open[R - 1] >> r & 1) << (R - 1);
            self.b.open[r] |= (self.a.open[0] >> r & 1) | (self.a.open[R - 1] >> r & 1) << (R - 1);
        }
        // what the vias of its places lead to it for
        if self.k.places[s.k].news >> s.l & 1 != 0 {
            self.k.places[s.k].news &= !(1 << s.l);
            let by = &self.k.bys[self.k.places[s.k].by as usize];
            let (mut which, mut rows) = ([0; T], 0);
            for r in 0..T {
                let m: &[u32; T] = by[r * T..][..T].try_into().unwrap();
                let d: &mut [u32; T] = (&mut self.a.d[r + 1][1..T + 1]).try_into().unwrap();
                let (open, mut better) = (own[r], 0);
                for i in 0..T {
                    let n = d[i].min(m[i] | shut(open, i));
                    let x = n ^ d[i];
                    better |= x;
                    which[i] |= x;
                    d[i] = n;
                }
                rows |= ((better != 0) as u32) << r;
            }
            new.all(rows, any(&which));
        }
        // THE STEPS INTO IT, AND ITS SWEEPS
        let across = self.enter(&mut new) > 0;
        if new.rows == 0 {
            return false;
        }
        let same = self.sweep(even, across, &mut new);
        // WHAT CAME CHEAPER is written, and told
        let n = self.costs(t);
        let mut least = FAR;
        for r in (0..T).filter(|r| new.rows >> r & 1 != 0) {
            let its: &[u32; T] = self.a.d[r + 1][1..T + 1].try_into().unwrap();
            self.k.costs[n][r * T..][..T].copy_from_slice(its);
            least = its.iter().fold(least, |m, &c| m.min(c));
        }
        self.k.spots[t].least = self.k.spots[t].least.min(least);
        self.by_via(read, s, least, best);
        if !same {
            edges(&self.a.d, &mut self.b.d);
        }
        self.leave(read, s, best);
        true
    }

    /// THE STEPS INTO A TILE from the cells round it -> how many more cells came cheaper by those over its first and last column than over its rows
    fn enter(&mut self, new: &mut News) -> i32 {
        let mut which = [[0; T]; 2];
        let into = |side: &mut Side, rim: &Rim, which: &mut [u32; T]| {
            [(0, 0, 1), (1, R - 1, T)].map(|(k, r, its)| {
                rim[k].iter().any(|&c| c < FAR) && row::<BACK_>(&rim[k], &mut side.d[its], &side.p[r], &side.p[its], side.open[r], side.open[its], which)
            })
        };
        let over = into(self.a, &self.rows, &mut which[0]);
        edges(&self.a.d, &mut self.b.d);
        let past = into(self.b, &self.cols, &mut which[1]);
        for k in [1, T] {
            for r in 1..T + 1 {
                self.a.d[r][k] = self.b.d[k][r];
            }
        }
        let (rows, cols) = (any(&which[1]), any(&which[0]));
        let ends = |on: [bool; 2]| (on[0] as u32, (on[1] as u32) << (T - 1));
        let ((top, bottom), (first, last)) = (ends(over), ends(past));
        new.down |= top | rows;
        new.up |= bottom | rows;
        new.right |= first | cols;
        new.left |= last | cols;
        new.rows |= top | bottom | rows;
        rows.count_ones() as i32 - cols.count_ones() as i32
    }

    /// ITS SWEEPS, those first that go the way more of the news comes in. A SWEEP'S GAINS NEED THE TWO SWEEPS ACROSS IT, NEVER THE ONE BACK: a cell reached by a step to the right is
    /// never left to the left for less than the cell before it reaches that one by a straight step; aslant to the left go the sweeps up and down as well. In a tile whose cells are
    /// all open at one price the cheapest way between two of its cells goes in two directions beside one another, so that one sweep each way has them all; in any other they go on
    /// until none has news for another. -> whether the columns stand as the rows do at the end
    fn sweep(&mut self, even: u32, mut across: bool, new: &mut News) -> bool {
        let mut same = false;
        if even == 0 {
            turned(&self.a.p, &mut self.b.p);
        }
        for turn in 0.. {
            if across {
                if new.right & ON | new.left & BACK != 0 {
                    turned(&self.a.d, &mut self.b.d);
                    let mut which = 0;
                    if new.right & ON != 0 {
                        which |= self.b.down::<BACK_>(new.right, even).1;
                    }
                    if new.left & BACK != 0 {
                        which |= self.b.up::<BACK_>(new.left, even).1;
                    }
                    if which != 0 {
                        turned(&self.b.d, &mut self.a.d);
                    }
                    same = true;
                    (new.down, new.up, new.rows) = (new.down | which, new.up | which, new.rows | which);
                }
                (new.right, new.left) = (0, 0);
            } else {
                let mut which = 0;
                if new.down & ON != 0 {
                    let (r, c) = self.a.down::<BACK_>(new.down, even);
                    (new.rows, which) = (new.rows | r, which | c);
                }
                if new.up & BACK != 0 {
                    let (r, c) = self.a.up::<BACK_>(new.up, even);
                    (new.rows, which) = (new.rows | r, which | c);
                }
                same &= which == 0;
                (new.down, new.up, new.right, new.left) = (0, 0, new.right | which, new.left | which);
            }
            across = !across;
            if even > 0 && turn == 1 || (new.down | new.right) & ON == 0 && (new.up | new.left) & BACK == 0 {
                break;
            }
        }
        same
    }

    /// what a way by a via at a tile's places makes cheaper for the other layers; `least`: of what came cheaper in it
    fn by_via<G: Ground>(&mut self, read: &mut Read<G>, s: At, least: u32, best: u32) {
        let (one, nl) = (self.size.one(), self.size.nl);
        // (where the cheapest of it cannot lead to a way worth having on any layer, nobody is told)
        let left = (0..nl).filter(|&o| o != s.l).map(|o| self.k.air[o * one + s.k]).min().unwrap_or(FAR);
        if least.saturating_add(left) > best || least >= self.k.places[s.k].roof {
            return;
        }
        let v = read.over(s.k);
        let low = read.k.overs[v].least;
        if low == FAR || least + low >= self.k.places[s.k].roof || (least + low).saturating_add(left) > best {
            return;
        }
        if self.k.places[s.k].by == NONE {
            let n = another(&mut self.k.bys, &mut self.k.taken[1], || [FAR; CELLS]);
            self.k.bys[n as usize].fill(FAR);
            self.k.places[s.k].by = n;
        }
        // (a via ends on open ground, a target in another's reach is come to by a step alone; a source there may be left by one)
        let g = read.ground(s.t);
        let open = if BACK_ { read.k.tiles[g].open } else { [u32::MAX; T] };
        let (by, over) = (&mut self.k.bys[self.k.places[s.k].by as usize], &read.k.overs[v].v);
        let (mut cheaper, mut most) = (FAR, 0);
        for r in 0..T {
            let m: &mut [u32; T] = (&mut by[r * T..][..T]).try_into().unwrap();
            let v: &[u32; T] = over[r * T..][..T].try_into().unwrap();
            let d: &[u32; T] = self.a.d[r + 1][1..T + 1].try_into().unwrap();
            for i in 0..T {
                let c = (d[i] + v[i]) | shut(open[r], i);
                cheaper = cheaper.min(if c < m[i] { c } else { FAR });
                m[i] = m[i].min(c);
                most = most.max(if v[i] == FAR { 0 } else { m[i] });
            }
        }
        self.k.places[s.k].roof = most;
        for o in (0..nl).filter(|&o| o != s.l && cheaper < FAR) {
            let t = o * one + s.k;
            if cheaper + self.k.air[t] <= best {
                // (a layer no way leads over has no open cell)
                let g = read.ground(t);
                if read.k.tiles[g].open.iter().any(|&o| o != 0) {
                    self.k.places[s.k].news |= 1 << o;
                    self.tell(t, cheaper, best);
                }
            }
        }
    }

    /// THE STEPS OUT OF A TILE: what they make cheaper than it stands is told to the tile it stands in
    fn leave<G: Ground>(&mut self, read: &mut Read<G>, s: At, best: u32) {
        let (t, w) = (s.t, self.size.across);
        for (rows, past, there, o) in [(true, 0, s.up, t.wrapping_sub(w)), (true, 1, s.down, t + w), (false, 0, s.left, t.wrapping_sub(1)), (false, 1, s.right, t + 1)] {
            if !there {
                continue;
            }
            let (r, last, its) = if past == 0 { (0, 1, T - 1) } else { (R - 1, T, 0) };
            let (side, rim) = if rows { (&*self.a, &self.rows[past]) } else { (&*self.b, &self.cols[past]) };
            // (nothing on that side can gain, whatever is open there, or lead to a way worth having)
            let d = &side.d[last];
            let least = d[1..T + 1].iter().fold(FAR, |m, &c| m.min(c));
            if least == FAR || least.saturating_add(self.k.air[o]) > best || !worth(d, rim) {
                continue;
            }
            let bits = if rows { read.bits(o, its) } else { read.column(o, its) };
            let side = if rows { &mut *self.a } else { &mut *self.b };
            side.open[r] = (bits as u64) << 1;
            if !BACK_ {
                let g = read.ground(o);
                for i in 0..T {
                    side.p[r][i + 1] = read.price(g, if rows { its * T + i } else { i * T + its });
                }
            }
            let was = *rim;
            let mut n = was;
            // (from the tile's own cells alone: what comes from those past its corners is for their tiles to tell)
            row::<BACK_>(&side.d[last], &mut n, &side.p[last], &side.p[r], side.open[last], side.open[r], &mut [0; T]);
            let least = (1..T + 1).fold(FAR, |m, i| m.min(if n[i] < was[i] { n[i] } else { FAR }));
            if least < FAR {
                self.tell(o, least, best);
            }
        }
        // the corners
        for (south, east) in [(false, false), (false, true), (true, false), (true, true)] {
            if !(if south { s.down } else { s.up }) || !(if east { s.right } else { s.left }) {
                continue;
            }
            let (r, i) = (if south { T } else { 1 }, if east { T } else { 1 });
            let d = self.a.d[r][i];
            if d == FAR {
                continue;
            }
            let (ov, oh) = (if south { t + w } else { t - w }, if east { t + 1 } else { t - 1 });
            let o = if east { ov + 1 } else { ov - 1 };
            let (row_, col) = (if south { 0 } else { T - 1 }, if east { 0 } else { T - 1 });
            let was = if self.k.spots[o].cost == NONE { FAR } else { self.k.costs[self.k.spots[o].cost as usize][row_ * T + col] };
            if d >= was || d.saturating_add(self.k.air[o]) > best {
                continue;
            }
            let p = if BACK_ {
                self.a.p[r][i]
            } else {
                let g = read.ground(o);
                read.price(g, row_ * T + col)
            };
            let c = d + slant(p);
            if c < was && read.bits(o, row_) >> col & 1 != 0 && read.bits(ov, row_) >> (i - 1) & 1 != 0 && read.bits(oh, r - 1) >> col & 1 != 0 {
                self.tell(o, c, best);
            }
        }
    }
}

/// THE SEARCH: the map from the targets, as far as it is needed, and where that grows one from the sources beside it
pub(crate) struct Search<'a, G: Ground> {
    read: Read<'a, G>,
    to: Map<'a, true>,
    from: Map<'a, false>,
    /// the cheapest way known from a source to a target
    pub best: u32,
}

/// so many tiles are worked on from the targets before the sources are asked too
const SOON: usize = 16;

impl<'a, G: Ground> Search<'a, G> {
    /// a search over a window; `step`: the least price of a step
    pub(crate) fn new(g: &'a mut G, kept: &'a mut Kept, size: Size, step: u32) -> Self {
        let Kept { ground, sides, work } = kept;
        ground.at.clear();
        ground.at.resize(size.nl * size.one(), NONE);
        ground.places.clear();
        ground.places.resize(size.one(), NONE);
        ground.taken = [0; 2];
        if work.is_empty() {
            let side = || Side { d: [[FAR; R]; R], p: [[1; R]; R], open: [0; R] };
            work.extend([(side(), side()), (side(), side())]);
        }
        let ([one, two], [a, b]) = (sides, &mut work[..]) else { unreachable!() };
        // (a bucket of the queues is a quarter of a tile wide)
        let wide = (step * T as u32 / 4).max(1);
        Search { read: Read { g, k: ground, size }, to: Map::new(size, one, a, wide), from: Map::new(size, two, b, wide), best: FAR }
    }

    /// THE CHEAPEST WAY from one of `led.ends` to one of `targets`, its cost `best` (FAR: there is none). `sources`: the cells themselves that the ends are left from. Afterwards the
    /// cost of every cell on every cheapest way stands in the map from the targets for good.
    ///
    /// That map goes on until no news of it can lead to a way that costs no more than the best known. What is left from a tile is the way through the air; and once the sources are
    /// asked as well, no less than what their map has found to the cheapest cell of the tile, or than what it has found nothing below: a way that is still to be found from them
    /// costs `level` in all at least, so to a cell no less than that without the rest of it, through the air, to the targets. A net shut in at either end is known to be so when the
    /// pocket there is asked out, and dear ground at the far end is paid for before the open ground this side is asked.
    pub(crate) fn find(&mut self, targets: &[Cell], sources: &[Cell], led: &Led) {
        let size = self.read.size;
        through_air(size, led.ends.iter().map(|e| e.0), led, &mut self.to.k.air);
        let mut ends: Vec<(usize, usize, u32)> = led.ends.iter().map(|&(c, more)| (size.of(c).0, size.of(c).1, more)).collect();
        ends.sort_unstable();
        self.to.begin(targets);
        // (how much the way through the air can differ within a tile)
        let wide: Vec<u32> = led.steps.iter().map(|&p| (T as u32 - 1) * slant(p.max(1))).collect();
        let (mut asked, mut through) = (false, false);
        loop {
            let level = if through { FAR } else if asked { self.from.level() } else { 0 };
            // WHAT IS LEFT from a tile (the text above)
            let (known, rest) = (&self.from.k.spots, &self.from.k.air);
            let air = std::mem::take(&mut self.to.k.air);
            let left = |t: usize| if asked { air[t].max(known[t].least.min(level.saturating_sub(rest[t] + wide[t / size.one()]))) } else { air[t] };
            let t = self.to.next(self.best, left);
            self.to.k.air = air;
            let Some(t) = t else { return };
            if self.to.work(&mut self.read, t, self.best) {
                let n = self.to.k.spots[t].cost as usize;
                for &(_, k, more) in &ends[ends.partition_point(|e| e.0 < t)..ends.partition_point(|e| e.0 <= t)] {
                    self.best = self.best.min(self.to.k.costs[n][k].saturating_add(more));
                }
                self.meet(t);
            }
            if self.to.tiles < SOON || through || sources.is_empty() {
                continue;
            }
            if !asked {
                asked = true;
                through_air(size, targets.iter().copied(), led, &mut self.from.k.air);
                self.from.begin(sources);
            }
            while !through && self.from.tiles < self.to.tiles {
                let air = std::mem::take(&mut self.from.k.air);
                let t = self.from.next(self.best, |t| air[t]);
                self.from.k.air = air;
                match t {
                    None => through = true,
                    Some(t) => {
                        if self.from.work(&mut self.read, t, self.best) {
                            self.meet(t);
                        }
                    }
                }
            }
        }
    }

    /// a way over a tile both sides have come to
    fn meet(&mut self, t: usize) {
        let (a, b) = (self.to.k.spots[t].cost, self.from.k.spots[t].cost);
        if a != NONE && b != NONE && self.to.k.spots[t].least.saturating_add(self.from.k.spots[t].least) < self.best {
            let (a, b) = (&self.to.k.costs[a as usize], &self.from.k.costs[b as usize]);
            self.best = a.iter().zip(b).fold(self.best, |m, (x, y)| m.min(x + y));
        }
    }
}

/// the first and last column handed from the rows to the columns
fn edges(from: &Rows, to: &mut Rows) {
    for k in [1, T] {
        for r in 1..T + 1 {
            to[k][r] = from[r][k];
        }
    }
}

/// whether a step from a row could make any cell of the next cheaper, were they all open and the step for nothing
#[inline(always)]
fn worth(d: &[u32; R], rim: &[u32; R]) -> bool {
    let mut gain = 0;
    for i in 1..T + 1 {
        gain |= (d[i].min(d[i - 1].min(d[i + 1])) < rim[i]) as u32;
    }
    gain != 0
}

/// WHAT A WAY IS READ OFF: the costs of a map, and the ground it was made on, by cell of the window
pub(crate) trait Costs {
    fn cost(&self, c: Cell) -> u32;
    fn open(&mut self, c: Cell) -> bool;
    fn price(&mut self, c: Cell) -> u32;
    /// what a via costs at a place, FAR where none may stand
    fn via(&mut self, j: usize, i: usize) -> u32;
    /// layers, rows, columns
    fn size(&self) -> Cell;
}

/// the steps, rows and columns, in the order they are asked: the slanting ones first, so that a way bends where it begins and runs straight where it ends. On boards drawn full that plans more
/// nets than the straight ones first, on the others as many; why it does is not understood
pub(crate) const STEPS: [(i32, i32); 8] = [(1, 1), (1, -1), (-1, 1), (-1, -1), (0, 1), (0, -1), (1, 0), (-1, 0)];

/// THE CHEAPEST WAY FROM A CELL TO A TARGET, read off a map: from cell to cell as their costs say, by the first of STEPS that is as cheap as any, else by a via to the first layer. It is the
/// same whoever made the map, and the order is the same for every net: where many ways cost the same, two nets side by side take the same turns
pub(crate) fn read_off(m: &mut dyn Costs, from: Cell) -> Vec<Cell> {
    let (nl, h, w) = m.size();
    let (mut c, mut way) = (from, vec![from]);
    while m.cost(c) > 0 {
        let ((l, j, i), its) = (c, m.cost(c));
        let step = STEPS.into_iter().find_map(|(dj, di)| {
            let (y, x, aslant) = (j as i32 + dj, i as i32 + di, dj != 0 && di != 0);
            if y < 0 || x < 0 || y as usize >= h || x as usize >= w {
                return None;
            }
            let v = (l, y as usize, x as usize);
            let d = m.cost(v);
            if d >= its {
                return None;
            }
            let p = m.price(v);
            let fits = d + (if aslant { slant(p) } else { p }) == its && (!aslant || m.open((l, v.1, i)) && m.open((l, j, v.2))) && (d == 0 || m.open(v));
            fits.then_some(v)
        });
        let next = step.or_else(|| {
            let p = m.via(j, i);
            (0..nl).map(|o| (o, j, i)).find(|&v| v.0 != l && p < FAR && m.cost(v).saturating_add(p) == its && m.open(v))
        });
        match next {
            Some(v) => c = v,
            // (a map that does not hold together: no way rather than one that ends nowhere)
            None => return vec![],
        }
        way.push(c);
    }
    way
}

impl<G: Ground> Costs for Search<'_, G> {
    fn cost(&self, c: Cell) -> u32 {
        self.to.cost(c)
    }

    fn open(&mut self, c: Cell) -> bool {
        let (t, k) = self.read.size.of(c);
        self.read.bits(t, k / T) >> (k % T) & 1 != 0
    }

    fn price(&mut self, c: Cell) -> u32 {
        let (t, k) = self.read.size.of(c);
        let g = self.read.ground(t);
        self.read.price(g, k)
    }

    fn via(&mut self, j: usize, i: usize) -> u32 {
        let (t, k) = self.read.size.of((0, j, i));
        let n = self.read.over(t);
        self.read.k.overs[n].v[k]
    }

    fn size(&self) -> Cell {
        let z = self.read.size;
        (z.nl, z.down * T, z.across * T)
    }
}
