//! Dense per-layer store for the obstacle map's layer-proximity costs.
//!
//! The obstacle map held `FxHashMap<u64, i32>` per layer, and the A* step
//! looks a cost up for every neighbour it expands, so each expansion paid a
//! hash probe. This grid answers the same lookup with a bounds check and two
//! loads: a dense table over a window of 16 x 16 cell tiles maps each tile to
//! a lazily allocated block of costs (or NONE), two bytes each while they all
//! fit in that and four from then on.
//!
//! Semantics are exactly the map's: a cell is present iff its cost is
//! nonzero (only positive costs are ever stored, as a running max from 0),
//! an absent cell reads 0, `len()` is the number of present cells and
//! `for_each` visits every present cell once (no caller depends on order).
//!
//! Memory is bounded: the table never covers more than TABLE_MAX_TILES tiles
//! and at most TILE_CAP tiles are allocated. A cell that does not fit (far
//! coordinates, or the tile cap reached) goes to an overflow hash map, and
//! from then until `clear` no tile is allocated and the table does not grow,
//! so a cell is in the overflow map iff its tile has no block. Pathological
//! input degrades speed, never values.

use rustc_hash::FxHashMap;
use std::sync::Arc;

use crate::types::pack_xy;

const SHIFT: i32 = 4;
const SIDE: i32 = 1 << SHIFT;
const MASK: i32 = SIDE - 1;
const CELLS: usize = (SIDE * SIDE) as usize;
const NONE: u32 = u32::MAX;
/// Tiles of margin added on each side when the table grows.
const GROW_MARGIN: i32 = 8;
/// Largest table (tiles): 2^20 tiles = 4 MiB of indices, 16384 x 16384 cells.
const TABLE_MAX_TILES: i64 = 1 << 20;
/// Most cost blocks per layer: 2^16 x 512 bytes = 32 MiB, 64 where every one
/// holds a cost past two bytes.
const TILE_CAP: usize = 1 << 16;

/// The costs of a tile. A copy of the grid shares them: a block is copied when
/// the one or the other first writes to it.
#[derive(Clone)]
enum Block {
    Short(Arc<[u16; CELLS]>),
    Long(Arc<[i32; CELLS]>),
}

impl Block {
    #[inline]
    fn at(&self, o: usize) -> i32 {
        match self {
            Block::Short(t) => t[o] as i32,
            Block::Long(t) => t[o],
        }
    }

    /// `cost` there, more than what it holds
    #[inline]
    fn put(&mut self, o: usize, cost: i32) {
        match self {
            Block::Short(t) if cost <= u16::MAX as i32 => Arc::make_mut(t)[o] = cost as u16,
            Block::Long(t) => Arc::make_mut(t)[o] = cost,
            Block::Short(t) => {
                let mut wide: [i32; CELLS] = std::array::from_fn(|k| t[k] as i32);
                wide[o] = cost;
                *self = Block::Long(Arc::new(wide));
            }
        }
    }
}

#[inline]
fn off(gx: i32, gy: i32) -> usize {
    (((gy & MASK) << SHIFT) | (gx & MASK)) as usize
}

#[derive(Default)]
pub struct ProxGrid {
    /// Window in tile coordinates.
    tx0: i32,
    ty0: i32,
    tw: i32, // 0 = no table
    th: i32,
    table: Vec<u32>,
    /// Allocated cost blocks; the first `used` are live, the rest are a pool
    /// kept zeroed for reuse after `clear`.
    tiles: Vec<Block>,
    /// Absolute tile coordinates of each live block.
    keys: Vec<(i32, i32)>,
    used: usize,
    overflow: FxHashMap<u64, i32>,
    /// A cell went to the overflow map: no new blocks, no growth until clear.
    spilled: bool,
    len: usize,
}

impl Clone for ProxGrid {
    fn clone(&self) -> Self {
        if self.len == 0 {
            return ProxGrid::default();
        }
        ProxGrid {
            tx0: self.tx0,
            ty0: self.ty0,
            tw: self.tw,
            th: self.th,
            table: self.table.clone(),
            tiles: self.tiles[..self.used].to_vec(),
            keys: self.keys.clone(),
            used: self.used,
            overflow: self.overflow.clone(),
            spilled: self.spilled,
            len: self.len,
        }
    }
}

impl ProxGrid {
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    #[inline]
    fn slot(&self, tx: i32, ty: i32) -> Option<usize> {
        let x = tx.wrapping_sub(self.tx0) as u32;
        let y = ty.wrapping_sub(self.ty0) as u32;
        if x < self.tw as u32 && y < self.th as u32 {
            Some(y as usize * self.tw as usize + x as usize)
        } else {
            None
        }
    }

    /// The stored cost, 0 when absent.
    #[inline]
    pub fn get(&self, gx: i32, gy: i32) -> i32 {
        if let Some(s) = self.slot(gx >> SHIFT, gy >> SHIFT) {
            let i = self.table[s];
            if i != NONE {
                return self.tiles[i as usize].at(off(gx, gy));
            }
        }
        if self.overflow.is_empty() {
            return 0;
        }
        self.overflow.get(&pack_xy(gx, gy)).copied().unwrap_or(0)
    }

    /// Grow the table to cover tiles [tx_lo..=tx_hi] x [ty_lo..=ty_hi] plus a
    /// margin. False when that would pass TABLE_MAX_TILES.
    fn grow(&mut self, tx_lo: i32, ty_lo: i32, tx_hi: i32, ty_hi: i32) -> bool {
        let (mut x0, mut y0, mut x1, mut y1) = (
            tx_lo as i64 - GROW_MARGIN as i64,
            ty_lo as i64 - GROW_MARGIN as i64,
            tx_hi as i64 + GROW_MARGIN as i64,
            ty_hi as i64 + GROW_MARGIN as i64,
        );
        if self.tw > 0 {
            x0 = x0.min(self.tx0 as i64);
            y0 = y0.min(self.ty0 as i64);
            x1 = x1.max(self.tx0 as i64 + self.tw as i64 - 1);
            y1 = y1.max(self.ty0 as i64 + self.th as i64 - 1);
        }
        let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
        if w * h > TABLE_MAX_TILES {
            return false;
        }
        let mut table = vec![NONE; (w * h) as usize];
        for (i, &(tx, ty)) in self.keys[..self.used].iter().enumerate() {
            table[((ty as i64 - y0) * w + (tx as i64 - x0)) as usize] = i as u32;
        }
        self.tx0 = x0 as i32;
        self.ty0 = y0 as i32;
        self.tw = w as i32;
        self.th = h as i32;
        self.table = table;
        true
    }

    /// Make sure the table covers this tile range, unless spilled or capped.
    fn reserve(&mut self, tx_lo: i32, ty_lo: i32, tx_hi: i32, ty_hi: i32) {
        if self.spilled {
            return;
        }
        let covered = self.tw > 0
            && self.slot(tx_lo, ty_lo).is_some()
            && self.slot(tx_hi, ty_hi).is_some();
        if !covered && !self.grow(tx_lo, ty_lo, tx_hi, ty_hi) {
            self.spilled = true;
        }
    }

    /// Block index for a cell's tile, allocating it when allowed.
    #[inline]
    fn block_for(&mut self, gx: i32, gy: i32) -> Option<usize> {
        let (tx, ty) = (gx >> SHIFT, gy >> SHIFT);
        if !self.spilled && self.slot(tx, ty).is_none() {
            self.reserve(tx, ty, tx, ty);
        }
        let s = self.slot(tx, ty)?;
        let i = self.table[s];
        if i != NONE {
            return Some(i as usize);
        }
        if self.spilled || self.used >= TILE_CAP {
            self.spilled = true;
            return None;
        }
        if self.used == self.tiles.len() {
            self.tiles.push(Block::Short(Arc::new([0; CELLS])));
        }
        self.keys.truncate(self.used);
        self.keys.push((tx, ty));
        self.table[s] = self.used as u32;
        self.used += 1;
        Some(self.used - 1)
    }

    /// Store max(current, cost); cost must be > 0.
    #[inline]
    pub fn set_max(&mut self, gx: i32, gy: i32, cost: i32) {
        debug_assert!(cost > 0);
        match self.block_for(gx, gy) {
            Some(b) => {
                let (t, o) = (&mut self.tiles[b], off(gx, gy));
                let was = t.at(o);
                if was < cost {
                    self.len += (was == 0) as usize;
                    t.put(o, cost);
                }
            }
            None => {
                let e = self.overflow.entry(pack_xy(gx, gy)).or_insert(0);
                if *e == 0 {
                    self.len += 1;
                }
                *e = (*e).max(cost);
            }
        }
    }

    /// Cover a batch's bounding box (cells) with one table growth.
    pub fn reserve_cells(&mut self, gx_lo: i32, gy_lo: i32, gx_hi: i32, gy_hi: i32) {
        self.reserve(gx_lo >> SHIFT, gy_lo >> SHIFT, gx_hi >> SHIFT, gy_hi >> SHIFT);
    }

    /// Remove every cost. Blocks that no copy shares are zeroed and kept for
    /// reuse; the table keeps its window.
    pub fn clear(&mut self) {
        for i in 0..self.used {
            let (tx, ty) = self.keys[i];
            if let Some(s) = self.slot(tx, ty) {
                self.table[s] = NONE;
            }
        }
        let used = self.used;
        let mut i = 0;
        self.tiles.retain_mut(|t| {
            i += 1;
            i > used
                || match t {
                    Block::Short(t) => Arc::get_mut(t).map(|t| t.fill(0)).is_some(),
                    Block::Long(_) => false,
                }
        });
        self.keys.clear();
        self.used = 0;
        self.overflow.clear();
        self.spilled = false;
        self.len = 0;
    }

    /// Release the block pool and excess capacity.
    pub fn shrink_to_fit(&mut self) {
        self.tiles.truncate(self.used);
        self.tiles.shrink_to_fit();
        self.keys.shrink_to_fit();
        self.overflow.shrink_to_fit();
        if self.len == 0 {
            self.tw = 0;
            self.th = 0;
            self.table = Vec::new();
        }
    }

    /// Visit every present cell as (pack_xy key, cost).
    pub fn for_each(&self, mut f: impl FnMut(u64, i32)) {
        for i in 0..self.used {
            let (tx, ty) = self.keys[i];
            for o in 0..CELLS {
                let v = self.tiles[i].at(o);
                if v != 0 {
                    let gx = (tx << SHIFT) | (o as i32 & MASK);
                    let gy = (ty << SHIFT) | (o as i32 >> SHIFT);
                    f(pack_xy(gx, gy), v);
                }
            }
        }
        for (&k, &v) in self.overflow.iter() {
            f(k, v);
        }
    }

    /// Bytes held (table, blocks incl. pool, overflow estimate).
    pub fn heap_bytes(&self) -> usize {
        self.table.capacity() * 4
            + self.tiles.iter().map(|t| if let Block::Short(_) = t { 2 * CELLS } else { 4 * CELLS }).sum::<usize>()
            + self.keys.capacity() * 8
            + self.overflow.capacity() * 13
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(s: &mut u64) -> u64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        *s >> 33
    }

    fn check(g: &ProxGrid, m: &FxHashMap<u64, i32>, probes: &[(i32, i32)]) {
        assert_eq!(g.len(), m.len());
        for &(x, y) in probes {
            let want = m.get(&pack_xy(x, y)).copied().unwrap_or(0);
            assert_eq!(g.get(x, y), want, "cell {x},{y}");
        }
        let mut seen: FxHashMap<u64, i32> = FxHashMap::default();
        g.for_each(|k, v| {
            assert!(seen.insert(k, v).is_none());
        });
        assert_eq!(&seen, m);
    }

    fn run(seed: u64, span: i32, far: bool) {
        let mut s = seed;
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        for round in 0..4 {
            let mut probes = Vec::new();
            for _ in 0..4000 {
                let mut x = (lcg(&mut s) % (2 * span as u64)) as i32 - span;
                let mut y = (lcg(&mut s) % (2 * span as u64)) as i32 - span;
                if far && lcg(&mut s) % 50 == 0 {
                    x = x.wrapping_mul(1 << 14);
                    y = y.wrapping_add(i32::MIN / 2);
                }
                // (now and then more than two bytes hold)
                let c = 1 + (lcg(&mut s) % 1000) as i32 * if lcg(&mut s) % 200 == 0 { 900 } else { 1 };
                g.set_max(x, y, c);
                let e = m.entry(pack_xy(x, y)).or_insert(0);
                *e = (*e).max(c);
                probes.push((x, y));
                probes.push((x + 1, y - 1));
            }
            check(&g, &m, &probes);
            let c = g.clone();
            check(&c, &m, &probes);
            if round % 2 == 1 {
                g.clear();
                m.clear();
                check(&g, &m, &probes);
            }
        }
        g.shrink_to_fit();
        check(&g, &m, &[]);
    }

    #[test]
    fn matches_hashmap_dense() {
        for seed in 1..20 {
            run(seed, 70, false);
        }
    }

    #[test]
    fn matches_hashmap_far_coordinates() {
        for seed in 1..20 {
            run(seed, 3000, true);
        }
    }

    #[test]
    fn tile_cap_spills_to_overflow() {
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        // one cell per tile, more tiles than the cap
        let n = (TILE_CAP as i32) + 500;
        let row = 300;
        let mut probes = Vec::new();
        for i in 0..n {
            let (x, y) = ((i % row) * SIDE, (i / row) * SIDE);
            g.set_max(x, y, 1 + i % 7);
            *m.entry(pack_xy(x, y)).or_insert(0) = 1 + i % 7;
            if i % 97 == 0 {
                probes.push((x, y));
                probes.push((x + 1, y));
            }
        }
        assert!(g.spilled && !g.overflow.is_empty());
        check(&g, &m, &probes);
        g.clear();
        m.clear();
        g.set_max(5, 5, 3);
        m.insert(pack_xy(5, 5), 3);
        assert!(!g.spilled);
        check(&g, &m, &[(5, 5), (6, 5)]);
    }


    fn put(g: &mut ProxGrid, m: &mut FxHashMap<u64, i32>, x: i32, y: i32, c: i32) {
        g.set_max(x, y, c);
        let e = m.entry(pack_xy(x, y)).or_insert(0);
        *e = (*e).max(c);
    }

    fn bounded(g: &ProxGrid) {
        assert!((g.tw as i64) * (g.th as i64) <= TABLE_MAX_TILES);
        assert!(g.table.len() as i64 <= TABLE_MAX_TILES);
        assert!(g.used <= TILE_CAP && g.keys.len() == g.used);
    }

    #[test]
    fn tile_boundaries_and_i32_extremes() {
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        let edges = [-17, -16, -15, -1, 0, 1, 15, 16, 17, 31, 32];
        let mut probes = Vec::new();
        let mut c = 1;
        for &x in &edges {
            for &y in &edges {
                put(&mut g, &mut m, x, y, c);
                c = c % 9 + 1;
            }
        }
        for &x in &edges {
            for &y in &edges {
                for d in -1..=1 {
                    probes.push((x + d, y));
                    probes.push((x, y + d));
                }
            }
        }
        check(&g, &m, &probes);
        // extremes: far outside any table, must spill and keep values
        for &(x, y) in &[(i32::MIN, i32::MIN), (i32::MAX, i32::MAX), (i32::MIN, i32::MAX),
                         (i32::MAX, 0), (0, i32::MIN)] {
            put(&mut g, &mut m, x, y, 7);
            probes.push((x, y));
            probes.push((x.wrapping_add(1), y));
        }
        // after the spill, cells in existing blocks and in new tiles
        put(&mut g, &mut m, 3, 3, 100);
        put(&mut g, &mut m, 5000, -5000, 4);
        put(&mut g, &mut m, 5000, -5000, 2);
        probes.extend([(3, 3), (5000, -5000), (5001, -5000)]);
        assert!(g.spilled);
        check(&g, &m, &probes);
        bounded(&g);
        let cl = g.clone();
        check(&cl, &m, &probes);
    }

    /// Mirror of obstacle_map::set_layer_proximity_batch for one layer:
    /// bbox of the stored rows, one reserve, then rows in input order.
    fn batch(g: &mut ProxGrid, m: &mut FxHashMap<u64, i32>, rows: &[(i32, i32, i32)]) {
        let mut b = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
        for &(x, y, c) in rows {
            if c > 0 {
                b = (b.0.min(x), b.1.min(y), b.2.max(x), b.3.max(y));
            }
        }
        if b.0 <= b.2 {
            g.reserve_cells(b.0, b.1, b.2, b.3);
        }
        for &(x, y, c) in rows {
            if c > 0 {
                put(g, m, x, y, c);
            }
        }
    }

    #[test]
    fn batch_reserve_matches_map_incl_outlier_and_nonpositive() {
        let mut s = 99u64;
        for case in 0..6 {
            let mut g = ProxGrid::default();
            let mut m: FxHashMap<u64, i32> = FxHashMap::default();
            let mut probes = Vec::new();
            for round in 0..3 {
                let mut rows = Vec::new();
                for _ in 0..3000 {
                    let x = (lcg(&mut s) % 900) as i32 - 450 + round * 2000;
                    let y = (lcg(&mut s) % 900) as i32 - 450;
                    let c = (lcg(&mut s) % 40) as i32 - 5; // includes 0 and negatives
                    rows.push((x, y, c));
                    probes.push((x, y));
                }
                if case % 2 == 1 {
                    // one far outlier makes the bbox exceed the table cap
                    rows.push((i32::MAX - 3, i32::MIN + 3, 11));
                    probes.push((i32::MAX - 3, i32::MIN + 3));
                }
                if case >= 4 {
                    // outlier with cost 0 must not affect anything
                    rows.push((i32::MIN, i32::MIN, 0));
                }
                batch(&mut g, &mut m, &rows);
                check(&g, &m, &probes);
                bounded(&g);
                if case % 2 == 0 {
                    assert!(!g.spilled, "case {case} round {round}");
                }
            }
            g.clear();
            m.clear();
            check(&g, &m, &probes);
            batch(&mut g, &mut m, &[(1, 1, 5), (1, 1, 3), (-1, -1, 2)]);
            check(&g, &m, &[(1, 1), (-1, -1), (0, 0)]);
        }
    }

    #[test]
    fn clone_is_independent_and_clear_reuses_pool() {
        let mut g = ProxGrid::default();
        let mut m: FxHashMap<u64, i32> = FxHashMap::default();
        for i in 0..500 {
            put(&mut g, &mut m, i * 3 - 700, i * 5 - 1200, 1 + i % 13);
        }
        put(&mut g, &mut m, i32::MAX, 0, 9); // spilled state
        let mut c = g.clone();
        let mut mc = m.clone();
        put(&mut c, &mut mc, 1, 1, 77);
        put(&mut g, &mut m, 2, 2, 55);
        check(&g, &m, &[(1, 1), (2, 2), (i32::MAX, 0)]);
        check(&c, &mc, &[(1, 1), (2, 2), (i32::MAX, 0)]);
        // clear keeps the blocks no copy shares, zeroed: old cells read 0 in the new window use
        let (pool, all) = (g.tiles.iter().filter(|t| matches!(t, Block::Short(t) if Arc::strong_count(t) == 1)).count(), g.tiles.len());
        g.clear();
        m.clear();
        assert_eq!(g.tiles.len(), pool);
        assert!(pool < all && g.tiles.iter().all(|t| (0..CELLS).all(|o| t.at(o) == 0)));
        let mut lone = ProxGrid::default();
        (0..500).for_each(|i| lone.set_max(i * 3, i * 5, 1 + i));
        let pool = lone.tiles.len();
        lone.clear();
        assert!(lone.tiles.len() == pool && pool > 100 && lone.tiles.iter().all(|t| (0..CELLS).all(|o| t.at(o) == 0)));
        put(&mut g, &mut m, 40_000, 40_000, 3);
        let probes: Vec<(i32, i32)> = (0..500).map(|i| (i * 3 - 700, i * 5 - 1200)).collect();
        check(&g, &m, &probes);
        // clone of an empty grid, then use it
        let mut e = ProxGrid::default().clone();
        let mut me: FxHashMap<u64, i32> = FxHashMap::default();
        put(&mut e, &mut me, -3, 4, 2);
        check(&e, &me, &[(-3, 4), (4, -3)]);
        // the source grid is untouched by edits to the clone
        check(&c, &mc, &[(1, 1), (40_000, 40_000)]);
    }

    #[test]
    fn large_board_area_stays_dense_and_bounded() {
        // a 235 x 420 mm board at 0.1 mm = 2350 x 4200 cells,
        // every cell set: must fit in tiles (no spill) under the caps.
        let mut g = ProxGrid::default();
        g.reserve_cells(0, 0, 2349, 4199);
        for y in (0..4200).step_by(7) {
            for x in (0..2350).step_by(3) {
                g.set_max(x, y, 1 + (x ^ y) % 50);
            }
        }
        for y in 0..4200 {
            g.set_max(2349, y, 1);
            g.set_max(0, y, 1);
        }
        assert!(!g.spilled && g.overflow.is_empty());
        bounded(&g);
        let tiles = ((2350 + 15) / 16) * ((4200 + 15) / 16);
        assert!(g.used <= tiles, "{} > {}", g.used, tiles);
        assert!(g.heap_bytes() < 48 << 20, "{}", g.heap_bytes());
    }
}
