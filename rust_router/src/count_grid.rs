//! Tiled dense refcount grid: a drop-in store for the obstacle map's
//! per-cell reference counts (`blocked_cells`, `blocked_vias`, via rungs).
//!
//! The obstacle map used `FxHashMap<u64, u16>` per layer. Building a
//! board-global map stamps millions of cells, and every stamp paid a hash
//! probe (plus rehash growth). Copper is spatially clustered, so a grid of
//! lazily allocated 64 x 64 tiles holds the same counts with one hash probe
//! per TILE (and none at all while consecutive cells stay in the last tile
//! touched, which is the common case for the column spans the rasterizer
//! emits). Semantics are exactly the map's: a cell is present iff its count
//! is nonzero, `len()` is the number of present cells, and iteration visits
//! every present cell once (in tile order; no caller depends on order, the
//! one exported list is sorted by its caller).

use rustc_hash::FxHashMap;
use std::sync::Arc;

const SHIFT: i32 = 6;
const SIDE: i32 = 1 << SHIFT;
const MASK: i32 = SIDE - 1;
const CELLS: usize = (SIDE * SIDE) as usize;
const NONE: u32 = u32::MAX;
/// A count that reached u16::MAX stays there: adds saturate and removals
/// leave it. The number of references is no longer known at that point, so
/// the cell stays present (blocked) for the life of the grid instead of
/// wrapping to absent.
const SATURATED: u16 = u16::MAX;

#[inline]
fn split(gx: i32, gy: i32) -> (u64, usize) {
    let tx = (gx >> SHIFT) as u32 as u64;
    let ty = (gy >> SHIFT) as u32 as u64;
    // Column-major inside a tile: the rasterizer emits spans along gy.
    let off = (((gx & MASK) << SHIFT) | (gy & MASK)) as usize;
    ((tx << 32) | ty, off)
}

#[derive(Clone)]
pub struct CountGrid {
    index: FxHashMap<u64, u32>,
    keys: Vec<u64>,
    /// (a copy of the grid shares them: each is copied when the one or the other first writes to it)
    tiles: Vec<Arc<[u16; CELLS]>>,
    nonzero: Vec<u32>,
    len: usize,
    /// Some count has reached SATURATED (it never leaves, so this never
    /// clears short of `clear`).
    saturated: bool,
    last_key: u64,
    last_idx: u32,
}

impl Default for CountGrid {
    fn default() -> Self {
        Self {
            index: FxHashMap::default(),
            keys: Vec::new(),
            tiles: Vec::new(),
            nonzero: Vec::new(),
            len: 0,
            saturated: false,
            last_key: 0,
            last_idx: NONE,
        }
    }
}

impl CountGrid {
    #[inline]
    fn find(&self, tkey: u64) -> Option<usize> {
        if self.last_idx != NONE && self.last_key == tkey {
            return Some(self.last_idx as usize);
        }
        self.index.get(&tkey).map(|&i| i as usize)
    }

    #[inline]
    fn find_mut(&mut self, tkey: u64) -> Option<usize> {
        if self.last_idx != NONE && self.last_key == tkey {
            return Some(self.last_idx as usize);
        }
        let i = *self.index.get(&tkey)?;
        self.last_key = tkey;
        self.last_idx = i;
        Some(i as usize)
    }

    #[inline]
    fn find_or_alloc(&mut self, tkey: u64) -> usize {
        if let Some(i) = self.find_mut(tkey) {
            return i;
        }
        let i = self.tiles.len() as u32;
        self.tiles.push(Arc::new([0u16; CELLS]));
        self.keys.push(tkey);
        self.nonzero.push(0);
        self.index.insert(tkey, i);
        self.last_key = tkey;
        self.last_idx = i;
        i as usize
    }

    /// Count at (gx, gy); 0 when absent.
    #[inline]
    pub fn get(&self, gx: i32, gy: i32) -> u16 {
        let (tkey, off) = split(gx, gy);
        match self.find(tkey) {
            Some(i) => self.tiles[i][off],
            None => 0,
        }
    }

    /// The present cells of the column gx, OR-ed into `out` as bits from the row y0 on, a multiple of 64
    pub(crate) fn or_column(&self, gx: i32, y0: i32, out: &mut [u64]) {
        debug_assert!(y0 & MASK == 0);
        for (k, w) in out.iter_mut().enumerate() {
            let (key, off) = split(gx, y0 + ((k as i32) << SHIFT));
            if let Some(&t) = self.index.get(&key) {
                if self.nonzero[t as usize] > 0 {
                    let its = &self.tiles[t as usize][off..off + SIDE as usize];
                    for (i, &n) in its.iter().enumerate() {
                        *w |= ((n != 0) as u64) << i;
                    }
                }
            }
        }
    }

    /// The box (x from, y from, x to, y to) of the tiles that hold a cell
    pub(crate) fn tile_box(&self) -> Option<(i32, i32, i32, i32)> {
        self.keys.iter().zip(&self.nonzero).filter(|(_, &n)| n > 0).fold(None, |its, (&key, _)| {
            let (x, y) = (((key >> 32) as u32 as i32) << SHIFT, ((key as u32) as i32) << SHIFT);
            let b = (x, y, x + MASK, y + MASK);
            Some(its.map_or(b, |a: (i32, i32, i32, i32)| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3))))
        })
    }

    #[inline]
    pub fn contains(&self, gx: i32, gy: i32) -> bool {
        self.get(gx, gy) != 0
    }

    /// Add `n` to the count, saturating at u16::MAX (see SATURATED).
    /// Returns true on the absent -> present transition.
    #[inline]
    pub fn add(&mut self, gx: i32, gy: i32, n: u16) -> bool {
        let (tkey, off) = split(gx, gy);
        let i = self.find_or_alloc(tkey);
        let c = &mut Arc::make_mut(&mut self.tiles[i])[off];
        let old = *c;
        let new = old.saturating_add(n);
        *c = new;
        if new == SATURATED {
            self.saturated = true;
        }
        if old == 0 && new != 0 {
            self.nonzero[i] += 1;
            self.len += 1;
            true
        } else {
            false
        }
    }

    #[inline]
    pub fn inc(&mut self, gx: i32, gy: i32) -> bool {
        self.add(gx, gy, 1)
    }

    /// Decrement a present count; returns true on the present -> absent
    /// transition. An absent cell is left untouched (the map's `get_mut`
    /// miss), and so is a saturated one.
    #[inline]
    pub fn dec(&mut self, gx: i32, gy: i32) -> bool {
        let (tkey, off) = split(gx, gy);
        let i = match self.find_mut(tkey) {
            Some(i) => i,
            None => return false,
        };
        let c = &mut Arc::make_mut(&mut self.tiles[i])[off];
        match *c {
            0 => false,
            1 => {
                *c = 0;
                self.nonzero[i] -= 1;
                self.len -= 1;
                true
            }
            SATURATED => false,
            _ => {
                *c -= 1;
                false
            }
        }
    }

    /// Subtract `n` from a present count, saturating at removal (the map's
    /// `if *cnt > n { *cnt -= n } else { remove }`). Returns true on the
    /// present -> absent transition; an absent or saturated cell is left
    /// untouched.
    #[inline]
    pub fn sub(&mut self, gx: i32, gy: i32, n: u16) -> bool {
        let (tkey, off) = split(gx, gy);
        let i = match self.find_mut(tkey) {
            Some(i) => i,
            None => return false,
        };
        let c = &mut Arc::make_mut(&mut self.tiles[i])[off];
        if *c == 0 || *c == SATURATED {
            false
        } else if *c > n {
            *c -= n;
            false
        } else {
            *c = 0;
            self.nonzero[i] -= 1;
            self.len -= 1;
            true
        }
    }

    /// `inc` for every cell of the column gx, lo..=hi: a tile's cells lie column by column, so each tile's part of it is one run
    #[inline]
    pub fn inc_span(&mut self, gx: i32, lo: i32, hi: i32) {
        let mut gy = lo;
        while gy <= hi {
            let end = (gy | MASK).min(hi);
            let (tkey, off) = split(gx, gy);
            let i = self.find_or_alloc(tkey);
            let (mut fresh, mut full) = (0u16, false);
            for c in &mut Arc::make_mut(&mut self.tiles[i])[off..=off + (end - gy) as usize] {
                fresh += (*c == 0) as u16;
                *c = c.saturating_add(1);
                full |= *c == SATURATED;
            }
            self.nonzero[i] += fresh as u32;
            self.len += fresh as usize;
            self.saturated |= full;
            if end == i32::MAX {
                break;
            }
            gy = end + 1;
        }
    }

    /// `dec` for every cell of the column gx, lo..=hi. `gone` is told the cells that left, a run of up to 64 at a time: (the first
    /// gy, a bit a cell)
    #[inline]
    pub fn dec_span(&mut self, gx: i32, lo: i32, hi: i32, mut gone: impl FnMut(i32, u64)) {
        let mut gy = lo;
        while gy <= hi {
            let end = (gy | MASK).min(hi);
            let (tkey, off) = split(gx, gy);
            if let Some(i) = self.find_mut(tkey) {
                let mut bits = 0u64;
                for (k, c) in Arc::make_mut(&mut self.tiles[i])[off..=off + (end - gy) as usize].iter_mut().enumerate() {
                    bits |= ((*c == 1) as u64) << k;
                    *c -= (*c != 0 && *c != SATURATED) as u16;
                }
                if bits != 0 {
                    self.nonzero[i] -= bits.count_ones();
                    self.len -= bits.count_ones() as usize;
                    gone(gy, bits);
                }
            }
            if end == i32::MAX {
                break;
            }
            gy = end + 1;
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.len
    }

    /// True when some count has saturated: that cell's reference count is no
    /// longer exact, so subtracting stamps from this grid does not give the
    /// grid a fresh build without them would.
    #[inline]
    pub fn has_saturated(&self) -> bool {
        self.saturated
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Drop tiles that hold no present cell, then shrink the containers.
    pub fn shrink_to_fit(&mut self) {
        if self.nonzero.iter().any(|&n| n == 0) {
            let mut out = Self::default();
            for (gx, gy, c) in self.iter() {
                out.add(gx, gy, c);
            }
            *self = out;
        }
        self.index.shrink_to_fit();
        self.keys.shrink_to_fit();
        self.tiles.shrink_to_fit();
        self.nonzero.shrink_to_fit();
    }

    /// Every present cell as (gx, gy, count).
    pub fn iter(&self) -> impl Iterator<Item = (i32, i32, u16)> + '_ {
        self.tiles.iter().enumerate().filter(move |(i, _)| self.nonzero[*i] != 0).flat_map(
            move |(i, t)| {
                let k = self.keys[i];
                let bx = ((k >> 32) as u32 as i32) << SHIFT;
                let by = (k as u32 as i32) << SHIFT;
                t.iter().enumerate().filter(|(_, &c)| c != 0).map(move |(off, &c)| {
                    let off = off as i32;
                    (bx + (off >> SHIFT), by + (off & MASK), c)
                })
            },
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustc_hash::FxHashMap;

    fn lcg(s: &mut u64) -> u64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        *s >> 33
    }

    /// Randomised equivalence against the hash map it replaces, including
    /// negative coordinates and tile borders.
    #[test]
    fn matches_hashmap_refcounts() {
        let mut g = CountGrid::default();
        let mut m: FxHashMap<(i32, i32), u16> = FxHashMap::default();
        let mut s = 7u64;
        for step in 0..200_000 {
            let gx = (lcg(&mut s) % 300) as i32 - 150;
            let gy = (lcg(&mut s) % 300) as i32 - 150;
            if lcg(&mut s) % 3 == 0 {
                let was = m.get(&(gx, gy)).copied().unwrap_or(0);
                let cleared = g.dec(gx, gy);
                if was > 1 {
                    *m.get_mut(&(gx, gy)).unwrap() -= 1;
                } else if was == 1 {
                    m.remove(&(gx, gy));
                }
                assert_eq!(cleared, was == 1);
            } else {
                let fresh = g.inc(gx, gy);
                let c = m.entry((gx, gy)).or_insert(0);
                *c += 1;
                assert_eq!(fresh, *c == 1);
            }
            assert_eq!(g.get(gx, gy), m.get(&(gx, gy)).copied().unwrap_or(0));
            if step % 50_000 == 0 {
                g.shrink_to_fit();
            }
        }
        assert_eq!(g.len(), m.len());
        let mut a: Vec<_> = g.iter().collect();
        let mut b: Vec<_> = m.iter().map(|(&(x, y), &c)| (x, y, c)).collect();
        a.sort_unstable();
        b.sort_unstable();
        assert_eq!(a, b);
        let c = g.clone();
        assert_eq!(c.len(), g.len());
    }

    /// `sub` saturates at removal like the map's subtract, and keeps len
    /// and iteration consistent.
    #[test]
    fn sub_matches_hashmap_saturation() {
        let mut g = CountGrid::default();
        let mut m: FxHashMap<(i32, i32), u16> = FxHashMap::default();
        let mut s = 11u64;
        for _ in 0..100_000 {
            let gx = (lcg(&mut s) % 200) as i32 - 100;
            let gy = (lcg(&mut s) % 200) as i32 - 100;
            let n = (lcg(&mut s) % 4) as u16 + 1;
            if lcg(&mut s) % 2 == 0 {
                g.add(gx, gy, n);
                *m.entry((gx, gy)).or_insert(0) += n;
            } else {
                let was = m.get(&(gx, gy)).copied().unwrap_or(0);
                let cleared = g.sub(gx, gy, n);
                if was > n {
                    *m.get_mut(&(gx, gy)).unwrap() -= n;
                } else if was > 0 {
                    m.remove(&(gx, gy));
                }
                assert_eq!(cleared, was > 0 && was <= n);
            }
            assert_eq!(g.get(gx, gy), m.get(&(gx, gy)).copied().unwrap_or(0));
        }
        assert_eq!(g.len(), m.len());
        let mut a: Vec<_> = g.iter().collect();
        let mut b: Vec<_> = m.iter().map(|(&(x, y), &c)| (x, y, c)).collect();
        a.sort_unstable();
        b.sort_unstable();
        assert_eq!(a, b);
    }

    /// Counts saturate at u16::MAX instead of wrapping to absent, a saturated
    /// count survives removals, and len / iteration stay consistent.
    #[test]
    fn counts_saturate_and_stick() {
        let mut g = CountGrid::default();
        for i in 0..65_536u32 {
            assert_eq!(g.inc(5, -7), i == 0);
        }
        assert_eq!(g.get(5, -7), u16::MAX);
        assert!(g.contains(5, -7));
        assert_eq!(g.len(), 1);
        assert!(g.has_saturated());
        assert!(g.clone().has_saturated());
        assert!(!g.dec(5, -7));
        assert!(!g.sub(5, -7, u16::MAX));
        assert_eq!(g.get(5, -7), u16::MAX);
        assert_eq!(g.len(), 1);

        // A merge-style add that sums past the range saturates too.
        assert!(g.add(70, 70, 40_000));
        assert!(!g.add(70, 70, 40_000));
        assert_eq!(g.get(70, 70), u16::MAX);
        assert!(!g.sub(70, 70, 40_000));
        assert!(g.contains(70, 70));
        assert_eq!(g.len(), 2);
        g.shrink_to_fit();
        assert_eq!(g.iter().count(), 2);
        assert!(g.has_saturated());

        // One below the top still balances.
        g.add(-1, -1, u16::MAX - 1);
        assert!(g.sub(-1, -1, u16::MAX - 1));
        assert!(!g.contains(-1, -1));
        assert_eq!(g.len(), 2);

        let mut h = CountGrid::default();
        h.add(0, 0, u16::MAX - 1);
        assert!(!h.has_saturated());
        h.inc(0, 0);
        assert!(h.has_saturated());
        h.clear();
        assert!(!h.has_saturated());
    }

    /// A span is its cells one by one: the same counts, length, tiles and cells that left, on grids with saturated counts too, for spans
    /// that begin and end anywhere in a tile, take in several and reach the ends of the i32 range.
    #[test]
    fn spans_are_their_cells() {
        let mut s = 5u64;
        for round in 0..40 {
            let (mut a, mut b) = (CountGrid::default(), CountGrid::default());
            for step in 0..600 {
                let gx = (lcg(&mut s) % 20) as i32 - 10;
                let lo = (lcg(&mut s) % 260) as i32 - 130;
                let hi = lo + (lcg(&mut s) % if step % 5 == 0 { 200 } else { 12 }) as i32 - 1;
                if step % 97 == 0 {
                    a.add(gx, lo, u16::MAX - 1);
                    b.add(gx, lo, u16::MAX - 1);
                }
                if lcg(&mut s) % 3 == 0 {
                    let mut left = Vec::new();
                    a.dec_span(gx, lo, hi, |gy, bits| left.extend((0..64).filter(|k| bits >> k & 1 != 0).map(|k| gy + k)));
                    assert_eq!(left, (lo..=hi).filter(|&gy| b.dec(gx, gy)).collect::<Vec<_>>());
                } else {
                    a.inc_span(gx, lo, hi);
                    (lo..=hi).for_each(|gy| {
                        b.inc(gx, gy);
                    });
                }
            }
            assert_eq!((a.len(), a.has_saturated(), &a.keys, &a.nonzero), (b.len(), b.has_saturated(), &b.keys, &b.nonzero), "round {round}");
            assert!(a.tiles == b.tiles);
        }
        let mut g = CountGrid::default();
        g.inc_span(3, i32::MAX - 70, i32::MAX);
        g.inc_span(3, i32::MIN, i32::MIN + 5);
        g.inc_span(3, 8, 7);
        assert_eq!(g.len(), 71 + 6);
        let mut n = 0;
        g.dec_span(3, i32::MAX - 70, i32::MAX, |_, bits| n += bits.count_ones());
        assert_eq!((n, g.len()), (71, 6));
    }

    /// Cells at the opposite corners of the i32 range land in separate tiles
    /// and read back.
    #[test]
    fn opposite_i32_corners() {
        let mut g = CountGrid::default();
        for &(x, y) in &[(i32::MIN, i32::MIN), (i32::MAX, i32::MAX), (i32::MIN, i32::MAX), (i32::MAX, i32::MIN)] {
            assert!(g.inc(x, y));
        }
        assert_eq!(g.len(), 4);
        let mut a: Vec<_> = g.iter().collect();
        a.sort_unstable();
        assert_eq!(a, vec![
            (i32::MIN, i32::MIN, 1), (i32::MIN, i32::MAX, 1),
            (i32::MAX, i32::MIN, 1), (i32::MAX, i32::MAX, 1),
        ]);
        assert!(g.dec(i32::MAX, i32::MAX));
        assert!(!g.contains(i32::MAX, i32::MAX));
        assert!(g.contains(i32::MIN, i32::MIN));
    }

    /// A copy shares the tiles until the one or the other writes: what is written to either is not in the other
    #[test]
    fn a_copy_is_its_own() {
        let mut grid = CountGrid::default();
        (0..300).for_each(|k| grid.inc_span(k, -k, 40));
        let was: Vec<_> = { let mut v: Vec<_> = grid.iter().collect(); v.sort_unstable(); v };
        let mut copy = grid.clone();
        (0..300).step_by(3).for_each(|k| copy.inc_span(k, -k, 40));
        copy.dec(5, 5);
        let now: Vec<_> = { let mut v: Vec<_> = grid.iter().collect(); v.sort_unstable(); v };
        assert_eq!(was, now);
        assert_eq!((copy.get(0, 0), grid.get(0, 0), copy.get(5, 5), grid.get(5, 5)), (2, 1, 0, 1));
        grid.dec(7, 7);
        assert_eq!((copy.get(7, 7), grid.get(7, 7)), (1, 0));
    }
}
