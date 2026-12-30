//! Grid-based obstacle map for PCB routing.

use pyo3::prelude::*;
use std::sync::Arc;
use numpy::{ndarray::Array2, IntoPyArray, PyArray2, PyReadonlyArray2, PyUntypedArrayMethods};
use rustc_hash::{FxHashMap, FxHashSet};

use crate::types::{pack_xy, unpack_xy};
use crate::count_grid::CountGrid;
use crate::prox_grid::ProxGrid;

/// Per-layer bitmap of blocked cells (S2, issue #384). A PURE CACHE of
/// "refcount > 0" for `GridObstacleMap.blocked_cells`: the refcount hashmaps
/// remain authoritative, and the bitmap is written ONLY at the 0->1 / 1->0
/// transitions inside the very same functions that touch the refcounts
/// (add_blocked_cell[s_batch], merge_blocked_from, remove_blocked_cells_batch)
/// -- never anywhere else, to keep the #208/#309 desync class closed.
///
/// The window grows lazily to cover the cells actually blocked (with a margin
/// so growth amortizes). Cells outside a size-capped window land in a per-layer
/// overflow hash set, so pathological coordinates degrade performance, never
/// correctness. `test()` is the is_blocked hot path: one bounds check + one
/// bit load (the overflow branch is a cheap is_empty() when unused).
#[derive(Clone)]
struct BlockedBitmap {
    min_x: i32,
    min_y: i32,
    width: i32,   // 0 = empty (nothing ever set)
    height: i32,
    words_per_layer: usize,
    num_layers: usize,
    bits: Vec<u64>, // num_layers * words_per_layer, layer-major; a layer's cells column by column, as the keep-outs come: in spans along gy
    overflow: Vec<FxHashSet<u64>>, // per-layer cells outside the capped window
}

/// Window growth margin in cells (amortizes reallocation).
const BITMAP_GROW_MARGIN: i32 = 128;
/// Hard cap on window area per layer (cells). 1<<26 cells = 8 MB of bits per
/// layer; a realistic board at 0.02-0.1 mm grid is a few thousand cells across,
/// far below this. Beyond the cap, cells go to the overflow sets.
const BITMAP_MAX_CELLS: i64 = 1 << 26;

/// The `n` bits of `src` starting at bit `s`, OR-ed into `dst` starting at bit
/// `d` (bit i of a slice = bit i & 63 of word i >> 6). The same result as
/// testing and setting each of the `n` bits in turn, a destination word at a
/// time.
#[inline]
fn copy_bit_run(src: &[u64], s: usize, dst: &mut [u64], d: usize, n: usize) {
    let mut done = 0;
    while done < n {
        let (di, si) = (d + done, s + done);
        let doff = di & 63;
        let take = (64 - doff).min(n - done);
        // `take` source bits from bit si, low-aligned; they may straddle two words.
        let (sw, soff) = (si >> 6, si & 63);
        let mut v = src[sw] >> soff;
        if soff + take > 64 {
            v |= src[sw + 1] << (64 - soff);
        }
        if take < 64 {
            v &= (1u64 << take) - 1;
        }
        dst[di >> 6] |= v << doff;
        done += take;
    }
}

impl BlockedBitmap {
    fn new(num_layers: usize) -> Self {
        Self {
            min_x: 0,
            min_y: 0,
            width: 0,
            height: 0,
            words_per_layer: 0,
            num_layers,
            bits: Vec::new(),
            overflow: (0..num_layers).map(|_| FxHashSet::default()).collect(),
        }
    }

    /// Linear cell index within a layer, or None if outside the window.
    #[inline]
    fn idx(&self, gx: i32, gy: i32) -> Option<usize> {
        let dx = gx.wrapping_sub(self.min_x);
        let dy = gy.wrapping_sub(self.min_y);
        if (dx as u32) < self.width as u32 && (dy as u32) < self.height as u32 {
            Some(dx as usize * self.height as usize + dy as usize)
        } else {
            None
        }
    }

    /// Total number of set bits across all layers plus overflow cells (#422:
    /// used only by get_static_stats for memory diagnostics -- popcount is O(bits)
    /// but this is off the routing hot path).
    fn population(&self) -> usize {
        let bits: usize = self.bits.iter().map(|w| w.count_ones() as usize).sum();
        let ov: usize = self.overflow.iter().map(|s| s.len()).sum();
        bits + ov
    }

    /// Hot-path test: is the cell's blocked bit set?
    #[inline]
    fn test(&self, gx: i32, gy: i32, layer: usize) -> bool {
        match self.idx(gx, gy) {
            Some(i) => {
                let w = self.bits[layer * self.words_per_layer + (i >> 6)];
                (w >> (i & 63)) & 1 != 0
            }
            None => {
                let ov = &self.overflow[layer];
                !ov.is_empty() && ov.contains(&pack_xy(gx, gy))
            }
        }
    }

    /// Is any cell of the rectangle [lo_x..=hi_x] x [lo_y..=hi_y] set on
    /// `layer`? The same answer as OR-ing `test()` over every cell of it, read
    /// a 64-bit word at a time. `None` when the window alone cannot answer:
    /// the rectangle leaves the window while this layer holds overflow cells
    /// (the caller then tests cell by cell).
    #[inline]
    fn any_in_rect(&self, lo_x: i32, hi_x: i32, lo_y: i32, hi_y: i32,
                   layer: usize) -> Option<bool> {
        let no_overflow = self.overflow[layer].is_empty();
        if self.width == 0 {
            return if no_overflow { Some(false) } else { None };
        }
        let (wx1, wy1) = (self.min_x + self.width - 1, self.min_y + self.height - 1);
        if !no_overflow
            && (lo_x < self.min_x || hi_x > wx1 || lo_y < self.min_y || hi_y > wy1) {
            return None;
        }
        let (cx0, cx1) = (lo_x.max(self.min_x), hi_x.min(wx1));
        let (cy0, cy1) = (lo_y.max(self.min_y), hi_y.min(wy1));
        if cx0 > cx1 || cy0 > cy1 {
            return Some(false);
        }
        let base = layer * self.words_per_layer;
        let h = self.height as usize;
        let (dy0, dy1) = ((cy0 - self.min_y) as usize, (cy1 - self.min_y) as usize);
        for x in cx0..=cx1 {
            let column = (x - self.min_x) as usize * h;
            if self.range_any(base, column + dy0, column + dy1) {
                return Some(true);
            }
        }
        Some(false)
    }

    /// Can any_in_rect / any_set_in_rect answer for this rectangle from the
    /// window alone (not None)?
    #[inline]
    fn rect_answerable(&self, lo_x: i32, hi_x: i32, lo_y: i32, hi_y: i32, layer: usize) -> bool {
        self.overflow[layer].is_empty()
            || (self.width > 0 && lo_x >= self.min_x && hi_x < self.min_x + self.width
                && lo_y >= self.min_y && hi_y < self.min_y + self.height)
    }

    /// Calls `hit(x, y)` for every set cell of the rectangle [lo_x..=hi_x] x
    /// [lo_y..=hi_y] on `layer`, read a 64-bit word at a time, and stops at the
    /// first call that returns true. Some(true) when one did, Some(false) when
    /// none did (or no cell is set). None, before any call, when the window
    /// alone cannot answer: the same condition as any_in_rect (the rectangle
    /// leaves the window while this layer holds overflow cells).
    #[inline]
    fn any_set_in_rect<F: FnMut(i32, i32) -> bool>(&self, lo_x: i32, hi_x: i32, lo_y: i32,
                                                    hi_y: i32, layer: usize,
                                                    mut hit: F) -> Option<bool> {
        let no_overflow = self.overflow[layer].is_empty();
        if self.width == 0 {
            return if no_overflow { Some(false) } else { None };
        }
        let (wx1, wy1) = (self.min_x + self.width - 1, self.min_y + self.height - 1);
        if !no_overflow
            && (lo_x < self.min_x || hi_x > wx1 || lo_y < self.min_y || hi_y > wy1) {
            return None;
        }
        let (cx0, cx1) = (lo_x.max(self.min_x), hi_x.min(wx1));
        let (cy0, cy1) = (lo_y.max(self.min_y), hi_y.min(wy1));
        if cx0 > cx1 || cy0 > cy1 {
            return Some(false);
        }
        let base = layer * self.words_per_layer;
        let h = self.height as usize;
        let (dy0, dy1) = ((cy0 - self.min_y) as usize, (cy1 - self.min_y) as usize);
        for x in cx0..=cx1 {
            let column = (x - self.min_x) as usize * h;
            let (i0, i1) = (column + dy0, column + dy1);
            let (w0, w1) = (i0 >> 6, i1 >> 6);
            for k in w0..=w1 {
                let mut word = self.bits[base + k];
                if k == w0 {
                    word &= !0u64 << (i0 & 63);
                }
                if k == w1 {
                    word &= !0u64 >> (63 - (i1 & 63));
                }
                while word != 0 {
                    let i = (k << 6) + word.trailing_zeros() as usize;
                    word &= word - 1;
                    let y = self.min_y + (i - column) as i32;
                    if hit(x, y) {
                        return Some(true);
                    }
                }
            }
        }
        Some(false)
    }

    /// Any bit set in the inclusive bit range [i0, i1] of the layer at `base`?
    #[inline]
    fn range_any(&self, base: usize, i0: usize, i1: usize) -> bool {
        let (w0, w1) = (i0 >> 6, i1 >> 6);
        let lo_mask = !0u64 << (i0 & 63);
        let hi_mask = !0u64 >> (63 - (i1 & 63));
        if w0 == w1 {
            return self.bits[base + w0] & lo_mask & hi_mask != 0;
        }
        if self.bits[base + w0] & lo_mask != 0 {
            return true;
        }
        for k in (w0 + 1)..w1 {
            if self.bits[base + k] != 0 {
                return true;
            }
        }
        self.bits[base + w1] & hi_mask != 0
    }

    /// Mark a cell blocked (refcount transitioned 0 -> 1).
    fn set(&mut self, gx: i32, gy: i32, layer: usize) {
        if self.idx(gx, gy).is_none() {
            self.grow_to_include(gx, gy);
        }
        match self.idx(gx, gy) {
            Some(i) => {
                self.bits[layer * self.words_per_layer + (i >> 6)] |= 1u64 << (i & 63);
            }
            None => {
                self.overflow[layer].insert(pack_xy(gx, gy));
            }
        }
    }

    /// Grow at once to take in a box (x from, y from, x to, y to): a build's cells come from all over its window, and a step at a time the
    /// growing cost more than the cells
    fn hold(&mut self, its: Option<(i32, i32, i32, i32)>) {
        if let Some((x0, y0, x1, y1)) = its {
            if self.idx(x0, y0).is_none() || self.idx(x1, y1).is_none() {
                let old = (self.width > 0).then(|| (self.min_x, self.min_y, self.min_x + self.width - 1, self.min_y + self.height - 1));
                let (a, b, c, d) = old.map_or((x0, y0, x1, y1), |o| (o.0.min(x0), o.1.min(y0), o.2.max(x1), o.3.max(y1)));
                self.grow_to(a, b, c, d);
            }
        }
    }

    /// `set` for every cell of the column gx, lo..=hi, a word at a time
    fn set_span(&mut self, gx: i32, lo: i32, hi: i32, layer: usize) {
        for gy in [lo, hi] {
            if self.idx(gx, gy).is_none() {
                self.grow_to_include(gx, gy);
            }
        }
        let (Some(a), Some(b)) = (self.idx(gx, lo), self.idx(gx, hi)) else {
            (lo..=hi).for_each(|gy| self.set(gx, gy, layer));
            return;
        };
        let base = layer * self.words_per_layer;
        let (first, last) = (!0u64 << (a & 63), !0u64 >> (63 - (b & 63)));
        if a >> 6 == b >> 6 {
            self.bits[base + (a >> 6)] |= first & last;
            return;
        }
        self.bits[base + (a >> 6)] |= first;
        self.bits[base + (a >> 6) + 1..base + (b >> 6)].fill(!0);
        self.bits[base + (b >> 6)] |= last;
    }

    /// `clear` for those of the up to 64 cells from (gx, gy) up the column that `gone` has a bit for
    fn clear_run(&mut self, gx: i32, gy: i32, mut gone: u64, layer: usize) {
        while gone != 0 {
            self.clear(gx, gy + gone.trailing_zeros() as i32, layer);
            gone &= gone - 1;
        }
    }

    /// Unmark a cell (refcount transitioned 1 -> 0).
    fn clear(&mut self, gx: i32, gy: i32, layer: usize) {
        match self.idx(gx, gy) {
            Some(i) => {
                self.bits[layer * self.words_per_layer + (i >> 6)] &= !(1u64 << (i & 63));
            }
            None => {
                self.overflow[layer].remove(&pack_xy(gx, gy));
            }
        }
    }

    /// The bits of every layer laid out in the window (new_min_x, new_min_y,
    /// new_w, new_h), which must hold the current window. Each old column is one
    /// contiguous bit run that lands as one contiguous run in the new window,
    /// copied a 64-bit word at a time. Growth runs on every map build (many
    /// rescue-map builds per board), where the old bit-at-a-time loop
    /// (`remap_bitwise`, kept as the test reference) was the top grid_router
    /// function.
    fn remap(&self, new_min_x: i32, new_min_y: i32, new_w: i32, new_h: i32) -> Vec<u64> {
        let new_words = ((new_w as usize * new_h as usize) + 63) / 64;
        let mut new_bits = vec![0u64; self.num_layers * new_words];
        if self.width > 0 {
            let (h, nh) = (self.height as usize, new_h as usize);
            let nx0 = (self.min_x - new_min_x) as usize;
            let ny0 = (self.min_y - new_min_y) as usize;
            for layer in 0..self.num_layers {
                let old = &self.bits[layer * self.words_per_layer..(layer + 1) * self.words_per_layer];
                let new = &mut new_bits[layer * new_words..(layer + 1) * new_words];
                for dx in 0..self.width as usize {
                    copy_bit_run(old, dx * h, new, (nx0 + dx) * nh + ny0, h);
                }
            }
        }
        new_bits
    }

    /// The original bit-at-a-time remap: the reference `remap` must match.
    #[cfg(test)]
    fn remap_bitwise(&self, new_min_x: i32, new_min_y: i32, new_w: i32, new_h: i32) -> Vec<u64> {
        let new_words = ((new_w as usize * new_h as usize) + 63) / 64;
        let mut new_bits = vec![0u64; self.num_layers * new_words];
        if self.width > 0 {
            for layer in 0..self.num_layers {
                let old_base = layer * self.words_per_layer;
                let new_base = layer * new_words;
                for dy in 0..self.height {
                    let ny = (self.min_y + dy) - new_min_y;
                    for dx in 0..self.width {
                        let i = dx as usize * self.height as usize + dy as usize;
                        if (self.bits[old_base + (i >> 6)] >> (i & 63)) & 1 != 0 {
                            let nx = (self.min_x + dx) - new_min_x;
                            let ni = nx as usize * new_h as usize + ny as usize;
                            new_bits[new_base + (ni >> 6)] |= 1u64 << (ni & 63);
                        }
                    }
                }
            }
        }
        new_bits
    }

    /// Grow the window to include (gx, gy) plus margin, remapping existing bits
    /// and migrating any overflow cells that fall inside the new window (they
    /// would otherwise be invisible to the in-window test path). Refuses to
    /// grow past BITMAP_MAX_CELLS; the caller then falls back to overflow.
    fn grow_to_include(&mut self, gx: i32, gy: i32) {
        let (x0, y0, x1, y1) = if self.width == 0 {
            (gx - BITMAP_GROW_MARGIN, gy - BITMAP_GROW_MARGIN,
             gx + BITMAP_GROW_MARGIN, gy + BITMAP_GROW_MARGIN)
        } else {
            (self.min_x.min(gx - BITMAP_GROW_MARGIN),
             self.min_y.min(gy - BITMAP_GROW_MARGIN),
             (self.min_x + self.width - 1).max(gx + BITMAP_GROW_MARGIN),
             (self.min_y + self.height - 1).max(gy + BITMAP_GROW_MARGIN))
        };
        self.grow_to(x0, y0, x1, y1);
    }

    /// The window as given, which holds the one it has; none where that is past the cap
    fn grow_to(&mut self, new_min_x: i32, new_min_y: i32, new_max_x: i32, new_max_y: i32) {
        let new_w = (new_max_x as i64 - new_min_x as i64 + 1) as i64;
        let new_h = (new_max_y as i64 - new_min_y as i64 + 1) as i64;
        if new_w * new_h > BITMAP_MAX_CELLS {
            return; // caller falls back to the overflow set
        }
        let new_w = new_w as i32;
        let new_h = new_h as i32;
        let new_words = ((new_w as usize * new_h as usize) + 63) / 64;
        let new_bits = self.remap(new_min_x, new_min_y, new_w, new_h);

        self.min_x = new_min_x;
        self.min_y = new_min_y;
        self.width = new_w;
        self.height = new_h;
        self.words_per_layer = new_words;
        self.bits = new_bits;

        // Migrate overflow cells that now fall inside the window.
        for layer in 0..self.num_layers {
            if self.overflow[layer].is_empty() {
                continue;
            }
            let inside: Vec<u64> = self.overflow[layer]
                .iter()
                .copied()
                .filter(|&key| {
                    let (x, y) = unpack_xy(key);
                    self.idx(x, y).is_some()
                })
                .collect();
            for key in inside {
                self.overflow[layer].remove(&key);
                let (x, y) = unpack_xy(key);
                if let Some(i) = self.idx(x, y) {
                    self.bits[layer * self.words_per_layer + (i >> 6)] |= 1u64 << (i & 63);
                }
            }
        }
    }
}

/// The rows of a table of N columns, one after the other
fn each_row<const N: usize>(table: &PyReadonlyArray2<i32>, mut f: impl FnMut([i32; N])) {
    match table.as_slice() {
        Ok(all) if table.is_c_contiguous() && table.shape()[1] == N => all.chunks_exact(N).for_each(|r| f(std::array::from_fn(|k| r[k]))),
        _ => table.as_array().rows().into_iter().for_each(|r| f(std::array::from_fn(|k| r[k]))),
    }
}

/// The cells of a table of rows (gx, gy, ..) in runs up a column: (the run's first row, its last gy). A disc's cells come so, each the one
/// after the cell before it, and a run costs little more than a cell
fn each_run<const N: usize>(table: &PyReadonlyArray2<i32>, mut f: impl FnMut([i32; N], i32)) {
    let mut run: Option<([i32; N], i32)> = None;
    each_row(table, |r: [i32; N]| match &mut run {
        Some((a, hi)) if a[0] == r[0] && a[2..] == r[2..] && hi.checked_add(1) == Some(r[1]) => *hi = r[1],
        _ => {
            if let Some((a, hi)) = run.replace((r, r[1])) {
                f(a, hi);
            }
        }
    });
    if let Some((a, hi)) = run {
        f(a, hi);
    }
}

/// The box (x from, y from, x to, y to) of `shapes` at their places `at`, on the layers and of the via places (layer -1); None where nothing is
fn boxes_of(shapes: &[PyReadonlyArray2<i32>], at: &PyReadonlyArray2<i32>) -> [Option<(i32, i32, i32, i32)>; 2] {
    let join = |a: Option<(i32, i32, i32, i32)>, b: (i32, i32, i32, i32)| {
        Some(a.map_or(b, |a| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3))))
    };
    let own: Vec<_> = shapes
        .iter()
        .map(|s| {
            let mut its = None;
            each_row(s, |[gx, lo, hi]| if lo <= hi { its = join(its, (gx, lo, gx, hi)) });
            its
        })
        .collect();
    let mut out = [None, None];
    each_row(at, |[k, x, y, layer]| {
        if let Some(b) = own[k as usize] {
            let its = &mut out[(layer == -1) as usize];
            *its = join(*its, (b.0 + x, b.1 + y, b.2 + x, b.3 + y));
        }
    });
    out
}

/// The columns of cells (gx, y_lo, y_hi, layer) of `shapes` at their places `at` (GridObstacleMap::add_blocked_shapes)
fn each_column(shapes: &[PyReadonlyArray2<i32>], at: &PyReadonlyArray2<i32>, mut f: impl FnMut(i32, i32, i32, i32)) {
    each_row(at, |[k, x, y, layer]| {
        each_row(&shapes[k as usize], |[gx, lo, hi]| {
            if lo <= hi {
                f(gx + x, lo + y, hi + y, layer);
            }
        })
    });
}

/// Grid-based obstacle map with reference counting for incremental updates.
/// Reference counting allows cells blocked by multiple nets to be correctly
/// managed when nets are added/removed.
#[pyclass]
pub struct GridObstacleMap {
    /// Blocked cells per layer: layer -> map of (gx, gy) packed as u64 -> ref count
    /// A cell is blocked if its ref count > 0
    pub blocked_cells: Vec<CountGrid>,
    /// S2: per-layer bitmap CACHE of "blocked_cells refcount > 0". Written only
    /// at 0->1 / 1->0 transitions inside the refcount-mutating functions.
    blocked_bitmap: BlockedBitmap,
    /// #422: per-layer bitmap of PERMANENT keep-out cells (board-edge clearance,
    /// off-board / outside-outline area, board cutouts / switch holes). These
    /// regions never change during routing, so they need only a set bit -- NOT a
    /// refcount `blocked_cells` entry (~38 B/cell vs 1 bit). On a large sparse
    /// board (split keyboard: 73 switch-hole cutouts + outside-outline) this is
    /// ~60% of all blocked cells; storing them as bits instead of hashmap entries
    /// is the #422 memory fix. is_blocked ORs this with `blocked_bitmap`, so a
    /// statically-blocked cell behaves identically to a refcounted one; it is
    /// simply never cleared by per-net remove/restore (no coincident-cell desync,
    /// because the two structures are independent -- a net's own copper still
    /// refcounts through `blocked_cells`, and removing it leaves the static bit).
    static_blocked_bitmap: Arc<BlockedBitmap>,
    /// #422: single-"layer" bitmap of PERMANENT via keep-out cells (edge/cutout/
    /// outside). Mirrors static_blocked_bitmap for is_via_blocked. Vias span all
    /// copper layers, so one layer suffices (matches `blocked_vias` being a single
    /// map, not per-layer).
    static_via_bitmap: Arc<BlockedBitmap>,
    /// Blocked via positions: packed (gx, gy) -> ref count
    pub blocked_vias: CountGrid,
    /// #568 / #530: via blocking at every OTHER via geometry a search may use,
    /// one refcounted map per rung, rung r stored at index r-1 (rung 0 is
    /// `blocked_vias`, the configured via). Rung 1 was the single "small fab
    /// rung" (advanced via, e.g. 0.25/0.15); #530's per-net via sizes add a
    /// rung per distinct size a routed net resolves to, larger OR smaller
    /// than the configured via. An EMPTY map means "not populated" and a
    /// query at that rung falls back to `blocked_vias` (conservative for a
    /// smaller via; callers stamping a LARGER via must populate its map), so
    /// existing single-rung callers behave identically.
    pub blocked_vias_rungs: Vec<CountGrid>,
    /// Stub proximity costs: (gx, gy) -> cost
    pub stub_proximity: ProxGrid,
    /// Layer-specific proximity costs (for track proximity on same layer)
    pub layer_proximity_costs: Vec<ProxGrid>,
    /// WHERE A PRICED LAYER'S PRICE IS PAID (route.py's pour price): a layer -> a cell -> what a step into it costs
    /// more, static (no per-route clear touches it, every clone keeps it); empty: nothing asked
    pub layer_region_costs: Vec<ProxGrid>,
    /// Number of layers
    #[pyo3(get)]
    pub num_layers: usize,
    /// BGA exclusion zones (min_gx, min_gy, max_gx, max_gy) - multiple zones supported
    pub bga_zones: Vec<(i32, i32, i32, i32)>,
    /// BGA proximity radius in grid units (for vertical attraction exclusion)
    pub bga_proximity_radius: i32,
    /// Allowed cells that override BGA zone blocking (for source/target points inside BGA)
    pub allowed_cells: FxHashSet<u64>,
    /// Source/target cells that can be routed to even if near obstacles
    /// These override regular blocking but NOT BGA zone blocking
    /// Stored per-layer: layer -> set of (gx, gy) packed as u64
    pub source_target_cells: Vec<FxHashSet<u64>>,
    /// Cross-layer track positions for vertical alignment attraction
    /// Key: packed (gx, gy), Value: bitmask of layers that have tracks here
    /// (B3, issue #386: u32 -- the old u8 wrapped/panicked on layers >= 8)
    pub cross_layer_tracks: FxHashMap<u64, u32>,
    /// P3 (#424 soft-knobs review): per-layer precomputed max attraction
    /// bonus, built once per net by build_attraction_field(); empty = the
    /// O(radius^2)-per-move scan fallback. attraction_field[L] answers
    /// "max falloff bonus at this cell from tracks on any layer != L".
    pub attraction_field: Vec<FxHashMap<u64, i32>>,
    /// Endpoint positions exempt from stub proximity costs (source and target)
    pub endpoint_exempt_positions: Vec<(i32, i32)>,
    /// Radius around endpoints to exempt from stub proximity costs
    pub endpoint_exempt_radius: i32,
    /// Free via positions: positions where layer changes have zero cost
    /// (e.g., through-hole pads on the same net - reuse existing holes instead of adding vias)
    pub free_via_positions: FxHashSet<u64>,
}

#[pymethods]
impl GridObstacleMap {
    #[new]
    pub fn new(num_layers: usize) -> Self {
        Self {
            blocked_cells: (0..num_layers).map(|_| CountGrid::default()).collect(),
            blocked_bitmap: BlockedBitmap::new(num_layers),
            static_blocked_bitmap: Arc::new(BlockedBitmap::new(num_layers)),
            static_via_bitmap: Arc::new(BlockedBitmap::new(1)),
            blocked_vias: CountGrid::default(),
            blocked_vias_rungs: Vec::new(),
            stub_proximity: ProxGrid::default(),
            layer_proximity_costs: (0..num_layers).map(|_| ProxGrid::default()).collect(),
            layer_region_costs: (0..num_layers).map(|_| ProxGrid::default()).collect(),
            num_layers,
            bga_zones: Vec::new(),
            bga_proximity_radius: 0,
            allowed_cells: FxHashSet::default(),
            source_target_cells: (0..num_layers).map(|_| FxHashSet::default()).collect(),
            cross_layer_tracks: FxHashMap::default(),
            attraction_field: Vec::new(),
            endpoint_exempt_positions: Vec::new(),
            endpoint_exempt_radius: 0,
            free_via_positions: FxHashSet::default(),
        }
    }

    /// Set endpoint positions exempt from stub proximity costs
    /// Call this before routing each net with source and target positions
    pub fn set_endpoint_exempt(&mut self, positions: Vec<(i32, i32)>, radius: i32) {
        self.endpoint_exempt_positions = positions;
        self.endpoint_exempt_radius = radius;
    }

    /// Clear endpoint exemptions
    pub fn clear_endpoint_exempt(&mut self) {
        self.endpoint_exempt_positions.clear();
        self.endpoint_exempt_radius = 0;
    }

    /// Set BGA proximity radius in grid units (for vertical attraction exclusion)
    pub fn set_bga_proximity_radius(&mut self, radius: i32) {
        self.bga_proximity_radius = radius;
    }

    /// Add a source/target cell that can be routed to even if near obstacles
    pub fn add_source_target_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            self.source_target_cells[layer].insert(pack_xy(gx, gy));
        }
    }

    /// Clear all source/target cells
    pub fn clear_source_target_cells(&mut self) {
        for layer_set in &mut self.source_target_cells {
            layer_set.clear();
        }
    }

    /// Create a deep copy of this obstacle map
    #[pyo3(name = "clone")]
    pub fn py_clone(&self) -> Self {
        Self {
            blocked_cells: self.blocked_cells.clone(),
            blocked_bitmap: self.blocked_bitmap.clone(),
            static_blocked_bitmap: self.static_blocked_bitmap.clone(),
            static_via_bitmap: self.static_via_bitmap.clone(),
            blocked_vias: self.blocked_vias.clone(),
            blocked_vias_rungs: self.blocked_vias_rungs.clone(),
            stub_proximity: self.stub_proximity.clone(),
            layer_proximity_costs: self.layer_proximity_costs.clone(),
            layer_region_costs: self.layer_region_costs.clone(),
            num_layers: self.num_layers,
            bga_zones: self.bga_zones.clone(),
            bga_proximity_radius: self.bga_proximity_radius,
            allowed_cells: self.allowed_cells.clone(),
            source_target_cells: self.source_target_cells.clone(),
            cross_layer_tracks: self.cross_layer_tracks.clone(),
            attraction_field: self.attraction_field.clone(),
            endpoint_exempt_positions: self.endpoint_exempt_positions.clone(),
            endpoint_exempt_radius: self.endpoint_exempt_radius,
            free_via_positions: self.free_via_positions.clone(),
        }
    }

    /// Create a deep copy for a fresh route (clears source_target_cells)
    ///
    /// Use this instead of clone() when starting a new route to avoid
    /// source/target cells from a previous route leaking into the new one.
    pub fn clone_fresh(&self) -> Self {
        Self {
            blocked_cells: self.blocked_cells.clone(),
            blocked_bitmap: self.blocked_bitmap.clone(),
            static_blocked_bitmap: self.static_blocked_bitmap.clone(),
            static_via_bitmap: self.static_via_bitmap.clone(),
            blocked_vias: self.blocked_vias.clone(),
            blocked_vias_rungs: self.blocked_vias_rungs.clone(),
            stub_proximity: self.stub_proximity.clone(),
            layer_proximity_costs: self.layer_proximity_costs.clone(),
            layer_region_costs: self.layer_region_costs.clone(),
            num_layers: self.num_layers,
            bga_zones: self.bga_zones.clone(),
            bga_proximity_radius: self.bga_proximity_radius,
            allowed_cells: self.allowed_cells.clone(),
            source_target_cells: (0..self.num_layers).map(|_| FxHashSet::default()).collect(),
            cross_layer_tracks: self.cross_layer_tracks.clone(),
            attraction_field: self.attraction_field.clone(),
            endpoint_exempt_positions: self.endpoint_exempt_positions.clone(),
            endpoint_exempt_radius: self.endpoint_exempt_radius,
            free_via_positions: self.free_via_positions.clone(),
        }
    }

    /// True when a blocked-cell, blocked-via or via-rung refcount has reached
    /// the top of its u16 range. Such a count is sticky (it stays blocked and
    /// removals leave it), so a map with one must not be the base of
    /// subtract_counts arithmetic that is expected to equal a fresh build.
    pub fn has_saturated_counts(&self) -> bool {
        self.blocked_cells.iter().any(|m| m.has_saturated())
            || self.blocked_vias.has_saturated()
            || self.blocked_vias_rungs.iter().any(|m| m.has_saturated())
    }

    /// Get memory statistics for this obstacle map
    /// Returns (blocked_cells_count, blocked_vias_count, stub_proximity_count,
    ///          layer_proximity_count, cross_layer_count, source_target_count, free_vias_count)
    pub fn get_stats(&self) -> (usize, usize, usize, usize, usize, usize, usize, usize) {
        let blocked_cells_count: usize = self.blocked_cells.iter().map(|m| m.len()).sum();
        let blocked_vias_count = self.blocked_vias.len();
        // #568: small-rung via map appended LAST so positional consumers of the
        // legacy 7-tuple (audit labels, dump harnesses) stay index-compatible.
        // #530: with several rungs this is the SUM over all of them.
        let blocked_vias_small_count: usize =
            self.blocked_vias_rungs.iter().map(|m| m.len()).sum();
        let stub_proximity_count = self.stub_proximity.len();
        let layer_proximity_count: usize = self.layer_proximity_costs.iter().map(|m| m.len()).sum();
        let cross_layer_count = self.cross_layer_tracks.len();
        let source_target_count: usize = self.source_target_cells.iter().map(|s| s.len()).sum();
        let free_vias_count = self.free_via_positions.len();

        (blocked_cells_count, blocked_vias_count, stub_proximity_count,
         layer_proximity_count, cross_layer_count, source_target_count, free_vias_count,
         blocked_vias_small_count)
    }

    /// #422: Promote ALL current dynamic blocked cells/vias into the permanent
    /// static bitmaps, then empty the dynamic refcount maps. Valid ONLY on a map
    /// that will never have any of these cells individually removed again -- i.e.
    /// the BASE obstacle map, which holds non-target, non-rippable copper + board
    /// geometry and is never mutated after construction (target nets and rippable
    /// pre-existing nets live in the per-net caches added on top of a CLONE, not
    /// in base). After freezing, is_blocked/is_via_blocked read these cells from
    /// the static bitmap (identical result); the working clone then carries the
    /// frozen base as cheap bits and only the mutable per-net caches as refcount
    /// entries. Cuts the working map's hashmap to just the cache cells.
    pub fn freeze_dynamic_to_static(&mut self) {
        for layer in 0..self.num_layers {
            // Take the layer map out to avoid borrowing self while mutating the
            // static bitmap; the dynamic layer map is left empty.
            let m = std::mem::take(&mut self.blocked_cells[layer]);
            for (gx, gy, _) in m.iter() {
                Arc::make_mut(&mut self.static_blocked_bitmap).set(gx, gy, layer);
            }
        }
        // The dynamic bitmap cached exactly these (now-frozen) cells; reset it.
        self.blocked_bitmap = BlockedBitmap::new(self.num_layers);
        let mv = std::mem::take(&mut self.blocked_vias);
        for (gx, gy, _) in mv.iter() {
            Arc::make_mut(&mut self.static_via_bitmap).set(gx, gy, 0);
        }
        // #568: the static via bitmap is consulted by EVERY rung, so freezing
        // the full-size cells over-blocks a SMALLER rung exactly as the
        // pre-rung code did -- conservative, never wrong. A LARGER rung's
        // extra cells must survive the freeze, so a rung map is only cleared
        // when it is a subset of what was frozen (#530); otherwise its cells
        // beyond the frozen set are kept as a dynamic overlay.
        for m in self.blocked_vias_rungs.iter_mut() {
            let extra: Vec<(i32, i32, u16)> = m.iter()
                .filter(|&(gx, gy, _)| !self.static_via_bitmap.test(gx, gy, 0))
                .collect();
            let mut keep = CountGrid::default();
            for (gx, gy, c) in extra { keep.add(gx, gy, c); }
            *m = keep;
        }
    }

    /// #422 diagnostic: (distinct_cells, cells_with_refcount>=2, max_refcount,
    /// distinct_vias, vias_refcount>=2) across the DYNAMIC refcount maps. Sizes
    /// the potential "bitmap + overflow" sparse rewrite (only refcount>=2 cells
    /// truly need a hashmap entry; refcount-1 cells are redundant with the bitmap).
    pub fn dynamic_refcount_stats(&self) -> (usize, usize, usize, usize, usize) {
        let mut distinct = 0usize;
        let mut ge2 = 0usize;
        let mut maxc = 0usize;
        for layer in &self.blocked_cells {
            for (_, _, c) in layer.iter() {
                distinct += 1;
                if c >= 2 { ge2 += 1; }
                if c as usize > maxc { maxc = c as usize; }
            }
        }
        let vd = self.blocked_vias.len();
        let vge2 = self.blocked_vias.iter().filter(|&(_, _, c)| c >= 2).count();
        (distinct, ge2, maxc, vd, vge2)
    }

    /// Clear stub proximity costs and zone centers (for reuse with different stubs).
    pub fn clear_stub_proximity(&mut self) {
        self.stub_proximity.clear();
    }

    /// Shrink all internal collections to fit their contents.
    /// Call this after bulk operations to release excess memory.
    pub fn shrink_to_fit(&mut self) {
        for layer_map in &mut self.blocked_cells {
            layer_map.shrink_to_fit();
        }
        self.blocked_vias.shrink_to_fit();
        self.stub_proximity.shrink_to_fit();
        for layer_map in &mut self.layer_proximity_costs {
            layer_map.shrink_to_fit();
        }
        self.allowed_cells.shrink_to_fit();
        for layer_set in &mut self.source_target_cells {
            layer_set.shrink_to_fit();
        }
        self.cross_layer_tracks.shrink_to_fit();
        self.free_via_positions.shrink_to_fit();
        Arc::make_mut(&mut self.static_blocked_bitmap).bits.shrink_to_fit();
        Arc::make_mut(&mut self.static_via_bitmap).bits.shrink_to_fit();
    }

    /// Clear allowed cells (for reuse with different source/target)
    pub fn clear_allowed_cells(&mut self) {
        self.allowed_cells.clear();
    }

    /// Add an allowed cell that overrides BGA zone blocking
    pub fn add_allowed_cell(&mut self, gx: i32, gy: i32) {
        self.allowed_cells.insert(pack_xy(gx, gy));
    }

    /// #800: add a RECTANGLE of allowed cells in one crossing, inclusive of
    /// both bounds. Exactly `add_allowed_cell` over the same cells -- same set,
    /// same idempotence -- with the loop moved across the boundary.
    ///
    /// A rect rather than the `N x 3` cell batch the issue sketched, for two
    /// reasons found in the code. First, `allowed_cells` is ONE set keyed by
    /// `pack_xy` with no layer dimension at all, so an `N x 3` array would
    /// carry a column this map cannot store. Second, every caller is already a
    /// rectangle around a terminal (5 sites: the 21x21 exemption block in
    /// `route_net_with_obstacles`, the via-unblock 11x11, the target 11x11, and
    /// two diff-pair blocks), so a rect costs 4 ints per terminal where a cell
    /// batch would have Python build a 441-row array first -- paying much of
    /// the per-cell cost the batch exists to remove.
    ///
    /// Cost, per cell, which is the part that reproduces: ~50 ns -> ~3 ns, a
    /// 15-17x reduction, against the ~2.5x an `N x 3` cell batch would have
    /// given (93 -> 37 ns/cell in the issue's own microbenchmark). One rp2350
    /// route emits 655,531,651 exemption cells in 1,487,872 blocks (441 cells
    /// each), counted directly.
    ///
    /// Deliberately no whole-route percentage: it divides by a route time that
    /// swings with board, machine and run, and a single A/B pair cannot resolve
    /// a low-single-digit effect from noise.
    ///
    /// An inverted range (min > max) inserts nothing, which is what makes the
    /// callers' bounds clipping safe to hand over verbatim: a terminal whose
    /// block lies wholly outside `bounds` clips to an empty range and must add
    /// no cells, exactly as the Python `range()` did.
    pub fn add_allowed_rect(&mut self, min_gx: i32, min_gy: i32, max_gx: i32, max_gy: i32) {
        if min_gx > max_gx || min_gy > max_gy {
            return;
        }
        let w = (max_gx - min_gx + 1) as usize;
        let h = (max_gy - min_gy + 1) as usize;
        self.allowed_cells.reserve(w.saturating_mul(h));
        for gx in min_gx..=max_gx {
            for gy in min_gy..=max_gy {
                self.allowed_cells.insert(pack_xy(gx, gy));
            }
        }
    }

    /// Add a BGA exclusion zone (multiple zones supported)
    pub fn set_bga_zone(&mut self, min_gx: i32, min_gy: i32, max_gx: i32, max_gy: i32) {
        self.bga_zones.push((min_gx, min_gy, max_gx, max_gy));
    }

    /// Add a blocked cell (increments reference count)
    pub fn add_blocked_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            if self.blocked_cells[layer].inc(gx, gy) {
                self.blocked_bitmap.set(gx, gy, layer); // S2: 0->1 transition
            }
        }
    }

    /// Add a blocked via position (increments reference count)
    pub fn add_blocked_via(&mut self, gx: i32, gy: i32) {
        self.blocked_vias.inc(gx, gy);
    }

    /// #568: add/remove a SMALL-rung (rung 1) blocked via (refcounted, mirrors
    /// blocked_vias). Callers stamping a net's via blocking at both rungs
    /// use the same cell-set discipline as the full-size map so the
    /// obstacle audit's working==base+caches invariant holds per rung.
    pub fn add_blocked_via_small(&mut self, gx: i32, gy: i32) {
        self.add_blocked_via_rung(1, gx, gy);
    }

    pub fn remove_blocked_via_small(&mut self, gx: i32, gy: i32) {
        self.remove_blocked_via_rung(1, gx, gy);
    }

    /// Batch forms (shape: N x 2, columns gx, gy).
    pub fn add_blocked_vias_small_batch(&mut self, vias: PyReadonlyArray2<i32>) {
        self.add_blocked_vias_rung_batch(1, vias);
    }

    pub fn remove_blocked_vias_small_batch(&mut self, vias: PyReadonlyArray2<i32>) {
        self.remove_blocked_vias_rung_batch(1, vias);
    }

    /// #530: the general rung API. Rung 0 is `blocked_vias` (the configured
    /// via); rung r >= 1 is its own refcounted map, created on first use.
    pub fn rung_count(&self) -> usize {
        self.blocked_vias_rungs.len() + 1
    }

    /// Number of blocked cells at `rung` (0 when the rung is unpopulated).
    pub fn rung_len(&self, rung: usize) -> usize {
        if rung == 0 { return self.blocked_vias.len(); }
        self.blocked_vias_rungs.get(rung - 1).map(|m| m.len()).unwrap_or(0)
    }

    pub fn add_blocked_via_rung(&mut self, rung: usize, gx: i32, gy: i32) {
        if rung == 0 { self.add_blocked_via(gx, gy); return; }
        self.rung_map_mut(rung).inc(gx, gy);
    }

    pub fn remove_blocked_via_rung(&mut self, rung: usize, gx: i32, gy: i32) {
        if rung == 0 {
            self.blocked_vias.dec(gx, gy);
            return;
        }
        self.rung_map_mut(rung).dec(gx, gy);
    }

    pub fn add_blocked_vias_rung_batch(&mut self, rung: usize, vias: PyReadonlyArray2<i32>) {
        if rung == 0 { self.add_blocked_vias_batch(vias); return; }
        let m = self.rung_map_mut(rung);
        each_run(&vias, |[gx, lo], hi| m.inc_span(gx, lo, hi));
    }

    pub fn remove_blocked_vias_rung_batch(&mut self, rung: usize, vias: PyReadonlyArray2<i32>) {
        if rung == 0 { self.remove_blocked_vias_batch(vias); return; }
        let m = self.rung_map_mut(rung);
        each_run(&vias, |[gx, lo], hi| m.dec_span(gx, lo, hi, |_, _| {}));
    }

    /// add_blocked_vias_rung_batch of columns (gx, y_lo, y_hi), as add_blocked_via_spans_batch takes them
    pub fn add_blocked_via_spans_rung_batch(&mut self, rung: usize, spans: PyReadonlyArray2<i32>) {
        if rung == 0 { self.add_blocked_via_spans_batch(spans); return; }
        let m = self.rung_map_mut(rung);
        each_row(&spans, |[gx, lo, hi]| m.inc_span(gx, lo, hi));
    }

    /// ...and what takes the same columns off again
    pub fn remove_blocked_via_spans_rung_batch(&mut self, rung: usize, spans: PyReadonlyArray2<i32>) {
        if rung == 0 { self.remove_blocked_via_spans_batch(spans); return; }
        let m = self.rung_map_mut(rung);
        each_row(&spans, |[gx, lo, hi]| m.dec_span(gx, lo, hi, |_, _| {}));
    }

    /// Every dynamically blocked via cell at `rung` as a list of (gx, gy) --
    /// so Python can build a base map at another via geometry and copy its
    /// via cells into a rung of the working map (#530). Sorted, so two maps
    /// stamped identically export identically.
    pub fn blocked_via_cells_at_rung(&self, rung: usize) -> Vec<(i32, i32)> {
        let src: Option<&CountGrid> = if rung == 0 {
            Some(&self.blocked_vias)
        } else {
            self.blocked_vias_rungs.get(rung - 1)
        };
        let mut rows: Vec<(i32, i32)> = Vec::new();
        if let Some(m) = src {
            rows.reserve(m.len());
            for (gx, gy, _) in m.iter() {
                rows.push((gx, gy));
            }
        }
        rows.sort_unstable();
        rows
    }

    /// #568 / #530: rung-aware via legality. rung 0 = the configured via
    /// (exactly is_via_blocked); rung >= 1 = another via geometry. An
    /// UNPOPULATED rung map falls back to rung 0 -- a smaller via is never
    /// legal where the caller hasn't proven it, and a larger via's map must
    /// have been populated by the caller.
    pub fn is_via_blocked_rung(&self, gx: i32, gy: i32, rung: usize) -> bool {
        if rung >= 1 {
            if let Some(m) = self.blocked_vias_rungs.get(rung - 1) {
                if !m.is_empty() {
                    let key = pack_xy(gx, gy);
                    if m.contains(gx, gy) { return true; }
                    if self.static_via_bitmap.test(gx, gy, 0) { return true; }
                    for (min_gx, min_gy, max_gx, max_gy) in &self.bga_zones {
                        if gx >= *min_gx && gx <= *max_gx && gy >= *min_gy && gy <= *max_gy {
                            return !self.allowed_cells.contains(&key);
                        }
                    }
                    return false;
                }
            }
        }
        self.is_via_blocked(gx, gy)
    }

    /// Batch add blocked cells from numpy array (shape: N x 3, columns: gx, gy, layer)
    pub fn add_blocked_cells_batch(&mut self, cells: PyReadonlyArray2<i32>) {
        each_run(&cells, |[gx, lo, layer], hi| self.block_span(gx, lo, hi, layer as usize));
    }

    /// SPAN form of add_blocked_cells_batch (shape: N x 4, columns:
    /// gx, y_lo, y_hi, layer; both y bounds INCLUSIVE).
    ///
    /// The capsule rasterizer's output is convex per column, so a keep-out is
    /// naturally ~8 cells per column. Sending spans instead of cells is the
    /// same cell multiset -- each span lists each of its cells exactly once,
    /// so the refcounts land identically -- at 12 bytes per column instead of
    /// 8 bytes per cell (measured 5.2x smaller over 400 representative
    /// capsules), and it is what lets the Python-side memo cache spans rather
    /// than materialised cells. Expanding in Python would cost 7.4 us per
    /// call against a 0.17 us cache hit, i.e. ~65 s per route, which is why
    /// the expansion belongs here.
    pub fn add_blocked_cell_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi, layer]| self.block_span(gx, lo, hi, layer as usize));
    }

    /// SPAN form of add_blocked_vias_batch (shape: N x 3: gx, y_lo, y_hi).
    pub fn add_blocked_via_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi]| self.blocked_vias.inc_span(gx, lo, hi));
    }

    /// SHAPES AT THEIR PLACES, all that a build blocks in one call: `shapes` are columns of cells each (rows gx, y_lo, y_hi: a track's keep-out as
    /// it lies on the grid, a round via's or a pad's as seen from its middle), `at` rows (the shape's number, its place gx, gy, the layer; layer
    /// -1: where a via may not stand). The same cells, counted as often, as add_blocked_cell_spans_batch and add_blocked_via_spans_batch
    /// would count them of the columns written out one by one, which is what took the time
    pub fn add_blocked_shapes(&mut self, shapes: Vec<PyReadonlyArray2<i32>>, at: PyReadonlyArray2<i32>) {
        self.blocked_bitmap.hold(boxes_of(&shapes, &at)[0]);
        each_column(&shapes, &at, |gx, lo, hi, layer| match layer {
            -1 => self.blocked_vias.inc_span(gx, lo, hi),
            _ => self.block_span(gx, lo, hi, layer as usize),
        });
    }

    /// ...as permanent keep-outs (add_static_blocked_cells_batch)
    pub fn add_static_blocked_shapes(&mut self, shapes: Vec<PyReadonlyArray2<i32>>, at: PyReadonlyArray2<i32>) {
        let [cells, places] = boxes_of(&shapes, &at);
        Arc::make_mut(&mut self.static_blocked_bitmap).hold(cells);
        Arc::make_mut(&mut self.static_via_bitmap).hold(places);
        let layers = self.num_layers;
        each_column(&shapes, &at, |gx, lo, hi, layer| {
            if layer == -1 {
                Arc::make_mut(&mut self.static_via_bitmap).set_span(gx, lo, hi, 0);
            } else if (layer as usize) < layers {
                Arc::make_mut(&mut self.static_blocked_bitmap).set_span(gx, lo, hi, layer as usize);
            }
        });
    }

    /// SPAN form of add_static_blocked_cells_batch (shape: N x 4).
    pub fn add_static_blocked_cell_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi, layer]| {
            if (layer as usize) < self.num_layers && lo <= hi {
                Arc::make_mut(&mut self.static_blocked_bitmap).set_span(gx, lo, hi, layer as usize);
            }
        });
    }

    /// Batch add blocked vias from numpy array (shape: N x 2, columns: gx, gy)
    pub fn add_blocked_vias_batch(&mut self, vias: PyReadonlyArray2<i32>) {
        each_run(&vias, |[gx, lo], hi| self.blocked_vias.inc_span(gx, lo, hi));
    }

    /// #422: Add a single PERMANENT (static) blocked cell (bitmap only, no
    /// refcount entry). Mirrors add_blocked_cell for board geometry.
    pub fn add_static_blocked_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            Arc::make_mut(&mut self.static_blocked_bitmap).set(gx, gy, layer);
        }
    }

    /// #422: Add a single PERMANENT (static) blocked via cell (bitmap only).
    pub fn add_static_blocked_via(&mut self, gx: i32, gy: i32) {
        Arc::make_mut(&mut self.static_via_bitmap).set(gx, gy, 0);
    }

    /// #422: Batch add PERMANENT (static) blocked cells from numpy array
    /// (shape: N x 3, columns gx, gy, layer). These cells are set in the static
    /// keep-out bitmap ONLY -- no `blocked_cells` refcount entry -- because they
    /// are board geometry (edge clearance, off-board area, cutouts) that never
    /// changes during routing. is_blocked ORs the static bitmap with the dynamic
    /// one, so routing sees them identically to refcounted blocks; they are just
    /// stored as 1 bit instead of a ~38 B hashmap entry, and are immune to the
    /// per-net remove/restore cycle (never cleared).
    pub fn add_static_blocked_cells_batch(&mut self, cells: PyReadonlyArray2<i32>) {
        each_run(&cells, |[gx, lo, layer], hi| {
            if (layer as usize) < self.num_layers {
                Arc::make_mut(&mut self.static_blocked_bitmap).set_span(gx, lo, hi, layer as usize);
            }
        });
    }

    /// #422: Batch add PERMANENT (static) blocked via cells (shape: N x 2,
    /// columns gx, gy). Set in the static via bitmap only (no `blocked_vias`
    /// refcount entry). Mirrors add_static_blocked_cells_batch for vias.
    pub fn add_static_blocked_vias_batch(&mut self, vias: PyReadonlyArray2<i32>) {
        each_run(&vias, |[gx, lo], hi| Arc::make_mut(&mut self.static_via_bitmap).set_span(gx, lo, hi, 0));
    }

    /// SPAN form of add_static_blocked_vias_batch (shape: N x 3: gx, lo, hi).
    /// Needed so _StaticStampProxy can redirect the span path too -- without
    /// it, a base build (which stamps through that proxy) would fall back to
    /// the cell form and lose the memo density the spans exist for.
    pub fn add_static_blocked_via_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi]| {
            if lo <= hi {
                Arc::make_mut(&mut self.static_via_bitmap).set_span(gx, lo, hi, 0);
            }
        });
    }

    /// #422: (static_blocked_cells, static_blocked_vias) population counts, for
    /// memory diagnostics only. Kept separate from get_stats() so its tuple arity
    /// (and every existing caller) is unchanged.
    pub fn get_static_stats(&self) -> (usize, usize) {
        (self.static_blocked_bitmap.population(),
         self.static_via_bitmap.population())
    }

    /// Merge blocked cells and vias from another obstacle map into this one
    /// (Adds reference counts from other map to this one)
    pub fn merge_blocked_from(&mut self, other: &GridObstacleMap) {
        for (layer, other_cells) in other.blocked_cells.iter().enumerate() {
            if layer < self.num_layers {
                for (gx, gy, count) in other_cells.iter() {
                    if self.blocked_cells[layer].add(gx, gy, count) {
                        self.blocked_bitmap.set(gx, gy, layer); // S2: 0->1 transition
                    }
                }
            }
        }
        for (gx, gy, count) in other.blocked_vias.iter() {
            self.blocked_vias.add(gx, gy, count);
        }
    }

    /// Subtract another map's refcounts from this one (the inverse of
    /// merge_blocked_from): blocked cells, blocked vias and via rungs. A count
    /// that reaches 0 drops its entry and clears the bitmap bit; counts below
    /// what `other` holds saturate at removal, like remove_blocked_cells_batch.
    /// Used to derive one net's map from a shared no-net base by taking that
    /// net's own stamps out (the stamps were added by identical calls, so the
    /// result equals a fresh build cell for cell; see content_digest).
    pub fn subtract_counts(&mut self, other: &GridObstacleMap) {
        for (layer, other_cells) in other.blocked_cells.iter().enumerate() {
            if layer >= self.num_layers { continue; }
            for (gx, gy, count) in other_cells.iter() {
                if self.blocked_cells[layer].sub(gx, gy, count) {
                    self.blocked_bitmap.clear(gx, gy, layer);
                }
            }
        }
        for (gx, gy, count) in other.blocked_vias.iter() {
            self.blocked_vias.sub(gx, gy, count);
        }
        for (i, other_rung) in other.blocked_vias_rungs.iter().enumerate() {
            if i >= self.blocked_vias_rungs.len() { break; }
            let mine = &mut self.blocked_vias_rungs[i];
            for (gx, gy, count) in other_rung.iter() {
                mine.sub(gx, gy, count);
            }
        }
    }

    /// Order-independent 64-bit digest of the obstacle content a route
    /// consults: refcounted cells/vias/rungs (key and count), the effective
    /// blocked set (refcount bitmap and static bitmaps), BGA zones and radius,
    /// stub and layer proximity costs, allowed cells and free vias. Two maps
    /// with equal digests are equal cell for cell (up to 64-bit collisions).
    pub fn content_digest(&self) -> u64 {
        #[inline]
        fn mix(mut z: u64) -> u64 {
            z = z.wrapping_add(0x9E3779B97F4A7C15);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
            z ^ (z >> 31)
        }
        #[inline]
        fn item(tag: u64, key: u64, val: u64) -> u64 {
            mix(mix(mix(tag) ^ key) ^ val)
        }
        let mut h: u64 = 0;
        for (layer, cells) in self.blocked_cells.iter().enumerate() {
            for (gx, gy, c) in cells.iter() { h = h.wrapping_add(item(1 + (layer as u64) * 16, pack_xy(gx, gy), c as u64)); }
        }
        for (gx, gy, c) in self.blocked_vias.iter() { h = h.wrapping_add(item(2, pack_xy(gx, gy), c as u64)); }
        for (r, rung) in self.blocked_vias_rungs.iter().enumerate() {
            for (gx, gy, c) in rung.iter() { h = h.wrapping_add(item(3 + (r as u64) * 16, pack_xy(gx, gy), c as u64)); }
        }
        let bm = |b: &BlockedBitmap, tag: u64, h: &mut u64| {
            for layer in 0..b.num_layers {
                if b.width > 0 {
                    let base = layer * b.words_per_layer;
                    let n = (b.width as usize) * (b.height as usize);
                    for w in 0..b.words_per_layer {
                        let mut word = b.bits[base + w];
                        while word != 0 {
                            let bit = word.trailing_zeros() as usize;
                            word &= word - 1;
                            let i = w * 64 + bit;
                            if i >= n { break; }
                            let gx = b.min_x + (i / b.height as usize) as i32;
                            let gy = b.min_y + (i % b.height as usize) as i32;
                            *h = h.wrapping_add(item(tag + (layer as u64) * 16, pack_xy(gx, gy), 0));
                        }
                    }
                }
                for &k in b.overflow[layer].iter() {
                    *h = h.wrapping_add(item(tag + (layer as u64) * 16, k, 0));
                }
            }
        };
        bm(&self.blocked_bitmap, 4, &mut h);
        bm(&self.static_blocked_bitmap, 5, &mut h);
        bm(&self.static_via_bitmap, 6, &mut h);
        for &(a, b, c, d) in self.bga_zones.iter() {
            h = h.wrapping_add(item(7, ((a as u32 as u64) << 32) | (b as u32 as u64),
                                    ((c as u32 as u64) << 32) | (d as u32 as u64)));
        }
        h = h.wrapping_add(item(8, self.bga_proximity_radius as u32 as u64, self.num_layers as u64));
        self.stub_proximity.for_each(|k, v| h = h.wrapping_add(item(9, k, v as u32 as u64)));
        for (layer, m) in self.layer_proximity_costs.iter().enumerate() {
            m.for_each(|k, v| { h = h.wrapping_add(item(10 + (layer as u64) * 16, k, v as u32 as u64)); });
        }
        for &k in self.allowed_cells.iter() { h = h.wrapping_add(item(11, k, 0)); }
        for &k in self.free_via_positions.iter() { h = h.wrapping_add(item(12, k, 0)); }
        for (&k, &v) in self.cross_layer_tracks.iter() { h = h.wrapping_add(item(13, k, v as u64)); }
        h
    }

    /// Remove blocked cells from numpy array (decrements reference count, removes entry when count reaches 0)
    pub fn remove_blocked_cells_batch(&mut self, cells: PyReadonlyArray2<i32>) {
        each_run(&cells, |[gx, lo, layer], hi| self.unblock_span(gx, lo, hi, layer as usize));
    }

    /// Remove blocked vias from numpy array (decrements reference count, removes entry when count reaches 0)
    pub fn remove_blocked_vias_batch(&mut self, vias: PyReadonlyArray2<i32>) {
        each_run(&vias, |[gx, lo], hi| self.blocked_vias.dec_span(gx, lo, hi, |_, _| {}));
    }

    /// SPAN form of remove_blocked_cells_batch (shape: N x 4: gx, y_lo, y_hi, layer).
    ///
    /// The unstamp twin of add_blocked_cell_spans_batch, and it must expand to
    /// the SAME cell multiset that add did -- the per-net obstacle cache stamps
    /// a net's capsules on entry and unstamps the identical arrays on exit, so
    /// any asymmetry leaves cells stuck blocked and the router silently loses
    /// routable space (the invariant route.py asserts:
    /// working_obstacles == base_obstacles + sum(net_obstacles_cache)).
    /// Each span lists each of its cells exactly once, so refcounts land
    /// identically whether the caller used the cell form or this one.
    pub fn remove_blocked_cell_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi, layer]| self.unblock_span(gx, lo, hi, layer as usize));
    }

    /// SPAN form of remove_blocked_vias_batch (shape: N x 3: gx, y_lo, y_hi).
    pub fn remove_blocked_via_spans_batch(&mut self, spans: PyReadonlyArray2<i32>) {
        each_row(&spans, |[gx, lo, hi]| self.blocked_vias.dec_span(gx, lo, hi, |_, _| {}));
    }

    /// Set stub proximity cost
    pub fn set_stub_proximity(&mut self, gx: i32, gy: i32, cost: i32) {
        if cost > 0 {
            self.stub_proximity.set_max(gx, gy, cost);
        }
    }

    /// set_stub_proximity of every row (gx, gy, cost)
    pub fn set_stub_proximity_batch(&mut self, costs: PyReadonlyArray2<i32>) {
        let arr = costs.as_array();
        // (their box first: the grid grows once)
        let priced = arr.rows().into_iter().filter(|r| r[2] > 0);
        let b = priced.fold((i32::MAX, i32::MAX, i32::MIN, i32::MIN), |b, r| (b.0.min(r[0]), b.1.min(r[1]), b.2.max(r[0]), b.3.max(r[1])));
        if b.0 <= b.2 {
            self.stub_proximity.reserve_cells(b.0, b.1, b.2, b.3);
        }
        for row in arr.rows() {
            self.set_stub_proximity(row[0], row[1], row[2]);
        }
    }

    /// Batch compute and add stub proximity costs (much faster than Python iteration)
    /// stubs: Vec of (gx, gy) grid positions
    /// radius: proximity radius in grid units
    /// max_cost: maximum cost at stub center
    ///
    /// (Historically also took block_vias for the via_proximity_cost=0 ban
    /// mode; 0 now means "no extra via cost" so the ban -- and its B2
    /// refcount ledger -- is gone.)
    pub fn add_stub_proximity_costs_batch(
        &mut self,
        stubs: Vec<(i32, i32)>,
        radius: i32,
        max_cost: i32,
    ) {
        let radius_sq = radius * radius;
        let radius_f = radius as f32;

        for (gcx, gcy) in stubs {
            for dx in -radius..=radius {
                for dy in -radius..=radius {
                    let dist_sq = dx * dx + dy * dy;
                    if dist_sq <= radius_sq {
                        let dist = (dist_sq as f32).sqrt();
                        let proximity = 1.0 - (dist / radius_f);
                        let cost = (proximity * max_cost as f32) as i32;

                        self.set_stub_proximity(gcx + dx, gcy + dy, cost);
                    }
                }
            }
        }
    }

    /// Sum-composition stub proximity (KICAD_PROXIMITY_SUM): each group is one
    /// SOURCE (a net's stubs, a ripped net's ghost vias) with its own
    /// (radius, max_cost) falloff. Within a group the per-cell cost is the MAX
    /// over the group's point disks (dedupe: a net's 6 connector stubs are one
    /// source, and cost stays independent of point/sampling density); across
    /// groups the per-cell costs ADD (a corridor threading 10 nets' stub
    /// fields prices 10x one net's). Adds into the existing map -- callers
    /// clear (or start from a fresh clone) before the per-route stamp
    /// sequence, exactly like the max-mode batch above.
    ///
    /// max_zone_rects ('zoned' mode): inclusive grid rectangles (BGA zones
    /// expanded by the proximity radius -- the escape fields) inside which
    /// cells compose by MAX instead of ADD: there the stacked foreign-stub
    /// fields price a net's MANDATORY approach, not an avoidable crowd.
    #[pyo3(signature = (groups, max_zone_rects=None))]
    pub fn add_stub_proximity_costs_grouped(
        &mut self,
        groups: Vec<(Vec<(i32, i32)>, i32, i32)>,
        max_zone_rects: Option<Vec<(i32, i32, i32, i32)>>,
    ) {
        let rects = max_zone_rects.unwrap_or_default();
        for (points, radius, max_cost) in groups {
            if radius <= 0 || points.is_empty() {
                continue;
            }
            let radius_sq = radius * radius;
            let radius_f = radius as f32;
            let mut field: FxHashMap<u64, i32> = FxHashMap::default();
            for (gcx, gcy) in points {
                for dx in -radius..=radius {
                    for dy in -radius..=radius {
                        let dist_sq = dx * dx + dy * dy;
                        if dist_sq <= radius_sq {
                            let dist = (dist_sq as f32).sqrt();
                            let proximity = 1.0 - (dist / radius_f);
                            let cost = (proximity * max_cost as f32) as i32;
                            if cost > 0 {
                                let entry = field.entry(pack_xy(gcx + dx, gcy + dy)).or_insert(0);
                                if cost > *entry {
                                    *entry = cost;
                                }
                            }
                        }
                    }
                }
            }
            for (key, cost) in field {
                let (gx, gy) = unpack_xy(key);
                let in_max_zone = rects.iter().any(|&(x0, y0, x1, y1)|
                    gx >= x0 && gx <= x1 && gy >= y0 && gy <= y1);
                let there = if in_max_zone { 0 } else { self.stub_proximity.get(gx, gy) };
                self.stub_proximity.set_max(gx, gy, there + cost);
            }
        }
    }

    /// Check if cell is blocked
    #[inline]
    pub fn is_blocked(&self, gx: i32, gy: i32, layer: usize) -> bool {
        if layer >= self.num_layers {
            return true;
        }

        // Check if cell is in blocked_cells (tracks, stubs, pads from other nets).
        // S2: the per-layer bitmap caches "refcount > 0" (the refcount hashmaps
        // stay authoritative; the bitmap is written only at their transitions).
        // #422: OR the static keep-out bitmap (board edge / off-board / cutouts).
        // A statically-blocked cell behaves identically to a refcounted one --
        // same source/target override -- it is just stored as a bit, not a
        // hashmap entry, and never cleared by per-net remove/restore.
        if self.blocked_bitmap.test(gx, gy, layer)
            || self.static_blocked_bitmap.test(gx, gy, layer) {
            // Blocked by other nets' obstacles - check if it's a source/target cell.
            // source_target_cells can override blocking for exact endpoint positions
            // only; this takes precedence over BGA zone allowed_cells.
            return !self.source_target_cells[layer].contains(&pack_xy(gx, gy));
        }

        // S2 hoist: with no BGA zones nothing else can block - skip the zone scan.
        if self.bga_zones.is_empty() {
            return false;
        }

        // If in BGA zone: allowed_cells overrides the zone blocking
        // (but NOT blocking from blocked_cells which was already checked above)
        let in_bga_zone = self.bga_zones.iter().any(|(min_gx, min_gy, max_gx, max_gy)| {
            gx >= *min_gx && gx <= *max_gx && gy >= *min_gy && gy <= *max_gy
        });
        if in_bga_zone {
            // Allowed cell inside BGA zone - permit routing here
            return !self.allowed_cells.contains(&pack_xy(gx, gy));
        }

        false
    }

    /// True when no cell of the rectangle [lo_x..=hi_x] x [lo_y..=hi_y] can be
    /// blocked on `layer`: neither blocked bitmap has a bit in it and the
    /// rectangle overlaps no BGA zone (is_blocked reads nothing else: a cell
    /// outside every zone is blocked only by the bitmaps). A rectangle that
    /// overlaps a zone answers false -- inside it a cell is blocked unless it
    /// is an allowed cell -- so a board with a BGA zone keeps the box test
    /// everywhere off its zones (#2121). False means only "some cell may
    /// block" -- the caller then runs its exact per-cell test, which also
    /// applies the source/target override.
    #[inline]
    pub fn rect_surely_free(&self, lo_x: i32, hi_x: i32, lo_y: i32, hi_y: i32,
                            layer: usize) -> bool {
        layer < self.num_layers
            && !self.bga_zones.iter().any(|&(zx0, zy0, zx1, zy1)| {
                lo_x <= zx1 && hi_x >= zx0 && lo_y <= zy1 && hi_y >= zy0
            })
            && self.blocked_bitmap.any_in_rect(lo_x, hi_x, lo_y, hi_y, layer) == Some(false)
            && self.static_blocked_bitmap.any_in_rect(lo_x, hi_x, lo_y, hi_y, layer)
                == Some(false)
    }

    /// Which cells of a window, `w` wide and `h` high from (gx0, gy0) on, are blocked on `layer` (is_blocked); without a layer, on which of them no via may
    /// stand (is_via_blocked). A row of the table for each gy
    #[pyo3(signature = (gx0, gy0, w, h, layer=None))]
    pub fn blocked_window<'py>(&self, py: Python<'py>, gx0: i32, gy0: i32, w: usize, h: usize, layer: Option<usize>) -> Bound<'py, PyArray2<bool>> {
        let mut out = Array2::from_elem((h, w), false);
        for ((j, i), cell) in out.indexed_iter_mut() {
            let (gx, gy) = (gx0 + i as i32, gy0 + j as i32);
            *cell = layer.map_or_else(|| self.is_via_blocked(gx, gy), |l| self.is_blocked(gx, gy, l));
        }
        out.into_pyarray(py)
    }

    /// Check if cell is blocked with extra margin (for wide tracks)
    /// Checks all cells within margin radius - if any is blocked, returns true.
    /// This is O(margin^2) so only use for wide power tracks.
    #[inline]
    pub fn is_blocked_with_margin(&self, gx: i32, gy: i32, layer: usize, margin: i32) -> bool {
        if margin <= 0 {
            return self.is_blocked(gx, gy, layer);
        }

        // Check all cells within the margin square
        // Early exit on first blocked cell found
        for dx in -margin..=margin {
            for dy in -margin..=margin {
                if self.is_blocked(gx + dx, gy + dy, layer) {
                    return true;
                }
            }
        }
        false
    }

    /// Swept-capsule clearance check for wide tracks (issues #156 / #173): true if
    /// any blocked cell centre is within Euclidean distance `r` (in grid cells) of
    /// the SEGMENT (gx1,gy1)->(gx2,gy2) -- i.e. the extra-half-width `r` of a wide
    /// track swept along this A* move.
    ///
    /// Replaces is_blocked_with_margin for wide tracks. That function tested a
    /// Chebyshev SQUARE around ONLY the destination cell, so (a) it over-covered
    /// corners and (b) it never checked the swept body of a 45deg move -- a
    /// diagonal step could slip a blocked cell sub-cell between its endpoints
    /// (the residual grazes in #173, and why #156's point-disc was a no-win:
    /// a disc at the endpoint still misses the swept segment). This checks the
    /// true point-to-segment distance with an exact Euclidean radius, covering
    /// the diagonal sweep. A degenerate segment (p1==p2, used for layer-change
    /// checks) reduces to a disc of radius `r` about the point. `r <= 0` falls
    /// back to a plain destination-cell check (base-width tracks: identical to
    /// the old is_blocked_with_margin(.., 0)).
    #[inline]
    pub fn segment_blocked(&self, gx1: i32, gy1: i32, gx2: i32, gy2: i32,
                           layer: usize, r: f64) -> bool {
        if r <= 0.0 {
            return self.is_blocked(gx2, gy2, layer);
        }
        let r2 = r * r;
        let rc = r.ceil() as i32;
        let lo_x = gx1.min(gx2) - rc;
        let hi_x = gx1.max(gx2) + rc;
        let lo_y = gy1.min(gy2) - rc;
        let hi_y = gy1.max(gy2) + rc;
        // Nothing in the box can block: the per-cell scan below would find
        // nothing either (most moves of a wide track, read a word at a time).
        if self.rect_surely_free(lo_x, hi_x, lo_y, hi_y, layer) {
            return false;
        }
        let (ax, ay) = (gx1 as f64, gy1 as f64);
        let dx = (gx2 - gx1) as f64;
        let dy = (gy2 - gy1) as f64;
        let len2 = dx * dx + dy * dy;
        let within = |cx: i32, cy: i32| -> bool {
            let px = cx as f64;
            let py = cy as f64;
            let d2 = if len2 <= 0.0 {
                let ex = px - ax;
                let ey = py - ay;
                ex * ex + ey * ey
            } else {
                let mut t = ((px - ax) * dx + (py - ay) * dy) / len2;
                if t < 0.0 { t = 0.0; } else if t > 1.0 { t = 1.0; }
                let ex = px - (ax + t * dx);
                let ey = py - (ay + t * dy);
                ex * ex + ey * ey
            };
            d2 <= r2
        };
        // Off the BGA zones a cell is blocked exactly when a bitmap holds it and
        // the source/target override does not free it (is_blocked), so visiting
        // only the set bits of the box, a word at a time, gives the per-cell
        // scan's answer. A wide track's box is mostly empty, so this skips most
        // of the per-cell work. A box touching a BGA zone, or one that a bitmap
        // cannot answer for (overflow beyond its window), keeps the per-cell scan.
        if layer < self.num_layers
            && !self.bga_zones.iter().any(|&(zx0, zy0, zx1, zy1)| {
                lo_x <= zx1 && hi_x >= zx0 && lo_y <= zy1 && hi_y >= zy0
            })
            && self.blocked_bitmap.rect_answerable(lo_x, hi_x, lo_y, hi_y, layer)
            && self.static_blocked_bitmap.rect_answerable(lo_x, hi_x, lo_y, hi_y, layer)
        {
            let st = &self.source_target_cells[layer];
            let mut hit = |cx: i32, cy: i32| {
                within(cx, cy) && (st.is_empty() || !st.contains(&pack_xy(cx, cy)))
            };
            return self.blocked_bitmap.any_set_in_rect(lo_x, hi_x, lo_y, hi_y, layer, &mut hit)
                == Some(true)
                || self.static_blocked_bitmap.any_set_in_rect(lo_x, hi_x, lo_y, hi_y, layer,
                                                              &mut hit) == Some(true);
        }
        for cx in lo_x..=hi_x {
            for cy in lo_y..=hi_y {
                if self.is_blocked(cx, cy, layer) && within(cx, cy) {
                    return true;
                }
            }
        }
        false
    }

    /// Check if via is blocked
    #[inline]
    pub fn is_via_blocked(&self, gx: i32, gy: i32) -> bool {
        // Check explicit via blocks (with ref counting, presence means count > 0)
        if self.blocked_vias.contains(gx, gy) {
            return true;
        }
        // #422: static (permanent) via keep-outs (edge/cutout/outside) live in a
        // bitmap, not the refcount map -- check it too. Unconditional block, same
        // as a blocked_vias entry (vias never get a source/target override here).
        if self.static_via_bitmap.test(gx, gy, 0) {
            return true;
        }
        // Check BGA zones - vias blocked inside unless allowed
        let key = pack_xy(gx, gy);
        for (min_gx, min_gy, max_gx, max_gy) in &self.bga_zones {
            if gx >= *min_gx && gx <= *max_gx && gy >= *min_gy && gy <= *max_gy {
                return !self.allowed_cells.contains(&key);
            }
        }
        false
    }

    /// All open (non-via-blocked) cells within Chebyshev `radius` of (cx, cy),
    /// excluding the center, returned nearest-first (by squared Euclidean
    /// distance). Lets the Python via-site search (`find_via_position`) replace
    /// its per-cell `is_via_blocked()` spiral - one batched query across the FFI
    /// boundary instead of O(radius^2) calls. (v0.16.0)
    pub fn open_via_cells_within(&self, cx: i32, cy: i32, radius: i32) -> Vec<(i32, i32)> {
        let mut cells: Vec<(i64, i32, i32)> = Vec::new();
        for dy in -radius..=radius {
            for dx in -radius..=radius {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let gx = cx + dx;
                let gy = cy + dy;
                if !self.is_via_blocked(gx, gy) {
                    let d2 = (dx as i64) * (dx as i64) + (dy as i64) * (dy as i64);
                    cells.push((d2, gx, gy));
                }
            }
        }
        cells.sort_by_key(|c| c.0);
        cells.into_iter().map(|c| (c.1, c.2)).collect()
    }

    /// Check if position is within BGA proximity radius of any BGA zone
    #[inline]
    pub fn is_in_bga_proximity(&self, gx: i32, gy: i32) -> bool {
        if self.bga_proximity_radius <= 0 {
            return false;
        }
        for (min_gx, min_gy, max_gx, max_gy) in &self.bga_zones {
            // Expand zone by proximity radius
            let expanded_min_gx = min_gx - self.bga_proximity_radius;
            let expanded_min_gy = min_gy - self.bga_proximity_radius;
            let expanded_max_gx = max_gx + self.bga_proximity_radius;
            let expanded_max_gy = max_gy + self.bga_proximity_radius;
            if gx >= expanded_min_gx && gx <= expanded_max_gx &&
               gy >= expanded_min_gy && gy <= expanded_max_gy {
                return true;
            }
        }
        false
    }

    /// Check if position is in any proximity zone (stub or BGA)
    /// Used to determine if a route endpoint requires proximity heuristic
    #[inline]
    pub fn is_in_any_proximity_zone(&self, gx: i32, gy: i32) -> bool {
        // Check stub proximity (has non-zero cost at this position)
        if self.stub_proximity.get(gx, gy) > 0 {
            return true;
        }
        // Check BGA proximity
        self.is_in_bga_proximity(gx, gy)
    }

    /// Get stub proximity cost
    /// Returns 0 if position is within endpoint_exempt_radius of any endpoint
    #[inline]
    pub fn get_stub_proximity_cost(&self, gx: i32, gy: i32) -> i32 {
        if self.stub_proximity.is_empty() {
            return 0;
        }
        // Lookup FIRST, exemption scan only on a nonzero hit (soft-knobs P4:
        // the exempt loop ran per lookup even for cells with no stub cost --
        // and the C5 single-ended exemptions made the list longer).
        let cost = self.stub_proximity.get(gx, gy);
        if cost != 0 && self.endpoint_exempt_radius > 0 {
            let radius_sq = self.endpoint_exempt_radius * self.endpoint_exempt_radius;
            for (ex, ey) in &self.endpoint_exempt_positions {
                let dx = gx - ex;
                let dy = gy - ey;
                if dx * dx + dy * dy <= radius_sq {
                    return 0;
                }
            }
        }
        cost
    }

    /// Set layer-specific proximity cost (for track proximity on same layer)
    pub fn set_layer_proximity(&mut self, gx: i32, gy: i32, layer: usize, cost: i32) {
        if layer < self.num_layers && cost > 0 {
            self.layer_proximity_costs[layer].set_max(gx, gy, cost);
        }
    }

    /// set_layer_proximity of every cell of the columns (gx, gy from, gy to, layer), one cost for all
    pub fn set_layer_proximity_spans(&mut self, spans: PyReadonlyArray2<i32>, cost: i32) {
        if cost <= 0 {
            return;
        }
        // (the box of a layer's first, so each grid grows at most once)
        let mut bbox = vec![(i32::MAX, i32::MAX, i32::MIN, i32::MIN); self.num_layers];
        each_row(&spans, |[gx, lo, hi, layer]| {
            if let Some(b) = bbox.get_mut(layer as usize).filter(|_| lo <= hi) {
                *b = (b.0.min(gx), b.1.min(lo), b.2.max(gx), b.3.max(hi));
            }
        });
        for (layer, b) in bbox.iter().enumerate().filter(|(_, b)| b.0 <= b.2) {
            self.layer_proximity_costs[layer].reserve_cells(b.0, b.1, b.2, b.3);
        }
        each_row(&spans, |[gx, lo, hi, layer]| {
            if (layer as usize) < self.num_layers {
                (lo..=hi).for_each(|gy| self.layer_proximity_costs[layer as usize].set_max(gx, gy, cost));
            }
        });
    }

    /// Batch set layer proximity costs from numpy array
    /// Array should have shape (N, 4) with columns [layer, gx, gy, cost]
    pub fn set_layer_proximity_batch(&mut self, costs: PyReadonlyArray2<i32>) {
        let arr = costs.as_array();
        // Bounding box per layer first, so each grid grows at most once.
        let mut bbox = vec![(i32::MAX, i32::MAX, i32::MIN, i32::MIN); self.num_layers];
        for row in arr.rows() {
            let layer = row[0] as usize;
            if layer < self.num_layers && row[3] > 0 {
                let b = &mut bbox[layer];
                *b = (b.0.min(row[1]), b.1.min(row[2]), b.2.max(row[1]), b.3.max(row[2]));
            }
        }
        for (layer, b) in bbox.iter().enumerate() {
            if b.0 <= b.2 {
                self.layer_proximity_costs[layer].reserve_cells(b.0, b.1, b.2, b.3);
            }
        }
        for row in arr.rows() {
            let layer = row[0] as usize;
            let gx = row[1];
            let gy = row[2];
            let cost = row[3];
            if layer < self.num_layers && cost > 0 {
                self.layer_proximity_costs[layer].set_max(gx, gy, cost);
            }
        }
    }

    /// Get layer-specific proximity cost
    #[inline]
    pub fn get_layer_proximity_cost(&self, gx: i32, gy: i32, layer: usize) -> i32 {
        if layer >= self.num_layers || self.layer_proximity_costs[layer].is_empty() {
            return 0;
        }
        self.layer_proximity_costs[layer].get(gx, gy)
    }

    /// Set the static region costs (route.py's pour price) from an (N, 4) array [layer, gx, gy, cost]: a step into
    /// the cell on that layer costs that much more, on this map and every clone of it
    pub fn set_layer_region_cost_batch(&mut self, costs: PyReadonlyArray2<i32>) {
        let arr = costs.as_array();
        let mut bbox = vec![(i32::MAX, i32::MAX, i32::MIN, i32::MIN); self.num_layers];
        for row in arr.rows() {
            let layer = row[0] as usize;
            if layer < self.num_layers && row[3] > 0 {
                let b = &mut bbox[layer];
                *b = (b.0.min(row[1]), b.1.min(row[2]), b.2.max(row[1]), b.3.max(row[2]));
            }
        }
        for (layer, b) in bbox.iter().enumerate() {
            if b.0 <= b.2 {
                self.layer_region_costs[layer].reserve_cells(b.0, b.1, b.2, b.3);
            }
        }
        for row in arr.rows() {
            let layer = row[0] as usize;
            if layer < self.num_layers && row[3] > 0 {
                self.layer_region_costs[layer].set_max(row[1], row[2], row[3]);
            }
        }
    }

    /// The static region cost of a cell on a layer (0: none)
    #[inline]
    pub fn get_layer_region_cost(&self, gx: i32, gy: i32, layer: usize) -> i32 {
        if layer >= self.num_layers || self.layer_region_costs[layer].is_empty() {
            return 0;
        }
        self.layer_region_costs[layer].get(gx, gy)
    }

    /// Clear the static region costs
    pub fn clear_layer_region_cost(&mut self) {
        for layer_map in &mut self.layer_region_costs {
            layer_map.clear();
        }
    }

    /// Clear layer-specific proximity costs
    pub fn clear_layer_proximity(&mut self) {
        for layer_map in &mut self.layer_proximity_costs {
            layer_map.clear();
        }
    }

    /// Add a track position for cross-layer attraction lookup
    pub fn add_cross_layer_track(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers && layer < 32 {
            // u32 bitmask supports up to 32 layers (B3: the u8 mask silently
            // wrapped `1 << layer` for layers >= 8 in release builds)
            let key = pack_xy(gx, gy);
            let entry = self.cross_layer_tracks.entry(key).or_insert(0);
            *entry |= 1 << layer;
        }
    }

    /// Get cross-layer attraction bonus (positive = cost reduction) at position for given layer
    /// Returns a bonus if OTHER layers have tracks here (not the current layer)
    /// Returns 0 if position is in stub proximity zone or BGA exclusion zone
    #[inline]
    pub fn get_cross_layer_attraction(
        &self,
        gx: i32,
        gy: i32,
        current_layer: usize,
        attraction_radius: i32,
        attraction_bonus: i32,
    ) -> i32 {
        if attraction_radius <= 0 || attraction_bonus <= 0 {
            return 0;
        }

        // No attraction bonus in stub proximity zones (near unrouted stubs)
        if self.stub_proximity.get(gx, gy) != 0 {
            return 0;
        }

        // No attraction bonus inside BGA exclusion zones (but allow within proximity radius)
        let in_bga_zone = self.bga_zones.iter().any(|(min_gx, min_gy, max_gx, max_gy)| {
            gx >= *min_gx && gx <= *max_gx && gy >= *min_gy && gy <= *max_gy
        });
        if in_bga_zone {
            return 0;
        }

        // P3: precomputed field short-circuit (exact same semantics as the
        // scan below; the field was built with identical falloff math).
        if !self.attraction_field.is_empty() {
            if current_layer < self.attraction_field.len() {
                return *self.attraction_field[current_layer]
                    .get(&pack_xy(gx, gy)).unwrap_or(&0);
            }
            return 0;
        }

        let radius_sq = attraction_radius * attraction_radius;
        let mut max_bonus = 0;

        for dx in -attraction_radius..=attraction_radius {
            for dy in -attraction_radius..=attraction_radius {
                let dist_sq = dx * dx + dy * dy;
                if dist_sq > radius_sq {
                    continue;
                }

                let key = pack_xy(gx + dx, gy + dy);
                if let Some(&layers_mask) = self.cross_layer_tracks.get(&key) {
                    // Check if any OTHER layer has a track here (B3: guard the
                    // shift -- current_layer >= 32 has no bit to mask out)
                    let own_bit = if current_layer < 32 { 1u32 << current_layer } else { 0 };
                    let other_layers = layers_mask & !own_bit;
                    if other_layers != 0 {
                        // Linear falloff: full bonus at center, zero at radius edge
                        let dist = (dist_sq as f32).sqrt();
                        let falloff = 1.0 - (dist / attraction_radius as f32);
                        let bonus = (falloff * attraction_bonus as f32) as i32;
                        max_bonus = max_bonus.max(bonus);
                    }
                }
            }
        }

        max_bonus
    }

    /// Clear cross-layer track data
    pub fn clear_cross_layer_tracks(&mut self) {
        self.cross_layer_tracks.clear();
        self.attraction_field.clear();
    }

    /// P3: precompute the per-layer attraction field so the hot path is an
    /// O(1) lookup instead of an O(radius^2) scan per candidate move. Call
    /// after the per-net add_cross_layer_track loop; cleared with the
    /// tracks. Gated to <= 8 layers (field memory is entries x disk x
    /// layers); more layers keep the scan fallback.
    pub fn build_attraction_field(&mut self, attraction_radius: i32, attraction_bonus: i32) {
        self.attraction_field.clear();
        if attraction_radius <= 0 || attraction_bonus <= 0 || self.num_layers > 8
            || self.cross_layer_tracks.is_empty() {
            return;
        }
        let radius_sq = attraction_radius * attraction_radius;
        let mut field: Vec<FxHashMap<u64, i32>> =
            (0..self.num_layers).map(|_| FxHashMap::default()).collect();
        for (&key, &mask) in self.cross_layer_tracks.iter() {
            let (cx, cy) = unpack_xy(key);
            for dx in -attraction_radius..=attraction_radius {
                for dy in -attraction_radius..=attraction_radius {
                    let dist_sq = dx * dx + dy * dy;
                    if dist_sq > radius_sq {
                        continue;
                    }
                    let dist = (dist_sq as f32).sqrt();
                    let falloff = 1.0 - (dist / attraction_radius as f32);
                    let bonus = (falloff * attraction_bonus as f32) as i32;
                    if bonus <= 0 {
                        continue;
                    }
                    let ckey = pack_xy(cx + dx, cy + dy);
                    for l in 0..self.num_layers {
                        let own_bit = if l < 32 { 1u32 << l } else { 0 };
                        if mask & !own_bit != 0 {
                            let e = field[l].entry(ckey).or_insert(0);
                            if bonus > *e {
                                *e = bonus;
                            }
                        }
                    }
                }
            }
        }
        self.attraction_field = field;
    }

    /// Add a free via position (layer change here has zero cost)
    /// Used for through-hole pads on the same net where we can reuse the existing hole
    pub fn add_free_via(&mut self, gx: i32, gy: i32) {
        self.free_via_positions.insert(pack_xy(gx, gy));
    }

    /// Check if position is a free via (zero-cost layer change)
    #[inline]
    pub fn is_free_via(&self, gx: i32, gy: i32) -> bool {
        !self.free_via_positions.is_empty()
            && self.free_via_positions.contains(&pack_xy(gx, gy))
    }

    /// Clear all free via positions
    pub fn clear_free_vias(&mut self) {
        self.free_via_positions.clear();
    }

    /// Batch add free via positions from a list of (gx, gy) tuples
    pub fn add_free_vias_batch(&mut self, positions: Vec<(i32, i32)>) {
        for (gx, gy) in positions {
            self.free_via_positions.insert(pack_xy(gx, gy));
        }
    }
}

// #530: plain (non-Python) helpers for the rung maps. Kept OUTSIDE the
// #[pymethods] block: pyo3 wraps every method in that block for Python, and a
// method returning `&mut FxHashMap` cannot be wrapped.
impl GridObstacleMap {
    /// A column of cells blocked once more, and its bits set: each count is one at least now
    #[inline]
    fn block_span(&mut self, gx: i32, lo: i32, hi: i32, layer: usize) {
        if layer < self.num_layers && lo <= hi {
            self.blocked_cells[layer].inc_span(gx, lo, hi);
            self.blocked_bitmap.set_span(gx, lo, hi, layer);
        }
    }

    /// ...once less, and the bits of those cells cleared that nothing blocks any more
    #[inline]
    fn unblock_span(&mut self, gx: i32, lo: i32, hi: i32, layer: usize) {
        if layer < self.num_layers {
            let bitmap = &mut self.blocked_bitmap;
            self.blocked_cells[layer].dec_span(gx, lo, hi, |gy, gone| bitmap.clear_run(gx, gy, gone, layer));
        }
    }

    fn rung_map_mut(&mut self, rung: usize) -> &mut CountGrid {
        // rung 0 is blocked_vias; callers route rung 0 there explicitly
        let idx = rung - 1;
        while self.blocked_vias_rungs.len() <= idx {
            self.blocked_vias_rungs.push(CountGrid::default());
        }
        &mut self.blocked_vias_rungs[idx]
    }
}

/// The ground of a map read column by column (ground.rs): `track_column` and `via_column` OR what is blocked of a column into the bits given
pub(crate) struct GroundColumns<'a> {
    map: &'a GridObstacleMap,
    y0: i32,
    words: usize,
    vias: &'a CountGrid,
    /// the cells of each layer that a source or a target opens, by column
    opened: Vec<FxHashMap<i32, Vec<i32>>>,
    free_vias: FxHashMap<i32, Vec<i32>>,
    /// the column the zones' bits were made for, and they
    zone_x: Option<i32>,
    zone: Vec<u64>,
}

fn by_column<'a>(cells: impl Iterator<Item = &'a u64>) -> FxHashMap<i32, Vec<i32>> {
    let mut out: FxHashMap<i32, Vec<i32>> = FxHashMap::default();
    for &key in cells {
        let (x, y) = unpack_xy(key);
        out.entry(x).or_default().push(y);
    }
    out
}

impl BlockedBitmap {
    /// The column gx of `layer` OR-ed into `out`, whose bits begin at the row y0; it holds the window
    fn or_column(&self, gx: i32, layer: usize, y0: i32, out: &mut [u64]) {
        let c = gx.wrapping_sub(self.min_x);
        if (c as u32) < self.width as u32 {
            let base = layer * self.words_per_layer;
            copy_bit_run(&self.bits[base..base + self.words_per_layer], c as usize * self.height as usize,
                         out, (self.min_y - y0) as usize, self.height as usize);
        }
    }

    fn window(&self) -> Option<(i32, i32, i32, i32)> {
        (self.width > 0).then(|| (self.min_x, self.min_y, self.min_x + self.width - 1, self.min_y + self.height - 1))
    }
}

impl GridObstacleMap {
    fn vias_at(&self, rung: usize) -> &CountGrid {
        // (is_via_blocked_rung: a rung nothing was stamped at is the run's own)
        match rung.checked_sub(1).and_then(|k| self.blocked_vias_rungs.get(k)) {
            Some(m) if !m.is_empty() => m,
            _ => &self.blocked_vias,
        }
    }

    /// The box past which nothing is blocked, for a track or a via of `rung`; None where a bitmap holds cells outside its window
    pub(crate) fn blocked_box(&self, rung: usize) -> Option<(i32, i32, i32, i32)> {
        let maps = [&self.blocked_bitmap, &self.static_blocked_bitmap, &self.static_via_bitmap];
        if maps.iter().any(|m| m.overflow.iter().any(|o| !o.is_empty())) {
            return None;
        }
        let its = maps.iter().filter_map(|m| m.window()).chain(self.vias_at(rung).tile_box()).chain(self.bga_zones.iter().copied());
        Some(its.reduce(|a, b| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3))).unwrap_or((0, 0, 0, 0)))
    }

    /// Its columns on the `layers`, from the row y0 on, a multiple of 64, as many `words` long; the box above lies in them
    pub(crate) fn ground_columns(&self, layers: &[usize], rung: usize, y0: i32, words: usize) -> GroundColumns<'_> {
        let mut opened = vec![FxHashMap::default(); self.num_layers];
        for &l in layers {
            opened[l] = by_column(self.source_target_cells[l].iter());
        }
        GroundColumns { map: self, y0, words, vias: self.vias_at(rung), opened, free_vias: by_column(self.free_via_positions.iter()),
                        zone_x: None, zone: Vec::new() }
    }
}

impl GroundColumns<'_> {
    /// What the BGA zones shut of the column: all of a zone but its allowed cells
    fn zones(&mut self, gx: i32) {
        if self.zone_x == Some(gx) {
            return;
        }
        self.zone_x = Some(gx);
        self.zone.clear();
        self.zone.resize(self.words, 0);
        for &(ax, ay, bx, by) in &self.map.bga_zones {
            if gx >= ax && gx <= bx {
                for gy in ay..=by {
                    if !self.map.allowed_cells.contains(&pack_xy(gx, gy)) {
                        let i = (gy - self.y0) as usize;
                        self.zone[i >> 6] |= 1 << (i & 63);
                    }
                }
            }
        }
    }

    /// (as is_blocked: what a bitmap holds is open to a source or a target alone; a zone shuts the rest of it)
    pub(crate) fn track_column(&mut self, gx: i32, layer: usize, out: &mut [u64]) {
        self.map.blocked_bitmap.or_column(gx, layer, self.y0, out);
        self.map.static_blocked_bitmap.or_column(gx, layer, self.y0, out);
        let mut opened: Vec<usize> = Vec::new();
        if let Some(ys) = self.opened[layer].get(&gx) {
            for &gy in ys {
                let i = (gy - self.y0) as usize;
                if gy >= self.y0 && i >> 6 < out.len() && out[i >> 6] >> (i & 63) & 1 != 0 {
                    opened.push(i);
                }
            }
        }
        if !self.map.bga_zones.is_empty() {
            self.zones(gx);
            for (w, z) in out.iter_mut().zip(&self.zone) {
                *w |= z;
            }
        }
        for i in opened {
            out[i >> 6] &= !(1 << (i & 63));
        }
    }

    pub(crate) fn via_column(&mut self, gx: i32, out: &mut [u64]) {
        self.vias.or_column(gx, self.y0, out);
        self.map.static_via_bitmap.or_column(gx, 0, self.y0, out);
        if !self.map.bga_zones.is_empty() {
            self.zones(gx);
            for (w, z) in out.iter_mut().zip(&self.zone) {
                *w |= z;
            }
        }
        if let Some(ys) = self.free_vias.get(&gx) {
            for &gy in ys {
                let i = (gy - self.y0) as usize;
                if gy >= self.y0 && i >> 6 < out.len() {
                    out[i >> 6] &= !(1 << (i & 63));
                }
            }
        }
    }
}

#[cfg(test)]
mod rect_tests {
    use super::*;

    /// segment_blocked's per-cell reference: the scan before the word-level
    /// path, every cell of the box through is_blocked plus the capsule test.
    fn segment_blocked_ref(m: &GridObstacleMap, gx1: i32, gy1: i32, gx2: i32, gy2: i32,
                           layer: usize, r: f64) -> bool {
        if r <= 0.0 {
            return m.is_blocked(gx2, gy2, layer);
        }
        let r2 = r * r;
        let rc = r.ceil() as i32;
        let (ax, ay) = (gx1 as f64, gy1 as f64);
        let (dx, dy) = ((gx2 - gx1) as f64, (gy2 - gy1) as f64);
        let len2 = dx * dx + dy * dy;
        for cx in (gx1.min(gx2) - rc)..=(gx1.max(gx2) + rc) {
            for cy in (gy1.min(gy2) - rc)..=(gy1.max(gy2) + rc) {
                if !m.is_blocked(cx, cy, layer) {
                    continue;
                }
                let (px, py) = (cx as f64, cy as f64);
                let d2 = if len2 <= 0.0 {
                    (px - ax) * (px - ax) + (py - ay) * (py - ay)
                } else {
                    let mut t = ((px - ax) * dx + (py - ay) * dy) / len2;
                    if t < 0.0 { t = 0.0; } else if t > 1.0 { t = 1.0; }
                    let (ex, ey) = (px - (ax + t * dx), py - (ay + t * dy));
                    ex * ex + ey * ey
                };
                if d2 <= r2 {
                    return true;
                }
            }
        }
        false
    }

    /// The word-level segment_blocked answers what the per-cell scan does:
    /// both bitmaps (dynamic and static), source/target overrides, BGA zones
    /// with allowed cells, an overflow cell beyond the window, degenerate
    /// (via) segments, fractional and whole radii, boxes across word and
    /// window edges, and cells removed again.
    #[test]
    fn segment_blocked_word_scan_matches_cell_scan() {
        let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        let (mut trues, mut falses) = (0, 0);
        for map_case in 0..6 {
            let mut m = GridObstacleMap::new(3);
            let density = [40u64, 400, 1500, 4000, 400, 400][map_case];
            let mut added = Vec::new();
            for _ in 0..density {
                let (x, y) = ((next() % 260) as i32 - 130, (next() % 260) as i32 - 130);
                let layer = (next() % 3) as usize;
                m.add_blocked_cell(x, y, layer);
                added.push((x, y, layer));
            }
            for &(x, y, layer) in added.iter().step_by(7) {
                m.blocked_bitmap.clear(x, y, layer);
            }
            let mut st = Vec::new();
            for _ in 0..150 {
                let (x, y) = ((next() % 260) as i32 - 130, (next() % 260) as i32 - 130);
                let layer = (next() % 3) as usize;
                m.add_source_target_cell(x, y, layer);
                st.push((x, y, layer));
            }
            for &(x, y, layer) in added.iter().take(60) {
                m.add_source_target_cell(x, y, layer);   // overrides on blocked cells
            }
            if map_case == 4 {
                m.set_bga_zone(-40, -30, 10, 20);
                for x in -40..=10 {
                    if x % 3 == 0 {
                        m.add_allowed_cell(x, 0);
                    }
                }
            }
            if map_case == 5 {
                m.add_blocked_cell(1 << 20, 1 << 20, 1);   // overflow on layer 1
            }
            if map_case >= 2 {
                for _ in 0..300 {
                    let (x, y) = ((next() % 300) as i32 - 150, (next() % 300) as i32 - 150);
                    m.add_static_blocked_cell(x, y, (next() % 3) as usize);
                }
            }
            for case in 0..20000 {
                let layer = (next() % 3) as usize;
                let (x1, y1) = ((next() % 320) as i32 - 160, (next() % 320) as i32 - 160);
                let (x2, y2) = match next() % 4 {
                    0 => (x1, y1),
                    _ => (x1 + (next() % 5) as i32 - 2, y1 + (next() % 5) as i32 - 2),
                };
                let r = match next() % 4 {
                    0 => 0.0,
                    1 => (next() % 15) as f64,
                    _ => (next() % 1500) as f64 / 100.0,
                };
                let want = segment_blocked_ref(&m, x1, y1, x2, y2, layer, r);
                let got = m.segment_blocked(x1, y1, x2, y2, layer, r);
                assert_eq!(got, want, "map {map_case} case {case}: ({x1},{y1})->({x2},{y2}) layer {layer} r {r}");
                if want { trues += 1 } else { falses += 1 }
            }
        }
        assert!(trues > 10000 && falses > 10000, "both answers exercised: {trues} {falses}");
    }

    /// any_set_in_rect visits exactly the set cells of the rectangle, and
    /// stops at the first hit.
    #[test]
    fn any_set_in_rect_visits_set_cells() {
        let mut bm = BlockedBitmap::new(2);
        let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for _ in 0..600 {
            let (x, y) = ((next() % 300) as i32 - 150, (next() % 300) as i32 - 150);
            bm.set(x, y, (next() % 2) as usize);
        }
        bm.set(1 << 20, 1 << 20, 1);
        for case in 0..5000 {
            let layer = (next() % 2) as usize;
            let lo_x = (next() % 420) as i32 - 210;
            let lo_y = (next() % 420) as i32 - 210;
            let (hi_x, hi_y) = (lo_x + (next() % 140) as i32, lo_y + (next() % 30) as i32);
            let mut want: Vec<(i32, i32)> = (lo_y..=hi_y)
                .flat_map(|y| (lo_x..=hi_x).map(move |x| (x, y)))
                .filter(|&(x, y)| bm.test(x, y, layer)).collect();
            let mut got = Vec::new();
            let res = bm.any_set_in_rect(lo_x, hi_x, lo_y, hi_y, layer, |x, y| { got.push((x, y)); false });
            assert_eq!(res.is_some(), bm.rect_answerable(lo_x, hi_x, lo_y, hi_y, layer), "case {case}");
            if res.is_none() {
                assert_eq!(layer, 1);
                assert!(got.is_empty());
                continue;
            }
            assert_eq!(res, Some(false));
            want.sort();
            got.sort();
            assert_eq!(got, want, "case {case}");
            if let Some(&first) = want.first() {
                let mut n = 0;
                assert_eq!(bm.any_set_in_rect(lo_x, hi_x, lo_y, hi_y, layer, |x, y| { n += 1; (x, y) == first }),
                           Some(true));
                assert!(n <= want.len());
            }
        }
    }

    /// The word-level segment_blocked stays equal to the per-cell scan while
    /// the window grows between queries (row strides off word multiples,
    /// negative origins), for boxes that leave the window on any side, on a
    /// layer past the map's layers, and with static and dynamic windows of
    /// different extents.
    #[test]
    fn segment_blocked_word_scan_matches_while_window_grows() {
        let mut seed: u64 = 0xD1B5_4A32_D192_ED03;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        let (mut trues, mut falses) = (0, 0);
        let mut m = GridObstacleMap::new(2);
        let mut span = 40i64;
        for round in 0..40 {
            // Each round may push the window out by an odd amount in a random direction.
            span += (next() % 37) as i64;
            for _ in 0..60 {
                let x = (next() % (2 * span as u64 + 1)) as i64 - span;
                let y = (next() % (2 * span as u64 + 1)) as i64 - span - 17;
                let layer = (next() % 2) as usize;
                if next() % 3 == 0 {
                    m.add_static_blocked_cell(x as i32 + 23, y as i32, layer);
                } else {
                    m.add_blocked_cell(x as i32, y as i32, layer);
                }
                if next() % 5 == 0 {
                    m.add_source_target_cell(x as i32, y as i32, layer);
                }
            }
            // Cells on the windows' own edges (inside, so they do not grow them):
            // a scan that strays past a row's end or the window's side meets them.
            for _ in 0..12 {
                let layer = (next() % 2) as usize;
                let stat = next() % 2 == 0;
                let b = if stat { &m.static_blocked_bitmap } else { &m.blocked_bitmap };
                let (x0, y0) = (b.min_x, b.min_y);
                let (x1, y1) = (x0 + b.width - 1, y0 + b.height - 1);
                let (x, y) = match next() % 4 {
                    0 => (x0, y0 + (next() % b.height as u64) as i32),
                    1 => (x1, y0 + (next() % b.height as u64) as i32),
                    2 => (x0 + (next() % b.width as u64) as i32, y0),
                    _ => (x0 + (next() % b.width as u64) as i32, y1),
                };
                if stat {
                    m.add_static_blocked_cell(x, y, layer);
                } else {
                    m.add_blocked_cell(x, y, layer);
                }
            }
            for case in 0..1500 {
                let layer = (next() % 3) as usize;   // 2 = past the map's layers
                let reach = span + 300;
                let x1 = (next() % (2 * reach as u64 + 1)) as i64 - reach;
                let y1 = (next() % (2 * reach as u64 + 1)) as i64 - reach;
                let (x1, y1) = (x1 as i32, y1 as i32);
                let (x2, y2) = (x1 + (next() % 7) as i32 - 3, y1 + (next() % 7) as i32 - 3);
                let r = match next() % 3 {
                    0 => (next() % 9) as f64,
                    _ => (next() % 2000) as f64 / 100.0,
                };
                let want = segment_blocked_ref(&m, x1, y1, x2, y2, layer, r);
                let got = m.segment_blocked(x1, y1, x2, y2, layer, r);
                assert_eq!(got, want, "round {round} case {case}: ({x1},{y1})->({x2},{y2}) layer {layer} r {r}");
                if want { trues += 1 } else { falses += 1 }
            }
        }
        assert!(trues > 5000 && falses > 5000, "both answers exercised: {trues} {falses}");
    }

    /// any_in_rect answers exactly what OR-ing test() over the rectangle does,
    /// across word boundaries, a grown window, and overflow cells.
    #[test]
    fn any_in_rect_matches_cell_by_cell() {
        let mut bm = BlockedBitmap::new(2);
        let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for _ in 0..400 {
            let (x, y) = ((next() % 300) as i32 - 150, (next() % 300) as i32 - 150);
            bm.set(x, y, (next() % 2) as usize);
        }
        // A far cell beyond the capped window lands in overflow on layer 1.
        bm.set(1 << 20, 1 << 20, 1);
        for case in 0..20000 {
            let layer = (next() % 2) as usize;
            let lo_x = (next() % 420) as i32 - 210;
            let lo_y = (next() % 420) as i32 - 210;
            let (hi_x, hi_y) = (lo_x + (next() % 70) as i32, lo_y + (next() % 12) as i32);
            let brute = (lo_x..=hi_x).any(|x| (lo_y..=hi_y).any(|y| bm.test(x, y, layer)));
            match bm.any_in_rect(lo_x, hi_x, lo_y, hi_y, layer) {
                Some(v) => assert_eq!(v, brute, "case {case} layer {layer} [{lo_x},{hi_x}]x[{lo_y},{hi_y}]"),
                None => assert_eq!(layer, 1, "only the overflow layer may defer"),
            }
        }
    }

    /// rect_surely_free never answers true for a rectangle holding a cell
    /// is_blocked calls blocked -- with BGA zones (and their allowed cells) on
    /// the map -- and it still answers true off the zones (#2121).
    #[test]
    fn rect_surely_free_exact_with_bga_zones() {
        let mut m = GridObstacleMap::new(2);
        let mut seed: u64 = 0xD1B5_4A32_D192_ED03;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for _ in 0..300 {
            let (x, y) = ((next() % 300) as i32 - 150, (next() % 300) as i32 - 150);
            m.add_blocked_cell(x, y, (next() % 2) as usize);
        }
        m.set_bga_zone(-40, -30, 10, 20);
        m.set_bga_zone(60, 60, 90, 75);
        for x in -40..=10 {
            if x % 3 == 0 {
                m.add_allowed_cell(x, 0);   // a channel through the first zone
            }
        }
        let (mut fast, mut zone_boxes) = (0, 0);
        for case in 0..20000 {
            let layer = (next() % 2) as usize;
            let lo_x = (next() % 400) as i32 - 200;
            let lo_y = (next() % 400) as i32 - 200;
            let (hi_x, hi_y) = (lo_x + (next() % 9) as i32, lo_y + (next() % 9) as i32);
            let any_blocked = (lo_x..=hi_x).any(|x| (lo_y..=hi_y).any(|y| m.is_blocked(x, y, layer)));
            let free = m.rect_surely_free(lo_x, hi_x, lo_y, hi_y, layer);
            assert!(!(free && any_blocked), "case {case}: box [{lo_x},{hi_x}]x[{lo_y},{hi_y}] layer {layer} \
                                             answered free with a blocked cell");
            let in_zone = (lo_x..=hi_x).any(|x| (lo_y..=hi_y).any(|y| (x >= -40 && x <= 10 && y >= -30 && y <= 20)
                                                                      || (x >= 60 && x <= 90 && y >= 60 && y <= 75)));
            if in_zone { zone_boxes += 1; assert!(!free, "case {case}: a box on a zone answered free"); }
            if free { fast += 1; }
        }
        assert!(fast > 1000, "the box test should still answer off the zones ({fast} fast answers)");
        assert!(zone_boxes > 100, "the cases should cover the zones ({zone_boxes})");
    }
    /// copy_bit_run equals testing and setting each bit in turn, for runs
    /// shorter than, equal to and longer than a word at every alignment.
    #[test]
    fn copy_bit_run_matches_bit_by_bit() {
        let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for case in 0..20000 {
            let src: Vec<u64> = (0..8).map(|_| next()).collect();
            let mut dst: Vec<u64> = (0..8).map(|_| if case % 3 == 0 { next() } else { 0 }).collect();
            let n = match case % 7 { 0 => 0, 1 => 1, 2 => 63, 3 => 64, 4 => 65, _ => (next() % 200) as usize };
            let s = (next() % (512 - n as u64 + 1)) as usize;
            let d = (next() % (512 - n as u64 + 1)) as usize;
            let mut want = dst.clone();
            for i in 0..n {
                if (src[(s + i) >> 6] >> ((s + i) & 63)) & 1 != 0 {
                    want[(d + i) >> 6] |= 1u64 << ((d + i) & 63);
                }
            }
            copy_bit_run(&src, s, &mut dst, d, n);
            assert_eq!(dst, want, "case {case} s {s} d {d} n {n}");
        }
    }

    /// The word-wise remap gives the same bits as the bit-at-a-time one for
    /// random windows (negative origins, widths and shifts off word
    /// boundaries) grown into random holding windows.
    #[test]
    fn remap_matches_bitwise() {
        let mut seed: u64 = 0xA076_1D64_78BD_642F;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for case in 0..3000 {
            let layers = 1 + (next() % 3) as usize;
            let mut bm = BlockedBitmap::new(layers);
            bm.min_x = (next() % 2000) as i32 - 1000;
            bm.min_y = (next() % 2000) as i32 - 1000;
            bm.width = 1 + (next() % 150) as i32;
            bm.height = 1 + (next() % 40) as i32;
            bm.words_per_layer = (bm.width as usize * bm.height as usize + 63) / 64;
            bm.bits = (0..layers * bm.words_per_layer).map(|_| next() & next()).collect();
            // Bits past the last cell stay zero, as set() leaves them.
            let tail = bm.width as usize * bm.height as usize;
            for l in 0..layers {
                for i in tail..bm.words_per_layer * 64 {
                    bm.bits[l * bm.words_per_layer + (i >> 6)] &= !(1u64 << (i & 63));
                }
            }
            let (gl, gr) = ((next() % 140) as i32, (next() % 140) as i32);
            let (gt, gb) = ((next() % 9) as i32, (next() % 9) as i32);
            let (nx, ny) = (bm.min_x - gl, bm.min_y - gt);
            let (nw, nh) = (bm.width + gl + gr, bm.height + gt + gb);
            assert_eq!(bm.remap(nx, ny, nw, nh), bm.remap_bitwise(nx, ny, nw, nh),
                       "case {case} {}x{} at ({},{}) grown by l{gl} r{gr} t{gt} b{gb}",
                       bm.width, bm.height, bm.min_x, bm.min_y);
        }
    }

    /// Random set/clear sequences that keep growing the window (and spill far
    /// cells into overflow) answer test() exactly like a plain cell set.
    #[test]
    fn grow_sequences_match_cell_set() {
        let mut seed: u64 = 0x8EBC_6AF0_9C88_C6E3;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for round in 0..20 {
            let layers = 1 + round % 3;
            let mut bm = BlockedBitmap::new(layers);
            let mut want: FxHashSet<(i32, i32, usize)> = FxHashSet::default();
            let spread = 200 + 400 * (round as i32 % 5);
            for step in 0..3000 {
                let (x, y) = ((next() % (2 * spread as u64)) as i32 - spread,
                              (next() % (2 * spread as u64)) as i32 - spread);
                let (x, y) = if step % 997 == 0 { (x + (1 << 21), y - (1 << 21)) } else { (x, y) };
                let layer = (next() % layers as u64) as usize;
                if next() % 4 == 0 {
                    bm.clear(x, y, layer);
                    want.remove(&(x, y, layer));
                } else {
                    bm.set(x, y, layer);
                    want.insert((x, y, layer));
                }
            }
            for &(x, y, layer) in &want {
                assert!(bm.test(x, y, layer), "round {round} lost ({x},{y},{layer})");
            }
            for _ in 0..20000 {
                let (x, y) = ((next() % (2 * spread as u64 + 300)) as i32 - spread - 150,
                              (next() % (2 * spread as u64 + 300)) as i32 - spread - 150);
                let layer = (next() % layers as u64) as usize;
                assert_eq!(bm.test(x, y, layer), want.contains(&(x, y, layer)),
                           "round {round} ({x},{y},{layer})");
            }
        }
    }

    /// A span set at once is its cells set one by one, and a run cleared by its bits its cells cleared: in the window, across its rim, where
    /// it grows, and far off, where the window may not grow and the cells lie in overflow.
    #[test]
    fn spans_set_what_their_cells_set() {
        let mut seed: u64 = 0x5DEE_CE66_D011_57A3;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for round in 0..30 {
            let (mut a, mut b) = (BlockedBitmap::new(2), BlockedBitmap::new(2));
            for step in 0..400 {
                let far = if step % 101 == 100 { 1 << 21 } else { 0 };
                let (x, y) = ((next() % 300) as i32 - 150 + far, (next() % 900) as i32 - 450 - far);
                let (n, layer) = (1 + (next() % if step % 9 == 0 { 500 } else { 40 }) as i32, (next() % 2) as usize);
                if next() % 3 == 0 {
                    let gone = next() & next();
                    a.clear_run(x, y, gone, layer);
                    (0..64).filter(|k| gone >> k & 1 != 0).for_each(|k| b.clear(x, y + k, layer));
                } else {
                    a.set_span(x, y, y + n - 1, layer);
                    (y..y + n).for_each(|gy| b.set(x, gy, layer));
                }
                if step % 20 == 0 {
                    for _ in 0..300 {
                        let (x, y, l) = ((next() % 340) as i32 - 170, (next() % 1600) as i32 - 800, (next() % 2) as usize);
                        assert_eq!(a.test(x, y, l), b.test(x, y, l), "round {round} step {step} ({x},{y},{l})");
                    }
                }
            }
            assert_eq!(a.population(), b.population(), "round {round}");
        }
    }

    /// A bitmap with the given window and random cell bits (tail bits zero).
    fn random_bitmap(next: &mut impl FnMut() -> u64, layers: usize, min_x: i32, min_y: i32,
                     width: i32, height: i32) -> BlockedBitmap {
        let mut bm = BlockedBitmap::new(layers);
        bm.min_x = min_x;
        bm.min_y = min_y;
        bm.width = width;
        bm.height = height;
        bm.words_per_layer = (width as usize * height as usize + 63) / 64;
        bm.bits = (0..layers * bm.words_per_layer).map(|_| next()).collect();
        let tail = width as usize * height as usize;
        for l in 0..layers {
            for i in tail..bm.words_per_layer * 64 {
                bm.bits[l * bm.words_per_layer + (i >> 6)] &= !(1u64 << (i & 63));
            }
        }
        bm
    }

    /// Widths and shifts on word boundaries (0, 64, 128) and just off them,
    /// and the zero-growth remap, which must return the old bits unchanged.
    #[test]
    fn remap_word_aligned_and_zero_shifts() {
        let mut seed: u64 = 0x1234_5678_9ABC_DEF1;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for &w in &[1, 63, 64, 65, 127, 128, 129, 192] {
            for &h in &[1, 2, 3, 7] {
                for &gl in &[0, 1, 63, 64, 65, 128] {
                    for &gr in &[0, 64, 3] {
                        for &gt in &[0, 1, 2] {
                            let bm = random_bitmap(&mut next, 2, -64, -1, w, h);
                            let (nx, ny, nw, nh) = (bm.min_x - gl, bm.min_y - gt, w + gl + gr, h + gt + 1);
                            assert_eq!(bm.remap(nx, ny, nw, nh), bm.remap_bitwise(nx, ny, nw, nh),
                                       "w{w} h{h} gl{gl} gr{gr} gt{gt}");
                        }
                    }
                }
                let bm = random_bitmap(&mut next, 3, 5, -7, w, h);
                assert_eq!(bm.remap(bm.min_x, bm.min_y, w, h), bm.bits, "zero growth w{w} h{h}");
            }
        }
    }

    /// Stray bits past the last cell of the old window (never written by
    /// set(), but possible in principle) are dropped by both remaps alike, and
    /// the new window's tail stays zero.
    #[test]
    fn remap_ignores_old_tail_bits() {
        let mut seed: u64 = 0x0F0F_1357_2468_ACE1;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for case in 0..2000 {
            let (w, h) = (1 + (next() % 130) as i32, 1 + (next() % 9) as i32);
            let mut bm = random_bitmap(&mut next, 2, -300, 40, w, h);
            for wd in bm.bits.iter_mut() { *wd |= next(); } // garbage everywhere incl. tail
            let (gl, gr, gb) = ((next() % 70) as i32, (next() % 70) as i32, (next() % 3) as i32);
            let (nx, ny, nw, nh) = (bm.min_x - gl, bm.min_y, w + gl + gr, h + gb);
            let got = bm.remap(nx, ny, nw, nh);
            assert_eq!(got, bm.remap_bitwise(nx, ny, nw, nh), "case {case}");
            let words = (nw as usize * nh as usize + 63) / 64;
            for l in 0..2 {
                for i in (nw as usize * nh as usize)..words * 64 {
                    assert_eq!((got[l * words + (i >> 6)] >> (i & 63)) & 1, 0, "case {case} tail bit {i}");
                }
            }
        }
    }

    /// grow_to_include end to end (no overflow): the new bits equal the
    /// upstream bit loop over the window grow chose, including calls for a
    /// cell already inside the window (margin-only growth) and calls whose
    /// growth the cap refuses (no change at all).
    #[test]
    fn grow_to_include_matches_bitwise_reference() {
        let mut seed: u64 = 0xDEAD_BEEF_CAFE_F00D;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for case in 0..2000 {
            let layers = 1 + (next() % 3) as usize;
            let (w, h) = (1 + (next() % 300) as i32, 1 + (next() % 300) as i32);
            let (mx, my) = ((next() % 4000) as i32 - 2000, (next() % 4000) as i32 - 2000);
            let mut bm = random_bitmap(&mut next, layers, mx, my, w, h);
            let before = bm.clone();
            let (gx, gy) = match case % 4 {
                0 => (mx + (next() % w as u64) as i32, my + (next() % h as u64) as i32), // inside
                3 => (mx + 9000, my - 9000), // far: the cap refuses it
                _ => ((next() % 1200) as i32 - 600 + mx, (next() % 1200) as i32 - 600 + my),
            };
            bm.grow_to_include(gx, gy);
            assert!(bm.min_x <= before.min_x && bm.min_y <= before.min_y, "case {case}");
            let want = before.remap_bitwise(bm.min_x, bm.min_y, bm.width, bm.height);
            assert_eq!(bm.bits, want, "case {case} grow to ({gx},{gy})");
        }
        // Refused by the cap: window and bits untouched.
        let mut bm = random_bitmap(&mut next, 1, 0, 0, 100, 100);
        let before = bm.clone();
        bm.grow_to_include(1 << 20, 1 << 20);
        assert_eq!((bm.min_x, bm.min_y, bm.width, bm.height), (0, 0, 100, 100));
        assert_eq!(bm.bits, before.bits);
    }

    /// A box taken in at once: its corners are in the window and the cells set are those that were; one past the cap changes nothing.
    #[test]
    fn a_box_held_at_once_keeps_the_cells() {
        let mut seed: u64 = 0x1357_2468_9BDF_ACE1;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for case in 0..500 {
            let (w, h) = (1 + (next() % 300) as i32, 1 + (next() % 300) as i32);
            let mut bm = if case % 7 == 0 { BlockedBitmap::new(2) } else { random_bitmap(&mut next, 2, -50, 30, w, h) };
            let before = bm.clone();
            let (x, y) = ((next() % 1500) as i32 - 700, (next() % 1500) as i32 - 700);
            let its = (x, y, x + (next() % 900) as i32, y + (next() % 900) as i32);
            bm.hold((case % 11 != 0).then_some(its));
            if case % 11 == 0 {
                assert_eq!((bm.width, bm.height), (before.width, before.height));
                continue;
            }
            assert!(bm.idx(its.0, its.1).is_some() && bm.idx(its.2, its.3).is_some(), "case {case}");
            assert_eq!(bm.bits, before.remap_bitwise(bm.min_x, bm.min_y, bm.width, bm.height), "case {case}");
        }
        let mut bm = random_bitmap(&mut next, 1, 0, 0, 100, 100);
        let before = bm.clone();
        bm.hold(Some((-9000, -9000, 9000, 9000)));
        assert_eq!((bm.min_x, bm.width, bm.height), (0, 100, 100));
        assert_eq!(bm.bits, before.bits);
    }

    /// Large windows near the cell cap and windows at the far ends of the
    /// i32 range remap like the bit loop (index arithmetic stays in range).
    #[test]
    fn remap_large_and_extreme_windows() {
        let mut seed: u64 = 0x5555_AAAA_3333_CCCC;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        // ~2/3 of the cap per layer, grown to just under it.
        let mut bm = random_bitmap(&mut next, 1, -3000, -2500, 6000, 7000);
        let before = bm.clone();
        bm.grow_to_include(-3000 - 1500, 4500 + 129);
        assert!((bm.width as i64) * (bm.height as i64) <= BITMAP_MAX_CELLS);
        assert!(bm.width > before.width && bm.height > before.height, "grew");
        assert_eq!(bm.bits, before.remap_bitwise(bm.min_x, bm.min_y, bm.width, bm.height));
        // Origins near i32::MIN and windows ending near i32::MAX.
        for &(mx, my) in &[(i32::MIN + 200, i32::MIN + 300), (i32::MAX - 500, i32::MAX - 400),
                           (i32::MIN + 130, i32::MAX - 600)] {
            let bm = random_bitmap(&mut next, 2, mx, my, 200, 50);
            let (nx, ny, nw, nh) = (mx - 67, my - 64, 200 + 67 + 100, 50 + 64 + 100);
            assert_eq!(bm.remap(nx, ny, nw, nh), bm.remap_bitwise(nx, ny, nw, nh), "({mx},{my})");
        }
    }
}
