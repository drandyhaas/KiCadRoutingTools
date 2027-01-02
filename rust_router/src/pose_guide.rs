//! WHAT IS LEFT TO THE TARGET, for a search of poses (pose_router): of a cell, about what the cheapest way from it to the target costs where no heading and no
//! turn is asked, at the prices of the search, the pair's two vias and their ground vias given their room; and whether any way leads there.
//!
//! The search's own estimate is a curve through empty ground. Where copper stands in the way it is far too low, and a search went through all the ground that
//! looked nearer before it tried the way round: of the whole searches of six boards' pairs one in three ended at its budget of 1.6 million steps.
//!
//! IN PIECES: the ground of a block of four by four cells, in as many pieces as do not touch in it (four at the most). Two pieces of blocks side by side are
//! joined where a cell of the one touches a cell of the other. So what the cells join the pieces join, and nothing else, and only the length of a way is
//! rounded, to the middles of the blocks. (A block taken for ground as soon as one of its cells was joined slivers between vias into ways that do not exist.)
//!
//! Found from the target, backwards, an A* towards the source, and ONLY AS FAR AS IT IS ASKED: where a cell is asked for whose piece it has not settled, it
//! goes on until it has.

use pyo3::prelude::*;
use rustc_hash::FxHashMap;
use std::sync::OnceLock;

use crate::obstacle_map::GridObstacleMap;
use crate::open_set::OpenSet;
use crate::pose_router::PoseRouter;
use crate::types::{GridState, DIAG_COST, DIRECTIONS, ORTHO_COST};

const SIDE: i32 = 4; // cells a block is wide
const MOST: usize = 4_000_000; // so many pieces at the most: past them the least that one not settled can cost is said
const HERE: u8 = 8; // (a piece come to by a via, and the first: no block beside it leads on)

/// Of each ground of a block (a bit for each cell, i + 4 j) the piece of each cell, two bits each
fn pieces() -> &'static [u32] {
    static OF: OnceLock<Vec<u32>> = OnceLock::new();
    OF.get_or_init(|| {
        (0..1u32 << 16)
            .map(|ground| {
                let (mut of, mut left, mut n) = (0u32, ground, 0u32);
                while left != 0 {
                    let (mut piece, mut rim) = (0u32, left & left.wrapping_neg());
                    while rim != 0 {
                        piece |= rim;
                        // (a cell and the eight round it, the columns at the block's edges kept apart)
                        let wide = rim | (rim & 0x7777) << 1 | (rim & 0xEEEE) >> 1;
                        rim = (wide | wide << 4 | wide >> 4) & ground & 0xFFFF & !piece;
                    }
                    left &= !piece;
                    for k in 0..16 {
                        if piece >> k & 1 != 0 {
                            of |= n << (2 * k);
                        }
                    }
                    n += 1;
                }
                of
            })
            .collect()
    })
}

/// For each of the eight directions the cells of a block and of the one beside it that touch
fn touching() -> &'static [Vec<(u8, u8)>; 8] {
    static OF: OnceLock<[Vec<(u8, u8)>; 8]> = OnceLock::new();
    OF.get_or_init(|| {
        DIRECTIONS.map(|(dx, dy)| {
            let mut out = Vec::new();
            for a in 0..16i32 {
                for b in 0..16i32 {
                    let (ax, ay, bx, by) = (a % 4, a / 4, b % 4 + dx * SIDE, b / 4 + dy * SIDE);
                    if (ax - bx).abs() <= 1 && (ay - by).abs() <= 1 {
                        out.push((a as u8, b as u8));
                    }
                }
            }
            out
        })
    })
}

#[derive(Clone, Copy)]
struct Piece {
    key: u64,
    g: i32,
    way: u8, // the direction in which the block lies that it goes on through, HERE: none
    settled: bool,
}

/// The pieces met, and a table of their numbers by key
struct Met {
    all: Vec<Piece>,
    table: Vec<u32>,
    bits: u32,
}

impl Met {
    fn new() -> Self {
        Self { all: Vec::new(), table: vec![0; 1 << 12], bits: 12 }
    }
    #[inline]
    fn spot(key: u64, bits: u32) -> usize {
        (key.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> (64 - bits)) as usize
    }
    /// the number of the piece, or its place in the table
    #[inline]
    fn find(&self, key: u64) -> Result<usize, usize> {
        let (mut k, mask) = (Self::spot(key, self.bits), self.table.len() - 1);
        loop {
            match self.table[k] {
                0 => return Err(k),
                n if self.all[n as usize - 1].key == key => return Ok(n as usize - 1),
                _ => k = (k + 1) & mask,
            }
        }
    }
    fn add(&mut self, k: usize, piece: Piece) -> usize {
        self.all.push(piece);
        self.table[k] = self.all.len() as u32;
        if self.all.len() * 3 > self.table.len() * 2 {
            self.bits += 1;
            let (mut table, mask) = (vec![0u32; 1 << self.bits], (1usize << self.bits) - 1);
            for (i, p) in self.all.iter().enumerate() {
                let mut k = Self::spot(p.key, self.bits);
                while table[k] != 0 {
                    k = (k + 1) & mask;
                }
                table[k] = i as u32 + 1;
            }
            self.table = table;
        }
        self.all.len() - 1
    }
}

/// (two bits of the layer's byte are the piece's)
#[inline]
fn key_of(x: i32, y: i32, layer: u8, piece: u32) -> u64 {
    GridState::new(x, y, layer | (piece as u8) << 6).as_key()
}

#[inline]
fn block_of(key: u64) -> (i32, i32, u8, u32) {
    let wide = |v: u64| if v & 0x80000 != 0 { (v as i64 - 0x100000) as i32 } else { v as i32 };
    (wide((key >> 28) & 0xFFFFF), wide((key >> 8) & 0xFFFFF), (key & 0x3F) as u8, (key >> 6 & 3) as u32)
}

/// the way between two places (dx, dy) apart, in steps of 1000
#[inline]
fn octile(dx: i32, dy: i32) -> i64 {
    let (dx, dy) = (dx.abs() as i64, dy.abs() as i64);
    (dx.max(dy) - dx.min(dy)) * ORTHO_COST as i64 + dx.min(dy) * DIAG_COST as i64
}

#[pyclass]
pub struct PoseGuide {
    from: (i32, i32, u8),   // the target
    to: (i32, i32, u8),     // the block where the search of poses begins: what this one runs towards
    via_spacing: Option<i32>,
    pub(crate) weight: f32, // what the search of poses gives its estimate
    met: Met,
    ground: FxHashMap<u64, u16>,
    open: OpenSet,
    count: u32,
    done: u32,
}

#[pymethods]
impl PoseGuide {
    /// From the cell (`tgt_x`, `tgt_y`, `tgt_layer`), for a search of poses that begins at (`src_x`, `src_y`, `src_layer`). Good as long as the map is not changed.
    #[new]
    #[pyo3(signature = (tgt_x, tgt_y, tgt_layer, src_x, src_y, src_layer, diff_pair_via_spacing=None, weight=1.2))]
    #[allow(clippy::too_many_arguments)]
    pub fn new(tgt_x: i32, tgt_y: i32, tgt_layer: u8, src_x: i32, src_y: i32, src_layer: u8, diff_pair_via_spacing: Option<i32>, weight: f32) -> Self {
        Self { from: (tgt_x, tgt_y, tgt_layer), to: (src_x.div_euclid(SIDE), src_y.div_euclid(SIDE), src_layer), via_spacing: diff_pair_via_spacing, weight,
               met: Met::new(), ground: FxHashMap::default(), open: OpenSet::new(), count: u32::MAX, done: 0 }
    }

    /// What is left from a cell to the target; None where no way leads there
    pub fn left(&mut self, router: &PoseRouter, obstacles: &GridObstacleMap, x: i32, y: i32, layer: u8) -> Option<i32> {
        self.ask(router, obstacles, x, y, layer)
    }

    /// How many pieces it has settled
    pub fn size(&self) -> u32 {
        self.done
    }
}

impl PoseGuide {
    /// The least a way from a block to where the search of poses begins can cost
    #[inline]
    fn ahead(&self, r: &PoseRouter, x: i32, y: i32, layer: u8) -> i32 {
        let (step, via) = r.least_prices();
        (octile(x - self.to.0, y - self.to.1) * (SIDE * step) as i64 / 1000) as i32 + if layer != self.to.2 { via } else { 0 }
    }

    /// The ground of a block
    #[inline]
    fn ground(&mut self, map: &GridObstacleMap, x: i32, y: i32, layer: u8) -> u16 {
        *self.ground.entry(key_of(x, y, layer, 0)).or_insert_with(|| {
            let (x0, y0, on) = (x * SIDE, y * SIDE, layer as usize);
            if map.rect_surely_free(x0, x0 + SIDE - 1, y0, y0 + SIDE - 1, on) {
                return 0xFFFF;
            }
            (0..16).filter(|k| !map.is_blocked(x0 + k % SIDE, y0 + k / SIDE, on)).fold(0, |m, k| m | 1 << k)
        })
    }

    /// (among pieces as dear the one met last goes first: it is the one nearest to the end)
    #[inline]
    fn reach(&mut self, r: &PoseRouter, x: i32, y: i32, layer: u8, piece: u32, g: i32, way: u8) {
        let key = key_of(x, y, layer, piece);
        let node = match self.met.find(key) {
            Ok(i) => {
                let p = &mut self.met.all[i];
                if p.settled || p.g <= g {
                    return;
                }
                (p.g, p.way) = (g, way);
                i
            }
            Err(k) => self.met.add(k, Piece { key, g, way, settled: false }),
        };
        let f = g + self.ahead(r, x, y, layer);
        self.open.push(f, self.count, g, node as u32);
        self.count -= 1;
    }

    /// What is left from a cell: what its piece costs, with the way from the cell to the middle of the block that the piece goes on through
    pub(crate) fn ask(&mut self, r: &PoseRouter, map: &GridObstacleMap, x: i32, y: i32, layer: u8) -> Option<i32> {
        let (bx, by) = (x.div_euclid(SIDE), y.div_euclid(SIDE));
        let cell = x.rem_euclid(SIDE) + SIDE * y.rem_euclid(SIDE);
        let ground = self.ground(map, bx, by, layer);
        if ground >> cell & 1 == 0 {
            return None;
        }
        let key = key_of(bx, by, layer, pieces()[ground as usize] >> (2 * cell) & 3);
        let (g, way) = match self.met.find(key) {
            Ok(i) if self.met.all[i].settled => (self.met.all[i].g, self.met.all[i].way),
            _ => self.go_on(r, map, key, bx, by, layer)?,
        };
        // (twice the cells, so that the middle of a block is a place)
        let (dx, dy) = if way == HERE { (0, 0) } else { DIRECTIONS[way as usize] };
        let to = octile(2 * x + 1 - (2 * (bx + dx) + 1) * SIDE, 2 * y + 1 - (2 * (by + dy) + 1) * SIDE) / 2;
        Some((g as i64 + to - octile(dx, dy) * SIDE as i64).max(0) as i32)
    }

    /// On from where it stood, until the piece `key` is settled
    fn go_on(&mut self, r: &PoseRouter, map: &GridObstacleMap, key: u64, qx: i32, qy: i32, ql: u8) -> Option<(i32, u8)> {
        if self.count == u32::MAX {
            let (x, y, l) = self.from;
            let (bx, by, cell) = (x.div_euclid(SIDE), y.div_euclid(SIDE), x.rem_euclid(SIDE) + SIDE * y.rem_euclid(SIDE));
            let ground = self.ground(map, bx, by, l);
            self.reach(r, bx, by, l, pieces()[ground as usize] >> (2 * cell) & 3, 0, HERE);
        }
        while let Some((f, g, node)) = self.open.pop() {
            let p = &mut self.met.all[node as usize];
            if p.settled || g > p.g {
                continue;
            }
            p.settled = true;
            let (at, way) = (p.key, p.way);
            self.done += 1;
            self.before(r, map, at, g);
            if at == key {
                return Some((g, way));
            }
            if self.met.all.len() > MOST {
                return Some(((f - self.ahead(r, qx, qy, ql)).max(0), HERE)); // (no piece still to be settled costs less than this)
            }
        }
        None
    }

    /// The pieces from which a step or a via comes to this one, `g` from the target
    fn before(&mut self, r: &PoseRouter, map: &GridObstacleMap, at: u64, g: i32) {
        let (x, y, l, piece) = block_of(at);
        let on = l as usize;
        if r.layer_forbidden(on) {
            return;
        }
        let ground = self.ground(map, x, y, l);
        let of = pieces()[ground as usize];
        let (mx, my) = (x * SIDE + SIDE / 2, y * SIDE + SIDE / 2);
        let near = map.get_stub_proximity_cost(mx, my) + map.get_layer_proximity_cost(mx, my, on);
        let drawn = r.attraction(map, mx, my, on);
        for (d, &(dx, dy)) in DIRECTIONS.iter().enumerate() {
            // (the step goes from the block beside it to this one)
            let (px, py) = (x + dx, y + dy);
            let theirs = self.ground(map, px, py, l);
            if theirs == 0 {
                continue;
            }
            let step = r.step_price(-dx, -dy, on);
            let cost = g + (step + near - drawn).max(step / 10) * SIDE;
            let back = ((d + 4) % 8) as u8;
            if ground == 0xFFFF && theirs == 0xFFFF {
                self.reach(r, px, py, l, 0, cost, back);
                continue;
            }
            let (its, mut met) = (pieces()[theirs as usize], 0u8);
            for &(a, b) in &touching()[d] {
                if ground >> a & 1 != 0 && of >> (2 * a) & 3 == piece && theirs >> b & 1 != 0 {
                    met |= 1 << (its >> (2 * b) & 3);
                }
            }
            for p in (0..4).filter(|p| met >> p & 1 != 0) {
                self.reach(r, px, py, l, p, cost, back);
            }
        }
        // (a via that comes here: the same cell, from another layer)
        let own = (0..16).filter(|k| ground >> k & 1 != 0 && of >> (2 * k) & 3 == piece).fold(0u16, |m, k| m | 1 << k);
        let mut room: Option<u16> = None;
        for a in 0..map.num_layers as u8 {
            if a == l || r.layer_forbidden(a as usize) {
                continue;
            }
            let theirs = self.ground(map, x, y, a);
            if own & theirs == 0 {
                continue;
            }
            let (its, cost) = (pieces()[theirs as usize], g + r.via_price(a as usize, on) + near * r.via_proximity());
            let dearer = |p: u32| self.met.find(key_of(x, y, a, p)).map_or(true, |i| !self.met.all[i].settled && self.met.all[i].g > cost);
            let asked = (0..4).filter(|&p| (0..16).any(|k| (own & theirs) >> k & 1 != 0 && its >> (2 * k) & 3 == p) && dearer(p)).fold(0u8, |m, p| m | 1 << p);
            if asked == 0 {
                continue;
            }
            let fits = *room.get_or_insert_with(|| {
                (0..16).filter(|k| own >> k & 1 != 0 && r.via_fits_somehow(map, x * SIDE + k % SIDE, y * SIDE + k / SIDE, self.via_spacing)).fold(0, |m, k| m | 1 << k)
            });
            for p in (0..4).filter(|p| asked >> p & 1 != 0) {
                if (0..16).any(|k| (fits & theirs) >> k & 1 != 0 && its >> (2 * k) & 3 == p) {
                    self.reach(r, x, y, a, p, cost, HERE);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pieces of every ground a block can have, beside a flood of its cells
    #[test]
    fn pieces_are_what_touches() {
        for ground in (0..1usize << 16).step_by(7) {
            let of = pieces()[ground];
            let free = |x: i32, y: i32| (0..4).contains(&x) && (0..4).contains(&y) && ground >> (x + 4 * y) & 1 != 0;
            let mut seen = [None; 16];
            let mut n = 0;
            for k in 0..16 {
                if !free(k % 4, k / 4) || seen[k as usize].is_some() {
                    continue;
                }
                let mut todo = vec![(k % 4, k / 4)];
                while let Some((x, y)) = todo.pop() {
                    if !free(x, y) || seen[(x + 4 * y) as usize].is_some() {
                        continue;
                    }
                    seen[(x + 4 * y) as usize] = Some(n);
                    todo.extend(DIRECTIONS.iter().map(|d| (x + d.0, y + d.1)));
                }
                n += 1;
            }
            for k in 0..16 {
                if let Some(p) = seen[k] {
                    assert_eq!(of >> (2 * k) & 3, p, "ground {ground:#x}, cell {k}");
                }
            }
        }
    }
}
