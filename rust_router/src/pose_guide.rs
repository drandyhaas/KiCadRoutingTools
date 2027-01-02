//! WHAT IS LEFT TO THE TARGET, for a search of poses (pose_router): of a cell, about what the cheapest way from it to the target costs where no heading and no
//! turn is asked, at the prices of the search, the pair's two vias and their ground vias given their room; and whether any way leads there.
//!
//! The search's own estimate is a curve through empty ground. Where copper stands in the way it is far too low, and a search went through all the ground that
//! looked nearer before it tried the way round: of the whole searches of six boards' pairs one in three ended at its budget of 1.6 million steps.
//!
//! IN PIECES: the ground of a block of eight by eight cells, in as many pieces as do not touch in it. Two pieces of blocks side by side are
//! joined where a cell of the one touches a cell of the other. So what the cells join the pieces join, and nothing else, and only the length of a way is
//! rounded, to the middles of the blocks. (A block taken for ground as soon as one of its cells was joined slivers between vias into ways that do not exist.)
//! A short way, of which that rounding is a good part, goes by blocks of four by four.
//!
//! Found from the target, backwards, an A* towards the source, and ONLY AS FAR AS IT IS ASKED: where a cell is asked for whose piece it has not settled, it
//! goes on until it has.

use pyo3::prelude::*;
use rustc_hash::FxHashMap;

use crate::obstacle_map::GridObstacleMap;
use crate::open_set::OpenSet;
use crate::pose_router::PoseRouter;
use crate::types::{DIAG_COST, DIRECTIONS, ORTHO_COST};

const SHORT: i64 = 400_000; // ends nearer than this, in steps of 1000, go by the small blocks
const MOST: usize = 1_000_000; // so many pieces at the most: past them the least that one not settled can cost is said
const HERE: u8 = 8; // (a piece come to by a via, and the first: no block beside it leads on)
const LOW: u64 = 0x0101_0101_0101_0101; // the cells of a block, a bit 8 x + y for each: those at y = 0, and those at y = 7
const HIGH: u64 = LOW << 7;

/// The blocks, so many cells wide (eight at the most): all the cells of one
#[derive(Clone, Copy)]
struct Blocks {
    side: i32,
    all: u64,
}

impl Blocks {
    fn of(side: i32) -> Self {
        Self { side, all: (0..side).fold(0, |m, x| m | ((1u64 << side) - 1) << (8 * x)) }
    }

    /// The cells of the block beside it in a direction that some cells of a block touch
    #[inline]
    fn across(&self, cells: u64, (dx, dy): (i32, i32)) -> u64 {
        // (the row or the column at that side first, moved to the far side of the next block, then its neighbours along that side)
        let far = self.side - 1;
        let side = match dx {
            1 => cells >> (8 * far),
            -1 => cells << (8 * far),
            _ => cells,
        };
        let side = match dy {
            1 => (side & LOW << far) >> far,
            -1 => (side & LOW) << far,
            _ => side,
        };
        self.all & match (dx, dy) {
            (0, _) => side | side << 8 | side >> 8,
            (_, 0) => side | (side & !HIGH) << 1 | (side & !LOW) >> 1,
            _ => side,
        }
    }
}

/// Some cells of a block with those beside them, in it
#[inline]
fn wider(cells: u64) -> u64 {
    let tall = cells | (cells & !HIGH) << 1 | (cells & !LOW) >> 1;
    tall | tall << 8 | tall >> 8
}

/// The pieces of a ground: cells that touch, side by side or by their corners
fn pieces_of(ground: u64, mut each: impl FnMut(u64)) {
    let mut left = ground;
    while left != 0 {
        let mut piece = left & left.wrapping_neg();
        loop {
            let more = wider(piece) & ground;
            if more == piece {
                break;
            }
            piece = more;
        }
        left &= !piece;
        each(piece);
    }
}

#[derive(Clone, Copy)]
struct Piece {
    cells: u64,
    block: u32,
    g: i32,
    way: u8, // the direction in which the block lies that it goes on through, HERE: none
    settled: bool,
}

#[derive(Clone, Copy)]
struct Block {
    x: i32,
    y: i32,
    layer: u8,
    first: u32, // its pieces are n from here on
    n: u32,
}

/// the way between two places (dx, dy) apart, in steps of 1000
#[inline]
fn octile(dx: i32, dy: i32) -> i64 {
    let (dx, dy) = (dx.abs() as i64, dy.abs() as i64);
    (dx.max(dy) - dx.min(dy)) * ORTHO_COST as i64 + dx.min(dy) * DIAG_COST as i64
}

#[pyclass]
pub struct PoseGuide {
    by: Blocks,
    from: (i32, i32, u8),   // the target
    to: (i32, i32, u8),     // the block where the search of poses begins: what this one runs towards
    via_spacing: Option<i32>,
    pub(crate) weight: f32, // what the search of poses gives its estimate
    blocks: Vec<Block>,
    pieces: Vec<Piece>,
    table: Vec<u32>, // of each block its number and one, by where it lies
    bits: u32,
    rooms: FxHashMap<(i32, i32), (u64, u64)>, // of a block the cells looked at, and those of them where a via fits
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
        let by = Blocks::of(if octile(tgt_x - src_x, tgt_y - src_y) < SHORT { 4 } else { 8 });
        Self { by, from: (tgt_x, tgt_y, tgt_layer), to: (src_x.div_euclid(by.side), src_y.div_euclid(by.side), src_layer), via_spacing: diff_pair_via_spacing, weight,
               blocks: Vec::new(), pieces: Vec::new(), table: vec![0; 1 << 12], bits: 12, rooms: FxHashMap::default(), open: OpenSet::new(), count: u32::MAX, done: 0 }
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
        (octile(x - self.to.0, y - self.to.1) * (self.by.side * step) as i64 / 1000) as i32 + if layer != self.to.2 { via } else { 0 }
    }

    #[inline]
    fn spot(x: i32, y: i32, layer: u8, bits: u32) -> usize {
        let key = (x as u32 as u64) << 32 ^ (y as u32 as u64) << 6 ^ layer as u64;
        (key.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> (64 - bits)) as usize
    }

    /// A block, its ground and its pieces read from the map the first time
    fn block(&mut self, map: &GridObstacleMap, x: i32, y: i32, layer: u8) -> Block {
        let (mut k, mask) = (Self::spot(x, y, layer, self.bits), self.table.len() - 1);
        loop {
            match self.table[k] {
                0 => break,
                n => {
                    let b = self.blocks[n as usize - 1];
                    if b.x == x && b.y == y && b.layer == layer {
                        return b;
                    }
                }
            }
            k = (k + 1) & mask;
        }
        let (first, block) = (self.pieces.len() as u32, self.blocks.len() as u32);
        let pieces = &mut self.pieces;
        pieces_of(map.open_square(x * self.by.side, y * self.by.side, layer as usize) & self.by.all, |cells| {
            pieces.push(Piece { cells, block, g: i32::MAX, way: HERE, settled: false })
        });
        let b = Block { x, y, layer, first, n: self.pieces.len() as u32 - first };
        self.blocks.push(b);
        self.table[k] = block + 1;
        if self.blocks.len() * 3 > self.table.len() * 2 {
            self.bits += 1;
            let (mut table, mask) = (vec![0u32; 1 << self.bits], (1usize << self.bits) - 1);
            for (i, b) in self.blocks.iter().enumerate() {
                let mut k = Self::spot(b.x, b.y, b.layer, self.bits);
                while table[k] != 0 {
                    k = (k + 1) & mask;
                }
                table[k] = i as u32 + 1;
            }
            self.table = table;
        }
        b
    }

    /// The number of the piece of a block that holds a cell
    #[inline]
    fn piece_at(&self, b: &Block, x: i32, y: i32) -> Option<usize> {
        let cell = 1 << (8 * x.rem_euclid(self.by.side) + y.rem_euclid(self.by.side));
        (b.first as usize..(b.first + b.n) as usize).find(|&i| self.pieces[i].cells & cell != 0)
    }

    /// (among pieces as dear the one met last goes first: it is the one nearest to the end)
    #[inline]
    fn reach(&mut self, r: &PoseRouter, i: usize, b: &Block, g: i32, way: u8) {
        let p = &mut self.pieces[i];
        if p.settled || p.g <= g {
            return;
        }
        (p.g, p.way) = (g, way);
        let f = g.saturating_add(self.ahead(r, b.x, b.y, b.layer));
        self.open.push(f, self.count, g, i as u32);
        self.count -= 1;
    }

    /// What is left from a cell: what its piece costs, with the way from the cell to the middle of the block that the piece goes on through
    pub(crate) fn ask(&mut self, r: &PoseRouter, map: &GridObstacleMap, x: i32, y: i32, layer: u8) -> Option<i32> {
        let side = self.by.side;
        let b = self.block(map, x.div_euclid(side), y.div_euclid(side), layer);
        let i = self.piece_at(&b, x, y)?;
        let (g, way) = if self.pieces[i].settled { (self.pieces[i].g, self.pieces[i].way) } else { self.go_on(r, map, i, &b)? };
        // (twice the cells, so that the middle of a block is a place)
        let (dx, dy) = if way == HERE { (0, 0) } else { DIRECTIONS[way as usize] };
        let to = octile(2 * x + 1 - (2 * (b.x + dx) + 1) * side, 2 * y + 1 - (2 * (b.y + dy) + 1) * side) / 2;
        Some((g as i64 + to - octile(dx, dy) * side as i64).max(0) as i32)
    }

    /// On from where it stood, until the piece `i`, of the block `b`, is settled
    fn go_on(&mut self, r: &PoseRouter, map: &GridObstacleMap, i: usize, b: &Block) -> Option<(i32, u8)> {
        if self.count == u32::MAX {
            let (x, y, l) = self.from;
            let end = self.block(map, x.div_euclid(self.by.side), y.div_euclid(self.by.side), l);
            if let Some(k) = self.piece_at(&end, x, y) {
                self.reach(r, k, &end, 0, HERE);
            }
        }
        while let Some((f, g, node)) = self.open.pop() {
            let p = &mut self.pieces[node as usize];
            if p.settled || g > p.g {
                continue;
            }
            p.settled = true;
            let (p, at) = (*p, self.blocks[p.block as usize]);
            self.done += 1;
            self.before(r, map, &p, &at);
            if node as usize == i {
                return Some((g, p.way));
            }
            if self.pieces.len() > MOST {
                return Some(((f - self.ahead(r, b.x, b.y, b.layer)).max(0), HERE)); // (no piece still to be settled costs less than this)
            }
        }
        None
    }

    /// Whether a via fits somewhere among some cells of a block, no cell looked at twice
    fn via_among(&mut self, r: &PoseRouter, map: &GridObstacleMap, x: i32, y: i32, cells: u64) -> bool {
        let (seen, fits) = self.rooms.entry((x, y)).or_insert((0, 0));
        let mut new = cells & !*seen;
        while *fits & cells == 0 && new != 0 {
            let k = new.trailing_zeros() as i32;
            *seen |= 1 << k;
            if r.via_fits_somehow(map, x * self.by.side + k / 8, y * self.by.side + k % 8, self.via_spacing) {
                *fits |= 1 << k;
            }
            new &= new - 1;
        }
        *fits & cells != 0
    }

    /// The pieces from which a step or a via comes to this one, its block `b`
    fn before(&mut self, r: &PoseRouter, map: &GridObstacleMap, piece: &Piece, b: &Block) {
        let on = b.layer as usize;
        if r.layer_forbidden(on) {
            return;
        }
        let side = self.by.side;
        let (mx, my) = (b.x * side + side / 2, b.y * side + side / 2);
        let near = map.get_stub_proximity_cost(mx, my) + map.get_layer_proximity_cost(mx, my, on);
        let drawn = r.attraction(map, mx, my, on);
        for (d, &(dx, dy)) in DIRECTIONS.iter().enumerate() {
            let met = self.by.across(piece.cells, (dx, dy));
            if met == 0 {
                continue;
            }
            // (the step goes from the block beside it to this one)
            let next = self.block(map, b.x + dx, b.y + dy, b.layer);
            let step = r.step_price(-dx, -dy, on);
            let cost = piece.g + (step + near - drawn).max(step / 10) * side;
            for i in next.first as usize..(next.first + next.n) as usize {
                if self.pieces[i].cells & met != 0 {
                    self.reach(r, i, &next, cost, ((d + 4) % 8) as u8);
                }
            }
        }
        // (a via that comes here: the same cell, from another layer)
        for a in 0..map.num_layers as u8 {
            if a == b.layer || r.layer_forbidden(a as usize) {
                continue;
            }
            let other = self.block(map, b.x, b.y, a);
            let cost = piece.g + r.via_price(a as usize, on) + near * r.via_proximity();
            for i in other.first as usize..(other.first + other.n) as usize {
                let p = self.pieces[i];
                if p.cells & piece.cells != 0 && !p.settled && p.g > cost && self.via_among(r, map, b.x, b.y, p.cells & piece.cells) {
                    self.reach(r, i, &other, cost, HERE);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grounds() -> impl Iterator<Item = u64> {
        let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
        (0..4000).map(move |n| {
            let mut next = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed
            };
            match n % 3 {
                0 => next(),
                1 => next() & next(),
                _ => next() | next(),
            }
        })
    }

    fn cells(of: u64) -> Vec<(i32, i32)> {
        (0..64).filter(|k| of >> k & 1 != 0).map(|k| (k / 8, k % 8)).collect()
    }

    /// The pieces of a ground, beside a flood of its cells one by one
    #[test]
    fn pieces_are_what_touches() {
        for ground in grounds() {
            let mut got = Vec::new();
            pieces_of(ground, |p| got.push(p));
            let free = cells(ground);
            let mut left = free.clone();
            let mut want = Vec::new();
            while let Some(c) = left.first().copied() {
                let (mut todo, mut piece) = (vec![c], 0u64);
                left.retain(|q| *q != c);
                while let Some((x, y)) = todo.pop() {
                    piece |= 1 << (8 * x + y);
                    let (beside, others): (Vec<_>, Vec<_>) = left.iter().partition(|(p, q)| (p - x).abs() <= 1 && (q - y).abs() <= 1);
                    todo.extend(beside);
                    left = others;
                }
                want.push(piece);
            }
            assert_eq!(got, want, "ground {ground:#x}");
        }
    }

    /// What some cells touch in the block beside theirs, cell by cell
    #[test]
    fn across_is_what_touches_over_the_side() {
        for (ground, by) in grounds().flat_map(|g| [4, 8].map(|side| (g & Blocks::of(side).all, Blocks::of(side)))) {
            for (dx, dy) in DIRECTIONS {
                let want = (0..64).filter(|k| k / 8 < by.side && k % 8 < by.side).filter(|k| {
                    let (x, y) = (k / 8 + by.side * dx, k % 8 + by.side * dy);
                    cells(ground).iter().any(|(p, q)| (p - x).abs() <= 1 && (q - y).abs() <= 1)
                }).fold(0u64, |m, k| m | 1 << k);
                assert_eq!(by.across(ground, (dx, dy)), want, "ground {ground:#x} to ({dx}, {dy}), {} wide", by.side);
            }
        }
    }
}
