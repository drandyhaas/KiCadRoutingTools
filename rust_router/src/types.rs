//! Shared types and constants for the grid router.

use rustc_hash::FxHashMap;

/// 8 directions for octilinear routing
pub const DIRECTIONS: [(i32, i32); 8] = [
    (1, 0),   // East
    (1, -1),  // NE
    (0, -1),  // North
    (-1, -1), // NW
    (-1, 0),  // West
    (-1, 1),  // SW
    (0, 1),   // South
    (1, 1),   // SE
];

pub const ORTHO_COST: i32 = 1000;
pub const DIAG_COST: i32 = 1414; // sqrt(2) * 1000
pub const DEFAULT_TURN_COST: i32 = 1000;  // Default penalty for changing direction (encourages straighter paths)

/// Pack (gx, gy) into a single u64 for fast hashing
#[inline]
pub fn pack_xy(gx: i32, gy: i32) -> u64 {
    let x = (gx as u64) & 0xFFFFFFFF;
    let y = (gy as u64) & 0xFFFFFFFF;
    (x << 32) | y
}

/// Inverse of pack_xy
#[inline]
pub fn unpack_xy(key: u64) -> (i32, i32) {
    ((key >> 32) as u32 as i32, key as u32 as i32)
}

/// Grid state: (x, y, layer) packed into a single u64 for fast hashing
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct GridState {
    pub gx: i32,
    pub gy: i32,
    pub layer: u8,
}

impl GridState {
    #[inline]
    pub fn new(gx: i32, gy: i32, layer: u8) -> Self {
        Self { gx, gy, layer }
    }

    #[inline]
    pub fn as_key(&self) -> u64 {
        // Pack into u64 for fast hashing: 20 bits x, 20 bits y, 8 bits layer
        let x = (self.gx as u64) & 0xFFFFF;
        let y = (self.gy as u64) & 0xFFFFF;
        let l = self.layer as u64;
        (x << 28) | (y << 8) | l
    }
}

/// Pose state: (x, y, theta_idx, layer) for orientation-aware routing
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct PoseState {
    pub gx: i32,
    pub gy: i32,
    pub theta_idx: u8,  // 0-7, corresponding to DIRECTIONS indices
    pub layer: u8,
}

impl PoseState {
    #[inline]
    pub fn new(gx: i32, gy: i32, theta_idx: u8, layer: u8) -> Self {
        Self { gx, gy, theta_idx, layer }
    }

    #[inline]
    pub fn as_key(&self) -> u64 {
        // Pack into u64: 19 bits x, 19 bits y, 3 bits theta, 8 bits layer
        // This allows x,y in range [-262144, 262143]
        let x = (self.gx as u64) & 0x7FFFF;
        let y = (self.gy as u64) & 0x7FFFF;
        let t = (self.theta_idx as u64) & 0x7;
        let l = self.layer as u64;
        (x << 30) | (y << 11) | (t << 8) | l
    }

    /// Get the direction vector for this pose's heading
    #[inline]
    pub fn direction(&self) -> (i32, i32) {
        DIRECTIONS[self.theta_idx as usize]
    }

    /// Get theta in radians, in the grid's own y-down frame: atan2(dy, dx) of
    /// `direction()`, so North (0,-1) is -pi/2. The Dubins calculator measures
    /// headings against raw grid coordinates, so a y-up angle would mirror every
    /// heading with a vertical component (#1441).
    #[inline]
    pub fn theta_radians(&self) -> f64 {
        -(self.theta_idx as f64) * std::f64::consts::FRAC_PI_4
    }
}

const TILE: u32 = 5;
const SIDE: usize = 1 << TILE;
const MASK20: i32 = 0xFFFFF;

/// The cells that blocked an A* search, reported by both routers where it fails.
///
/// One number a place of the board, a bit for each layer the search met it on, in tiles of 32 by 32 places. A via that
/// may not stand is blocked on every layer: that is one number written, and not one entry a layer in a set of cells,
/// which came to hundreds of megabytes in a search of a large board -- for the ten thousand of them that are handed on.
pub struct BlockedCellTracker {
    at: FxHashMap<(u32, u32), u32>,
    tiles: Vec<Box<[u32; SIDE * SIDE]>>,
    /// the tile last written to, and its number
    last: ((u32, u32), u32),
}

impl BlockedCellTracker {
    pub fn new() -> Self {
        Self { at: FxHashMap::default(), tiles: Vec::new(), last: ((u32::MAX, u32::MAX), 0) }
    }

    /// Track a blocked cell (coordinates of 20 bits, as in GridState's key)
    #[inline]
    pub fn track(&mut self, gx: i32, gy: i32, layer: u8) {
        self.track_layers(gx, gy, 1u32 << layer);
    }

    /// ...a place blocked on each layer that has its bit in `layers` (KiCad has 32 copper layers at the most)
    #[inline]
    pub fn track_layers(&mut self, gx: i32, gy: i32, layers: u32) {
        let (x, y) = ((gx & MASK20) as u32, (gy & MASK20) as u32);
        let tile = (x >> TILE, y >> TILE);
        if tile != self.last.0 {
            let next = self.tiles.len() as u32;
            let i = *self.at.entry(tile).or_insert(next);
            if i == next {
                self.tiles.push(Box::new([0; SIDE * SIDE]));
            }
            self.last = (tile, i);
        }
        self.tiles[self.last.1 as usize][((x as usize & (SIDE - 1)) << TILE) | (y as usize & (SIDE - 1))] |= layers;
    }

    /// Get blocked cells as (gx, gy, layer) tuples, by gx, gy and layer.
    /// Returns at most MAX_BLOCKED_CELLS (10000), evenly sampled for determinism.
    pub fn get_blocked(&self) -> Vec<(i32, i32, u8)> {
        const MAX_BLOCKED_CELLS: usize = 10000;

        let total: usize = self.tiles.iter().flat_map(|t| t.iter()).map(|m| m.count_ones() as usize).sum();
        let count = total.min(MAX_BLOCKED_CELLS);
        // (every one, or of more each of a whole number of steps)
        let step = if total <= MAX_BLOCKED_CELLS { 1.0 } else { total as f64 / MAX_BLOCKED_CELLS as f64 };
        let of = |i: usize| (i as f64 * step) as usize;
        let signed = |v: u32| if v & 0x80000 != 0 { v as i32 | !MASK20 } else { v as i32 };
        let mut tiles: Vec<((u32, u32), u32)> = self.at.iter().map(|(&k, &i)| (k, i)).collect();
        tiles.sort_unstable();
        let mut out = Vec::with_capacity(count);
        let mut passed = 0;
        for column in tiles.chunk_by(|a, b| a.0 .0 == b.0 .0) {
            for x in 0..SIDE {
                for &((tx, ty), i) in column {
                    for (y, &m) in self.tiles[i as usize][x << TILE..(x + 1) << TILE].iter().enumerate() {
                        let here = m.count_ones() as usize;
                        while out.len() < count && of(out.len()) < passed + here {
                            let mut left = m;
                            for _ in passed..of(out.len()) {
                                left &= left - 1;
                            }
                            out.push((signed(tx << TILE | x as u32), signed(ty << TILE | y as u32), left.trailing_zeros() as u8));
                        }
                        passed += here;
                    }
                }
            }
        }
        out
    }
}

impl Default for BlockedCellTracker {
    fn default() -> Self {
        Self::new()
    }
}

/// Statistics from an A* search for debugging and performance analysis.
/// (C2: the never-written max_f_score stat was removed.)
#[derive(Clone, Debug, Default)]
pub struct RouteStats {
    /// Cells popped from open set and processed (not skipped as duplicates)
    pub cells_expanded: u32,
    /// Total pushes to open set (includes duplicates from path improvements)
    pub cells_pushed: u32,
    /// Times we found a better g-cost for an existing node (path improvement)
    pub cells_revisited: u32,
    /// Times we skipped a cell because it was already in closed set
    pub duplicate_skips: u32,
    /// Final path length in grid steps (0 if no path found)
    pub path_length: u32,
    /// Final g-cost at goal (0 if no path found)
    pub path_cost: i32,
    /// Initial heuristic estimate from best source to targets
    pub initial_h: i32,
    /// Closest approach: min cost-to-go (f - g) over expanded nodes (#529)
    pub best_h: i32,
    /// Dynamic-iteration tranches granted beyond the base budget (#529)
    pub iteration_tranches: u32,
    /// Final g-cost (actual cost to reach goal)
    pub final_g: i32,
    /// Size of open set at termination
    pub open_set_size: u32,
    /// Size of closed set (unique cells visited)
    pub closed_set_size: u32,
    /// Number of via transitions in path
    pub via_count: u32,
}

/// C1 (issue #387): one search core, several sinks. The grid and pose A*
/// cores are generic over this trait; each variant's side-band behavior
/// (stats counting, blocked-frontier tracking, or nothing) is a sink, and
/// monomorphization compiles the no-op hooks out entirely. This replaces the
/// four hand-forked copies of the search loop (route_multi vs
/// route_with_frontier, route_pose vs route_pose_with_frontier, plus the
/// drifted visual_router fork -- B1 in #386).
pub trait SearchSink {
    /// A node was pushed to the open set (including the initial sources).
    #[inline]
    fn on_push(&mut self) {}
    /// A popped node was expanded (not a duplicate skip).
    #[inline]
    fn on_expand(&mut self) {}
    /// A popped node was skipped because it was already closed.
    #[inline]
    fn on_duplicate_skip(&mut self) {}
    /// A relax improved an already-visited node's g.
    #[inline]
    fn on_revisit(&mut self) {}
    /// Expansion into (gx, gy, layer) was vetoed by an obstacle.
    #[inline]
    fn on_blocked(&mut self, _gx: i32, _gy: i32, _layer: u8) {}
    /// ...a place on each layer that has its bit in `layers`.
    #[inline]
    fn on_blocked_layers(&mut self, _gx: i32, _gy: i32, _layers: u32) {}
}

/// Sink that ignores everything (route_pose, and any caller that wants the
/// bare search result).
pub struct NullSink;
impl SearchSink for NullSink {}

/// Sink that records blocked cells for the failure frontier
/// (route_with_frontier / route_pose_with_frontier rip-up analysis).
pub struct FrontierSink {
    pub tracker: BlockedCellTracker,
}

impl FrontierSink {
    pub fn new() -> Self {
        Self { tracker: BlockedCellTracker::new() }
    }
}

impl SearchSink for FrontierSink {
    #[inline]
    fn on_blocked(&mut self, gx: i32, gy: i32, layer: u8) {
        self.tracker.track(gx, gy, layer);
    }
    #[inline]
    fn on_blocked_layers(&mut self, gx: i32, gy: i32, layers: u32) {
        self.tracker.track_layers(gx, gy, layers);
    }
}

/// Sink that accumulates RouteStats (route_multi).
#[derive(Default)]
pub struct StatsSink {
    pub stats: RouteStats,
}

impl SearchSink for StatsSink {
    #[inline]
    fn on_push(&mut self) {
        self.stats.cells_pushed += 1;
    }
    #[inline]
    fn on_expand(&mut self) {
        self.stats.cells_expanded += 1;
    }
    #[inline]
    fn on_duplicate_skip(&mut self) {
        self.stats.duplicate_skips += 1;
    }
    #[inline]
    fn on_revisit(&mut self) {
        self.stats.cells_revisited += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    /// The cells a search was blocked at come back as from a set of them, sorted; of more than ten thousand the same ones evenly
    #[test]
    fn blocked_cells_are_those_of_a_sorted_set() {
        for (many, wide) in [(0, 9), (50, 9), (9_000, 300), (70_000, 700)] {
            let (mut tracker, mut set, mut s) = (BlockedCellTracker::new(), BTreeSet::new(), 9u64);
            let mut draw = |most: i32| {
                s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                ((s >> 33) % most as u64) as i32
            };
            for k in 0..many {
                let (x, y) = (draw(wide) - wide / 3, draw(wide) + if k % 7 == 0 { -500_000 } else { 0 });
                if k % 3 == 0 {
                    let layers = draw(1 << 12) as u32 | 1 << 31;
                    tracker.track_layers(x, y, layers);
                    set.extend((0..32).filter(|l| layers >> l & 1 != 0).map(|l| GridState::new(x, y, l).as_key()));
                } else {
                    let layer = draw(32) as u8;
                    tracker.track(x, y, layer);
                    set.insert(GridState::new(x, y, layer).as_key());
                }
            }
            let keys: Vec<u64> = set.into_iter().collect();
            let want: Vec<u64> = if keys.len() <= 10_000 {
                keys
            } else {
                let step = keys.len() as f64 / 10_000.0;
                (0..10_000).map(|i| keys[(i as f64 * step) as usize]).collect()
            };
            let got: Vec<u64> = tracker.get_blocked().iter().map(|&(x, y, l)| GridState::new(x, y, l).as_key()).collect();
            assert_eq!(got, want, "{many} cells");
        }
    }
}
