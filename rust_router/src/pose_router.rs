//! Pose-based A* Router with Dubins Heuristic.
//!
//! State space: (x, y, theta_idx, layer) where theta_idx is 0-7 for 8 directions.
//! Uses Dubins path length as heuristic for better orientation-aware routing.

use pyo3::prelude::*;
use crate::open_set::OpenSet;

use crate::dubins::DubinsCalculator;
use crate::obstacle_map::GridObstacleMap;
use crate::pose_guide::PoseGuide;
use crate::types::{PoseState, SearchSink, NullSink, FrontierSink, DIRECTIONS, ORTHO_COST, DIAG_COST};

/// ONE NODE A POSE: its cost, the node it was reached from, whether it is closed, and what the straight and turn rules count
#[derive(Clone, Copy)]
struct PoseNode {
    key: [u32; 2],  // the pose's key, high and low half (so that a node is 28 bytes)
    g: i32,
    parent: u32,    // bit 31: closed; the rest: the number of the node it was reached from, NO_NODE for the source
    steps: i32,     // steps_from_source
    taken: u16,     // straight_steps_taken (asked whether it is at least a few: it stops at the top)
    remaining: u16, // straight_steps_remaining
    turn_1: i8,     // cumulative_turn_1, cumulative_turn_2: set back every hundred steps
    turn_2: i8,
}

const CLOSED: u32 = 1 << 31;
const NO_NODE: u32 = CLOSED - 1;
const CHUNK: usize = 1 << 14;
const NEW_NODE: PoseNode = PoseNode { key: [0; 2], g: i32::MAX, parent: NO_NODE, steps: 0, taken: 0, remaining: 0, turn_1: 0, turn_2: 0 };

/// THE POSES OF ONE SEARCH: each a node with a number, in blocks that never move, and a table of the numbers by the pose's key. (A
/// search of some million poses on a board of twelve layers held two gigabytes as a hash map of 48-byte entries that doubles by copying)
struct PoseNodes {
    chunks: Vec<Box<[PoseNode]>>,
    len: u32,
    table: Vec<u32>, // a node's number plus one; 0: none
    bits: u32,
}

impl PoseNodes {
    fn new() -> Self {
        Self { chunks: Vec::new(), len: 0, table: vec![0; 1 << 12], bits: 12 }
    }
    #[inline]
    fn at(&self, i: u32) -> &PoseNode {
        &self.chunks[i as usize / CHUNK][i as usize % CHUNK]
    }
    #[inline]
    fn at_mut(&mut self, i: u32) -> &mut PoseNode {
        &mut self.chunks[i as usize / CHUNK][i as usize % CHUNK]
    }
    #[inline]
    fn spot(key: u64, bits: u32) -> usize {
        (key.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> (64 - bits)) as usize
    }
    /// the node of the pose, or the place in the table where it would stand
    #[inline]
    fn find(&self, key: u64) -> Result<u32, usize> {
        let half = [(key >> 32) as u32, key as u32];
        let (mut k, mask) = (Self::spot(key, self.bits), self.table.len() - 1);
        loop {
            match self.table[k] {
                0 => return Err(k),
                n if self.at(n - 1).key == half => return Ok(n - 1),
                _ => k = (k + 1) & mask,
            }
        }
    }
    /// ...made anew where there is none
    fn add(&mut self, key: u64, k: usize) -> u32 {
        let i = self.len;
        if i as usize == self.chunks.len() * CHUNK {
            self.chunks.push(vec![NEW_NODE; CHUNK].into_boxed_slice());
        }
        self.at_mut(i).key = [(key >> 32) as u32, key as u32];
        self.len += 1;
        self.table[k] = i + 1;
        if self.len as usize * 3 > self.table.len() * 2 {
            let bits = self.bits + 1;
            self.table = Vec::new(); // (the old one goes first: every node knows its key)
            let (mut table, mask) = (vec![0u32; 1 << bits], (1usize << bits) - 1);
            for n in 0..self.len {
                let [hi, lo] = self.at(n).key;
                let mut k = Self::spot((hi as u64) << 32 | lo as u64, bits);
                while table[k] != 0 {
                    k = (k + 1) & mask;
                }
                table[k] = n + 1;
            }
            (self.table, self.bits) = (table, bits);
        }
        i
    }
    /// The key and the node of a pose of a kind that is come to at the cost g, None where it, or one that may do more, is as cheap already
    #[inline]
    fn cheaper(&self, key: u64, kind: u64, g: i32) -> Option<(u64, Result<u32, usize>)> {
        if (kind + 1..KINDS).any(|k| self.find(of_kind(key, k)).is_ok_and(|i| self.at(i).g <= g)) {
            return None;
        }
        let key = of_kind(key, kind);
        let found = self.find(key);
        match found {
            Ok(i) if self.at(i).g <= g || self.at(i).parent & CLOSED != 0 => None,
            _ => Some((key, found)),
        }
    }
    #[inline]
    fn close(&mut self, i: u32) {
        self.at_mut(i).parent |= CLOSED;
    }
    /// Relaxed by a move or turn: all fields written together
    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn relax_move(&mut self, key: u64, found: Result<u32, usize>, g: i32, parent: u32, steps: i32, remaining: i32, taken: u16, turn_1: i32, turn_2: i32) -> u32 {
        let i = found.unwrap_or_else(|k| self.add(key, k));
        let n = self.at_mut(i);
        (n.g, n.parent, n.steps, n.remaining, n.taken, n.turn_1, n.turn_2) = (g, parent, steps, remaining as u16, taken, turn_1 as i8, turn_2 as i8);
        i
    }
    /// Relaxed by a via: straight_taken and both turn counters are LEFT UNTOUCHED: a pose met before keeps its values, a new one has 0
    #[inline]
    fn relax_via(&mut self, key: u64, found: Result<u32, usize>, g: i32, parent: u32, steps: i32, remaining: i32) -> u32 {
        let i = found.unwrap_or_else(|k| self.add(key, k));
        let n = self.at_mut(i);
        (n.g, n.parent, n.steps, n.remaining) = (g, parent, steps, remaining as u16);
        i
    }
}

/// WHAT A POSE MAY DO NEXT, by what the straight rules count: 0 on straight only, 1 turn as well, 2 take a via as well. The same place and heading is a pose of
/// its own for each. Taken for one it was closed as soon as it was met on the way out of a turn, and kept out the way that came to it straight and could have
/// turned there: a search of a pair's three millimetres round a corner went through all its steps and found nothing.
const KINDS: u64 = 3;
#[inline]
fn of_kind(key: u64, kind: u64) -> u64 {
    key | kind << 49
}

/// a pose from its key: 2 bits its kind, 19 bits x, 19 bits y, 3 bits theta, 8 bits layer
#[inline]
fn pose_of(key: [u32; 2]) -> PoseState {
    let k = (key[0] as u64) << 32 | key[1] as u64;
    let wide = |v: i32| if v & 0x40000 != 0 { v | !0x7FFFF_i32 } else { v };
    PoseState::new(wide(((k >> 30) & 0x7FFFF) as i32), wide(((k >> 11) & 0x7FFFF) as i32), ((k >> 8) & 0x7) as u8, (k & 0xFF) as u8)
}

/// Pose-based A* Router with Dubins heuristic
#[pyclass]
pub struct PoseRouter {
    via_cost: i32,
    h_weight: f32,
    turn_cost: i32,  // Cost per 45° turn
    min_radius_grid: f64,  // Minimum turning radius in grid units
    via_proximity_cost: i32,  // Multiplier on graded proximity cost when placing vias (0 = no extra cost)
    straight_after_via: i32,  // Required straight steps after via (derived from min_radius_grid)
    diff_pair_spacing: i32,  // P/N spacing in grid units (0 = not a diff pair)
    max_turn_units: i32,  // Max cumulative turn in 45° units before reset (default 6 = 270°)
    gnd_via_perp_offset: i32,  // GND via perpendicular offset from centerline (grid units, 0 = disabled)
    gnd_via_along_offset: i32,  // GND via along-heading offset from signal vias (grid units)
    vertical_attraction_radius: i32,  // Grid units for cross-layer attraction lookup (0 = disabled)
    vertical_attraction_bonus: i32,   // Cost reduction for positions aligned with other-layer tracks
    proximity_heuristic_cost: i32,  // Expected proximity cost per grid step (added to heuristic)
    layer_costs: Vec<i32>,  // Per-layer cost multipliers (1000 = 1.0x); empty = all 1.0 (issue #193)
    layer_direction_preferences: Vec<u8>,  // 0=H, 1=V, 255=none; empty = no preference (#658 diff parity)
    direction_preference_cost: i32,  // penalty per off-axis move; 0 = disabled
}

#[pymethods]
impl PoseRouter {
    #[new]
    #[pyo3(signature = (via_cost, h_weight, turn_cost, min_radius_grid, via_proximity_cost=10, diff_pair_spacing=0, max_turn_units=4, gnd_via_perp_offset=0, gnd_via_along_offset=0, vertical_attraction_radius=0, vertical_attraction_bonus=0, proximity_heuristic_cost=0, layer_costs=None, layer_direction_preferences=None, direction_preference_cost=0))]
    pub fn new(via_cost: i32, h_weight: f32, turn_cost: i32, min_radius_grid: f64, via_proximity_cost: i32, diff_pair_spacing: i32, max_turn_units: i32, gnd_via_perp_offset: i32, gnd_via_along_offset: i32, vertical_attraction_radius: i32, vertical_attraction_bonus: i32, proximity_heuristic_cost: i32, layer_costs: Option<Vec<i32>>, layer_direction_preferences: Option<Vec<u8>>, direction_preference_cost: i32) -> Self {
        // After a via, we need enough straight distance to allow the P/N offset tracks
        // to clear the vias before turning. Use min_radius_grid + 1 for safety margin.
        let base_straight = (min_radius_grid.ceil() as i32 + 1).max(3);
        // When GND vias are enabled, need enough straight distance to clear them.
        // The P/N tracks curve when turning, so we need to go past the GND via's
        // along-position plus a margin (2 grid) before turning is safe.
        // Testing showed +1 causes DRC failures, +2 is the minimum that works.
        let straight_after_via = if gnd_via_along_offset > 0 {
            base_straight.max(gnd_via_along_offset + 2)
        } else {
            base_straight
        };
        Self { via_cost, h_weight, turn_cost, min_radius_grid, via_proximity_cost, straight_after_via, diff_pair_spacing, max_turn_units, gnd_via_perp_offset, gnd_via_along_offset, vertical_attraction_radius, vertical_attraction_bonus, proximity_heuristic_cost, layer_costs: layer_costs.unwrap_or_default(), layer_direction_preferences: layer_direction_preferences.unwrap_or_default(), direction_preference_cost }
    }

    /// Set the proximity heuristic cost for subsequent routes.
    /// Call this before each route to adjust based on whether endpoints are in proximity zones.
    pub fn set_proximity_heuristic_cost(&mut self, cost: i32) {
        self.proximity_heuristic_cost = cost;
    }

    /// Route from source pose to target pose using pose-based A* with Dubins heuristic.
    ///
    /// Args:
    ///     obstacles: The obstacle map
    ///     src_x, src_y, src_layer: Source position
    ///     src_theta_idx: Source heading (0-7, index into DIRECTIONS)
    ///     tgt_x, tgt_y, tgt_layer: Target position
    ///     tgt_theta_idx: Target heading (0-7, index into DIRECTIONS)
    ///     max_iterations: Maximum A* iterations
    ///     diff_pair_via_spacing: Optional spacing in grid units for P/N via offset check.
    ///         If provided, via placement checks that both +offset and -offset positions
    ///         perpendicular to the heading are clear.
    ///
    /// Returns:
    ///     (path, iterations, gnd_via_directions) where:
    ///     - path is list of (gx, gy, theta_idx, layer) or None
    ///     - gnd_via_directions is list of i8 (1=ahead, -1=behind) for each layer change
    ///
    /// C1: thin wrapper over the shared pose_search core with a NullSink.
    #[pyo3(signature = (obstacles, src_x, src_y, src_layer, src_theta_idx, tgt_x, tgt_y, tgt_layer, tgt_theta_idx, max_iterations, diff_pair_via_spacing=None, guide=None))]
    #[allow(clippy::too_many_arguments)]
    pub fn route_pose(
        &self,
        obstacles: &GridObstacleMap,
        src_x: i32, src_y: i32, src_layer: u8, src_theta_idx: u8,
        tgt_x: i32, tgt_y: i32, tgt_layer: u8, tgt_theta_idx: u8,
        max_iterations: u32,
        diff_pair_via_spacing: Option<i32>,
        guide: Option<PyRefMut<'_, PoseGuide>>,
    ) -> (Option<Vec<(i32, i32, u8, u8)>>, u32, Vec<i8>) {
        let mut sink = NullSink;
        self.pose_search(obstacles,
                         src_x, src_y, src_layer, src_theta_idx,
                         tgt_x, tgt_y, tgt_layer, tgt_theta_idx,
                         max_iterations, diff_pair_via_spacing, guide, &mut sink)
    }

    /// Route with frontier analysis - returns blocked cells on failure.
    ///
    /// Same as route_pose but on failure returns the set of blocked cells
    /// that were encountered during the search.
    ///
    /// Returns (path, iterations, blocked_cells, gnd_via_directions) where:
    /// - On success: path is Some, blocked_cells is empty, gnd_via_directions has entries
    /// - On failure: path is None, blocked_cells contains cells that blocked expansion
    ///
    /// C1: thin wrapper over the shared pose_search core with a FrontierSink.
    #[pyo3(signature = (obstacles, src_x, src_y, src_layer, src_theta_idx, tgt_x, tgt_y, tgt_layer, tgt_theta_idx, max_iterations, diff_pair_via_spacing=None, guide=None))]
    #[allow(clippy::too_many_arguments)]
    pub fn route_pose_with_frontier(
        &self,
        obstacles: &GridObstacleMap,
        src_x: i32, src_y: i32, src_layer: u8, src_theta_idx: u8,
        tgt_x: i32, tgt_y: i32, tgt_layer: u8, tgt_theta_idx: u8,
        max_iterations: u32,
        diff_pair_via_spacing: Option<i32>,
        guide: Option<PyRefMut<'_, PoseGuide>>,
    ) -> (Option<Vec<(i32, i32, u8, u8)>>, u32, Vec<(i32, i32, u8)>, Vec<i8>) {
        let mut sink = FrontierSink::new();
        let (path, iterations, gnd_via_dirs) = self.pose_search(
            obstacles,
            src_x, src_y, src_layer, src_theta_idx,
            tgt_x, tgt_y, tgt_layer, tgt_theta_idx,
            max_iterations, diff_pair_via_spacing, guide, &mut sink);
        if path.is_some() {
            (path, iterations, Vec::new(), gnd_via_dirs)
        } else {
            (None, iterations, sink.tracker.get_blocked(), Vec::new())
        }
    }
}

impl PoseRouter {
    /// FORBIDDEN LAYER (`--layer-costs -1` => a negative entry in `layer_costs`):
    /// the router never places a track on, nor ends a via on, such a layer. It
    /// still acts as an obstacle and through-vias may SPAN it.
    #[inline]
    pub(crate) fn layer_forbidden(&self, layer: usize) -> bool {
        self.layer_costs.get(layer).map_or(false, |&c| c < 0)
    }

    /// Cost for arithmetic; forbidden/missing folds to neutral 1.0x (1000) so the
    /// sentinel can never leak into a subtraction.
    #[inline]
    /// #658: off-axis penalty for a move (dx, dy) on `layer`, mirroring
    /// router.rs -- diagonals are off-axis for both preferences.
    fn direction_penalty(&self, dx: i32, dy: i32, layer: usize) -> i32 {
        if self.direction_preference_cost <= 0 {
            return 0;
        }
        match self.layer_direction_preferences.get(layer).copied() {
            Some(0) => if dy != 0 { self.direction_preference_cost } else { 0 },
            Some(1) => if dx != 0 { self.direction_preference_cost } else { 0 },
            _ => 0,
        }
    }

    fn layer_cost_or_default(&self, layer: usize) -> i32 {
        match self.layer_costs.get(layer).copied() {
            Some(c) if c >= 0 => c,
            _ => 1000,
        }
    }

    /// A step (dx, dy) on `layer`
    #[inline]
    pub(crate) fn step_price(&self, dx: i32, dy: i32, layer: usize) -> i32 {
        ((if dx != 0 && dy != 0 { DIAG_COST } else { ORTHO_COST }) as i64 * self.layer_cost_or_default(layer) as i64 / 1000) as i32 + self.direction_penalty(dx, dy, layer)
    }

    /// What a pose may do next (KINDS)
    #[inline]
    fn kind(&self, remaining: i32, taken: u16) -> u64 {
        if remaining > 0 { 0 } else { 1 + (taken as i32 >= self.straight_after_via) as u64 }
    }

    /// A via from one layer to another, without what its place costs
    #[inline]
    pub(crate) fn via_price(&self, from: usize, to: usize) -> i32 {
        (self.via_cost + self.layer_cost_or_default(to) - self.layer_cost_or_default(from)).max(0)
    }

    #[inline]
    pub(crate) fn via_proximity(&self) -> i32 {
        self.via_proximity_cost
    }

    #[inline]
    pub(crate) fn attraction(&self, obstacles: &GridObstacleMap, x: i32, y: i32, layer: usize) -> i32 {
        obstacles.get_cross_layer_attraction(x, y, layer, self.vertical_attraction_radius, self.vertical_attraction_bonus)
    }

    /// (the least price of a step, in thousandths of one; the least of a via)
    #[inline]
    pub(crate) fn least_prices(&self) -> (i32, i32) {
        let own = || self.layer_costs.iter().copied().filter(|&c| c >= 0);
        let (least, most) = (own().min().unwrap_or(1000), own().max().unwrap_or(1000));
        (if self.vertical_attraction_bonus > 0 { least / 10 } else { least }, (self.via_cost + least - most).max(0))
    }

    /// Whether the pair's two vias, and its ground vias where it has any, fit round a place at one heading at the least
    pub(crate) fn via_fits_somehow(&self, obstacles: &GridObstacleMap, x: i32, y: i32, spacing: Option<i32>) -> bool {
        if obstacles.is_via_blocked(x, y) {
            return false;
        }
        let Some(spacing) = spacing else { return true };
        DIRECTIONS.iter().any(|&(dx, dy)| {
            let (px, py) = (-dy, dx);
            !obstacles.is_via_blocked(x + px * spacing, y + py * spacing)
                && !obstacles.is_via_blocked(x - px * spacing, y - py * spacing)
                && (self.gnd_via_perp_offset <= 0 || {
                    let (_sites, ahead, behind) = self.gnd_via_sites(obstacles, x, y, dx, dy, px, py);
                    ahead || behind
                })
        })
    }

    /// Dubins heuristic: estimate shortest path considering orientation
    fn dubins_heuristic(&self, dubins: &DubinsCalculator, state: &PoseState, goal: &PoseState) -> i32 {
        let theta1 = state.theta_radians();
        let theta2 = goal.theta_radians();

        let mut h = dubins.path_length(
            state.gx as f64, state.gy as f64, theta1,
            goal.gx as f64, goal.gy as f64, theta2,
        );

        // Add expected proximity cost per step (makes heuristic tighter for high-proximity boards)
        // Note: do this before adding via_cost so we don't count via_cost as path steps
        if self.proximity_heuristic_cost > 0 {
            // path_length returns distance * 1000, so divide to get step estimate
            let estimated_steps = h / 1000;
            h += estimated_steps * self.proximity_heuristic_cost;
        }

        // Add via cost if layers differ
        if state.layer != goal.layer {
            h += self.via_cost;
        }

        (h as f32 * self.h_weight) as i32
    }


    /// C1 (issue #387): THE pose A* search core; route_pose and
    /// route_pose_with_frontier drive this one loop with different sinks
    /// (NullSink / FrontierSink), so there is exactly one copy of the pose
    /// expansion logic.
    ///
    /// B6 (issue #386): forbidden-layer cells are no longer reported to the
    /// sink as "blocked" -- a forbidden layer is a routing rule, not copper,
    /// and tracking it polluted rip-up candidate scoring (the grid router
    /// never tracked them).
    #[allow(clippy::too_many_arguments)]
    fn pose_search<S: SearchSink>(
        &self,
        obstacles: &GridObstacleMap,
        src_x: i32, src_y: i32, src_layer: u8, src_theta_idx: u8,
        tgt_x: i32, tgt_y: i32, tgt_layer: u8, tgt_theta_idx: u8,
        max_iterations: u32,
        diff_pair_via_spacing: Option<i32>,
        mut guide: Option<PyRefMut<'_, PoseGuide>>,
        sink: &mut S,
    ) -> (Option<Vec<(i32, i32, u8, u8)>>, u32, Vec<i8>) {
        let dubins = DubinsCalculator::new(self.min_radius_grid);

        let start = PoseState::new(src_x, src_y, src_theta_idx, src_layer);
        let goal = PoseState::new(tgt_x, tgt_y, tgt_theta_idx, tgt_layer);
        let goal_key = goal.as_key();

        let mut open_set = OpenSet::new();
        let mut nodes = PoseNodes::new();
        let mut counter: u32 = 0;

        // (what is left from a pose: the curve to the target through empty ground, and what the ground asks where a guide knows it; None: no way from there)
        let mut left = |state: &PoseState| -> Option<i32> {
            match guide.as_deref_mut() {
                None => Some(self.dubins_heuristic(&dubins, state, &goal)),
                Some(g) => {
                    let ground = g.ask(self, obstacles, state.gx, state.gy, state.layer)?;
                    let curve = dubins.path_length(state.gx as f64, state.gy as f64, state.theta_radians(), goal.gx as f64, goal.gy as f64, goal.theta_radians());
                    Some((ground.max(curve) as f32 * g.weight) as i32)
                }
            }
        };

        // Initialize with start pose
        let start_key = start.as_key();
        let Some(h) = left(&start) else {
            return (None, 0, Vec::new());
        };
        let key = of_kind(start_key, 1);
        let node = nodes.add(key, nodes.find(key).unwrap_err());
        nodes.at_mut(node).g = 0;
        open_set.push(h, counter, 0, node);
        counter += 1;
        sink.on_push();

        let mut iterations: u32 = 0;
        // (a bit for each layer: KiCad has 32 at the most)
        let every = if obstacles.num_layers < 32 { (1u32 << obstacles.num_layers) - 1 } else { u32::MAX };

        while let Some((_f, g, current_i)) = open_set.pop() {
            if iterations >= max_iterations {
                break;
            }
            iterations += 1;

            let on = *nodes.at(current_i);
            let current = pose_of(on.key);
            let current_key = current.as_key();

            if on.parent & CLOSED != 0 {
                sink.on_duplicate_skip();
                continue;
            }
            sink.on_expand();

            // Goal check: position AND orientation must match
            if current_key == goal_key {
                let path = self.reconstruct_pose_path(&nodes, current_i);
                let gnd_via_dirs = self.compute_gnd_via_directions(obstacles, &path);
                return (Some(path), iterations, gnd_via_dirs);
            }

            nodes.close(current_i);

            // Get current constraint state
            let (current_steps, current_straight_remaining, current_straight_taken,
                 current_turn_1, current_turn_2) = (on.steps, on.remaining as i32, on.taken as i32, on.turn_1 as i32, on.turn_2 as i32);

            // G2: a forbidden source layer allows neither moves nor turns.
            // S6-style hoist: this test was repeated inside each branch below.
            let layer_ok = !self.layer_forbidden(current.layer as usize);

            // Expand neighbors: can move forward OR turn while moving
            // 1. Move forward in current direction
            let (dx, dy) = current.direction();
            let nx = current.gx + dx;
            let ny = current.gy + dy;

            if layer_ok {
                if obstacles.is_blocked(nx, ny, current.layer as usize) {
                    // B6: only genuinely blocked cells reach the tracker
                    sink.on_blocked(nx, ny, current.layer);
                } else {
                    let neighbor = PoseState::new(nx, ny, current.theta_idx, current.layer);
                    let move_cost = self.step_price(dx, dy, current.layer as usize);  // layer-cost scaled (issue #193; default 1.0x)
                    let proximity_cost = obstacles.get_stub_proximity_cost(nx, ny)
                        + obstacles.get_layer_proximity_cost(nx, ny, current.layer as usize);
                    // Floor: attraction must not make a move free/negative
                    // (soft-knobs review; same invariant as router.rs).
                    let new_g = g + (move_cost + proximity_cost - self.attraction(obstacles, nx, ny, current.layer as usize))
                        .max(move_cost / 10);
                    let (remaining, taken) = ((current_straight_remaining - 1).max(0), on.taken.saturating_add(1));
                    if let Some((key, found)) = nodes.cheaper(neighbor.as_key(), self.kind(remaining, taken), new_g) {
                        // Update constraint tracking for straight move;
                        // reset counters at their respective intervals
                        // (no turn delta for a straight move)
                        let new_steps = current_steps + 1;
                        let new_turn_1 = if new_steps % 100 == 0 { 0 } else { current_turn_1 };
                        let new_turn_2 = if new_steps % 100 == 50 { 0 } else { current_turn_2 };
                        if let Some(h) = left(&neighbor) {
                            let node = nodes.relax_move(key, found, new_g, current_i, new_steps, remaining, taken, new_turn_1, new_turn_2);
                            open_set.push(new_g + h, counter, new_g, node);
                            counter += 1;
                            sink.on_push();
                        }
                    }
                }
            }

            // 2. Move + turn by ±45°: move in the new direction while changing heading
            // With a minimum turning radius, you can't turn in place - must move along an arc
            // CONSTRAINTS:
            // - First move from start must be straight in src_theta direction
            // - After a via, must go straight (straight_remaining) before turning
            // - For diff pairs, limit cumulative turn to prevent loops
            if layer_ok && current_key != start_key && current_straight_remaining <= 0 {
                for delta in [-1i8, 1i8] {
                    let new_steps = current_steps + 1;
                    // Calculate new turn values, resetting at respective intervals
                    let new_turn_1 = if new_steps % 100 == 0 { delta as i32 } else { current_turn_1 + delta as i32 };
                    let new_turn_2 = if new_steps % 100 == 50 { delta as i32 } else { current_turn_2 + delta as i32 };

                    // For diff pairs, check both cumulative turn limits (max_turn_units * 45°)
                    if self.diff_pair_spacing > 0 && (new_turn_1.abs() > self.max_turn_units || new_turn_2.abs() > self.max_turn_units) {
                        continue;  // Would form a loop
                    }

                    let new_theta = ((current.theta_idx as i8 + delta + 8) % 8) as u8;
                    let (dx, dy) = DIRECTIONS[new_theta as usize];
                    let nx = current.gx + dx;
                    let ny = current.gy + dy;

                    if obstacles.is_blocked(nx, ny, current.layer as usize) {
                        sink.on_blocked(nx, ny, current.layer);  // B6: real blocks only
                        continue;
                    }

                    let neighbor = PoseState::new(nx, ny, new_theta, current.layer);
                    // Cost = movement + turn arc cost
                    let move_cost = self.step_price(dx, dy, current.layer as usize);  // layer-cost scaled (issue #193; default 1.0x)
                    let proximity_cost = obstacles.get_stub_proximity_cost(nx, ny)
                        + obstacles.get_layer_proximity_cost(nx, ny, current.layer as usize);
                    let new_g = g + (move_cost + self.turn_cost + proximity_cost
                        - self.attraction(obstacles, nx, ny, current.layer as usize)).max(move_cost / 10);
                    // After a turn, require min_radius_grid straight steps
                    // before the next turn; reset taken to 1 (first step in
                    // the new direction).
                    let (remaining, taken) = (self.min_radius_grid.ceil() as i32, 1);
                    if let Some((key, found)) = nodes.cheaper(neighbor.as_key(), self.kind(remaining, taken), new_g) {
                        if let Some(h) = left(&neighbor) {
                            let node = nodes.relax_move(key, found, new_g, current_i, new_steps, remaining, taken, new_turn_1, new_turn_2);
                            open_set.push(new_g + h, counter, new_g, node);
                            counter += 1;
                            sink.on_push();
                        }
                    }
                }
            }

            // 3. Via to other layer (keep same position and heading)
            // CONSTRAINTS for collinear vias:
            // - Need at least 2 steps from source before placing a via
            // - Cannot place via while still in post-via straight requirement
            // - Must approach via straight for min_radius steps (prevents P/N curving near each other's vias)
            // - After via, must go straight for min_radius steps
            // - If diff_pair_via_spacing is set, check that offset positions are also clear
            let can_place_via = current_steps >= 2
                && current_straight_remaining <= 0
                && current_straight_taken >= self.straight_after_via;

            // Check centerline via position
            let mut via_positions_clear = !obstacles.is_via_blocked(current.gx, current.gy);

            // Track via blocking for all layers
            if !via_positions_clear {
                sink.on_blocked_layers(current.gx, current.gy, every & !(1 << current.layer));
            }

            // For diff pairs, also check the perpendicular offset positions where P/N vias will go
            if via_positions_clear {
                if let Some(spacing) = diff_pair_via_spacing {
                    let (dx, dy) = current.direction();
                    // Perpendicular direction: rotate 90° -> (-dy, dx)
                    let perp_x = -dy;
                    let perp_y = dx;
                    // Check both offset positions
                    let p_via_x = current.gx + perp_x * spacing;
                    let p_via_y = current.gy + perp_y * spacing;
                    let n_via_x = current.gx - perp_x * spacing;
                    let n_via_y = current.gy - perp_y * spacing;
                    let p_blocked = obstacles.is_via_blocked(p_via_x, p_via_y);
                    let n_blocked = obstacles.is_via_blocked(n_via_x, n_via_y);
                    if p_blocked || n_blocked {
                        via_positions_clear = false;
                        // Track the blocked via offset positions on all layers
                        if p_blocked {
                            sink.on_blocked_layers(p_via_x, p_via_y, every);
                        }
                        if n_blocked {
                            sink.on_blocked_layers(n_via_x, n_via_y, every);
                        }
                    }

                    // Check GND via positions if enabled (gnd_via_perp_offset > 0).
                    // GND vias are placed outside the P/N tracks, offset along the
                    // heading (ahead preferred, behind as fallback).
                    if via_positions_clear && self.gnd_via_perp_offset > 0 {
                        let (sites, ahead_clear, behind_clear) = self.gnd_via_sites(
                            obstacles, current.gx, current.gy, dx, dy, perp_x, perp_y);
                        if !ahead_clear && !behind_clear {
                            // Both ahead and behind blocked - can't place GND vias here
                            via_positions_clear = false;
                            for &(sx, sy) in &sites {
                                sink.on_blocked_layers(sx, sy, every);
                            }
                        }
                    }
                }
            }

            // Graded via-proximity penalty, matching the single-ended router:
            // (stub + dest-layer proximity) x via_proximity_cost, ADDED to the
            // via cost. BGA proximity rides the layer-proximity map, so its
            // gradient -- and its cost knob's 0 = off -- apply here identically.
            // (Historically this was a binary via_cost x multiplier cliff for
            // any via anywhere in the stub/BGA proximity zones -- ~10x, a
            // ~90mm-detour equivalent across the whole 7mm BGA ring, which
            // effectively forbade diff-pair layer changes near escape fields.)
            let stub_prox_at_via = obstacles.get_stub_proximity_cost(current.gx, current.gy);

            if can_place_via && via_positions_clear {
                for layer in 0..obstacles.num_layers as u8 {
                    if layer == current.layer {
                        continue;
                    }
                    if self.layer_forbidden(layer as usize) {
                        continue;  // FORBIDDEN LAYER: never end a via here
                    }

                    if obstacles.is_blocked(current.gx, current.gy, layer as usize) {
                        sink.on_blocked(current.gx, current.gy, layer);
                        continue;
                    }

                    let neighbor = PoseState::new(current.gx, current.gy, current.theta_idx, layer);
                    let proximity_penalty = (stub_prox_at_via
                        + obstacles.get_layer_proximity_cost(current.gx, current.gy, layer as usize))
                        * self.via_proximity_cost;
                    // Layer transition: penalize a via INTO a costlier layer, discount into a cheaper one (issue #193)
                    let new_g = g + self.via_price(current.layer as usize, layer as usize) + proximity_penalty;
                    if let Some((key, found)) = nodes.cheaper(neighbor.as_key(), self.kind(self.straight_after_via, 0), new_g) {
                        // Via doesn't count as a step, but sets the straight
                        // requirement. straight_taken/turn counters are
                        // intentionally left untouched.
                        if let Some(h) = left(&neighbor) {
                            let node = nodes.relax_via(key, found, new_g, current_i, current_steps, self.straight_after_via);
                            open_set.push(new_g + h, counter, new_g, node);
                            counter += 1;
                            sink.on_push();
                        }
                    }
                }
            }
        }

        (None, iterations, Vec::new())
    }

    /// GND-via candidate sites for a signal via at (gx, gy) with heading
    /// (dx, dy) and perpendicular (perp_x, perp_y). Returns
    /// ([p_ahead, n_ahead, p_behind, n_behind], ahead_clear, behind_clear).
    /// C1: this ahead/behind block existed in three verbatim copies (both
    /// search forks + compute_gnd_via_directions).
    #[allow(clippy::too_many_arguments)]
    fn gnd_via_sites(&self, obstacles: &GridObstacleMap, gx: i32, gy: i32,
                     dx: i32, dy: i32, perp_x: i32, perp_y: i32)
                     -> ([(i32, i32); 4], bool, bool) {
        // GND via base positions (perpendicular offset from centerline)
        let gnd_p_base_x = gx + perp_x * self.gnd_via_perp_offset;
        let gnd_p_base_y = gy + perp_y * self.gnd_via_perp_offset;
        let gnd_n_base_x = gx - perp_x * self.gnd_via_perp_offset;
        let gnd_n_base_y = gy - perp_y * self.gnd_via_perp_offset;
        // Along-heading offsets
        let ahead_offset_x = dx * self.gnd_via_along_offset;
        let ahead_offset_y = dy * self.gnd_via_along_offset;
        let p_ahead = (gnd_p_base_x + ahead_offset_x, gnd_p_base_y + ahead_offset_y);
        let n_ahead = (gnd_n_base_x + ahead_offset_x, gnd_n_base_y + ahead_offset_y);
        let p_behind = (gnd_p_base_x - ahead_offset_x, gnd_p_base_y - ahead_offset_y);
        let n_behind = (gnd_n_base_x - ahead_offset_x, gnd_n_base_y - ahead_offset_y);
        let ahead_clear = !obstacles.is_via_blocked(p_ahead.0, p_ahead.1)
            && !obstacles.is_via_blocked(n_ahead.0, n_ahead.1);
        let behind_clear = !obstacles.is_via_blocked(p_behind.0, p_behind.1)
            && !obstacles.is_via_blocked(n_behind.0, n_behind.1);
        ([p_ahead, n_ahead, p_behind, n_behind], ahead_clear, behind_clear)
    }

    /// Compute GND via directions for each layer change in the path.
    /// Returns a Vec<i8> with one entry per layer change: 1 = ahead, -1 = behind.
    /// If gnd_via_perp_offset is 0, returns empty vec.
    fn compute_gnd_via_directions(&self, obstacles: &GridObstacleMap, path: &[(i32, i32, u8, u8)]) -> Vec<i8> {
        if self.gnd_via_perp_offset == 0 || path.len() < 2 {
            return Vec::new();
        }

        let mut directions = Vec::new();

        for i in 0..path.len() - 1 {
            let (gx, gy, theta_idx, layer) = path[i];
            let (_, _, _, next_layer) = path[i + 1];

            // Check for layer change
            if layer != next_layer {
                // Get heading direction from theta_idx
                let (dx, dy) = DIRECTIONS[theta_idx as usize];

                // Perpendicular direction (90° rotation: (-dy, dx))
                let perp_x = -dy;
                let perp_y = dx;

                let (_sites, ahead_clear, behind_clear) =
                    self.gnd_via_sites(obstacles, gx, gy, dx, dy, perp_x, perp_y);

                if ahead_clear {
                    directions.push(1); // Use ahead
                } else if behind_clear {
                    directions.push(-1); // Use behind
                } else {
                    // Both blocked - shouldn't happen if routing succeeded, but default to ahead
                    directions.push(1);
                }
            }
        }

        directions
    }

    /// Reconstruct path by walking parent links back to the source (whose parent is NO_NODE).
    fn reconstruct_pose_path(&self, nodes: &PoseNodes, goal: u32) -> Vec<(i32, i32, u8, u8)> {
        let (mut path, mut i) = (Vec::new(), goal);
        while i != NO_NODE {
            let n = nodes.at(i);
            let p = pose_of(n.key);
            path.push((p.gx, p.gy, p.theta_idx, p.layer));
            i = n.parent & !CLOSED;
        }
        path.reverse();
        path
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// A search's poses against a map of them: made, relaxed by a move and by a via, closed, over several blocks and doublings of the table
    #[test]
    fn poses_are_those_of_a_hash_map() {
        let (mut nodes, mut s) = (PoseNodes::new(), 5u64);
        let mut map: HashMap<u64, (u32, i32, u32, i32, i32, u16, i32, i32, bool)> = HashMap::new();
        let mut draw = |most: u64| {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (s >> 33) % most
        };
        for _ in 0..150_000 {
            let pose = PoseState::new(draw(200) as i32 - 100, draw(200) as i32 - 100, draw(8) as u8, draw(3) as u8);
            let key = pose.as_key();
            let found = nodes.find(key);
            let known = map.get(&key).map_or((i32::MAX, false), |n| (n.1, n.8));
            assert_eq!(found.map_or((i32::MAX, false), |i| (nodes.at(i).g, nodes.at(i).parent & CLOSED != 0)), known);
            assert_eq!(found.ok(), map.get(&key).map(|n| n.0));
            if known.1 {
                continue;
            }
            let (g, parent, steps, remaining) = (draw(1 << 30) as i32, draw(1 << 30) as u32, draw(9000) as i32, draw(300) as i32);
            let was = map.get(&key).copied();
            if draw(3) == 0 {
                let i = nodes.relax_via(key, found, g, parent, steps, remaining);
                let kept = was.map_or((0, 0, 0), |n| (n.5, n.6, n.7));
                map.insert(key, (i, g, parent, steps, remaining, kept.0, kept.1, kept.2, false));
            } else {
                let (taken, a, b) = (draw(60_000) as u16, draw(200) as i32 - 100, draw(200) as i32 - 100);
                let i = nodes.relax_move(key, found, g, parent, steps, remaining, taken, a, b);
                map.insert(key, (i, g, parent, steps, remaining, taken, a, b, false));
            }
            if draw(4) == 0 {
                let n = map.get_mut(&key).unwrap();
                n.8 = true;
                nodes.close(n.0);
            }
        }
        assert!(map.len() > 5 * CHUNK);
        for (&key, &(i, g, parent, steps, remaining, taken, a, b, closed)) in &map {
            let n = nodes.at(i);
            assert_eq!(pose_of(n.key).as_key(), key);
            assert_eq!((n.g, n.parent, n.steps, n.remaining as i32, n.taken, n.turn_1 as i32, n.turn_2 as i32),
                       (g, parent | if closed { CLOSED } else { 0 }, steps, remaining, taken, a, b));
        }
    }

    /// #1441: a pose heading straight at a goal ten steps ahead, arriving with
    /// the same heading, is a straight line for every one of the 8 headings,
    /// so the Dubins heuristic must not exceed the straight-line length.
    #[test]
    fn dubins_heuristic_straight_ahead_is_straight_line_for_all_headings() {
        let router = PoseRouter::new(0, 1.0, 0, 3.0, 0, 0, 4, 0, 0, 0, 0, 0, None, None, 0);
        let dubins = DubinsCalculator::new(3.0);
        for (idx, &(dx, dy)) in DIRECTIONS.iter().enumerate() {
            let start = PoseState::new(0, 0, idx as u8, 0);
            let goal = PoseState::new(10 * dx, 10 * dy, idx as u8, 0);
            let h = router.dubins_heuristic(&dubins, &start, &goal);
            let straight = (10.0 * ((dx * dx + dy * dy) as f64).sqrt() * 1000.0) as i32;
            assert!((h - straight).abs() <= 1,
                    "heading {} ({}, {}): h = {}, straight line = {}", idx, dx, dy, h, straight);
        }
    }
}
