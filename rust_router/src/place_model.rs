//! The placement objective of `py_placer/placement/simple.py`, held whole: what
//! the board says (`Board`, read once from Python) and one arrangement of its
//! parts with everything a move is priced against (`Live`). `place_anneal.rs`
//! makes the moves.
//!
//! A move of some parts re-prices those parts and the nets they are on, and
//! nothing else. What the cost was before the move is read from sums kept per
//! net, part, group and claim. After the move the terms are weighed from the
//! cheapest to the dearest. None of them can be below nothing, so as soon as the
//! terms weighed so far make the move dearer than the annealer would take
//! (`cut`, drawn before the move is weighed), it is refused and the rest is not
//! weighed: the same answer as weighing them all.
//!
//! Counts (crossings, pads in an airwire's way) and the congestion grid are held
//! in whole numbers, so putting a move's change in and taking it out again
//! leaves no trace, however long the run.

use pyo3::prelude::*;

pub type R4 = [f64; 4];

const NONE: u32 = u32::MAX;
const INF: f64 = f64::INFINITY;
/// mm past the outline, and mm2 inside a keep-out, that are rounding
/// (`legality.BOARD_TOL`, `legality.EPS`).
const BOARD_TOL: f64 = 1e-9;
const EPS: f64 = 1e-6;
/// A congestion grid's whole number for one mm of track (or mm2 of copper).
const FP: f64 = 1048576.0;
/// Cells a side of the congestion grid's blocks.
const BL: usize = 8;

// ---------------------------------------------------------------------------
// what Python hands over

/// One part at one turn, every length an offset from its origin.
#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct TabIn {
    /// its place in the board's list of turns
    pub turn: usize,
    /// its courtyard's box, and its boxes when it is drawn as several
    pub rect: R4,
    pub boxes: Vec<R4>,
    /// the box the floorplan grades it by
    pub grade: R4,
    /// what it presents on the far face (its leads), none when not drilled
    pub far: Vec<R4>,
    pub padbox: Option<R4>,
    /// its connected pads: where, their copper, their copper grown by the
    /// clearance (an airwire's obstacle) and by half of it (what it takes from
    /// the congestion grid)
    pub pads: Vec<[f64; 2]>,
    pub copper: Vec<R4>,
    pub rows: Vec<R4>,
    pub uses: Vec<R4>,
    /// west, east, north, south: the room its tracks need there (0: none) and
    /// the stretch of the side its pads face
    pub fronts: Vec<[f64; 3]>,
    /// the sides each pad faces, a bit for each of the four
    pub facing: Vec<u8>,
    /// a pin frame's holes, its pads' copper and its own drawn courtyard, the
    /// last two with their faces
    pub holes: Vec<R4>,
    pub pins: Vec<(R4, u8)>,
    pub court: Vec<(R4, u8)>,
    /// how far the height rule of a part with room under it reaches
    pub cover: Option<R4>,
    /// its drawn body where its courtyard keeps nothing off it, and what of it
    /// no other part's body may lie over
    pub roof: Vec<R4>,
    pub solid: Option<R4>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct PartIn {
    /// 0 front, 1 back; the faces it stands in the way on, a bit each; the
    /// faces it is a body on (none for a frame or an enclosure)
    pub side: u8,
    pub sides: u8,
    pub faces: u8,
    pub locked: bool,
    pub movable: bool,
    pub seated: bool,
    pub container: bool,
    pub fence: bool,
    /// paired by what it presents on the far face
    pub far: bool,
    pub drilled: bool,
    pub wide: bool,
    /// per connected pad: its net, its weight as an obstacle, its layers
    pub pad_net: Vec<usize>,
    pub pad_weight: Vec<u16>,
    pub pad_layers: Vec<u32>,
    /// the deepest room its tracks need on any side
    pub deep: f64,
    /// (kind, box, threshold, by its centre): 0 a keep-out box, 1 a keep-out
    /// circle (x, y, radius), 2 another block's own zone, 3 its own zone
    pub intent: Vec<(u8, R4, f64, bool)>,
    /// outline rings that are its own
    pub rings: Vec<usize>,
    /// the faces on which no body may lie over it, and whether it has to be
    /// reached from above
    pub open: u8,
    pub probe: bool,
    /// it may reach into a rule area's band: Python is asked
    pub banded: bool,
    pub tabs: Vec<TabIn>,
}

/// A part's rectangles at each of its turns, by the turn's place.
#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct ShapeIn {
    pub at: Vec<(usize, Vec<R4>)>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct HintIn {
    /// 0 near, 1 apart, 2 within, 3 to an edge
    pub kind: u8,
    pub a: Vec<usize>,
    pub b: Vec<usize>,
    pub weight: f64,
    /// the gap `within` allows, or `apart` asks for
    pub most: f64,
    /// 0 north, 1 south, 2 west, 3 east
    pub edge: u8,
    /// (part, shape) for a part measured from named pads
    pub pads: Vec<(usize, usize)>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct ClaimIn {
    pub a: usize,
    pub b: usize,
    /// per claimed pad: a's pads of that number, b's partner pads
    pub legs: Vec<(Vec<usize>, Vec<usize>)>,
    pub weight: f64,
    pub most: Option<f64>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct ClusterIn {
    /// (cap, its pad on the rail)
    pub caps: Vec<(usize, Option<usize>)>,
    /// per site, (chip, its pad) for each pin of it
    pub sites: Vec<Vec<(usize, usize)>>,
    /// the chips among them that need room for their tracks
    pub chips: Vec<usize>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct LimitIn {
    /// 0 a supply pin to its nearest cap, 1 a cap to its nearest chip
    pub kind: u8,
    pub anchor: usize,
    /// (part, shape): the anchor's own shape first, then the members'
    pub shape: usize,
    pub members: Vec<(usize, Option<usize>)>,
    pub most: f64,
    /// priced however far past the limit, else only to `reach`
    pub far: bool,
    /// past this distance a cap is not graded
    pub radius: Option<f64>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct KeepIn {
    pub gap: f64,
    /// (part, its pads in the rule)
    pub a: Vec<(usize, Vec<usize>)>,
    pub b: Vec<(usize, Vec<usize>)>,
}

/// The outline where it is not its box: `legality.BoardOutlineGate`.
#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct GateIn {
    pub margin: f64,
    pub usable: R4,
    pub outers: Vec<Vec<[f64; 2]>>,
    pub cutouts: Vec<Vec<[f64; 2]>>,
    /// every ring edge, and the ring (cutouts, then milled) it is of, or -1
    pub edges: Vec<R4>,
    pub ring: Vec<i64>,
    /// (ring, a point of it)
    pub inside: Vec<(usize, f64, f64)>,
    /// the cells clear of all of it: origin, cell, columns, rows, prefix sums
    pub grid: Option<(f64, f64, f64, usize, usize, Vec<i64>)>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
pub struct Spec {
    pub parts: Vec<PartIn>,
    /// the turns, four by four a quarter turn apart, in degrees
    pub turns: Vec<f64>,
    pub clearance: f64,
    /// mm two parts seated on one edge keep between them
    pub seat_gap: f64,
    /// the least a breach of the outline or a band is charged, mm2
    pub least: f64,
    /// a part of at most this many pads may stand in the room a fine-pitch part
    /// it is wired to needs
    pub small: usize,
    pub inner: R4,
    pub centre: [f64; 2],
    /// per net: its weight a mm, whether it takes part in crossings (those
    /// first), whether it needs channels, whether a part is drawn to it
    pub nets: Vec<(f64, bool, bool, bool)>,
    pub groups: Vec<Vec<usize>>,
    pub hints: Vec<HintIn>,
    pub claims: Vec<ClaimIn>,
    pub clusters: Vec<ClusterIn>,
    /// (chip, member, where from the chip unturned, its turn there)
    pub templates: Vec<(usize, usize, [f64; 2], usize)>,
    pub shapes: Vec<ShapeIn>,
    pub limits: Vec<LimitIn>,
    pub limit_reach: f64,
    pub keep: Vec<KeepIn>,
    /// the parts that need room for their tracks, and (one of them, another)
    /// that are meant to touch
    pub fine: Vec<usize>,
    pub touching: Vec<(usize, usize)>,
    /// crossings, pads in the way, claims, claim limits, decaps, decap limits,
    /// groups, templates, keep-away, halo, congestion
    pub weights: [f64; 11],
    /// the congestion grid: origin, cell, columns, rows, track pitch, layers
    pub grid: (f64, f64, f64, usize, usize, f64, usize),
    pub gate: Option<GateIn>,
    pub frames: Vec<usize>,
}

// ---------------------------------------------------------------------------
// plane geometry

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub a: u16,
}

/// Turn `a` by `q` quarter turns.
#[inline]
pub fn turned(a: u16, q: u16) -> u16 {
    (a & !3) | ((a + q) & 3)
}

/// (x, y) turned by `q` quarter turns, the board's way.
#[inline]
pub fn spin(x: f64, y: f64, q: u16) -> (f64, f64) {
    match q & 3 {
        0 => (x, y),
        1 => (y, -x),
        2 => (-x, -y),
        _ => (-y, x),
    }
}

/// Where a part at `p` goes when it is carried by another's move from `was` to
/// `now` (`simple.follow`).
#[inline]
pub fn follow(was: Pose, now: Pose, p: Pose) -> Pose {
    if was.a >> 2 == now.a >> 2 {
        let q = (now.a + 4 - was.a) & 3;
        if q != 0 {
            let (tx, ty) = spin(p.x - was.x, p.y - was.y, q);
            return Pose { x: now.x + tx, y: now.y + ty, a: turned(p.a, q) };
        }
    }
    Pose { x: p.x + now.x - was.x, y: p.y + now.y - was.y, a: p.a }
}

#[inline]
pub fn at(r: &R4, x: f64, y: f64) -> R4 {
    [x + r[0], y + r[1], x + r[2], y + r[3]]
}

#[inline]
pub fn grow(r: &R4, h: f64) -> R4 {
    [r[0] - h, r[1] - h, r[2] + h, r[3] + h]
}

#[inline]
fn hull(a: &R4, b: &R4) -> R4 {
    [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]
}

const NOWHERE: R4 = [INF, INF, -INF, -INF];

/// Two closed boxes share a point.
#[inline]
fn meet(a: &R4, b: &R4) -> bool {
    (a[0] <= b[2]) & (b[0] <= a[2]) & (a[1] <= b[3]) & (b[1] <= a[3])
}

/// The area two boxes share.
#[inline]
pub fn lap(a: &R4, b: &R4) -> f64 {
    let w = a[2].min(b[2]) - a[0].max(b[0]);
    if w <= 0.0 {
        return 0.0;
    }
    let h = a[3].min(b[3]) - a[1].max(b[1]);
    if h > 0.0 {
        w * h
    } else {
        0.0
    }
}

/// `simple.rect_gap`: the gap along x plus the gap along y.
#[inline]
pub fn gap_l1(a: &R4, b: &R4) -> f64 {
    (a[0].max(b[0]) - a[2].min(b[2])).max(0.0) + (a[1].max(b[1]) - a[3].min(b[3])).max(0.0)
}

/// `legality.rect_gap`: the straight gap, below 0 when they overlap.
#[inline]
pub fn gap_l2(a: &R4, b: &R4) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]);
    let dy = (a[1] - b[3]).max(b[1] - a[3]);
    if dx > 0.0 && dy > 0.0 {
        dx.hypot(dy)
    } else {
        dx.max(dy)
    }
}

#[inline]
fn seg_box(e: &R4) -> R4 {
    [e[0].min(e[2]), e[1].min(e[3]), e[0].max(e[2]), e[1].max(e[3])]
}

/// Two segments cross, each strictly on either side of the other's line.
#[inline]
fn crosses(a: &R4, b: &R4) -> bool {
    let o = |ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64| (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    let o1 = o(a[0], a[1], a[2], a[3], b[0], b[1]);
    let o2 = o(a[0], a[1], a[2], a[3], b[2], b[3]);
    if !((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0)) {
        return false;
    }
    let o3 = o(b[0], b[1], b[2], b[3], a[0], a[1]);
    let o4 = o(b[0], b[1], b[2], b[3], a[2], a[3]);
    (o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0)
}

/// Segment `s` touches box `r` (their boxes meet already): clipped to it.
#[inline]
fn touches(s: &R4, r: &R4) -> bool {
    let (dx, dy) = (s[2] - s[0], s[3] - s[1]);
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for (d, q) in [(-dx, s[0] - r[0]), (dx, r[2] - s[0]), (-dy, s[1] - r[1]), (dy, r[3] - s[1])] {
        if d.abs() < 1e-12 {
            if q < 0.0 {
                return false;
            }
        } else if d < 0.0 {
            lo = lo.max(q / d);
        } else {
            hi = hi.min(q / d);
        }
    }
    lo <= hi
}

#[inline]
fn point_seg(x: f64, y: f64, e: &R4) -> f64 {
    let (dx, dy) = (e[2] - e[0], e[3] - e[1]);
    let l = dx * dx + dy * dy;
    let t = if l > 0.0 { (((x - e[0]) * dx + (y - e[1]) * dy) / l).clamp(0.0, 1.0) } else { 0.0 };
    (x - e[0] - t * dx).hypot(y - e[1] - t * dy)
}

fn seg_seg(a: &R4, b: &R4) -> f64 {
    if crosses(a, b) {
        return 0.0;
    }
    point_seg(a[0], a[1], b).min(point_seg(a[2], a[3], b)).min(point_seg(b[0], b[1], a)).min(point_seg(b[2], b[3], a))
}

fn in_ring(x: f64, y: f64, p: &[[f64; 2]]) -> bool {
    let (mut inside, mut j) = (false, p.len() - 1);
    for i in 0..p.len() {
        let ([xi, yi], [xj, yj]) = (p[i], p[j]);
        if (yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

// ---------------------------------------------------------------------------
// the board

pub struct Tab {
    pub rect: R4,
    pub boxes: Vec<R4>,
    pub grade: R4,
    pub far: Vec<R4>,
    /// all it can overlap a part of either face in
    pub wide: R4,
    pub padbox: Option<R4>,
    pub pads: Vec<[f64; 2]>,
    pub copper: Vec<R4>,
    pub rows: Vec<R4>,
    pub uses: Vec<R4>,
    pub fronts: [[f64; 3]; 4],
    pub facing: Vec<u8>,
    pub holes: Vec<R4>,
    pub pins: Vec<(R4, u8)>,
    pub court: Vec<(R4, u8)>,
    frame: Option<R4>,
    roof: Vec<R4>,
    solid: Option<R4>,
}

pub struct Part {
    pub side: u8,
    pub sides: u8,
    pub faces: u8,
    pub locked: bool,
    pub movable: bool,
    pub seated: bool,
    pub container: bool,
    fence: bool,
    pub far: bool,
    pub drilled: bool,
    pub shaped: bool,
    pub cover: bool,
    roofed: bool,
    /// none of the above that makes a pair anything but two plain boxes
    plain: bool,
    open: u8,
    probe: bool,
    banded: bool,
    pub nets: Vec<u32>,
    pub pad0: usize,
    pub pads: usize,
    pub deep: f64,
    intent: Vec<(u8, R4, f64, bool)>,
    rings: Vec<usize>,
    /// its tables by turn
    tab: Vec<u32>,
    pub groups: Vec<u32>,
    pub hints: Vec<u32>,
    pub claims: Vec<u32>,
    /// the claims that name it as their partner
    pub claimed: Vec<u32>,
    pub clusters: Vec<u32>,
    pub templates: Vec<u32>,
    /// the templates it is the chip of
    pub anchors: Vec<u32>,
    pub limits: Vec<u32>,
    keep: bool,
    fine: u32,
}

pub struct Net {
    pub w: f64,
    pub signal: bool,
    pub cong: bool,
    /// its pads in the board's list, and the parts they are on
    pub pads: Vec<u32>,
    pub parts: Vec<u32>,
    slot: usize,
}

struct Gate {
    margin: f64,
    usable: R4,
    outers: Vec<Vec<[f64; 2]>>,
    cutouts: Vec<Vec<[f64; 2]>>,
    edges: Vec<R4>,
    ring: Vec<i64>,
    inside: Vec<(usize, f64, f64)>,
    grid: Option<(f64, f64, f64, usize, usize, Vec<i64>)>,
}

impl Tab {
    /// What the part presents on its own face, or on the far one.
    #[inline]
    fn on(&self, own: bool) -> &[R4] {
        if !own {
            &self.far
        } else if self.boxes.is_empty() {
            std::slice::from_ref(&self.rect)
        } else {
            &self.boxes
        }
    }
}

impl Gate {
    /// Only the board's straight sides can charge box `c`: the usable box
    /// decides it (`rect_bbox_decides`).
    fn plain(&self, c: &R4) -> bool {
        let Some((ox, oy, g, nx, ny, ps)) = &self.grid else { return false };
        let ix = |v: f64, o: f64| ((v - o) / g).floor();
        let (j0, j1, i0, i1) = (ix(c[0], *ox), ix(c[2], *ox), ix(c[1], *oy), ix(c[3], *oy));
        if j0 < 0.0 || i0 < 0.0 || j1 >= *nx as f64 || i1 >= *ny as f64 {
            return false;
        }
        let (j0, j1, i0, i1) = (j0 as usize, j1 as usize, i0 as usize, i1 as usize);
        let w = nx + 1;
        ps[(i1 + 1) * w + j1 + 1] - ps[i0 * w + j1 + 1] - ps[(i1 + 1) * w + j0] + ps[i0 * w + j0]
            == ((i1 - i0 + 1) * (j1 - j0 + 1)) as i64
    }

    /// `BoardOutlineGate.rect_outside_amount`, the rings in `own` left out.
    fn outside(&self, c: &R4, own: &[usize]) -> f64 {
        let u = &self.usable;
        let mut amt = (u[0] - c[0]).max(0.0) + (u[1] - c[1]).max(0.0) + (c[2] - u[2]).max(0.0) + (c[3] - u[3]).max(0.0);
        let mine = |r: i64| r >= 0 && own.contains(&(r as usize));
        for (x, y) in [(c[0], c[1]), (c[2], c[1]), (c[2], c[3]), (c[0], c[3])] {
            let on = (self.outers.is_empty() || self.outers.iter().any(|o| in_ring(x, y, o)))
                && !self.cutouts.iter().enumerate().any(|(i, o)| !mine(i as i64) && in_ring(x, y, o));
            if !on {
                let d = self.edges.iter().fold(INF, |d, e| d.min(point_seg(x, y, e)));
                amt += d.max(self.margin);
            }
        }
        let near = grow(c, self.margin);
        let sides =
            [[c[0], c[1], c[2], c[1]], [c[2], c[1], c[2], c[3]], [c[2], c[3], c[0], c[3]], [c[0], c[3], c[0], c[1]]];
        let mut best = [INF; 4];
        for (e, &r) in self.edges.iter().zip(&self.ring) {
            if !meet(&seg_box(e), &near) || mine(r) {
                continue;
            }
            for (b, s) in best.iter_mut().zip(&sides) {
                *b = b.min(seg_seg(s, e));
            }
        }
        for d in best {
            if d < self.margin {
                amt += self.margin - d;
            }
        }
        for &(r, x, y) in &self.inside {
            if !mine(r as i64) && c[0] <= x && x <= c[2] && c[1] <= y && y <= c[3] {
                amt += self.margin;
            }
        }
        amt
    }
}

struct Shape {
    at: Vec<Vec<R4>>,
}

/// What is asked of Python, rarely: how far a part reaches into a rule area's
/// band, and what two parts' heights say of them.
pub struct Ask {
    pub band: Option<Py<PyAny>>,
    pub heights: Option<Py<PyAny>>,
}

pub struct Weights {
    pub cross: f64,
    pub pads: f64,
    pub claims: f64,
    pub over: f64,
    pub decaps: f64,
    pub limits: f64,
    pub groups: f64,
    pub templates: f64,
    pub keep: f64,
    pub halo: f64,
    pub cong: f64,
}

pub struct Board {
    pub parts: Vec<Part>,
    tabs: Vec<Tab>,
    pub turns: Vec<f64>,
    pub clearance: f64,
    pub half: f64,
    seat_gap: f64,
    least: f64,
    small: usize,
    pub inner: R4,
    pub centre: [f64; 2],
    pub nets: Vec<Net>,
    /// the first so many nets take part in crossings
    pub signals: usize,
    pad_net: Vec<u32>,
    pub pad_part: Vec<u32>,
    pad_wt: Vec<u16>,
    pad_on: Vec<u32>,
    /// the places for tree edges of the nets that take part in crossings, and
    /// whose each is
    edges: usize,
    edge_net: Vec<u32>,
    pub groups: Vec<Vec<u32>>,
    pub hints: Vec<HintIn>,
    pub claims: Vec<ClaimIn>,
    pub clusters: Vec<ClusterIn>,
    /// how much further a site's second cap counts than its first: more than all
    /// the distances of a cluster together
    dearer: f64,
    pub templates: Vec<(usize, usize, [f64; 2], u16)>,
    shapes: Vec<Shape>,
    pub limits: Vec<LimitIn>,
    limit_reach: f64,
    keep: Vec<KeepIn>,
    keep_parts: Vec<u32>,
    pub fine: Vec<u32>,
    /// fine part x part: meant to touch
    touching: Vec<bool>,
    pub w: Weights,
    grid: (f64, f64, f64, usize, usize, f64, usize),
    gate: Option<Gate>,
    frames: Vec<u32>,
    pub ask: Ask,
}

impl Board {
    pub fn new(s: Spec, ask: Ask) -> PyResult<Board> {
        let bad = |t: &str| pyo3::exceptions::PyValueError::new_err(t.to_string());
        let n = s.parts.len();
        let (mut parts, mut tabs): (Vec<Part>, Vec<Tab>) = (Vec::with_capacity(n), Vec::new());
        let (mut pad_net, mut pad_part, mut pad_wt, mut pad_on) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let signals = s.nets.iter().take_while(|q| q.1).count();
        if s.nets.iter().skip(signals).any(|q| q.1) {
            return Err(bad("the nets that take part in crossings come first"));
        }
        if s.turns.len() % 4 != 0 {
            return Err(bad("turns come four by four"));
        }
        for (r, p) in s.parts.into_iter().enumerate() {
            let pad0 = pad_net.len();
            for ((&m, &w), &l) in p.pad_net.iter().zip(&p.pad_weight).zip(&p.pad_layers) {
                if m >= s.nets.len() {
                    return Err(bad("a pad on a net the board does not list"));
                }
                pad_net.push(m as u32);
                pad_part.push(r as u32);
                pad_wt.push(w);
                pad_on.push(l);
            }
            let mut nets: Vec<u32> = p.pad_net.iter().map(|&m| m as u32).collect();
            nets.sort_unstable();
            nets.dedup();
            let mut tab = vec![NONE; s.turns.len()];
            let (mut shaped, mut cover, mut roofed, mut past) = (false, false, false, false);
            for t in p.tabs {
                let k = p.pad_net.len();
                if t.turn >= tab.len() || t.fronts.len() != 4 {
                    return Err(bad("a turn the board does not list"));
                }
                if t.pads.len() != k
                    || t.copper.len() != k
                    || t.rows.len() != k
                    || t.uses.len() != k
                    || t.facing.len() != k
                {
                    return Err(bad("a part's pads differ from turn to turn"));
                }
                tab[t.turn] = tabs.len() as u32;
                shaped |= !t.boxes.is_empty();
                cover |= t.cover.is_some();
                let mut wide = t.rect;
                if p.wide {
                    wide = t.far.iter().fold(wide, |h, f| hull(&h, f));
                }
                if let Some(c) = &t.cover {
                    wide = hull(&wide, &grow(c, s.clearance));
                }
                roofed |= !t.roof.is_empty();
                wide = t.roof.iter().chain(&t.solid).fold(wide, |h, q| hull(&h, q));
                past |= t.solid.is_some_and(|q| hull(&t.rect, &q) != t.rect);
                let all = t.holes.iter().chain(t.pins.iter().map(|q| &q.0)).chain(t.court.iter().map(|q| &q.0));
                let frame = all.fold(NOWHERE, |h, q| hull(&h, q));
                tabs.push(Tab {
                    rect: t.rect,
                    boxes: t.boxes,
                    grade: t.grade,
                    far: t.far,
                    wide,
                    padbox: t.padbox,
                    // an obstacle's box from its pad's middle
                    rows: t.rows.iter().zip(&t.pads).map(|(q, o)| at(q, -o[0], -o[1])).collect(),
                    pads: t.pads,
                    copper: t.copper,
                    uses: t.uses,
                    fronts: [t.fronts[0], t.fronts[1], t.fronts[2], t.fronts[3]],
                    facing: t.facing,
                    holes: t.holes,
                    pins: t.pins,
                    court: t.court,
                    frame: if frame[0] < INF { Some(frame) } else { None },
                    roof: t.roof,
                    solid: t.solid,
                });
            }
            parts.push(Part {
                side: p.side,
                sides: p.sides,
                faces: p.faces,
                locked: p.locked,
                movable: p.movable,
                seated: p.seated,
                container: p.container,
                fence: p.fence,
                far: p.far,
                drilled: p.drilled,
                shaped,
                cover,
                roofed,
                plain: !(p.seated || p.far || shaped || cover || roofed || past),
                open: p.open,
                probe: p.probe,
                banded: p.banded,
                nets,
                pad0,
                pads: p.pad_net.len(),
                deep: p.deep,
                intent: p.intent,
                rings: p.rings,
                tab,
                groups: vec![],
                hints: vec![],
                claims: vec![],
                claimed: vec![],
                clusters: vec![],
                templates: vec![],
                anchors: vec![],
                limits: vec![],
                keep: false,
                fine: NONE,
            });
        }
        let mut nets: Vec<Net> = s
            .nets
            .iter()
            .map(|q| Net { w: q.0, signal: q.1, cong: q.2, pads: vec![], parts: vec![], slot: 0 })
            .collect();
        for (g, (&m, &r)) in pad_net.iter().zip(&pad_part).enumerate() {
            let q = &mut nets[m as usize];
            q.pads.push(g as u32);
            if q.parts.last() != Some(&r) {
                q.parts.push(r);
            }
        }
        let (mut edges, mut edge_net) = (0, vec![]);
        for (m, q) in nets.iter_mut().take(signals).enumerate() {
            q.slot = edges;
            edges += q.pads.len().saturating_sub(1);
            edge_net.resize(edges, m as u32);
        }
        let know = |r: usize| if r < n { Ok(r) } else { Err(bad("a part the board does not list")) };
        for (g, m) in s.groups.iter().enumerate() {
            for &r in m {
                parts[know(r)?].groups.push(g as u32);
            }
        }
        for (k, h) in s.hints.iter().enumerate() {
            let mut all: Vec<usize> = h.a.iter().chain(&h.b).copied().collect();
            all.sort_unstable();
            all.dedup();
            for r in all {
                parts[know(r)?].hints.push(k as u32);
            }
        }
        for (k, c) in s.claims.iter().enumerate() {
            parts[know(c.a)?].claims.push(k as u32);
            if c.b != c.a {
                parts[know(c.b)?].claims.push(k as u32);
            }
            parts[c.b].claimed.push(k as u32);
        }
        for (k, c) in s.clusters.iter().enumerate() {
            let mut all: Vec<usize> = c.caps.iter().map(|q| q.0).chain(c.sites.iter().flatten().map(|q| q.0)).collect();
            all.sort_unstable();
            all.dedup();
            for r in all {
                parts[know(r)?].clusters.push(k as u32);
            }
        }
        for (k, t) in s.templates.iter().enumerate() {
            parts[know(t.0)?].templates.push(k as u32);
            parts[t.0].anchors.push(k as u32);
            if t.1 != t.0 {
                parts[know(t.1)?].templates.push(k as u32);
            }
        }
        let turns = s.turns.len();
        let shapes: Vec<Shape> = s
            .shapes
            .into_iter()
            .map(|h| {
                let mut by = vec![vec![]; turns];
                for (a, v) in h.at {
                    if a < turns {
                        by[a] = v;
                    }
                }
                Shape { at: by }
            })
            .collect();
        for (k, l) in s.limits.iter().enumerate() {
            let mut all: Vec<usize> = l.members.iter().map(|q| q.0).chain([l.anchor]).collect();
            all.sort_unstable();
            all.dedup();
            for r in all {
                parts[know(r)?].limits.push(k as u32);
            }
        }
        let mut keep_parts: Vec<u32> = s.keep.iter().flat_map(|k| k.a.iter().chain(&k.b)).map(|q| q.0 as u32).collect();
        keep_parts.sort_unstable();
        keep_parts.dedup();
        for &r in &keep_parts {
            parts[know(r as usize)?].keep = true;
        }
        let mut touching = vec![false; s.fine.len() * n];
        for (k, &r) in s.fine.iter().enumerate() {
            parts[know(r)?].fine = k as u32;
        }
        for &(a, b) in &s.touching {
            let k = parts[know(a)?].fine;
            if k != NONE {
                touching[k as usize * n + know(b)?] = true;
            }
        }
        let w = s.weights;
        Ok(Board {
            parts,
            tabs,
            turns: s.turns,
            clearance: s.clearance,
            half: s.clearance / 2.0,
            seat_gap: s.seat_gap,
            least: s.least,
            small: s.small,
            inner: s.inner,
            centre: s.centre,
            nets,
            signals,
            pad_net,
            pad_part,
            pad_wt,
            pad_on,
            edges,
            edge_net,
            groups: s.groups.into_iter().map(|m| m.into_iter().map(|r| r as u32).collect()).collect(),
            hints: s.hints,
            claims: s.claims,
            dearer: {
                let most = s.clusters.iter().map(|c| c.caps.len()).max().unwrap_or(0) as f64;
                let i = &s.inner;
                (most + 1.0) * (i[2] - i[0] + i[3] - i[1] + 1000.0)
            },
            clusters: s.clusters,
            templates: s.templates.into_iter().map(|t| (t.0, t.1, t.2, t.3 as u16)).collect(),
            shapes,
            limits: s.limits,
            limit_reach: s.limit_reach,
            keep: s.keep,
            keep_parts,
            fine: s.fine.into_iter().map(|r| r as u32).collect(),
            touching,
            w: Weights {
                cross: w[0],
                pads: w[1],
                claims: w[2],
                over: w[3],
                decaps: w[4],
                limits: w[5],
                groups: w[6],
                templates: w[7],
                keep: w[8],
                halo: w[9],
                cong: w[10],
            },
            grid: s.grid,
            gate: s.gate.map(|g| Gate {
                margin: g.margin,
                usable: g.usable,
                outers: g.outers,
                cutouts: g.cutouts,
                edges: g.edges,
                ring: g.ring,
                inside: g.inside,
                grid: g.grid,
            }),
            frames: s.frames.into_iter().map(|r| r as u32).collect(),
            ask,
        })
    }

    /// Part `r` has been drawn at turn `a`.
    #[inline]
    pub fn has(&self, r: usize, a: u16) -> bool {
        self.parts[r].tab[a as usize] != NONE
    }

    #[inline]
    pub fn tab(&self, r: usize, a: u16) -> &Tab {
        &self.tabs[self.parts[r].tab[a as usize] as usize]
    }

    /// The pads of part `r` in the board's list.
    #[inline]
    fn pads(&self, r: usize) -> std::ops::Range<usize> {
        self.parts[r].pad0..self.parts[r].pad0 + self.parts[r].pads
    }

    /// The heights may have a say in the pair: one has room under it.
    #[inline]
    fn judged(&self, p: usize, q: usize) -> bool {
        let (s, t) = (&self.parts[p], &self.parts[q]);
        (s.cover || t.cover)
            && self.ask.heights.is_some()
            && !(s.container || t.container || s.seated || t.seated)
    }

    pub fn rect(&self, r: usize, p: Pose) -> R4 {
        at(&self.tab(r, p.a).rect, p.x, p.y)
    }

    /// The outline's margin and its cutouts.
    pub fn cutouts(&self) -> (f64, &[Vec<[f64; 2]>]) {
        self.gate.as_ref().map_or((0.0, &[]), |g| (g.margin, &g.cutouts))
    }
}

// ---------------------------------------------------------------------------
// the congestion grid

/// A net's share of the grid: its box, the cells it touches, its density.
#[derive(Clone, Copy, Default)]
struct Cover {
    i0: u32,
    i1: u32,
    j0: u32,
    j1: u32,
    b: R4,
    s: f64,
}

/// What every cell carries and can carry, in whole numbers (`FP`), and by
/// blocks of `BL` x `BL` cells how near the fullest cell is to overflowing
/// (`peak`, past it when above 0) and the overflow squared (`sq`).
#[derive(Clone)]
struct Grid {
    nx: usize,
    ny: usize,
    x0: f64,
    y0: f64,
    cell: f64,
    pitch: f64,
    nl: usize,
    bw: usize,
    bh: usize,
    /// mm of track asked for, what the layers' pads take, what is left
    d: Vec<i32>,
    u: Vec<i32>,
    k: Vec<i32>,
    peak: Vec<i32>,
    sq: Vec<f64>,
    sum: f64,
}

impl Grid {
    fn new(g: &(f64, f64, f64, usize, usize, f64, usize)) -> Grid {
        let (x0, y0, cell, nx, ny, pitch, nl) = *g;
        let (bw, bh) = (nx.div_ceil(BL), ny.div_ceil(BL));
        Grid {
            nx,
            ny,
            x0,
            y0,
            cell,
            pitch,
            nl,
            bw,
            bh,
            d: vec![0; nx * ny],
            u: vec![0; nx * ny * nl],
            k: vec![0; nx * ny],
            peak: vec![0; bw * bh],
            sq: vec![0.0; bw * bh],
            sum: 0.0,
        }
    }

    /// The cells box `b` touches, with density `s`; None outside the grid.
    fn cover(&self, b: R4, s: f64) -> Option<Cover> {
        let f = |v: f64, o: f64, n: usize, up: f64| (((v - o) / self.cell).floor() + up).clamp(0.0, n as f64) as u32;
        let c = Cover {
            i0: f(b[1], self.y0, self.ny, 0.0),
            i1: f(b[3], self.y0, self.ny, 1.0),
            j0: f(b[0], self.x0, self.nx, 0.0),
            j1: f(b[2], self.x0, self.nx, 1.0),
            b,
            s,
        };
        if c.i1 <= c.i0 || c.j1 <= c.j0 {
            None
        } else {
            Some(c)
        }
    }

    /// Each row's share of `c`'s box times its density, then each column's,
    /// added to `f`.
    fn spread(&self, c: &Cover, f: &mut Vec<f32>) {
        let one = |k: u32, o: f64, lo: f64, hi: f64| {
            let a = o + self.cell * k as f64;
            ((a + self.cell).min(hi) - a.max(lo)).max(0.0)
        };
        f.extend((c.i0..c.i1).map(|i| (one(i, self.y0, c.b[1], c.b[3]) * c.s * FP) as f32));
        f.extend((c.j0..c.j1).map(|j| one(j, self.x0, c.b[0], c.b[2]) as f32));
    }

    /// The most `c` puts in one cell.
    fn most(&self, c: &Cover) -> i32 {
        let w = (c.b[2] - c.b[0]).min(self.cell);
        let h = (c.b[3] - c.b[1]).min(self.cell);
        (w * h * c.s * FP) as i32 + 1
    }

    /// What is left of a cell with its pads' copper `u` on each layer.
    #[inline]
    fn room(&self, used: impl Iterator<Item = i32>) -> i32 {
        let cell = (self.cell * self.cell * FP) as i32;
        let left: i64 = used.map(|u| (cell - u).max(0) as i64).sum();
        (left as f64 / self.pitch) as i32
    }

    /// By how much each cell of block `b` is past what it can carry, below 0
    /// where it is not; the cells past the board's edge far below.
    #[inline]
    fn past(&self, b: usize) -> [i32; BL * BL] {
        let mut o = [i32::MIN / 2; BL * BL];
        let (bi, j0) = (b / self.bw, (b % self.bw) * BL);
        let w = BL.min(self.nx - j0);
        for (i, o) in o.chunks_exact_mut(BL).enumerate().take(self.ny - bi * BL) {
            let row = (bi * BL + i) * self.nx + j0;
            for ((o, d), k) in o.iter_mut().zip(&self.d[row..row + w]).zip(&self.k[row..row + w]) {
                *o = d - k;
            }
        }
        o
    }

    /// Block `b`'s peak and overflow squared, from its cells.
    fn block(&mut self, b: usize) {
        let o = self.past(b);
        let was = self.sq[b];
        self.peak[b] = o.iter().fold(i32::MIN, |m, &v| m.max(v));
        self.sq[b] = squared(&o);
        self.sum += self.sq[b] - was;
    }
}

/// The overflow squared of a block's cells, `o` past what each can carry.
#[inline]
fn squared(o: &[i32; BL * BL]) -> f64 {
    let mut s = [0.0f32; BL];
    for o in o.chunks_exact(BL) {
        for (s, &v) in s.iter_mut().zip(o) {
            let v = v.max(0) as f32;
            *s += v * v;
        }
    }
    s.iter().sum::<f32>() as f64 / (FP * FP)
}

// ---------------------------------------------------------------------------
// one arrangement

/// Boxes side by side, so that the ones a box meets are found many at a time. In
/// single precision, and each held a hair wider than it is: what is found
/// here is judged again by the exact boxes.
#[derive(Clone, Default)]
struct Boxes([Vec<f32>; 4]);

const HAIR: f32 = 1e-4;

impl Boxes {
    fn new(n: usize) -> Boxes {
        let far = f32::INFINITY;
        Boxes([vec![far; n], vec![far; n], vec![-far; n], vec![-far; n]])
    }

    #[inline]
    fn set(&mut self, i: usize, b: &R4) {
        self.0[0][i] = b[0] as f32 - HAIR;
        self.0[1][i] = b[1] as f32 - HAIR;
        self.0[2][i] = b[2] as f32 + HAIR;
        self.0[3][i] = b[3] as f32 + HAIR;
    }

    /// No boxes, and room for `n`.
    fn empty(&mut self, n: usize) {
        for v in &mut self.0 {
            v.clear();
            v.resize(n, 0.0);
        }
    }

    /// The place of each box that meets `q`, in order.
    #[inline]
    fn near(&self, q: &R4, mut hit: impl FnMut(usize)) {
        const L: usize = 16;
        let q = [q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32];
        let [x0, y0, x1, y1] = &self.0;
        let n = x0.len();
        let on = |i: usize| (x0[i] <= q[2]) & (q[0] <= x1[i]) & (y0[i] <= q[3]) & (q[1] <= y1[i]);
        let mut i = 0;
        for (((a, b), c), d) in x0.chunks_exact(L).zip(y0.chunks_exact(L)).zip(x1.chunks_exact(L)).zip(y1.chunks_exact(L)) {
            let mut m = [0u32; L];
            for l in 0..L {
                m[l] = ((a[l] <= q[2]) & (q[0] <= c[l]) & (b[l] <= q[3]) & (q[1] <= d[l])) as u32;
            }
            if m.iter().fold(0, |u, v| u | v) != 0 {
                for (l, &v) in m.iter().enumerate() {
                    if v != 0 {
                        hit(i + l);
                    }
                }
            }
            i += L;
        }
        for j in i..n {
            if on(j) {
                hit(j);
            }
        }
    }
}

/// What a weighed move would leave behind, kept only if it is taken.
#[derive(Clone, Default)]
struct Pending {
    /// the touched nets -- those that take part in crossings first, the small
    /// ones first -- with the least each can cost after the move, its new length
    /// and box, and its edges, one net's after the other, as the pads they join
    nets: Vec<u32>,
    least: Vec<f64>,
    len: Vec<f64>,
    bx: Vec<R4>,
    from: Vec<usize>,
    e: Vec<R4>,
    ep: Vec<[u32; 2]>,
    es: Boxes,
    claims: Vec<(u32, f64, f64)>,
    groups: Vec<(u32, f64)>,
    hints: Vec<(u32, f64, [u32; 2])>,
    clusters: Vec<Matched>,
    templates: Vec<(u32, f64)>,
    limits: Vec<(u32, f64)>,
    pairs: Vec<Vec<f64>>,
    /// the pairs the heights have a say in, and what they said
    judged: Vec<(u32, u32, Option<(bool, f64)>)>,
    /// each mover's charge for a rule area's band
    bands: Vec<f64>,
}

/// A decap cluster's caps at their sites: each cap's distance to each site, the
/// least of each cap's, the site it is matched to, and what it all costs.
#[derive(Clone, Default)]
struct Matched {
    which: u32,
    far: Vec<f64>,
    low: Vec<f64>,
    site: Vec<u32>,
    cost: f64,
    /// the matching with its prices, and the caps to be matched anew
    plan: Plan,
    anew: Vec<u32>,
}

/// Caps matched to places at the least total distance, with the prices that
/// prove it: every site is a place for one cap, and for a second, `dearer`
/// further off, and so on for as many as there are caps; the places left over
/// are held by caps that are not there, at no distance.
#[derive(Clone, Default)]
struct Plan {
    cap: Vec<f64>,
    place: Vec<f64>,
    held: Vec<u32>,
    low: Vec<f64>,
    way: Vec<u32>,
    seen: Vec<bool>,
}

impl Plan {
    /// Cap `i` (from 0) matched, by the shortest way through the places the
    /// others hold (Kuhn and Munkres with prices). Every other cap of the `n`
    /// holds a place, or is yet to come.
    fn admit(&mut self, i: usize, n: usize, cost: impl Fn(usize, usize) -> f64) {
        self.low.clear();
        self.low.resize(n + 1, INF);
        self.way.clear();
        self.way.resize(n + 1, 0);
        self.seen.clear();
        self.seen.resize(n + 1, false);
        self.held[0] = i as u32 + 1;
        let mut j0 = 0;
        loop {
            self.seen[j0] = true;
            let (i0, mut least, mut j1) = (self.held[j0] as usize, INF, 0);
            for j in 1..=n {
                if !self.seen[j] {
                    let c = cost(i0 - 1, j - 1) - self.cap[i0] - self.place[j];
                    if c < self.low[j] {
                        self.low[j] = c;
                        self.way[j] = j0 as u32;
                    }
                    if self.low[j] < least {
                        least = self.low[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=n {
                if self.seen[j] {
                    self.cap[self.held[j] as usize] += least;
                    self.place[j] -= least;
                } else {
                    self.low[j] -= least;
                }
            }
            j0 = j1;
            if self.held[j0] == 0 {
                break;
            }
        }
        while j0 != 0 {
            let j1 = self.way[j0] as usize;
            self.held[j0] = self.held[j1];
            j0 = j1;
        }
    }
}

#[derive(Clone, Default)]
struct Scratch {
    /// a tree's points, how near the tree each is, and where
    xs: Vec<f32>,
    ys: Vec<f32>,
    pad: Vec<u32>,
    to: Vec<u32>,
    low: Vec<f32>,
    from: Vec<u32>,
    best: Vec<f64>,
    order: Vec<(f64, f64, u32)>,
    rects: Vec<R4>,
    /// the congestion's: shares' rows and columns, the move's new shares, the
    /// blocks it touches and the ones it can overfill, its pads per layer
    parts: Vec<f32>,
    shares: Vec<(Cover, i32, u32, usize)>,
    fresh: Vec<Option<Cover>>,
    blocks: Vec<u32>,
    hot: Vec<u32>,
    used: Vec<i32>,
    local: Vec<(u8, usize)>,
    gain: Vec<i64>,
    stamp: Vec<u32>,
    tick: u32,
}

/// The sums of `Live::totals`, unweighted but for the claims' own weights.
#[derive(Default, Clone)]
pub struct Totals {
    pub wire: f64,
    pub crossings: u64,
    pub claims: f64,
    pub claim_limits: f64,
    pub decaps: f64,
    pub templates: f64,
    pub groups: Vec<f64>,
    pub hints: Vec<f64>,
    pub halo: f64,
    pub congestion: f64,
    pub pad_hits: u64,
    pub limits: f64,
    pub keep: f64,
    pub cost: f64,
}

#[derive(Clone)]
pub struct Live {
    pub pose: Vec<Pose>,
    /// each part's courtyard, grown by half the clearance, and all it can
    /// overlap anything in
    court: Vec<R4>,
    grown: Vec<R4>,
    reach: Vec<R4>,
    reaches: Boxes,
    /// each pad's place, its obstacle, and per part the box of its obstacles
    px: Vec<f64>,
    py: Vec<f64>,
    row: Vec<R4>,
    rows: Boxes,
    hull: Vec<R4>,
    /// per net its tree's length and box; the edges of those that take part in
    /// crossings, in a stretch of the list for each net, with the pads they
    /// join; and per pad the length of the edges at it, one within a part
    /// halved between its two ends
    len: Vec<f64>,
    bx: Vec<R4>,
    e: Vec<R4>,
    es: Boxes,
    ep: Vec<[u32; 2]>,
    en: Vec<u32>,
    hang: Vec<f64>,
    /// crossings net x net, and each net's; pads in the way net x part, each
    /// net's and each part's
    xc: Vec<u16>,
    xt: Vec<i64>,
    ph: Vec<u16>,
    pn: Vec<i64>,
    pp: Vec<i64>,
    group: Vec<f64>,
    hint: Vec<(f64, [u32; 2])>,
    claim: Vec<(f64, f64)>,
    cluster: Vec<Matched>,
    template: Vec<f64>,
    limit: Vec<f64>,
    pair: Vec<Vec<f64>>,
    /// what Python said of the parts where they stand: the pairs the heights
    /// judge, each part's charge for a rule area's band
    judged: Vec<(u32, u32, Option<(bool, f64)>)>,
    band: Vec<f64>,
    grid: Grid,
    nb: Vec<Option<Cover>>,
    // the move being weighed: its parts, where they stood, the nets on them
    // (their place among the move's, from 1)
    mine: Vec<u32>,
    was: Vec<Pose>,
    moving: Vec<bool>,
    touched: Vec<u32>,
    pend: Pending,
    s: Scratch,
}

pub struct Weighed {
    pub kept: bool,
    pub cost: f64,
    pub over: f64,
}

#[inline]
fn snap(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

impl Live {
    pub fn new(b: &Board, poses: &[Pose]) -> Live {
        let (n, m, s, p) = (b.parts.len(), b.nets.len(), b.signals, b.pad_net.len());
        let mut v = Live {
            pose: poses.to_vec(),
            court: vec![NOWHERE; n],
            grown: vec![NOWHERE; n],
            reach: vec![NOWHERE; n],
            reaches: Boxes::new(n),
            px: vec![0.0; p],
            py: vec![0.0; p],
            row: vec![NOWHERE; p],
            rows: Boxes::new(p),
            hull: vec![NOWHERE; n],
            len: vec![0.0; m],
            bx: vec![NOWHERE; m],
            e: vec![NOWHERE; b.edges],
            es: Boxes::new(b.edges),
            ep: vec![[NONE; 2]; b.edges],
            en: vec![0; s],
            hang: vec![0.0; p],
            xc: vec![0; s * s],
            xt: vec![0; s],
            ph: vec![0; s * n],
            pn: vec![0; s],
            pp: vec![0; n],
            group: vec![0.0; b.groups.len()],
            hint: vec![(0.0, [0; 2]); b.hints.len()],
            claim: vec![(0.0, 0.0); b.claims.len()],
            cluster: vec![Matched::default(); b.clusters.len()],
            template: vec![0.0; b.templates.len()],
            limit: vec![0.0; b.limits.len()],
            pair: b.limits.iter().map(|l| vec![INF; l.members.len()]).collect(),
            judged: vec![],
            band: vec![0.0; n],
            grid: Grid::new(&b.grid),
            nb: vec![None; m],
            mine: vec![],
            was: vec![],
            moving: vec![false; n],
            touched: vec![0; m],
            pend: Pending::default(),
            s: Scratch::default(),
        };
        let blocks = v.grid.bw * v.grid.bh;
        v.s.gain = vec![0; blocks];
        v.s.stamp = vec![0; blocks];
        v.rebuild(b);
        v
    }

    // -- where things are ----------------------------------------------------
    /// Part `r` at `p`: its boxes, for the overlap.
    #[inline]
    fn put(&mut self, b: &Board, r: usize, p: Pose) {
        let t = b.tab(r, p.a);
        self.pose[r] = p;
        self.court[r] = at(&t.rect, p.x, p.y);
        self.grown[r] = grow(&self.court[r], b.half);
        self.reach[r] = if b.parts[r].plain { self.grown[r] } else { grow(&at(&t.wide, p.x, p.y), b.half) };
        self.reaches.set(r, &self.reach[r]);
    }

    /// Part `r`'s pads where it now stands.
    #[inline]
    fn put_pads(&mut self, b: &Board, r: usize) {
        let p = self.pose[r];
        let t = b.tab(r, p.a);
        let g0 = b.parts[r].pad0;
        let mut h = NOWHERE;
        for (k, (o, w)) in t.pads.iter().zip(&t.rows).enumerate() {
            let (x, y) = (snap(p.x + o[0]), snap(p.y + o[1]));
            self.px[g0 + k] = x;
            self.py[g0 + k] = y;
            let q = at(w, x, y);
            h = hull(&h, &q);
            self.row[g0 + k] = q;
            self.rows.set(g0 + k, &q);
        }
        self.hull[r] = h;
    }

    #[inline]
    pub fn court(&self, r: usize) -> R4 {
        self.court[r]
    }

    #[inline]
    pub fn grown(&self, r: usize) -> R4 {
        self.grown[r]
    }

    /// Part `r`'s pad `k`.
    #[inline]
    pub fn pad(&self, b: &Board, r: usize, k: usize) -> [f64; 2] {
        let g = b.parts[r].pad0 + k;
        [self.px[g], self.py[g]]
    }

    /// (place, part) of every pad on net `m`.
    pub fn net_pads<'a>(&'a self, b: &'a Board, m: usize) -> impl Iterator<Item = (f64, f64, usize)> + 'a {
        b.nets[m].pads.iter().map(move |&g| (self.px[g as usize], self.py[g as usize], b.pad_part[g as usize] as usize))
    }

    /// The site cap `i` of cluster `c` is matched to.
    pub fn site(&self, c: usize, i: usize) -> usize {
        self.cluster[c].site[i] as usize
    }

    /// Every sum from the poses alone.
    pub fn rebuild(&mut self, b: &Board) {
        for r in 0..b.parts.len() {
            let p = self.pose[r];
            self.put(b, r, p);
            self.put_pads(b, r);
        }
        let mut pend = std::mem::take(&mut self.pend);
        for m in 0..b.nets.len() {
            pend.e.clear();
            pend.ep.clear();
            let (l, bx) = self.tree(b, m, &mut pend.e, &mut pend.ep);
            self.len[m] = l;
            self.bx[m] = bx;
            self.lay(b, m, &pend.e, &pend.ep);
        }
        self.pend = pend;
        self.xc.fill(0);
        self.xt.fill(0);
        self.ph.fill(0);
        self.pn.fill(0);
        self.pp.fill(0);
        for m in 0..b.signals {
            self.count_crossings(b, m);
            self.touched[m] = 1; // counted with the nets after it
            self.count_pads(b, m);
        }
        self.touched.fill(0);
        for g in 0..b.groups.len() {
            self.group[g] = self.gap_tree(b, g);
        }
        for h in 0..b.hints.len() {
            self.hint[h] = self.hint_full(b, h, None);
        }
        for c in 0..b.claims.len() {
            self.claim[c] = (self.claim_cost(b, c), self.claim_over(b, c));
        }
        for c in 0..b.clusters.len() {
            let mut m = std::mem::take(&mut self.cluster[c]);
            m.which = c as u32;
            self.cluster_far(b, &mut m, true);
            self.cluster_cost(b, &mut m);
            self.cluster[c] = m;
        }
        for t in 0..b.templates.len() {
            self.template[t] = self.template_cost(b, t);
        }
        for l in 0..b.limits.len() {
            for m in 0..b.limits[l].members.len() {
                self.pair[l][m] = self.limit_pair(b, l, m);
            }
            self.limit[l] = self.limit_value(b, l, &self.pair[l]);
        }
        let all: Vec<u32> = (0..b.parts.len() as u32).collect();
        self.moving.fill(true);
        let mut judged = vec![];
        self.each_pair(&all, |p, q| {
            if b.judged(p, q) {
                judged.push((p as u32, q as u32, self.heights(b, p, q)));
            }
        });
        self.moving.fill(false);
        self.judged = judged;
        for r in 0..b.parts.len() {
            self.band[r] = self.banded(b, r);
        }
        self.fill_grid(b);
    }

    // -- overlap --------------------------------------------------------------
    /// What the heights say of a pair with a part with room under it: (one fits
    /// under the other, mm2 their bodies share under a raised one).
    fn heights(&self, b: &Board, p: usize, q: usize) -> Option<(bool, f64)> {
        let ask = b.ask.heights.as_ref()?;
        let (u, v) = (self.pose[p], self.pose[q]);
        let (ua, va) = (b.turns[u.a as usize], b.turns[v.a as usize]);
        Python::attach(|py| {
            let got = ask.call1(py, (p, u.x, u.y, ua, q, v.x, v.y, va)).and_then(|o| o.extract(py));
            got.unwrap_or_else(|e| {
                e.print(py);
                panic!("the heights of two parts could not be asked")
            })
        })
    }

    /// What part `r` is charged for reaching into a rule area's band, mm2.
    fn banded(&self, b: &Board, r: usize) -> f64 {
        let Some(ask) = b.ask.band.as_ref().filter(|_| b.parts[r].banded) else { return 0.0 };
        let (p, c) = (self.pose[r], self.court[r]);
        let past: f64 = Python::attach(|py| {
            let got = ask.call1(py, (r, p.x, p.y, b.turns[p.a as usize])).and_then(|o| o.extract(py));
            got.unwrap_or_else(|e| {
                e.print(py);
                panic!("a rule area's band could not be asked")
            })
        });
        if past > 0.0 {
            (past * (c[2] - c[0] + c[3] - c[1])).max(b.least)
        } else {
            0.0
        }
    }

    /// Two drilled or opposite parts: on each face they share, what each
    /// presents there, the larger face's area.
    fn far_area(&self, b: &Board, p: usize, q: usize) -> f64 {
        let (pp, pq) = (self.pose[p], self.pose[q]);
        let (tp, tq) = (b.tab(p, pp.a), b.tab(q, pq.a));
        let mut worst = 0.0f64;
        for f in 0..2u8 {
            if b.parts[p].sides & b.parts[q].sides & (1 << f) == 0 {
                continue;
            }
            let (ps, qs) = (tp.on(b.parts[p].side == f), tq.on(b.parts[q].side == f));
            let mut v = 0.0;
            for c in ps {
                let c = grow(&at(c, pp.x, pp.y), b.half);
                for d in qs {
                    v += lap(&c, &grow(&at(d, pq.x, pq.y), b.half));
                }
            }
            worst = worst.max(v);
        }
        worst
    }

    /// A pair with a courtyard of several boxes: box by box, never more than
    /// the whole boxes share.
    fn box_area(&self, b: &Board, p: usize, q: usize, whole: f64) -> f64 {
        let (pp, pq) = (self.pose[p], self.pose[q]);
        let (tp, tq) = (b.tab(p, pp.a), b.tab(q, pq.a));
        let mut v = 0.0;
        for c in tp.on(true) {
            let c = grow(&at(c, pp.x, pp.y), b.half);
            for d in tq.on(true) {
                v += lap(&c, &grow(&at(d, pq.x, pq.y), b.half));
            }
        }
        v.min(whole)
    }

    /// What of part `q` lies under part `p`'s body where `p`'s courtyard keeps
    /// nothing off it. Under a part with room there the heights speak for all but
    /// what has to be reached from above.
    fn under(&self, b: &Board, p: usize, q: usize) -> f64 {
        let (s, t) = (&b.parts[p], &b.parts[q]);
        if !s.roofed || t.open & (1 << s.side) == 0 || (s.cover && !t.probe) {
            return 0.0;
        }
        let (u, v) = (self.pose[p], self.pose[q]);
        let Some(k) = b.tab(q, v.a).solid.map(|k| at(&k, v.x, v.y)) else { return 0.0 };
        b.tab(p, u.a).roof.iter().map(|c| lap(&k, &at(c, u.x, u.y))).sum()
    }

    /// The overlap two parts are charged, mm2, `said` by the heights of them
    /// (seats, heights, leads, shaped courtyards: `compiled.Compiled`).
    fn pair(&self, b: &Board, p: usize, q: usize, said: Option<(bool, f64)>) -> f64 {
        let (s, t) = (&b.parts[p], &b.parts[q]);
        if s.plain && t.plain {
            return if s.faces & t.faces != 0 { lap(&self.grown[p], &self.grown[q]) } else { 0.0 };
        }
        let mut v = self.under(b, p, q) + self.under(b, q, p);
        if let Some((cleared, over)) = said {
            v += over;
            if cleared {
                return v;
            }
        }
        if s.faces & t.faces == 0 {
            return v;
        }
        if (s.seated && !t.movable) || (t.seated && !s.movable) {
            return v; // a seat's stretches keep it clear of what is fixed
        }
        let less = if s.seated && t.seated { b.clearance - b.seat_gap } else { 0.0 };
        if less == 0.0 && s.far && t.far && s.side != t.side && (s.drilled || t.drilled) {
            return v + self.far_area(b, p, q);
        }
        let (g, h) = (&self.grown[p], &self.grown[q]);
        let ox = g[2].min(h[2]) - g[0].max(h[0]) - less;
        let oy = g[3].min(h[3]) - g[1].max(h[1]) - less;
        if ox <= 0.0 || oy <= 0.0 {
            return v;
        }
        if (s.shaped || t.shaped) && less == 0.0 && !(s.cover || t.cover) {
            return v + self.box_area(b, p, q, ox * oy);
        }
        v + ox * oy
    }

    /// What part `r` is charged for where it stands by itself, a rule area's
    /// band apart: off the board, in what the intent keeps it out of.
    fn alone(&self, b: &Board, r: usize) -> f64 {
        let s = &b.parts[r];
        let c = self.court[r];
        let (w, h) = (c[2] - c[0], c[3] - c[1]);
        let mut v = 0.0;
        if !s.seated {
            let i = &b.inner;
            v = h * ((i[0] - c[0]).max(0.0) + (c[2] - i[2]).max(0.0))
                + w * ((i[1] - c[1]).max(0.0) + (c[3] - i[3]).max(0.0));
            if let Some(g) = &b.gate {
                if !g.plain(&c) {
                    let a = g.outside(&c, &s.rings);
                    if a > BOARD_TOL {
                        v += (a * (w + h)).max(b.least);
                    }
                }
            }
        }
        if !s.intent.is_empty() {
            let p = self.pose[r];
            let t = b.tab(r, p.a);
            let g = at(&t.grade, p.x, p.y);
            let far = t.far.iter().map(|f| at(f, p.x, p.y));
            for &(kind, z, most, centre) in &s.intent {
                let (a, k) = match kind {
                    0 => {
                        let hit = lap(&g, &z).max(far.clone().map(|f| lap(&f, &z)).sum());
                        (if hit > EPS { hit } else { 0.0 }, 1.0)
                    }
                    1 => {
                        let on =
                            |q: &R4| (z[0].max(q[0]).min(q[2]) - z[0]).hypot(z[1].max(q[1]).min(q[3]) - z[1]) < z[2];
                        (if on(&g) || far.clone().any(|f| on(&f)) { 1.0 } else { 0.0 }, 1.0)
                    }
                    2 => (lap(&g, &z), 1.0),
                    _ => {
                        let q = if centre {
                            let (x, y) = ((g[0] + g[2]) / 2.0, (g[1] + g[3]) / 2.0);
                            [x, y, x, y]
                        } else {
                            g
                        };
                        ((z[0] - q[0]).max(z[1] - q[1]).max(q[2] - z[2]).max(q[3] - z[3]).max(0.0), w + h)
                    }
                };
                v += (a - most).max(0.0) * k;
            }
        }
        v
    }

    /// The pin frames' pairs with a part of `mine`: a courtyard over their
    /// holes or their own drawn courtyard, pads over their pads' copper.
    fn pins(&self, b: &Board, mine: &[u32]) -> f64 {
        let mut v = 0.0;
        for &f in &b.frames {
            let p = self.pose[f as usize];
            let t = b.tab(f as usize, p.a);
            let Some(h) = t.frame.map(|q| at(&q, p.x, p.y)) else { continue };
            let n = if self.moving[f as usize] { b.parts.len() } else { mine.len() };
            for k in 0..n {
                let q = if self.moving[f as usize] { k } else { mine[k] as usize };
                let s = &b.parts[q];
                if q == f as usize || (s.container && !s.fence) {
                    continue;
                }
                let o = self.pose[q];
                let c = self.court[q];
                if c[2] <= h[0] || h[2] <= c[0] || c[3] <= h[1] || h[3] <= c[1] {
                    continue;
                }
                v += t.holes.iter().map(|q| lap(&c, &at(q, p.x, p.y))).sum::<f64>();
                v += t.court.iter().filter(|q| q.1 & s.sides != 0).map(|q| lap(&c, &at(&q.0, p.x, p.y))).sum::<f64>();
                if let Some(k) = b.tab(q, o.a).padbox.map(|q| at(&q, o.x, o.y)) {
                    v += t.pins.iter().filter(|q| q.1 & s.sides != 0).map(|q| lap(&k, &at(&q.0, p.x, p.y))).sum::<f64>();
                }
            }
        }
        v
    }

    /// Each pair with a part of `mine` (marked `moving`) whose reaches meet,
    /// once.
    #[inline]
    fn each_pair(&self, mine: &[u32], mut f: impl FnMut(usize, usize)) {
        for &p in mine {
            let p = p as usize;
            self.reaches.near(&self.reach[p], |q| {
                if q != p && !(self.moving[q] && q < p) {
                    f(p, q);
                }
            });
        }
    }

    /// The overlap (mm2) of every pair with a part of `mine`, each once, and
    /// what those parts are charged by themselves, as far as it is known here:
    /// the pairs the heights have a say in go into `judged`, and a rule area's
    /// band is left out. None of the rest can be below nothing.
    fn overlap_least(&self, b: &Board, mine: &[u32], judged: &mut Vec<(u32, u32, Option<(bool, f64)>)>) -> f64 {
        let mut v: f64 = mine.iter().map(|&r| self.alone(b, r as usize)).sum();
        judged.clear();
        self.each_pair(mine, |p, q| {
            if b.judged(p, q) {
                judged.push((p as u32, q as u32, None));
            } else {
                v += self.pair(b, p, q, None);
            }
        });
        if !b.frames.is_empty() {
            v += self.pins(b, mine);
        }
        v
    }

    /// ... and the rest of it, asked of Python: the heights' answers into
    /// `judged`, each part's band into `bands`.
    fn overlap_rest(
        &self,
        b: &Board,
        mine: &[u32],
        judged: &mut [(u32, u32, Option<(bool, f64)>)],
        bands: &mut Vec<f64>,
    ) -> f64 {
        let mut v = 0.0;
        for q in judged.iter_mut() {
            q.2 = self.heights(b, q.0 as usize, q.1 as usize);
            v += self.pair(b, q.0 as usize, q.1 as usize, q.2);
        }
        bands.clear();
        bands.extend(mine.iter().map(|&r| self.banded(b, r as usize)));
        v + bands.iter().sum::<f64>()
    }

    /// The overlap where the parts stand, from what Python said of them there.
    fn overlap_was(&self, b: &Board, mine: &[u32], judged: &mut Vec<(u32, u32, Option<(bool, f64)>)>) -> f64 {
        let mut v = self.overlap_least(b, mine, judged);
        for &(p, q, _) in judged.iter() {
            let said = self.judged.iter().find(|j| (j.0, j.1) == (p, q) || (j.0, j.1) == (q, p)).and_then(|j| j.2);
            v += self.pair(b, p as usize, q as usize, said);
        }
        v + mine.iter().map(|&r| self.band[r as usize]).sum::<f64>()
    }

    /// The overlap of any parts, at their present poses, all of it asked for.
    pub fn overlap(&mut self, b: &Board, mine: &[u32]) -> f64 {
        for &r in mine {
            self.moving[r as usize] = true;
        }
        let (mut judged, mut bands) = (vec![], vec![]);
        let v = self.overlap_least(b, mine, &mut judged);
        let v = v + self.overlap_rest(b, mine, &mut judged, &mut bands);
        for &r in mine {
            self.moving[r as usize] = false;
        }
        v
    }

    /// The overlap part `r` alone would have at `p`: as far as it is known
    /// here, and whether Python has a say in the rest.
    pub fn overlap_at(&mut self, b: &Board, r: usize, p: Pose) -> (f64, bool) {
        let was = self.pose[r];
        self.put(b, r, p);
        let mut judged = std::mem::take(&mut self.pend.judged);
        let v = self.overlap_least(b, &[r as u32], &mut judged);
        let open = !judged.is_empty() || (b.parts[r].banded && b.ask.band.is_some());
        self.pend.judged = judged;
        self.put(b, r, was);
        (v, open)
    }

    /// ... and all of it.
    pub fn overlap_whole(&mut self, b: &Board, r: usize, p: Pose) -> f64 {
        let was = self.pose[r];
        self.put(b, r, p);
        let v = self.overlap(b, &[r as u32]);
        self.put(b, r, was);
        v
    }

    /// The parts whose boxes meet part `r`'s, grown, at `p` on a face r has, and
    /// that r would be charged for there.
    pub fn hits(&mut self, b: &Board, r: usize, p: Pose) -> Vec<u32> {
        let was = self.pose[r];
        self.put(b, r, p);
        let g = self.grown[r];
        let out = (0..b.parts.len())
            .filter(|&q| {
                let (s, t) = (&b.parts[r], &b.parts[q]);
                // a seated part's pairs are its seat's: still in the way
                q != r
                    && s.faces & t.faces != 0
                    && (lap(&g, &self.grown[q]) > 0.0 || self.under(b, r, q) + self.under(b, q, r) > 0.0)
                    && (s.seated
                        || t.seated
                        || self.pair(b, r, q, if b.judged(r, q) { self.heights(b, r, q) } else { None }) > 0.0)
            })
            .map(|q| q as u32)
            .collect();
        self.put(b, r, was);
        out
    }

    /// Where part `r` stands for a moment, without its pads: for a shove.
    pub fn stand(&mut self, b: &Board, r: usize, p: Pose) {
        self.put(b, r, p);
    }

    // -- trees ----------------------------------------------------------------
    /// Net `m`'s tree at the pads' present places: its length and box, its edges
    /// as the pads they join added to `ep`, and, for a net that takes part in
    /// crossings, as they lie to `e`.
    fn tree(&mut self, b: &Board, m: usize, e: &mut Vec<R4>, ep: &mut Vec<[u32; 2]>) -> (f64, R4) {
        let net = &b.nets[m];
        let k = net.pads.len();
        if k < 2 || !(net.w > 0.0 || net.cong) {
            return (0.0, NOWHERE);
        }
        let (x, y) = (&self.px, &self.py);
        if k == 2 {
            let (g, h) = (net.pads[0] as usize, net.pads[1] as usize);
            let s = [x[g], y[g], x[h], y[h]];
            if s[0] == s[2] && s[1] == s[3] {
                return (0.0, NOWHERE);
            }
            ep.push([g as u32, h as u32]);
            if net.signal {
                e.push(s);
            }
            return ((s[0] - s[2]).abs() + (s[1] - s[3]).abs(), seg_box(&s));
        }
        let s = &mut self.s;
        if !net.signal {
            return rail_tree(net, x, y, s, ep);
        }
        // Prim from the first point in reading order, the first of equal keys
        s.order.clear();
        s.order.extend(net.pads.iter().map(|&g| (x[g as usize], y[g as usize], g)));
        s.order.sort_by(|p, q| (p.0, p.1).partial_cmp(&(q.0, q.1)).unwrap_or(std::cmp::Ordering::Equal));
        s.order.dedup_by(|q, p| q.0 == p.0 && q.1 == p.1);
        let k = s.order.len();
        if k < 2 {
            return (0.0, NOWHERE);
        }
        let mut bx = NOWHERE;
        for p in &s.order {
            bx = [bx[0].min(p.0), bx[1].min(p.1), bx[2].max(p.0), bx[3].max(p.1)];
        }
        let o = &s.order;
        s.best.clear();
        s.best.extend(o.iter().map(|p| (o[0].0 - p.0).abs() + (o[0].1 - p.1).abs()));
        s.from.clear();
        s.from.resize(k, 0);
        s.best[0] = -1.0; // below nothing: in the tree
        let mut total = 0.0;
        for _ in 1..k {
            let (mut j, mut d) = (usize::MAX, INF);
            for (i, &v) in s.best.iter().enumerate() {
                if v >= 0.0 && v < d {
                    d = v;
                    j = i;
                }
            }
            s.best[j] = -1.0;
            total += d;
            let (f, t) = (o[s.from[j] as usize], o[j]);
            e.push([f.0, f.1, t.0, t.1]);
            ep.push([f.2, t.2]);
            for i in 0..k {
                let v = (t.0 - o[i].0).abs() + (t.1 - o[i].1).abs();
                if v < s.best[i] {
                    s.best[i] = v;
                    s.from[i] = j as u32;
                }
            }
        }
        (total, bx)
    }

    /// Net `m`'s edges into its stretch of the list, and their lengths to the
    /// pads they join.
    fn lay(&mut self, b: &Board, m: usize, e: &[R4], ep: &[[u32; 2]]) {
        for &g in &b.nets[m].pads {
            self.hang[g as usize] = 0.0;
        }
        for &[g, h] in ep {
            let (g, h) = (g as usize, h as usize);
            let l = (self.px[g] - self.px[h]).abs() + (self.py[g] - self.py[h]).abs();
            let l = if b.pad_part[g] == b.pad_part[h] { l / 2.0 } else { l };
            self.hang[g] += l;
            self.hang[h] += l;
        }
        if m >= b.signals {
            return;
        }
        let at = b.nets[m].slot;
        for (k, (s, o)) in e.iter().zip(ep).enumerate() {
            self.e[at + k] = *s;
            self.es.set(at + k, &seg_box(s));
            self.ep[at + k] = *o;
        }
        for k in e.len()..self.en[m] as usize {
            self.es.set(at + k, &NOWHERE);
        }
        self.en[m] = e.len() as u32;
    }

    #[inline]
    fn slots(&self, b: &Board, m: usize) -> std::ops::Range<usize> {
        let s = b.nets[m].slot;
        s..s + self.en[m] as usize
    }

    /// The other nets' edges edge `s` crosses, those of the nets `touched` left
    /// out: the net of each.
    #[inline]
    fn crossed(&self, b: &Board, s: &R4, mut f: impl FnMut(usize)) {
        let sb = seg_box(s);
        self.es.near(&sb, |i| {
            let o = b.edge_net[i] as usize;
            if self.touched[o] == 0 && meet(&sb, &seg_box(&self.e[i])) && crosses(s, &self.e[i]) {
                f(o);
            }
        });
    }

    /// Net `m`'s crossings with the nets not `touched` into the sums.
    fn count_crossings(&mut self, b: &Board, m: usize) {
        let n = b.signals;
        self.touched[m] += 1; // never with itself
        let mut c: Vec<usize> = vec![];
        for k in self.slots(b, m) {
            self.crossed(b, &self.e[k], |o| c.push(o));
        }
        self.touched[m] -= 1;
        for o in c {
            self.xc[m * n + o] += 1;
            self.xc[o * n + m] += 1;
            self.xt[m] += 1;
            self.xt[o] += 1;
        }
    }

    /// Edge `s` of net `m` between pads `ends` runs over pad `g`'s obstacle: its
    /// weight; nothing for its own net's pads and its two ends' parts'.
    #[inline]
    fn over_pad(&self, b: &Board, m: u32, s: &R4, sb: &R4, ends: &[u32; 2], g: usize) -> u32 {
        let r = b.pad_part[g];
        if b.pad_net[g] == m
            || b.pad_part[ends[0] as usize] == r
            || b.pad_part[ends[1] as usize] == r
            || !meet(sb, &self.row[g])
            || !touches(s, &self.row[g])
        {
            return 0;
        }
        b.pad_wt[g] as u32
    }

    /// Net `m`'s edges over every part's pads into the sums.
    fn count_pads(&mut self, b: &Board, m: usize) {
        let n = b.parts.len();
        for k in self.slots(b, m) {
            let (s, ends) = (self.e[k], self.ep[k]);
            let sb = seg_box(&s);
            let (ph, rows) = (&mut self.ph, &self.row);
            let (mut all, pp) = (0i64, &mut self.pp);
            self.rows.near(&sb, |g| {
                let r = b.pad_part[g];
                if b.pad_net[g] != m as u32
                    && b.pad_part[ends[0] as usize] != r
                    && b.pad_part[ends[1] as usize] != r
                    && meet(&sb, &rows[g])
                    && touches(&s, &rows[g])
                {
                    let w = b.pad_wt[g];
                    ph[m * n + r as usize] += w;
                    pp[r as usize] += w as i64;
                    all += w as i64;
                }
            });
            self.pn[m] += all;
        }
    }

    /// The edges of the nets not `touched` over part `r`'s pads: each one's net
    /// and weight.
    #[inline]
    fn over_part(&self, b: &Board, r: usize, mut f: impl FnMut(usize, u32)) {
        self.es.near(&self.hull[r], |i| {
            let o = b.edge_net[i];
            if self.touched[o as usize] == 0 {
                let (s, sb) = (&self.e[i], seg_box(&self.e[i]));
                let c: u32 = b.pads(r).map(|g| self.over_pad(b, o, s, &sb, &self.ep[i], g)).sum();
                if c > 0 {
                    f(o as usize, c);
                }
            }
        });
    }

    // -- groups, hints, claims ------------------------------------------------
    /// The spanning tree over group `g`'s courtyards, an edge the gap between
    /// two: nothing while they form one piece.
    fn gap_tree(&mut self, b: &Board, g: usize) -> f64 {
        let m = &b.groups[g];
        let s = &mut self.s;
        s.rects.clear();
        s.rects.extend(m.iter().map(|&r| self.court[r as usize]));
        let q = &mut s.rects;
        let mut k = q.len();
        if k < 2 {
            return 0.0;
        }
        // the last one in the tree is swapped out of the way each time
        let mut t = q.swap_remove(0);
        k -= 1;
        s.best.clear();
        s.best.resize(k, INF);
        let mut total = 0.0;
        while k > 0 {
            let (mut j, mut d) = (0, INF);
            for i in 0..k {
                let v = s.best[i].min(gap_l1(&t, &q[i]));
                s.best[i] = v;
                if v < d {
                    d = v;
                    j = i;
                }
            }
            total += d;
            t = q[j];
            k -= 1;
            q.swap(j, k);
            s.best.swap(j, k);
        }
        total
    }

    /// A part's rectangles for hint `h`: its named pads, else its courtyard.
    fn hint_gap(&self, b: &Board, h: &HintIn, p: usize, q: usize) -> f64 {
        if h.pads.is_empty() {
            return gap_l1(&self.court[p], &self.court[q]);
        }
        let of = |r: usize| -> Vec<R4> {
            let o = self.pose[r];
            for &(a, s) in &h.pads {
                if a == r && !b.shapes[s].at[o.a as usize].is_empty() {
                    return b.shapes[s].at[o.a as usize].iter().map(|q| at(q, o.x, o.y)).collect();
                }
            }
            vec![self.court[r]]
        };
        let (u, v) = (of(p), of(q));
        u.iter().flat_map(|x| v.iter().map(move |y| gap_l1(x, y))).fold(INF, f64::min)
    }

    fn edge_gap(&self, b: &Board, h: &HintIn, r: usize) -> f64 {
        let (q, i) = (&self.court[r], &b.inner);
        match h.edge {
            0 => q[1] - i[1],
            1 => i[3] - q[3],
            2 => q[0] - i[0],
            _ => i[2] - q[2],
        }
    }

    /// Hint `h`'s gap and the pair (or the part) it is at, from `seed`'s gap
    /// down.
    fn hint_full(&self, b: &Board, h: usize, seed: Option<[u32; 2]>) -> (f64, [u32; 2]) {
        let h = &b.hints[h];
        let mut best = (INF, [0, 0]);
        if h.kind == 3 {
            for &r in &h.a {
                let v = self.edge_gap(b, h, r);
                if v < best.0 {
                    best = (v, [r as u32; 2]);
                }
            }
            return best;
        }
        if let Some(w) = seed {
            best = (self.hint_gap(b, h, w[0] as usize, w[1] as usize), w);
        }
        for &p in &h.a {
            for &q in &h.b {
                if best.0 <= 0.0 {
                    return best; // no gap is below nothing
                }
                let v = self.hint_gap(b, h, p, q);
                if v < best.0 {
                    best = (v, [p as u32, q as u32]);
                }
            }
        }
        best
    }

    /// `hint_full` after the parts marked `moving` moved: the gap kept stands
    /// unless a part of its pair moved, and only a moved part's own pairs can
    /// lower it.
    fn hint_moved(&self, b: &Board, k: usize) -> (f64, [u32; 2]) {
        let h = &b.hints[k];
        let mut best = self.hint[k];
        if self.moving[best.1[0] as usize] || self.moving[best.1[1] as usize] {
            return self.hint_full(b, k, if h.kind == 3 { None } else { Some(best.1) });
        }
        if h.kind == 3 {
            for &r in h.a.iter().filter(|&&r| self.moving[r]) {
                let v = self.edge_gap(b, h, r);
                if v < best.0 {
                    best = (v, [r as u32; 2]);
                }
            }
            return best;
        }
        for &p in h.a.iter().filter(|&&r| self.moving[r]) {
            for &q in &h.b {
                let v = self.hint_gap(b, h, p, q);
                if v < best.0 {
                    best = (v, [p as u32, q as u32]);
                }
            }
        }
        for &q in h.b.iter().filter(|&&r| self.moving[r]) {
            for &p in h.a.iter().filter(|&&r| !self.moving[r]) {
                let v = self.hint_gap(b, h, p, q);
                if v < best.0 {
                    best = (v, [p as u32, q as u32]);
                }
            }
        }
        best
    }

    /// Hint `h`'s cost at gap `v`.
    fn hint_cost(h: &HintIn, v: f64) -> f64 {
        h.weight
            * match h.kind {
                0 => v,
                1 => (h.most - v).max(0.0),
                2 => (v - h.most).max(0.0),
                _ => v.max(0.0),
            }
    }

    /// Hint `h`'s gap at the present poses.
    pub fn hint_now(&self, h: usize) -> f64 {
        self.hint[h].0
    }

    /// Claim `c`: each claimed pad's distance to its nearest partner pad.
    fn claim_cost(&self, b: &Board, c: usize) -> f64 {
        let c = &b.claims[c];
        let mut v = 0.0;
        for (s, p) in &c.legs {
            let Some(&s) = s.first() else { continue };
            let [x, y] = self.pad(b, c.a, s);
            let d = p.iter().map(|&q| self.pad(b, c.b, q)).fold(INF, |d, q| d.min((q[0] - x).hypot(q[1] - y)));
            if d < INF {
                v += d;
            }
        }
        v
    }

    /// Claim `c`'s mm past its limit, pad edge to pad edge, over its pads.
    fn claim_over(&self, b: &Board, c: usize) -> f64 {
        self.claim_over_at(b, c, self.pose[b.claims[c].a], self.pose[b.claims[c].b])
    }

    /// ... with its two parts at `p` and `q`.
    pub fn claim_over_at(&self, b: &Board, c: usize, p: Pose, q: Pose) -> f64 {
        let c = &b.claims[c];
        let Some(most) = c.most else { return 0.0 };
        let (t, u) = (b.tab(c.a, p.a), b.tab(c.b, q.a));
        let mut v = 0.0;
        for (s, o) in &c.legs {
            if o.is_empty() {
                continue;
            }
            for &k in s {
                let a = at(&t.copper[k], p.x, p.y);
                let d = o.iter().fold(INF, |d, &j| d.min(gap_l2(&a, &at(&u.copper[j], q.x, q.y))));
                v += (d - most).max(0.0);
            }
        }
        v
    }

    pub fn claim(&self, c: usize) -> (f64, f64) {
        self.claim[c]
    }

    /// Per leg of claim `c`, its widest pad gap.
    pub fn claim_gaps(&self, b: &Board, c: usize) -> Vec<f64> {
        let c = &b.claims[c];
        let (p, q) = (self.pose[c.a], self.pose[c.b]);
        let (t, u) = (b.tab(c.a, p.a), b.tab(c.b, q.a));
        c.legs
            .iter()
            .map(|(s, o)| {
                s.iter()
                    .map(|&k| {
                        let a = at(&t.copper[k], p.x, p.y);
                        o.iter().fold(INF, |d, &j| d.min(gap_l2(&a, &at(&u.copper[j], q.x, q.y))))
                    })
                    .fold(-INF, f64::max)
            })
            .collect()
    }

    // -- decaps ---------------------------------------------------------------
    /// The distances of cluster `k.which`'s caps to its sites, those of a cap
    /// that moved (or all, `whole` or when a chip did), and the least of each.
    fn cluster_far(&self, b: &Board, k: &mut Matched, whole: bool) {
        let c = &b.clusters[k.which as usize];
        let (m, ns) = (c.caps.len(), c.sites.len());
        k.far.resize(m * ns, 0.0);
        k.low.resize(m, 0.0);
        k.anew.clear();
        let whole = whole || c.sites.iter().flatten().any(|q| self.moving[q.0]);
        for (i, &(cap, pad)) in c.caps.iter().enumerate() {
            if !(whole || self.moving[cap]) || ns == 0 {
                continue;
            }
            k.anew.push(i as u32);
            let Some(pad) = pad else { continue };
            let [x, y] = self.pad(b, cap, pad);
            let mut low = INF;
            for (d, s) in k.far[i * ns..(i + 1) * ns].iter_mut().zip(&c.sites) {
                let v = s.iter().map(|&(r, p)| self.pad(b, r, p)).fold(INF, |v, q| v.min((q[0] - x).hypot(q[1] - y)));
                *d = if v < INF { v } else { 0.0 };
                low = low.min(*d);
            }
            k.low[i] = low;
        }
    }

    /// Each of its caps at a site, every site taking one before any takes two,
    /// at the least total distance; and the halo a cap pays a chip whose tracks
    /// it stands in the way of, on a side its pin is not on.
    fn cluster_cost(&self, b: &Board, k: &mut Matched) {
        let c = &b.clusters[k.which as usize];
        let (m, ns) = (c.caps.len(), c.sites.len());
        k.site.clear();
        k.site.resize(m, 0);
        k.cost = 0.0;
        if ns == 0 {
            return;
        }
        if m == 1 {
            k.site[0] = (0..ns).fold(0, |a, j| if k.far[j] < k.far[a] { j } else { a }) as u32;
        } else if ns > 1 {
            let n = ns * m.div_ceil(ns);
            let far = &k.far;
            let cost = |i: usize, j: usize| if i < m { far[i * ns + j % ns] + b.dearer * (j / ns) as f64 } else { 0.0 };
            let p = &mut k.plan;
            if k.anew.len() * 2 > m {
                // most of it changed: from the beginning
                for v in [&mut p.cap, &mut p.place] {
                    v.clear();
                    v.resize(n + 1, 0.0);
                }
                p.held.clear();
                p.held.resize(n + 1, 0);
                (0..n).for_each(|i| p.admit(i, n, cost));
            } else {
                for &i in &k.anew {
                    for h in p.held.iter_mut().filter(|h| **h == i + 1) {
                        *h = 0;
                    }
                    p.cap[i as usize + 1] = 0.0;
                }
                k.anew.iter().for_each(|&i| p.admit(i as usize, n, cost));
            }
            for (j, &i) in p.held.iter().enumerate().skip(1) {
                if i as usize <= m {
                    k.site[i as usize - 1] = ((j - 1) % ns) as u32;
                }
            }
        }
        k.cost = (0..m).map(|i| k.far[i * ns + k.site[i] as usize]).sum();
        if b.w.decaps > 0.0 && !c.chips.is_empty() {
            let mut halo = 0.0;
            for (i, &(cap, _)) in c.caps.iter().enumerate() {
                if b.parts[cap].pads > b.small {
                    continue; // a bigger cap pays as any part does
                }
                for &ic in &c.chips {
                    if !self.near_enough(b, cap, ic) {
                        continue;
                    }
                    let t = b.tab(ic, self.pose[ic].a);
                    let own = c.sites[k.site[i] as usize].iter().filter(|q| q.0 == ic).fold(0u8, |v, q| v | t.facing[q.1]);
                    halo += self.halo_raw(b, cap, ic, own);
                }
            }
            k.cost += halo / b.w.decaps;
        }
    }

    // -- the room fine-pitch parts' tracks need ---------------------------------
    #[inline]
    fn near_enough(&self, b: &Board, p: usize, q: usize) -> bool {
        let need = b.parts[p].deep + b.parts[q].deep;
        let (u, v) = (&self.court[p], &self.court[q]);
        !(u[2] + need <= v[0] || v[2] + need <= u[0] || u[3] + need <= v[1] || v[3] + need <= u[1])
    }

    /// The halo of a pair: nothing for two fixed parts, a frame, parts of
    /// opposite faces, or a small part meant to touch (a decap at its chip is
    /// priced with its cluster).
    fn halo(&self, b: &Board, p: usize, q: usize) -> f64 {
        let (s, t) = (&b.parts[p], &b.parts[q]);
        if (s.deep <= 0.0 && t.deep <= 0.0) || !self.near_enough(b, p, q) {
            return 0.0;
        }
        if s.pads.min(t.pads) <= b.small {
            let n = b.parts.len();
            if (s.fine != NONE && b.touching[s.fine as usize * n + q])
                || (t.fine != NONE && b.touching[t.fine as usize * n + p])
            {
                return 0.0;
            }
        }
        self.halo_raw(b, p, q, 0)
    }

    /// The pair's halo, `q`'s room on the sides in `drop` left out.
    fn halo_raw(&self, b: &Board, p: usize, q: usize, drop: u8) -> f64 {
        let (s, t) = (&b.parts[p], &b.parts[q]);
        if (s.locked && t.locked) || s.container || t.container || s.sides & t.sides == 0 {
            return 0.0;
        }
        let (o, r) = (self.pose[p], self.pose[q]);
        let (tp, tq) = (b.tab(p, o.a), b.tab(q, r.a));
        let (fa, mut fb) = (tp.fronts, tq.fronts);
        for (k, f) in fb.iter_mut().enumerate() {
            if drop >> k & 1 == 1 {
                f[0] = 0.0;
            }
        }
        let w = b.w.halo;
        if s.side == t.side && tp.boxes.is_empty() && tq.boxes.is_empty() {
            return w * halo_of(&self.court[p], &self.court[q], o, r, &fa, &fb);
        }
        let mut worst = 0.0f64;
        for f in 0..2u8 {
            if s.sides & t.sides & (1 << f) == 0 || (s.side == t.side && f != s.side) {
                continue;
            }
            let on = |part: &Part, tab: &Tab| -> Vec<R4> {
                if f != part.side {
                    tab.far.clone()
                } else if tab.boxes.is_empty() {
                    vec![tab.rect]
                } else {
                    tab.boxes.clone()
                }
            };
            let v = on(t, tq);
            for c in on(s, tp) {
                for d in &v {
                    worst = worst.max(halo_of(&at(&c, o.x, o.y), &at(d, r.x, r.y), o, r, &fa, &fb));
                }
            }
        }
        w * worst
    }

    /// The halo of every pair with a part of `mine`, each once.
    fn halo_with(&self, b: &Board, mine: &[u32]) -> f64 {
        let mut v = 0.0;
        for &p in mine {
            let p = p as usize;
            if b.parts[p].deep > 0.0 {
                for q in 0..b.parts.len() {
                    if q != p && !(self.moving[q] && q < p) {
                        v += self.halo(b, p, q);
                    }
                }
            } else {
                for &q in &b.fine {
                    let q = q as usize;
                    if q != p && !(self.moving[q] && q < p) {
                        v += self.halo(b, p, q);
                    }
                }
                // a fine part among the movers below p has met p already
            }
        }
        v
    }

    // -- templates, limits, keep-away -------------------------------------------
    /// Where template row `t` puts its member for its chip's present pose.
    pub fn template_pose(&self, b: &Board, t: usize) -> Pose {
        let (a, _, o, turn) = b.templates[t];
        let p = self.pose[a];
        if b.turns[(p.a & !3) as usize].abs() < 1e-9 {
            let (x, y) = spin(o[0], o[1], p.a & 3);
            Pose { x: p.x + x, y: p.y + y, a: turned(turn, p.a & 3) }
        } else {
            Pose { x: p.x + o[0], y: p.y + o[1], a: turn }
        }
    }

    /// Template row `t`'s member: its pads' mean distance from there.
    fn template_cost(&self, b: &Board, t: usize) -> f64 {
        let r = b.templates[t].1;
        let (p, q) = (self.pose[r], self.template_pose(b, t));
        let (u, v) = (&b.tab(r, p.a).pads, &b.tab(r, q.a).pads);
        if u.is_empty() {
            return (p.x - q.x).hypot(p.y - q.y);
        }
        let sum: f64 = u.iter().zip(v).map(|(c, d)| (p.x + c[0] - q.x - d[0]).hypot(p.y + c[1] - q.y - d[1])).sum();
        sum / u.len() as f64
    }

    /// Limit `l`'s distance to its member `m`; INF when they have no pads that
    /// could meet.
    fn limit_pair(&self, b: &Board, l: usize, m: usize) -> f64 {
        let (r, _) = b.limits[l].members[m];
        self.limit_pair_at(b, l, m, self.pose[b.limits[l].anchor], self.pose[r])
    }

    pub fn limit_pair_at(&self, b: &Board, l: usize, m: usize, p: Pose, q: Pose) -> f64 {
        let t = &b.limits[l];
        let Some(shape) = t.members[m].1 else { return INF };
        let Some(a) = b.shapes[t.shape].at[p.a as usize].first() else { return INF };
        let a = at(a, p.x, p.y);
        let of = &b.shapes[shape].at[q.a as usize];
        if t.kind == 0 {
            return of.iter().fold(INF, |d, r| d.min(gap_l2(&a, &at(r, q.x, q.y))));
        }
        // a cap's middle to a chip's box
        of.iter().fold(INF, |d, r| {
            let r = at(r, q.x, q.y);
            d.min((r[0] - a[0]).max(a[0] - r[2]).max(0.0).hypot((r[1] - a[1]).max(a[1] - r[3]).max(0.0)))
        })
    }

    /// mm past each decap limit, as far as it is, and each claim limit the parts
    /// of `new` have a share in: where they stand, and where `new` puts them.
    pub fn past_limits(&self, b: &Board, new: &[(u32, Pose)]) -> Vec<(f64, f64)> {
        let to = |r: usize| new.iter().find(|q| q.0 as usize == r).map_or(self.pose[r], |q| q.1);
        let (mut limits, mut claims) = (vec![], vec![]);
        for q in new {
            limits.extend_from_slice(&b.parts[q.0 as usize].limits);
            claims.extend_from_slice(&b.parts[q.0 as usize].claims);
        }
        limits.sort_unstable();
        limits.dedup();
        claims.sort_unstable();
        claims.dedup();
        let past = |l: usize, d: f64| if d < INF { (d - b.limits[l].most).max(0.0) } else { 0.0 };
        let mut out: Vec<(f64, f64)> = limits
            .iter()
            .map(|&l| {
                let (l, m) = (l as usize, &b.limits[l as usize].members);
                let now = self.pair[l].iter().copied().fold(INF, f64::min);
                let then = (0..m.len())
                    .map(|k| self.limit_pair_at(b, l, k, to(b.limits[l].anchor), to(m[k].0)))
                    .fold(INF, f64::min);
                (past(l, now), past(l, then))
            })
            .collect();
        out.extend(
            claims
                .iter()
                .map(|&c| c as usize)
                .filter(|&c| b.claims[c].most.is_some())
                .map(|c| (self.claim[c].1, self.claim_over_at(b, c, to(b.claims[c].a), to(b.claims[c].b)))),
        );
        out
    }

    /// Limit `l` read off its pairs.
    pub fn limit_value(&self, b: &Board, l: usize, pairs: &[f64]) -> f64 {
        let d = pairs.iter().copied().fold(INF, f64::min);
        if d == INF || b.limits[l].radius.is_some_and(|r| d > r + EPS) {
            return 0.0;
        }
        d
    }

    fn limit_over(&self, b: &Board, l: usize, v: f64) -> f64 {
        let t = &b.limits[l];
        let over = (v - t.most).max(0.0);
        if t.far {
            over
        } else {
            over.min(b.limit_reach)
        }
    }

    pub fn limit(&self, l: usize) -> (f64, &[f64]) {
        (self.limit[l], &self.pair[l])
    }

    /// mm two parts fall short of the keep-away gaps, both ways.
    fn keep_pair(&self, b: &Board, p: usize, q: usize) -> f64 {
        let mut v = 0.0;
        for k in &b.keep {
            for (x, y) in [(p, q), (q, p)] {
                let (Some(a), Some(c)) = (k.a.iter().find(|r| r.0 == x), k.b.iter().find(|r| r.0 == y)) else {
                    continue;
                };
                let (o, r) = (self.pose[x], self.pose[y]);
                let (t, u) = (b.tab(x, o.a), b.tab(y, r.a));
                let mut d = INF;
                for &i in &a.1 {
                    let c0 = at(&t.copper[i], o.x, o.y);
                    for &j in &c.1 {
                        if b.pad_net[b.parts[x].pad0 + i] != b.pad_net[b.parts[y].pad0 + j] {
                            d = d.min(gap_l2(&c0, &at(&u.copper[j], r.x, r.y)));
                        }
                    }
                }
                if d < k.gap - 1e-9 {
                    v += k.gap - d;
                }
            }
        }
        v
    }

    /// The keep-away shortfall of every pair with a part of `mine`, each once.
    fn keep_with(&self, b: &Board, mine: &[u32]) -> f64 {
        let most = b.keep.iter().map(|k| k.gap).fold(0.0, f64::max);
        let mut v = 0.0;
        for &p in mine.iter().filter(|&&p| b.parts[p as usize].keep) {
            let p = p as usize;
            let t = b.tab(p, self.pose[p].a);
            let g = t.copper.iter().fold(NOWHERE, |h, q| hull(&h, q));
            let g = grow(&at(&g, self.pose[p].x, self.pose[p].y), most);
            for &q in &b.keep_parts {
                let q = q as usize;
                if q != p && !(self.moving[q] && q < p) && meet(&g, &self.hull[q]) {
                    v += self.keep_pair(b, p, q);
                }
            }
        }
        v
    }

    /// How many pairs stand inside a keep-away gap.
    pub fn keep_broken(&self, b: &Board) -> usize {
        let k = &b.keep_parts;
        (0..k.len())
            .flat_map(|i| (i + 1..k.len()).map(move |j| (i, j)))
            .filter(|&(i, j)| self.keep_pair(b, k[i] as usize, k[j] as usize) > 0.0)
            .count()
    }

    // -- congestion -------------------------------------------------------------
    /// A net's share of the grid from its tree: its length spread over its box.
    fn share(&self, b: &Board, m: usize, len: f64, bx: &R4) -> Option<Cover> {
        if !b.nets[m].cong || bx[0] > bx[2] {
            return None;
        }
        let g = grow(bx, self.grid.pitch / 2.0);
        self.grid.cover(g, len / ((g[2] - g[0]) * (g[3] - g[1])))
    }

    /// Put `c` into the grid, or take it out.
    fn lay_cover(&mut self, c: &Cover, sign: i32) {
        let mut f = std::mem::take(&mut self.s.parts);
        f.clear();
        self.grid.spread(c, &mut f);
        let (rows, cols) = f.split_at((c.i1 - c.i0) as usize);
        let g = &mut self.grid;
        for (i, &y) in (c.i0 as usize..c.i1 as usize).zip(rows) {
            let row = i * g.nx;
            for (d, &x) in g.d[row + c.j0 as usize..row + c.j1 as usize].iter_mut().zip(cols) {
                *d += sign * (y * x + 0.5) as i32;
            }
        }
        self.s.parts = f;
    }

    /// Part `r`'s pads at `p` put on the grid, or taken off it.
    fn lay_pads(&mut self, b: &Board, r: usize, p: Pose, sign: i32) {
        let t = b.tab(r, p.a);
        let mut f = std::mem::take(&mut self.s.parts);
        for (k, u) in t.uses.iter().enumerate() {
            let on = b.pad_on[b.parts[r].pad0 + k];
            let Some(c) = self.grid.cover(at(u, p.x, p.y), 1.0) else { continue };
            f.clear();
            self.grid.spread(&c, &mut f);
            let (rows, cols) = f.split_at((c.i1 - c.i0) as usize);
            let g = &mut self.grid;
            for l in (0..g.nl).filter(|l| on >> l & 1 == 1) {
                for (i, &y) in (c.i0 as usize..c.i1 as usize).zip(rows) {
                    let row = (l * g.ny + i) * g.nx;
                    for (d, &x) in g.u[row + c.j0 as usize..row + c.j1 as usize].iter_mut().zip(cols) {
                        *d += sign * (y * x + 0.5) as i32;
                    }
                }
            }
        }
        self.s.parts = f;
    }

    /// The cells part `r`'s pads touch at `p`.
    fn pad_cells(&self, b: &Board, r: usize, p: Pose) -> Option<Cover> {
        let t = b.tab(r, p.a);
        if t.uses.is_empty() {
            return None;
        }
        let h = t.uses.iter().fold(NOWHERE, |h, q| hull(&h, q));
        self.grid.cover(at(&h, p.x, p.y), 1.0)
    }

    fn room_again(&mut self, c: &Cover) {
        let size = self.grid.nx * self.grid.ny;
        for i in c.i0 as usize..c.i1 as usize {
            for j in c.j0 as usize..c.j1 as usize {
                let at = i * self.grid.nx + j;
                self.grid.k[at] = self.grid.room((0..self.grid.nl).map(|l| self.grid.u[l * size + at]));
            }
        }
    }

    fn fill_grid(&mut self, b: &Board) {
        if b.w.cong <= 0.0 {
            return;
        }
        self.grid.d.fill(0);
        self.grid.u.fill(0);
        for m in 0..b.nets.len() {
            self.nb[m] = self.share(b, m, self.len[m], &self.bx[m]);
            if let Some(c) = self.nb[m] {
                self.lay_cover(&c, 1);
            }
        }
        for r in 0..b.parts.len() {
            self.lay_pads(b, r, self.pose[r], 1);
        }
        let all = Cover { i0: 0, i1: self.grid.ny as u32, j0: 0, j1: self.grid.nx as u32, ..Default::default() };
        self.room_again(&all);
        self.grid.sq.fill(0.0);
        self.grid.sum = 0.0;
        for k in 0..self.grid.sq.len() {
            self.grid.block(k);
        }
        self.grid.sum = self.grid.sq.iter().sum();
    }

    /// Mark the blocks `c` touches, each with `gain` more demand at most.
    fn mark(&mut self, c: &Cover, gain: impl Fn(usize, usize) -> i64) {
        let (s, bw) = (&mut self.s, self.grid.bw);
        for bi in c.i0 as usize / BL..=(c.i1 as usize - 1) / BL {
            for bj in c.j0 as usize / BL..=(c.j1 as usize - 1) / BL {
                let k = bi * bw + bj;
                if s.stamp[k] != s.tick {
                    s.stamp[k] = s.tick;
                    s.gain[k] = 0;
                    s.blocks.push(k as u32);
                }
                s.gain[k] += gain(bi, bj);
            }
        }
    }

    /// The blocks the move's old shares and pads touch, marked.
    fn mark_old(&mut self, b: &Board, pend: &Pending, mine: &[u32], was: &[Pose]) {
        self.s.tick = self.s.tick.wrapping_add(1);
        self.s.blocks.clear();
        for &m in &pend.nets {
            if let Some(c) = self.nb[m as usize] {
                self.mark(&c, |_, _| 0);
            }
        }
        for (&r, &p) in mine.iter().zip(was) {
            if let Some(c) = self.pad_cells(b, r as usize, p) {
                self.mark(&c, |_, _| i32::MAX as i64);
            }
        }
    }

    /// All the overflow squared a move can relieve: that of the blocks its old
    /// shares and pads touch.
    fn relief(&mut self, b: &Board, pend: &Pending, mine: &[u32], was: &[Pose]) -> f64 {
        self.mark_old(b, pend, mine, was);
        self.s.blocks.iter().map(|&k| self.grid.sq[k as usize]).sum()
    }

    /// The change a weighed move makes to the overflow squared. The move's nets
    /// are in `pend`; its parts `mine` stand where they would go, and stood at
    /// `was`.
    fn congestion(&mut self, b: &Board, pend: &Pending, mine: &[u32], was: &[Pose]) -> f64 {
        self.mark_old(b, pend, mine, was);
        let mut fresh = std::mem::take(&mut self.s.fresh);
        fresh.clear();
        for (k, &m) in pend.nets.iter().enumerate() {
            let c = self.share(b, m as usize, pend.len[k], &pend.bx[k]);
            fresh.push(c);
            let Some(c) = c else { continue };
            let most = self.grid.most(&c) as i64;
            let old = self.nb[m as usize].map(|o| (o, self.grid.most(&o) as i64 - 2));
            self.mark(&c, |bi, bj| match &old {
                // wholly inside the old share: only its density changes
                Some((o, had))
                    if bi * BL > o.i0 as usize
                        && (bi + 1) * BL < o.i1 as usize
                        && bj * BL > o.j0 as usize
                        && (bj + 1) * BL < o.j1 as usize =>
                {
                    (most - had).max(0)
                }
                _ => most,
            });
        }
        for &r in mine {
            if let Some(c) = self.pad_cells(b, r as usize, self.pose[r as usize]) {
                self.mark(&c, |_, _| i32::MAX as i64);
            }
        }
        let v = self.overflow_change(b, pend, &fresh, mine, was);
        self.s.fresh = fresh;
        v
    }

    fn overflow_change(
        &mut self,
        b: &Board,
        pend: &Pending,
        fresh: &[Option<Cover>],
        mine: &[u32],
        was: &[Pose],
    ) -> f64 {
        let mut hot = std::mem::take(&mut self.s.hot);
        hot.clear();
        hot.extend(self.s.blocks.iter().filter(|&&k| self.grid.peak[k as usize] as i64 + self.s.gain[k as usize] > 0));
        if hot.is_empty() {
            self.s.hot = hot;
            return 0.0;
        }
        let g = &self.grid;
        // each share's rows, then its columns, in one list: (share, sign, its
        // layers, where its rows begin)
        let (mut f, mut shares) = (std::mem::take(&mut self.s.parts), std::mem::take(&mut self.s.shares));
        f.clear();
        shares.clear();
        for (k, &m) in pend.nets.iter().enumerate() {
            for (c, sign) in [(self.nb[m as usize], -1), (fresh[k], 1)] {
                if let Some(c) = c {
                    shares.push((c, sign, 0, f.len()));
                    g.spread(&c, &mut f);
                }
            }
        }
        let nets = shares.len();
        for (i, &r) in mine.iter().enumerate() {
            let r = r as usize;
            for (p, sign) in [(was[i], -1), (self.pose[r], 1)] {
                for (k, u) in b.tab(r, p.a).uses.iter().enumerate() {
                    if let Some(c) = g.cover(at(u, p.x, p.y), 1.0) {
                        shares.push((c, sign, b.pad_on[b.parts[r].pad0 + k], f.len()));
                        g.spread(&c, &mut f);
                    }
                }
            }
        }
        let size = g.nx * g.ny;
        let mut change = 0.0;
        let mut used = std::mem::take(&mut self.s.used);
        used.resize(g.nl * BL * BL, 0);
        for &k in &hot {
            let k = k as usize;
            let (i0, j0) = ((k / g.bw) * BL, (k % g.bw) * BL);
            let (i1, j1) = ((i0 + BL).min(g.ny), (j0 + BL).min(g.nx));
            let mut o = g.past(k);
            let mut under = false;
            for (n, (c, sign, on, at)) in shares.iter().enumerate() {
                let (r0, r1) = (i0.max(c.i0 as usize), i1.min(c.i1 as usize));
                let (c0, c1) = (j0.max(c.j0 as usize), j1.min(c.j1 as usize));
                if r0 >= r1 || c0 >= c1 {
                    continue;
                }
                let cols = at + (c.i1 - c.i0) as usize;
                let xs = &f[cols + c0 - c.j0 as usize..cols + c1 - c.j0 as usize];
                let rows = &f[at + r0 - c.i0 as usize..at + r1 - c.i0 as usize];
                if n < nets {
                    for (i, &y) in (r0 - i0..).zip(rows) {
                        let y = y * *sign as f32;
                        let half = 0.5 * *sign as f32;
                        for (v, &x) in o[i * BL + c0 - j0..].iter_mut().zip(xs) {
                            *v += (y * x + half) as i32;
                        }
                    }
                    continue;
                }
                if !under {
                    under = true;
                    used.fill(0);
                }
                for l in (0..g.nl).filter(|l| on >> l & 1 == 1) {
                    for (i, &y) in (r0 - i0..).zip(rows) {
                        for (v, &x) in used[l * BL * BL + i * BL + c0 - j0..].iter_mut().zip(xs) {
                            *v += sign * (y * x + 0.5) as i32;
                        }
                    }
                }
            }
            if under {
                // a cell with other pads on it has other room
                for i in i0..i1 {
                    for j in j0..j1 {
                        let (c, n) = (i * g.nx + j, (i - i0) * BL + j - j0);
                        if (0..g.nl).any(|l| used[l * BL * BL + n] != 0) {
                            let room = g.room((0..g.nl).map(|l| g.u[l * size + c] + used[l * BL * BL + n]));
                            o[n] += g.k[c] - room;
                        }
                    }
                }
            }
            change += squared(&o) - g.sq[k];
        }
        (self.s.hot, self.s.parts, self.s.shares, self.s.used) = (hot, f, shares, used);
        change
    }

    /// The weighed move's shares and pads into the grid.
    fn take_grid(&mut self, b: &Board, pend: &Pending, mine: &[u32], was: &[Pose]) {
        let fresh = std::mem::take(&mut self.s.fresh);
        for (k, &m) in pend.nets.iter().enumerate() {
            if let Some(c) = self.nb[m as usize] {
                self.lay_cover(&c, -1);
            }
            if let Some(c) = fresh[k] {
                self.lay_cover(&c, 1);
            }
            self.nb[m as usize] = fresh[k];
        }
        self.s.fresh = fresh;
        for (&r, &p) in mine.iter().zip(was) {
            self.lay_pads(b, r as usize, p, -1);
            self.lay_pads(b, r as usize, self.pose[r as usize], 1);
        }
        for (&r, &p) in mine.iter().zip(was) {
            for p in [p, self.pose[r as usize]] {
                if let Some(c) = self.pad_cells(b, r as usize, p) {
                    self.room_again(&c);
                }
            }
        }
        let blocks = std::mem::take(&mut self.s.blocks);
        for &k in &blocks {
            self.grid.block(k as usize);
        }
        self.s.blocks = blocks;
    }

    // -- a move -----------------------------------------------------------------
    /// Weigh moving the parts of `new` there: the change of the cost and of the
    /// overlap. Taken when the cost's change and `lam` times the overlap's
    /// together are below `cut` or not above 0 -- unless `keep` is false, when
    /// it is only weighed. A move refused before all is weighed reports the
    /// least it would have cost.
    ///
    /// What is dear is weighed last: the big rails' trees, the caps of a large
    /// cluster matched to their sites, the congestion, the questions only Python
    /// answers. Until then each stands for the least it can come to -- a net, its
    /// tree without the edges at the parts that move (the tree over the others
    /// holds all its edges between them); a cluster, each cap at its nearest site;
    /// the grid, its touched blocks' overflow gone.
    pub fn weigh(&mut self, b: &Board, new: &[(u32, Pose)], lam: f64, cut: f64, keep: bool) -> Weighed {
        let w = &b.w;
        let (mut mine, mut was) = (std::mem::take(&mut self.mine), std::mem::take(&mut self.was));
        let mut pend = std::mem::take(&mut self.pend);
        mine.clear();
        mine.extend(new.iter().map(|q| q.0));
        mine.sort_unstable();
        was.clear();
        pend.nets.clear();
        for &r in &mine {
            was.push(self.pose[r as usize]);
            self.moving[r as usize] = true;
            for &m in &b.parts[r as usize].nets {
                if self.touched[m as usize] == 0 && (b.nets[m as usize].w > 0.0 || b.nets[m as usize].cong) {
                    self.touched[m as usize] = 1;
                    pend.nets.push(m);
                }
            }
        }
        pend.nets.sort_unstable_by_key(|&m| (!b.nets[m as usize].signal, b.nets[m as usize].pads.len(), m));
        let sig = pend.nets.iter().take_while(|&&m| b.nets[m as usize].signal).count();
        pend.least.clear();
        for (k, &m) in pend.nets.iter().enumerate() {
            self.touched[m as usize] = k as u32 + 1;
            pend.least.push(self.len[m as usize]);
        }
        for &r in &mine {
            for g in b.pads(r as usize) {
                let k = self.touched[b.pad_net[g] as usize] as usize;
                if k > 0 {
                    pend.least[k - 1] -= self.hang[g];
                }
            }
        }
        let mut due = 0.0;
        for (l, &m) in pend.least.iter_mut().zip(&pend.nets) {
            *l = l.max(0.0) * b.nets[m as usize].w;
            due += *l;
        }
        let was_over = self.overlap_was(b, &mine, &mut pend.judged);
        let before = self.before(b, &mine, &pend, sig);
        for &(r, p) in new {
            self.put(b, r as usize, p);
        }
        let mut over = self.overlap_least(b, &mine, &mut pend.judged) - was_over;
        // what it costs with the terms weighed so far; with what is still due it
        // costs at least that much more, less what the grid may be relieved of
        let mut acc = lam * over - before;
        let mut relief = w.cong * self.grid.sum;
        let (mut live, mut weighed) = (false, false);
        'weighing: {
            macro_rules! dear {
                () => {
                    let least = acc + due - relief;
                    if least >= cut && least > 0.0 {
                        break 'weighing;
                    }
                };
            }
            dear!();
            weighed = true;
            for &r in &mine {
                self.put_pads(b, r as usize);
            }
            pend.len.clear();
            pend.bx.clear();
            pend.from.clear();
            pend.e.clear();
            pend.ep.clear();
            for k in 0..sig {
                let m = pend.nets[k] as usize;
                pend.from.push(pend.ep.len());
                let (l, bx) = self.tree(b, m, &mut pend.e, &mut pend.ep);
                pend.len.push(l);
                pend.bx.push(bx);
                acc += b.nets[m].w * l;
                due -= pend.least[k];
                dear!();
            }
            self.local_terms(b, &mine, &mut pend, &mut acc);
            acc += self.halo_with(b, &mine);
            if !b.keep.is_empty() {
                acc += w.keep * self.keep_with(b, &mine);
            }
            for k in &pend.clusters {
                due += w.decaps * k.low.iter().sum::<f64>();
            }
            dear!();
            if relief > 0.0 && acc + due >= cut {
                // only the grid could save it: by how much, at most
                relief = w.cong * self.relief(b, &pend, &mine, &was);
                dear!();
            }
            let room = |acc: f64, due: f64, w: f64| if cut < INF { (cut.max(0.0) + relief - acc - due) / w } else { INF };
            if w.cross > 0.0 {
                acc += w.cross * self.new_crossings(b, &mut pend, sig, room(acc, due, w.cross)) as f64;
                dear!();
            }
            if w.pads > 0.0 {
                acc += w.pads * self.new_pad_hits(b, &pend, sig, &mine, room(acc, due, w.pads)) as f64;
                dear!();
            }
            for k in pend.clusters.iter_mut() {
                due -= w.decaps * k.low.iter().sum::<f64>();
                self.cluster_cost(b, k);
                acc += w.decaps * k.cost;
                dear!();
            }
            for k in sig..pend.nets.len() {
                let m = pend.nets[k] as usize;
                pend.from.push(pend.ep.len());
                let (l, bx) = self.tree(b, m, &mut pend.e, &mut pend.ep);
                pend.len.push(l);
                pend.bx.push(bx);
                acc += b.nets[m].w * l;
                due -= pend.least[k];
                dear!();
            }
            pend.from.push(pend.ep.len());
            if w.cong > 0.0 {
                acc += w.cong * self.congestion(b, &pend, &mine, &was);
                relief = 0.0;
                dear!();
            }
            let rest = self.overlap_rest(b, &mine, &mut pend.judged, &mut pend.bands);
            over += rest;
            acc += lam * rest;
            dear!();
            live = true;
        }
        let kept = live && keep;
        if kept {
            self.take(b, &pend, sig, &mine, &was);
        } else {
            for (&r, &p) in mine.iter().zip(&was) {
                self.put(b, r as usize, p);
                if weighed {
                    self.put_pads(b, r as usize);
                }
            }
        }
        for &r in &mine {
            self.moving[r as usize] = false;
        }
        for &m in &pend.nets {
            self.touched[m as usize] = 0;
        }
        (self.mine, self.was, self.pend) = (mine, was, pend);
        Weighed { kept, cost: acc - lam * over, over }
    }

    /// What the parts of `mine` and their nets cost where they stand, the
    /// congestion apart.
    fn before(&self, b: &Board, mine: &[u32], pend: &Pending, sig: usize) -> f64 {
        let w = &b.w;
        let (n, s) = (b.parts.len(), b.signals);
        let mut v: f64 = pend.nets.iter().map(|&m| b.nets[m as usize].w * self.len[m as usize]).sum();
        let t = &pend.nets[..sig];
        let (mut x, mut h) = (0i64, 0i64);
        for (i, &m) in t.iter().enumerate() {
            let m = m as usize;
            x += self.xt[m] - t[..i].iter().map(|&o| self.xc[m * s + o as usize] as i64).sum::<i64>();
            h += self.pn[m] - mine.iter().map(|&r| self.ph[m * n + r as usize] as i64).sum::<i64>();
        }
        h += mine.iter().map(|&r| self.pp[r as usize]).sum::<i64>();
        v += w.cross * x as f64 + w.pads * h as f64;
        self.each_local(b, mine, |kind, k| {
            v += match kind {
                0 => b.claims[k].weight * (w.claims * self.claim[k].0 + w.over * self.claim[k].1),
                1 => w.groups * self.group[k],
                2 => Self::hint_cost(&b.hints[k], self.hint[k].0),
                3 => w.decaps * self.cluster[k].cost,
                4 => w.templates * self.template[k],
                _ => w.limits * self.limit_over(b, k, self.limit[k]),
            }
        });
        v += self.halo_with(b, mine);
        if !b.keep.is_empty() {
            v += w.keep * self.keep_with(b, mine);
        }
        v
    }

    /// Each claim, group, hint, decap cluster, template and limit a part of
    /// `mine` is in, once, as (0 to 5, which).
    fn each_local(&self, b: &Board, mine: &[u32], mut f: impl FnMut(u8, usize)) {
        for kind in 0..6u8 {
            for (i, &r) in mine.iter().enumerate() {
                let of = |r: u32| {
                    let p = &b.parts[r as usize];
                    match kind {
                        0 => &p.claims,
                        1 => &p.groups,
                        2 => &p.hints,
                        3 => &p.clusters,
                        4 => &p.templates,
                        _ => &p.limits,
                    }
                };
                for &k in of(r) {
                    if !mine[..i].iter().any(|&q| of(q).contains(&k)) {
                        f(kind, k as usize);
                    }
                }
            }
        }
    }

    /// Those terms after the move, added to `acc`; a decap cluster's distances
    /// alone.
    fn local_terms(&mut self, b: &Board, mine: &[u32], pend: &mut Pending, acc: &mut f64) {
        let w = &b.w;
        let mut all = std::mem::take(&mut self.s.local);
        all.clear();
        self.each_local(b, mine, |kind, k| all.push((kind, k)));
        pend.claims.clear();
        pend.groups.clear();
        pend.hints.clear();
        pend.templates.clear();
        pend.limits.clear();
        let mut clusters = 0;
        for &(kind, k) in &all {
            match kind {
                0 => {
                    let (c, o) = (self.claim_cost(b, k), self.claim_over(b, k));
                    *acc += b.claims[k].weight * (w.claims * c + w.over * o);
                    pend.claims.push((k as u32, c, o));
                }
                1 => {
                    let v = self.gap_tree(b, k);
                    *acc += w.groups * v;
                    pend.groups.push((k as u32, v));
                }
                2 => {
                    let (v, at) = self.hint_moved(b, k);
                    *acc += Self::hint_cost(&b.hints[k], v);
                    pend.hints.push((k as u32, v, at));
                }
                3 => {
                    if pend.clusters.len() <= clusters {
                        pend.clusters.push(Matched::default());
                    }
                    let c = &mut pend.clusters[clusters];
                    clusters += 1;
                    c.which = k as u32;
                    let old = &self.cluster[k];
                    c.far.clone_from(&old.far);
                    c.low.clone_from(&old.low);
                    c.plan.cap.clone_from(&old.plan.cap);
                    c.plan.place.clone_from(&old.plan.place);
                    c.plan.held.clone_from(&old.plan.held);
                    self.cluster_far(b, c, false);
                }
                4 => {
                    let v = self.template_cost(b, k);
                    *acc += w.templates * v;
                    pend.templates.push((k as u32, v));
                }
                _ => {
                    let i = pend.limits.len();
                    if pend.pairs.len() <= i {
                        pend.pairs.push(vec![]);
                    }
                    let l = &b.limits[k];
                    let all = self.moving[l.anchor];
                    let pairs = &mut pend.pairs[i];
                    pairs.clear();
                    for (m, q) in l.members.iter().enumerate() {
                        pairs.push(if all || self.moving[q.0] { self.limit_pair(b, k, m) } else { self.pair[k][m] });
                    }
                    let v = self.limit_value(b, k, pairs);
                    *acc += w.limits * self.limit_over(b, k, v);
                    pend.limits.push((k as u32, v));
                }
            }
        }
        pend.clusters.truncate(clusters);
        self.s.local = all;
    }

    /// The crossings of the move's new edges with every other net's and with
    /// each other; counting stops past `most`.
    fn new_crossings(&self, b: &Board, pend: &mut Pending, sig: usize, most: f64) -> u32 {
        let mut c = 0u32;
        for s in &pend.e {
            self.crossed(b, s, |_| c += 1);
            if c as f64 > most {
                return c;
            }
        }
        if sig < 2 {
            return c;
        }
        pend.es.empty(pend.e.len());
        for (i, s) in pend.e.iter().enumerate() {
            pend.es.set(i, &seg_box(s));
        }
        for k in 0..sig {
            let own = pend.from[k]..self.edges_to(pend, sig, k);
            for s in &pend.e[own.clone()] {
                let sb = seg_box(s);
                pend.es.near(&sb, |i| {
                    // each pair once: from the net further on
                    if i < own.start && meet(&sb, &seg_box(&pend.e[i])) && crosses(s, &pend.e[i]) {
                        c += 1;
                    }
                });
            }
            if c as f64 > most {
                return c;
            }
        }
        c
    }

    /// Where the edges of the move's net `k` end: the last of the `sig` that take
    /// part in crossings is not followed yet.
    #[inline]
    fn edges_to(&self, pend: &Pending, sig: usize, k: usize) -> usize {
        if k + 1 < sig {
            pend.from[k + 1]
        } else {
            pend.e.len()
        }
    }

    /// The weight of the pads in the way of the move's new edges, and of the
    /// moved parts' pads in the way of the other nets' edges; counting stops
    /// past `most`.
    fn new_pad_hits(&self, b: &Board, pend: &Pending, sig: usize, mine: &[u32], most: f64) -> u32 {
        let mut c = 0u32;
        for k in 0..sig {
            let m = pend.nets[k];
            for i in pend.from[k]..self.edges_to(pend, sig, k) {
                let (s, ends) = (&pend.e[i], &pend.ep[i]);
                let sb = seg_box(s);
                self.rows.near(&sb, |g| c += self.over_pad(b, m, s, &sb, ends, g));
                if c as f64 > most {
                    return c;
                }
            }
        }
        for &r in mine {
            self.over_part(b, r as usize, |_, w| c += w);
            if c as f64 > most {
                return c;
            }
        }
        c
    }

    /// The weighed move is taken: everything it changed, kept.
    fn take(&mut self, b: &Board, pend: &Pending, sig: usize, mine: &[u32], was: &[Pose]) {
        let (n, s) = (b.parts.len(), b.signals);
        // its nets' crossings and its nets' and parts' pad hits out of the sums
        for &m in &pend.nets[..sig] {
            let m = m as usize;
            for o in 0..s {
                let c = self.xc[m * s + o] as i64;
                if c > 0 {
                    self.xc[m * s + o] = 0;
                    self.xc[o * s + m] = 0;
                    self.xt[m] -= c;
                    self.xt[o] -= c;
                }
            }
            for r in 0..n {
                let c = self.ph[m * n + r] as i64;
                if c > 0 {
                    self.ph[m * n + r] = 0;
                    self.pn[m] -= c;
                    self.pp[r] -= c;
                }
            }
        }
        for &r in mine {
            let r = r as usize;
            for m in 0..s {
                let c = self.ph[m * n + r] as i64;
                if c > 0 {
                    self.ph[m * n + r] = 0;
                    self.pn[m] -= c;
                    self.pp[r] -= c;
                }
            }
        }
        // ... and as they now are back in: the other nets' over the moved parts'
        // pads, then the move's own nets', a pair of them once
        for &r in mine {
            let mut over: Vec<(usize, u32)> = vec![];
            self.over_part(b, r as usize, |m, w| over.push((m, w)));
            for (m, w) in over {
                self.ph[m * n + r as usize] += w as u16;
                self.pn[m] += w as i64;
                self.pp[r as usize] += w as i64;
            }
        }
        for (k, &m) in pend.nets.iter().enumerate() {
            let m = m as usize;
            self.len[m] = pend.len[k];
            self.bx[m] = pend.bx[k];
            let r = pend.from[k]..pend.from[k + 1];
            self.lay(b, m, if k < sig { &pend.e[r.clone()] } else { &[] }, &pend.ep[r]);
        }
        for &m in &pend.nets[..sig] {
            self.touched[m as usize] = 0;
        }
        for &m in &pend.nets[..sig] {
            self.count_crossings(b, m as usize);
            self.touched[m as usize] = 1;
            self.count_pads(b, m as usize);
        }
        for &(k, c, o) in &pend.claims {
            self.claim[k as usize] = (c, o);
        }
        for &(k, v) in &pend.groups {
            self.group[k as usize] = v;
        }
        for &(k, v, at) in &pend.hints {
            self.hint[k as usize] = (v, at);
        }
        for k in &pend.clusters {
            self.cluster[k.which as usize].clone_from(k);
        }
        for &(k, v) in &pend.templates {
            self.template[k as usize] = v;
        }
        for (i, &(k, v)) in pend.limits.iter().enumerate() {
            self.limit[k as usize] = v;
            self.pair[k as usize].clone_from(&pend.pairs[i]);
        }
        if b.ask.heights.is_some() {
            let moving = &self.moving;
            self.judged.retain(|q| !(moving[q.0 as usize] || moving[q.1 as usize]));
            self.judged.extend_from_slice(&pend.judged);
        }
        for (&r, &v) in mine.iter().zip(&pend.bands) {
            self.band[r as usize] = v;
        }
        if b.w.cong > 0.0 {
            self.take_grid(b, pend, mine, was);
        }
    }

    /// The whole cost and its terms, from the sums kept.
    pub fn totals(&mut self, b: &Board) -> Totals {
        let w = &b.w;
        let n = b.parts.len();
        let mut t = Totals {
            wire: b.nets.iter().zip(&self.len).map(|(m, l)| m.w * l).sum(),
            crossings: (self.xt.iter().sum::<i64>() / 2) as u64,
            pad_hits: self.pn.iter().sum::<i64>() as u64,
            groups: self.group.clone(),
            hints: b.hints.iter().zip(&self.hint).map(|(h, v)| Self::hint_cost(h, v.0)).collect(),
            claims: b.claims.iter().zip(&self.claim).map(|(c, v)| c.weight * v.0).sum(),
            claim_limits: b.claims.iter().zip(&self.claim).map(|(c, v)| c.weight * v.1).sum(),
            decaps: self.cluster.iter().map(|k| k.cost).sum(),
            templates: self.template.iter().sum(),
            limits: (0..b.limits.len()).map(|l| self.limit_over(b, l, self.limit[l])).sum(),
            congestion: if w.cong > 0.0 { self.grid.sum } else { 0.0 },
            ..Default::default()
        };
        let all: Vec<u32> = (0..n as u32).collect();
        self.moving.fill(true);
        t.halo = self.halo_with(b, &all);
        t.keep = self.keep_with(b, &all);
        self.moving.fill(false);
        if w.pads <= 0.0 {
            t.pad_hits = 0;
        }
        t.cost = t.wire
            + w.cross * t.crossings as f64
            + w.claims * t.claims
            + w.over * t.claim_limits
            + w.decaps * t.decaps
            + w.groups * t.groups.iter().sum::<f64>()
            + t.hints.iter().sum::<f64>()
            + t.halo
            + w.cong * t.congestion
            + w.pads * t.pad_hits as f64
            + w.limits * t.limits
            + w.keep * t.keep
            + w.templates * t.templates;
        t
    }
}

/// The tree of a net that takes no part in crossings -- a rail, of hundreds of
/// pads on a large board -- by its length and box, its edges added to `ep`:
/// Prim, the points side by side and swapped out of the way as they join.
fn rail_tree(net: &Net, x: &[f64], y: &[f64], s: &mut Scratch, ep: &mut Vec<[u32; 2]>) -> (f64, R4) {
    const L: usize = 8;
    let mut bx = NOWHERE;
    s.xs.clear();
    s.ys.clear();
    for &g in &net.pads {
        let (u, v) = (x[g as usize], y[g as usize]);
        bx = [bx[0].min(u), bx[1].min(v), bx[2].max(u), bx[3].max(v)];
        s.xs.push(u as f32);
        s.ys.push(v as f32);
    }
    s.pad.clone_from(&net.pads);
    let mut k = s.xs.len() - 1;
    let (mut tx, mut ty, mut t) = (s.xs[k], s.ys[k], s.pad[k]);
    s.low.clear();
    s.low.resize(k, f32::INFINITY);
    s.to.clear();
    s.to.resize(k, 0);
    let mut total = 0.0;
    while k > 0 {
        let (low, to, xs, ys) = (&mut s.low[..k], &mut s.to[..k], &s.xs[..k], &s.ys[..k]);
        let (mut best, mut at) = ([f32::INFINITY; L], [0u32; L]);
        let whole = k - k % L;
        let mut i = 0;
        while i < whole {
            let (q, o, x, y) = (&mut low[i..i + L], &mut to[i..i + L], &xs[i..i + L], &ys[i..i + L]);
            for l in 0..L {
                let v = (x[l] - tx).abs() + (y[l] - ty).abs();
                let nearer = v < q[l];
                q[l] = if nearer { v } else { q[l] };
                o[l] = if nearer { t } else { o[l] };
                let least = q[l] < best[l];
                best[l] = if least { q[l] } else { best[l] };
                at[l] = if least { (i + l) as u32 } else { at[l] };
            }
            i += L;
        }
        let (mut d, mut j) = (best[0], at[0] as usize);
        for l in 1..L {
            if best[l] < d {
                d = best[l];
                j = at[l] as usize;
            }
        }
        for i in whole..k {
            let v = (xs[i] - tx).abs() + (ys[i] - ty).abs();
            if v < low[i] {
                low[i] = v;
                to[i] = t;
            }
            if low[i] < d {
                d = low[i];
                j = i;
            }
        }
        let g = s.pad[j];
        total += (x[g as usize] - x[to[j] as usize]).abs() + (y[g as usize] - y[to[j] as usize]).abs();
        ep.push([to[j], g]);
        (tx, ty, t) = (s.xs[j], s.ys[j], g);
        k -= 1;
        for v in [&mut s.xs, &mut s.ys, &mut s.low] {
            v[j] = v[k];
        }
        s.pad[j] = s.pad[k];
        s.to[j] = s.to[k];
    }
    (total, bx)
}

/// The shortfall squared of the room two boxes' fronts ask for, on the axis
/// that separates them best (`simple.Model._halo_rects`).
fn halo_of(ra: &R4, rb: &R4, a: Pose, b: Pose, fa: &[[f64; 3]; 4], fb: &[[f64; 3]; 4]) -> f64 {
    let (mut short, mut any) = (INF, false);
    for (lo, hi, olo, ohi, ca, cb, k) in [(0, 2, 1, 3, a.y, b.y, 0), (1, 3, 0, 2, a.x, b.x, 2)] {
        let (gap, sa, sb) = if ra[lo] + ra[hi] <= rb[lo] + rb[hi] {
            (rb[lo] - ra[hi], &fa[k + 1], &fb[k])
        } else {
            (ra[lo] - rb[hi], &fa[k], &fb[k + 1])
        };
        let mut need = 0.0;
        if sa[0] > 0.0 && sa[1] + ca < rb[ohi] && sa[2] + ca > rb[olo] {
            need += sa[0];
        }
        if sb[0] > 0.0 && sb[1] + cb < ra[ohi] && sb[2] + cb > ra[olo] {
            need += sb[0];
        }
        any |= need > 0.0;
        short = f64::min(short, need - gap);
    }
    if !any || short <= 0.0 {
        0.0
    } else {
        short * short
    }
}
