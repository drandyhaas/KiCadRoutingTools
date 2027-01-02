//! WHAT OF A NET HANGS TOGETHER BY COPPER: the geometry of check_connected.check_net_connectivity (the rules, each with its reason, stand
//! there), read off the board's own objects.
//!
//! The net is a set of points: the two ends of each track, and a via and a pad on each layer they have copper on. What touches is joined, and each
//! joint is kept as a pair of points in the order in which the rules find it, for the caller replays them without this or that track, and a part is
//! named by the point its tree of joints ends in. That order is the one of the grids of cells the rules were written over, so it is kept here to the
//! cell. The pours are the caller's: he reads which points stand on one and joins them.
//!
//! Every distance is the one check_drc measures, expression by expression.

use numpy::{IntoPyArray, PyArray1};
use pyo3::exceptions::PyValueError;
use pyo3::intern;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyTuple};

use crate::room::{exact_hypot, squared};

/// Python's `v // w` of two numbers, w > 0
fn floor_div(v: f64, w: f64) -> i64 {
    let mut rest = v % w;
    let mut whole = (v - rest) / w;
    if rest < 0.0 {
        rest += w;
        whole -= 1.0;
    }
    let _ = rest;
    let down = whole.floor();
    (if whole - down > 0.5 { down + 1.0 } else { down }) as i64
}

/// geometry_utils.point_to_segment_distance
fn point_to_segment(px: f64, py: f64, x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    let (dx, dy) = (x2 - x1, y2 - y1);
    let long = dx * dx + dy * dy;
    if long < 1e-10 {
        return (squared(px - x1) + squared(py - y1)).sqrt();
    }
    let t = ((px - x1) * dx + (py - y1) * dy) / long;
    let t = if t < 1.0 { t } else { 1.0 };
    let t = if t > 0.0 { t } else { 0.0 };
    (squared(px - (x1 + t * dx)) + squared(py - (y1 + t * dy))).sqrt()
}

fn ccw(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> bool {
    (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)
}

type Line = (f64, f64, f64, f64);

fn cross(a: &Line, b: &Line) -> bool {
    ccw(a.0, a.1, b.0, b.1, b.2, b.3) != ccw(a.2, a.3, b.0, b.1, b.2, b.3) && ccw(a.0, a.1, a.2, a.3, b.0, b.1) != ccw(a.0, a.1, a.2, a.3, b.2, b.3)
}

/// geometry_utils.segment_to_segment_distance
fn segment_to_segment(a: &Line, b: &Line) -> f64 {
    if cross(a, b) {
        return 0.0;
    }
    point_to_segment(a.0, a.1, b.0, b.1, b.2, b.3)
        .min(point_to_segment(a.2, a.3, b.0, b.1, b.2, b.3))
        .min(point_to_segment(b.0, b.1, a.0, a.1, a.2, a.3))
        .min(point_to_segment(b.2, b.3, a.0, a.1, a.2, a.3))
}

/// check_connected.point_on_segment
fn on_segment(px: f64, py: f64, l: &Line, tolerance: f64) -> bool {
    let &(x1, y1, x2, y2) = l;
    if !(x1.min(x2) - tolerance <= px && px <= x1.max(x2) + tolerance && y1.min(y2) - tolerance <= py && py <= y1.max(y2) + tolerance) {
        return false;
    }
    let (dx, dy) = (x2 - x1, y2 - y1);
    let long = dx * dx + dy * dy;
    if long < 1e-10 {
        return (px - x1).abs() < tolerance && (py - y1).abs() < tolerance;
    }
    let t = (((px - x1) * dx + (py - y1) * dy) / long).min(1.0).max(0.0);
    squared(px - (x1 + t * dx)) + squared(py - (y1 + t * dy)) <= tolerance * tolerance
}

/// check_drc._point_in_poly
fn inside(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    let (mut in_it, mut before) = (false, poly[poly.len() - 1]);
    for &here in poly {
        if (here.1 > y) != (before.1 > y) && x < (before.0 - here.0) * (y - here.1) / (before.1 - here.1) + here.0 {
            in_it = !in_it;
        }
        before = here;
    }
    in_it
}

fn sides(poly: &[(f64, f64)]) -> impl Iterator<Item = Line> + '_ {
    (0..poly.len()).map(|k| (poly[k].0, poly[k].1, poly[(k + 1) % poly.len()].0, poly[(k + 1) % poly.len()].1))
}

/// A pad's copper: a rectangle with round corners, turned, or polygons
struct Copper {
    x: f64,
    y: f64,
    sx: f64,
    sy: f64,
    corner: f64,
    turn: Option<(f64, f64)>,
    polygons: Option<Vec<Vec<(f64, f64)>>>,
    /// no outline: a place where something ends
    point: bool,
}

impl Copper {
    fn read(pad: &Bound<'_, PyAny>) -> PyResult<Copper> {
        let py = pad.py();
        let number = |name: &Bound<'_, pyo3::types::PyString>| -> PyResult<f64> {
            Ok(match pad.getattr_opt(name)? {
                Some(v) if !v.is_none() => v.extract()?,
                _ => 0.0,
            })
        };
        let (sx, sy) = (number(intern!(py, "size_x"))?, number(intern!(py, "size_y"))?);
        let shape: String = match pad.getattr_opt(intern!(py, "shape"))? {
            Some(s) if !s.is_none() => s.extract()?,
            _ => String::new(),
        };
        let corner = match shape.as_str() {
            "circle" | "oval" => sx.min(sy) / 2.0,
            "roundrect" => number(intern!(py, "roundrect_rratio"))? * sx.min(sy),
            _ => 0.0,
        };
        let turned = number(intern!(py, "rect_rotation"))?;
        let turn = (turned != 0.0).then(|| {
            let rad = turned * (std::f64::consts::PI / 180.0);
            (rad.cos(), rad.sin())
        });
        let polygons = match pad.getattr_opt(intern!(py, "polygons"))? {
            Some(p) if !p.is_none() && p.len()? > 0 => {
                let mut out = vec![];
                for poly in p.try_iter()? {
                    let mut ring = vec![];
                    for corner in poly?.try_iter()? {
                        let corner = corner?;
                        ring.push((corner.get_item(0)?.extract()?, corner.get_item(1)?.extract()?));
                    }
                    if !ring.is_empty() {
                        out.push(ring);
                    }
                }
                Some(out)
            }
            _ => None,
        };
        let point = shape.is_empty() || (sx <= 0.0 && sy <= 0.0);
        Ok(Copper { x: number(intern!(py, "global_x"))?, y: number(intern!(py, "global_y"))?, sx, sy, corner, turn, polygons, point })
    }

    /// check_connected._pad_bounding_radius
    fn radius(&self) -> f64 {
        exact_hypot(self.sx, self.sy) / 2.0
    }

    /// check_drc.point_to_pad_distance
    fn to_point(&self, px: f64, py: f64) -> f64 {
        if let Some(polys) = &self.polygons {
            let mut best = f64::INFINITY;
            for poly in polys {
                if inside(px, py, poly) {
                    return 0.0;
                }
                for (ax, ay, bx, by) in sides(poly) {
                    best = best.min(point_to_segment(px, py, ax, ay, bx, by));
                }
            }
            return best;
        }
        let (mut x, mut y) = (px, py);
        if let Some((c, s)) = self.turn {
            let (dx, dy) = (px - self.x, py - self.y);
            (x, y) = (self.x + dx * c + dy * s, self.y - dx * s + dy * c);
        }
        let (rx, ry, hx, hy, r) = ((x - self.x).abs(), (y - self.y).abs(), self.sx / 2.0, self.sy / 2.0, self.corner);
        if r > 0.0 {
            let (ix, iy) = (hx - r, hy - r);
            if rx > ix && ry > iy {
                let (dx, dy) = (rx - ix, ry - iy);
                return ((dx * dx + dy * dy).sqrt() - r).max(0.0);
            }
        }
        let (dx, dy) = ((rx - hx).max(0.0), (ry - hy).max(0.0));
        (dx * dx + dy * dy).sqrt()
    }

    /// check_connected._point_in_pad
    fn holds(&self, px: f64, py: f64, margin: f64) -> bool {
        let (dx, dy, reach) = (px - self.x, py - self.y, self.sx.max(self.sy) / 2.0 + margin);
        dx * dx + dy * dy <= reach * reach * 2.0 && self.to_point(px, py) <= margin
    }

    /// geometry_utils.pad_copper_core: polygons, and how far the copper reaches round them
    fn core(&self) -> (Vec<Vec<(f64, f64)>>, f64) {
        if let Some(polys) = &self.polygons {
            return (polys.clone(), 0.0);
        }
        let (hx, hy) = (self.sx / 2.0, self.sy / 2.0);
        let r = self.corner.min(hx).min(hy);
        let (ix, iy) = (hx - r, hy - r);
        let ring = [(-ix, -iy), (ix, -iy), (ix, iy), (-ix, iy)].map(|(lx, ly)| match self.turn {
            Some((c, s)) => (self.x + lx * c - ly * s, self.y + lx * s + ly * c),
            None => (self.x + lx, self.y + ly),
        });
        (vec![ring.to_vec()], r)
    }

    /// check_connected.track_reaches_pad
    fn touched_by(&self, track: &Line, width: f64, tolerance: f64) -> bool {
        let reach = (width / 2.0 - 1e-6).max(tolerance);
        if point_to_segment(self.x, self.y, track.0, track.1, track.2, track.3) > self.radius() + reach {
            return false;
        }
        let (core, r) = self.core();
        let mut best = f64::INFINITY;
        for poly in &core {
            if inside(track.0, track.1, poly) || inside(track.2, track.3, poly) {
                return true;
            }
            for side in sides(poly) {
                best = best.min(segment_to_segment(track, &side));
            }
        }
        (best - r).max(0.0) <= reach
    }

    /// check_connected._pads_join
    fn joins(&self, other: &Copper, tolerance: f64, meeting: f64) -> bool {
        match (self.point, other.point) {
            (true, true) => return exact_hypot(self.x - other.x, self.y - other.y) <= tolerance,
            (true, false) => return other.to_point(self.x, self.y) <= tolerance,
            (false, true) => return self.to_point(other.x, other.y) <= tolerance,
            _ => {}
        }
        let ((a, ra), (b, rb)) = (self.core(), other.core());
        let far = ra + rb + meeting + 1e-3; // (sides farther apart than that decide nothing)
        for pa in &a {
            for pb in &b {
                if inside(pa[0].0, pa[0].1, pb) || inside(pb[0].0, pb[0].1, pa) {
                    return true;
                }
                let around = |p: &[(f64, f64)]| p.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
                                                              |b, c| (b.0.min(c.0), b.1.min(c.1), b.2.max(c.0), b.3.max(c.1)));
                let meets = |s: &Line, b: &Line| s.0.min(s.2) <= b.2 + far && s.0.max(s.2) >= b.0 - far && s.1.min(s.3) <= b.3 + far && s.1.max(s.3) >= b.1 - far;
                let (round_a, round_b) = (around(pa), around(pb));
                let (of_a, of_b): (Vec<Line>, Vec<Line>) = (sides(pa).filter(|s| meets(s, &round_b)).collect(), sides(pb).filter(|s| meets(s, &round_a)).collect());
                for s in &of_a {
                    let round_s = (s.0.min(s.2), s.1.min(s.3), s.0.max(s.2), s.1.max(s.3));
                    if of_b.iter().any(|t| meets(t, &round_s) && (segment_to_segment(s, t) - ra - rb).max(0.0) <= meeting) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

struct Pad {
    copper: Copper,
    /// its copper on a layer where that is another's (a padstack)
    on: Vec<(usize, Copper)>,
    drilled: bool,
    /// bits of the net's copper layers: those it has copper on, and those of them on which its hole alone joins
    layers: u64,
    hole_only: u64,
    hole: (Line, f64),
    first: u32,
}

impl Pad {
    fn on(&self, layer: usize) -> &Copper {
        self.on.iter().find(|c| c.0 == layer).map_or(&self.copper, |c| &c.1)
    }

    /// connectivity.copper_reaches_pad_hole
    fn hole_reached(&self, x: f64, y: f64, radius: f64) -> bool {
        let ((ax, ay, bx, by), r) = self.hole;
        let (dx, dy) = (bx - ax, by - ay);
        let long = dx * dx + dy * dy;
        let t = if long < 1e-12 { 0.0 } else { (((x - ax) * dx + (y - ay) * dy) / long).min(1.0).max(0.0) };
        exact_hypot(x - (ax + t * dx), y - (ay + t * dy)) <= r + radius
    }
}

struct Track {
    line: Line,
    width: f64,
    layer: usize,
}

struct Via {
    x: f64,
    y: f64,
    size: f64,
    layers: u64,
    first: u32,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Start,
    End,
    Via,
    Pad,
}

struct Point {
    x: f64,
    y: f64,
    layer: usize,
    id: u32,
    size: f64,
    kind: Kind,
    of: u32,
}

/// Things at a point by cells of a size, as check_connected.SpatialIndex: `near` hands them over column by column, cell by cell, and in a cell as they were put in
struct Cells {
    size: f64,
    at: Vec<(usize, i64, i64, u32)>,
}

impl Cells {
    fn new(size: f64, its: impl Iterator<Item = (usize, f64, f64, u32)>) -> Cells {
        let mut at: Vec<_> = its.map(|(layer, x, y, k)| (layer, floor_div(x, size), floor_div(y, size), k)).collect();
        at.sort_by_key(|c| (c.0, c.1, c.2)); // (those of one cell stay in their order)
        Cells { size, at }
    }

    fn near(&self, layer: usize, x: f64, y: f64, radius: f64, mut f: impl FnMut(u32)) {
        let (gx, gy, n) = (floor_div(x, self.size), floor_div(y, self.size), (radius / self.size) as i64 + 1);
        let mut k = self.at.partition_point(|c| (c.0, c.1, c.2) < (layer, gx - n, gy - n));
        while k < self.at.len() {
            let c = self.at[k];
            if c.0 != layer || c.1 > gx + n {
                break;
            }
            if c.2 < gy - n {
                k += self.at[k..].partition_point(|d| (d.0, d.1, d.2) < (layer, c.1, gy - n));
            } else if c.2 > gy + n {
                k += self.at[k..].partition_point(|d| (d.0, d.1, d.2) < (layer, c.1 + 1, gy - n));
            } else {
                f(c.3);
                k += 1;
            }
        }
    }
}

/// The tracks by the cells their lines go through; `in_order` puts those that were found in the order in which the boxes round them come, as check_connected.SegmentIndex
struct Lines {
    size: f64,
    /// of each track the lowest cell of its box and its highest
    boxes: Vec<(i64, i64, i64, i64)>,
    at: Vec<(usize, i64, i64, u32)>,
}

impl Lines {
    fn new(size: f64, tracks: &[Option<Track>]) -> Lines {
        let (mut boxes, mut at) = (vec![], vec![]);
        for (k, t) in tracks.iter().enumerate() {
            let Some(t) = t else {
                boxes.push((0, 0, -1, -1));
                continue;
            };
            let (x1, y1, x2, y2) = t.line;
            let (gx1, gy1, gx2, gy2) = (floor_div(x1.min(x2), size), floor_div(y1.min(y2), size), floor_div(x1.max(x2), size), floor_div(y1.max(y2), size));
            boxes.push((gx1, gy1, gx2, gy2));
            let slanted = gx2 - gx1 > 2 && gy2 - gy1 > 2;
            let up = if slanted { (y2 - y1) / (x2 - x1) } else { 0.0 };
            for gx in gx1..=gx2 {
                let (mut from, mut to) = (gy1, gy2);
                if slanted {
                    // (the line's cells column by column, a hundredth of a cell wider for the rounding)
                    let a = y1 + ((gx as f64 - 0.01) * size - x1) * up;
                    let b = y1 + ((gx as f64 + 1.01) * size - x1) * up;
                    from = from.max(((a.min(b) - 0.01 * size) / size).floor() as i64);
                    to = to.min(((a.max(b) + 0.01 * size) / size).floor() as i64);
                }
                at.extend((from..=to).map(|gy| (t.layer, gx, gy, k as u32)));
            }
        }
        at.sort_unstable();
        Lines { size, boxes, at }
    }

    /// The tracks with a cell among those round (x, y), a cell either way or as many as `radius` takes, that are `found`, in the order of the boxes round them
    fn near(&self, layer: usize, x: f64, y: f64, radius: f64, found: impl Fn(u32) -> bool, out: &mut Vec<u32>) {
        let (gx, gy) = (floor_div(x, self.size), floor_div(y, self.size));
        let r = if radius > self.size { floor_div(radius, self.size) + 1 } else { 1 };
        out.clear();
        for cx in gx - r..=gx + r {
            let mut k = self.at.partition_point(|c| (c.0, c.1, c.2) < (layer, cx, gy - r));
            while k < self.at.len() && self.at[k].0 == layer && self.at[k].1 == cx && self.at[k].2 <= gy + r {
                let t = self.at[k].3;
                if !out.contains(&t) && found(t) {
                    out.push(t);
                }
                k += 1;
            }
        }
        if out.len() > 1 {
            out.sort_by_key(|&t| {
                let b = self.boxes[t as usize];
                (b.0.max(gx - r), b.1.max(gy - r), t)
            });
        }
    }
}

/// geometry_utils.UnionFind over the points, the same root for the same joints in the same order
struct Parts {
    up: Vec<u32>,
    rank: Vec<u32>,
}

impl Parts {
    fn root(&mut self, mut k: u32) -> u32 {
        while self.up[k as usize] != k {
            let next = self.up[self.up[k as usize] as usize];
            self.up[k as usize] = next;
            k = next;
        }
        k
    }

    fn join(&mut self, a: u32, b: u32) {
        let (mut a, mut b) = (self.root(a), self.root(b));
        if a == b {
            return;
        }
        if self.rank[a as usize] < self.rank[b as usize] {
            (a, b) = (b, a);
        }
        self.up[b as usize] = a;
        if self.rank[a as usize] == self.rank[b as usize] {
            self.rank[a as usize] += 1;
        }
    }
}

#[pyclass]
pub struct NetJoins {
    names: Vec<String>,
    /// the net's copper layers, in the order of the stack: which of `names` each is
    copper: Vec<usize>,
    tracks: Vec<Option<Track>>,
    vias: Vec<Via>,
    pads: Vec<Pad>,
    points: Vec<Point>,
    ids: u32,
    parts: Parts,
    edges: Vec<(u32, u32)>,
    tolerance: f64,
    strict: Option<f64>,
    via_margin: Option<f64>,
    near_copper: f64,
    pads_meet: f64,
}

/// Each layer's name once
fn name_of(names: &mut Vec<String>, layer: &Bound<'_, PyAny>) -> PyResult<usize> {
    let s: &str = &layer.extract::<std::borrow::Cow<'_, str>>()?;
    Ok(match names.iter().position(|n| n == s) {
        Some(k) => k,
        None => {
            names.push(s.to_string());
            names.len() - 1
        }
    })
}

fn stack_order(name: &str) -> (i32, i64, String) {
    let inner = name.strip_prefix("In").and_then(|n| n.strip_suffix(".Cu"));
    match name {
        "F.Cu" => (0, 0, String::new()),
        "B.Cu" => (2, 0, String::new()),
        _ if inner.is_some() => (1, inner.unwrap().parse().unwrap_or(999), String::new()),
        _ => (3, 0, name.to_string()),
    }
}

/// geometry_utils._copper_order
fn copper_order(name: &str) -> i64 {
    match name {
        "F.Cu" => 0,
        "B.Cu" => 10_000,
        _ => name.strip_prefix("In").and_then(|n| n.strip_suffix(".Cu")).filter(|n| !n.is_empty() && n.bytes().all(|c| c.is_ascii_digit()))
            .and_then(|n| n.parse().ok()).unwrap_or(-1),
    }
}

impl NetJoins {
    fn union(&mut self, a: u32, b: u32) {
        self.parts.join(a, b);
        self.edges.push((a, b));
    }

    fn bits(&self, k: u64) -> impl Iterator<Item = usize> + '_ {
        (0..self.copper.len()).filter(move |&l| k >> l & 1 != 0)
    }
}

#[pymethods]
impl NetJoins {
    /// `zone_layers`: the layers of the net's pours, as the caller takes them for copper. `pad_on_layer`: kicad_parser's, asked for a pad whose copper is another on
    /// some layer; `pad_drill_capsule`: asked for its hole. `strict`: how deep two tracks have to overlap in the strict view, None in the other; `near_copper` and
    /// `pads_meet`: check_connected.NEAR_COPPER and PAD_JOIN_EPS. The other arguments are check_net_connectivity's own.
    #[new]
    #[pyo3(signature = (segments, vias, pads, zone_layers, tolerance, strict, via_in_pad_margin, unflashed_hole_only, pad_on_layer, pad_drill_capsule, near_copper, pads_meet))]
    #[allow(clippy::too_many_arguments)]
    fn new(py: Python<'_>, segments: &Bound<'_, PyAny>, vias: &Bound<'_, PyAny>, pads: &Bound<'_, PyAny>, zone_layers: Vec<String>, tolerance: f64, strict: Option<f64>,
           via_in_pad_margin: Option<f64>, unflashed_hole_only: bool, pad_on_layer: &Bound<'_, PyAny>, pad_drill_capsule: &Bound<'_, PyAny>, near_copper: f64,
           pads_meet: f64) -> PyResult<Self> {
        let (mut names, mut is_copper) = (Vec::<String>::new(), Vec::<bool>::new());
        let note = |names: &Vec<String>, is: &mut Vec<bool>, k: usize| {
            is.resize(names.len(), false);
            is[k] = true;
        };
        let mut tracks = vec![];
        for s in segments.try_iter()? {
            let s = s?;
            let layer = name_of(&mut names, &s.getattr(intern!(py, "layer"))?)?;
            if names[layer].ends_with(".Cu") {
                note(&names, &mut is_copper, layer);
            }
            let truth = |name| -> PyResult<bool> { s.getattr_opt(name)?.map_or(Ok(false), |v: Bound<'_, PyAny>| v.is_truthy()) };
            let mut width: f64 = s.getattr(intern!(py, "width"))?.extract()?;
            // check_connected.conducting_stroke
            if truth(intern!(py, "graphic"))? {
                if truth(intern!(py, "owner_ref"))? {
                    tracks.push(None);
                    continue;
                }
                if let Some(drawn) = s.getattr_opt(intern!(py, "drawn_width"))?.filter(|d| !d.is_none()) {
                    width = drawn.extract()?;
                }
            }
            let at = |name| -> PyResult<f64> { s.getattr(name)?.extract() };
            let line = (at(intern!(py, "start_x"))?, at(intern!(py, "start_y"))?, at(intern!(py, "end_x"))?, at(intern!(py, "end_y"))?);
            tracks.push(Some(Track { line, width, layer }));
        }
        // (a via's layers, where it is one through part of the stack; what a pad's list names)
        let mut of_via: Vec<(Option<(i64, i64)>, Bound<'_, PyAny>)> = vec![];
        for v in vias.try_iter()? {
            let v = v?;
            let mut ends = None;
            let layers = v.getattr(intern!(py, "layers"))?;
            if layers.is_truthy()? {
                let mut orders = vec![];
                for l in layers.try_iter()? {
                    let k = name_of(&mut names, &l?)?;
                    if names[k].ends_with(".Cu") {
                        note(&names, &mut is_copper, k);
                    }
                    orders.push(copper_order(&names[k]));
                }
                let partial = match v.getattr_opt(intern!(py, "via_type"))? {
                    Some(t) if !t.is_none() => matches!(&*t.extract::<std::borrow::Cow<'_, str>>()?, "blind" | "buried" | "micro"),
                    _ => false,
                };
                if partial && orders.len() >= 2 {
                    let (a, b) = (orders[0], orders[orders.len() - 1]);
                    ends = Some((a.min(b), a.max(b)));
                }
            }
            of_via.push((ends, v));
        }
        let mut of_pad: Vec<(Vec<usize>, Bound<'_, PyAny>)> = vec![];
        for p in pads.try_iter()? {
            let (p, mut on) = (p?, vec![]);
            for l in p.getattr(intern!(py, "layers"))?.try_iter()? {
                let k = name_of(&mut names, &l?)?;
                if names[k].ends_with(".Cu") && !names[k].starts_with('*') {
                    note(&names, &mut is_copper, k);
                }
                on.push(k);
            }
            of_pad.push((on, p));
        }
        for l in &zone_layers {
            let k = names.iter().position(|n| n == l).unwrap_or_else(|| {
                names.push(l.clone());
                names.len() - 1
            });
            note(&names, &mut is_copper, k);
        }
        is_copper.resize(names.len(), false);
        let mut copper: Vec<usize> = (0..names.len()).filter(|&k| is_copper[k]).collect();
        copper.sort_by_key(|&k| stack_order(&names[k]));
        if copper.is_empty() {
            for l in ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"] {
                copper.push(names.iter().position(|n| n == l).unwrap_or_else(|| {
                    names.push(l.to_string());
                    names.len() - 1
                }));
            }
        }
        if copper.len() > 64 {
            return Err(PyValueError::new_err("more than 64 copper layers"));
        }
        let every = if copper.len() == 64 { u64::MAX } else { (1u64 << copper.len()) - 1 };
        let bit = |k: usize| copper.iter().position(|&c| c == k).map_or(0, |l| 1u64 << l);
        let named = |n: &str| names.iter().position(|m| m == n).map_or(0, bit);

        let (mut points, mut ids, mut first) = (vec![], 0u32, Vec::<(u32, u32)>::new());
        for (k, t) in tracks.iter().enumerate() {
            if let Some(t) = t {
                points.push(Point { x: t.line.0, y: t.line.1, layer: t.layer, id: ids, size: t.width, kind: Kind::Start, of: k as u32 });
                points.push(Point { x: t.line.2, y: t.line.3, layer: t.layer, id: ids + 1, size: t.width, kind: Kind::End, of: k as u32 });
                first.push((ids, ids + 1));
            }
            ids += 2;
        }
        let mut on_layers = |points: &mut Vec<Point>, first: &mut Vec<(u32, u32)>, layers: u64, x: f64, y: f64, size: f64, kind: Kind, of: u32| {
            let from = ids;
            for (_, &l) in copper.iter().enumerate().filter(|(k, _)| layers >> k & 1 != 0) {
                points.push(Point { x, y, layer: l, id: ids, size, kind, of });
                ids += 1;
            }
            first.extend((from + 1..ids).map(|k| (from, k)));
            from
        };
        let mut its_vias = vec![];
        for (k, (ends, v)) in of_via.iter().enumerate() {
            let layers = match ends {
                Some((a, b)) if *a >= 0 => copper.iter().enumerate().filter(|(_, &c)| {
                    let o = copper_order(&names[c]);
                    o < 0 || (*a <= o && o <= *b)
                }).fold(0u64, |m, (l, _)| m | 1 << l),
                _ => every,
            };
            let layers = if layers == 0 { every } else { layers };
            let (x, y) = (v.getattr(intern!(py, "x"))?.extract()?, v.getattr(intern!(py, "y"))?.extract()?);
            let size = v.getattr_opt(intern!(py, "size"))?.map_or(Ok(0.6), |s| s.extract())?;
            let from = on_layers(&mut points, &mut first, layers, x, y, size, Kind::Via, k as u32);
            its_vias.push(Via { x, y, size, layers: copper.iter().enumerate().filter(|(l, &c)| layers >> l & 1 != 0 && names[c].ends_with(".Cu")).fold(0, |m, (l, _)| m | 1 << l), first: from });
        }
        let mut its_pads = vec![];
        for (k, (on, p)) in of_pad.iter().enumerate() {
            // net_queries.expand_pad_layers
            let layers = on.iter().fold(0u64, |m, &l| m | match names[l].as_str() {
                "*.Cu" => every,
                "F&B.Cu" | "F&B" => named("F.Cu") | named("B.Cu"),
                n if n.ends_with(".Cu") => bit(l),
                _ => 0,
            });
            let base = Copper::read(p)?;
            let from = on_layers(&mut points, &mut first, layers, base.x, base.y, if strict.is_some() { 0.0 } else { 0.4 }, Kind::Pad, k as u32);
            let other = |name| -> PyResult<bool> { Ok(p.getattr_opt(name)?.is_some_and(|v: Bound<'_, PyAny>| !v.is_none())) };
            let mut on = vec![];
            if other(intern!(py, "layer_copper"))? || other(intern!(py, "join_polygons"))? {
                for (l, &c) in copper.iter().enumerate().filter(|(l, _)| layers >> l & 1 != 0) {
                    let there = pad_on_layer.call1((p, names[c].as_str(), true))?;
                    if !there.is(p) {
                        on.push((l, Copper::read(&there)?));
                    }
                }
            }
            let drill: f64 = p.getattr_opt(intern!(py, "drill"))?.filter(|d| !d.is_none()).map_or(Ok(0.0), |d| d.extract())?;
            // connectivity.pad_unflashed_layers
            let (mut hole_only, mut hole) = (0, ((0.0, 0.0, 0.0, 0.0), 0.0));
            if unflashed_hole_only && drill > 0.0 {
                let text = |name| -> PyResult<String> { p.getattr_opt(name)?.filter(|v: &Bound<'_, PyAny>| !v.is_none()).map_or(Ok(String::new()), |v| v.extract()) };
                let mode = text(intern!(py, "unconnected_layer_mode"))?;
                if !mode.is_empty() && mode != "keep_all" && text(intern!(py, "pad_type"))? != "np_thru_hole" {
                    hole_only = layers & if mode == "remove_except_start_end" { !(named("F.Cu") | named("B.Cu")) } else { u64::MAX };
                    let (a, b, r): ((f64, f64), (f64, f64), f64) = pad_drill_capsule.call1((p,))?.extract()?;
                    hole = ((a.0, a.1, b.0, b.1), r);
                }
            }
            its_pads.push(Pad { copper: base, on, drilled: drill > 0.0, layers, hole_only, hole, first: from });
        }
        let parts = Parts { up: (0..ids).collect(), rank: vec![0; ids as usize] };
        let mut made = NetJoins { names, copper, tracks, vias: its_vias, pads: its_pads, points, ids, parts, edges: vec![], tolerance, strict, via_margin: via_in_pad_margin,
                                  near_copper, pads_meet };
        for (a, b) in first {
            made.union(a, b);
        }
        Ok(made)
    }

    /// (their ids, x, y, size, kind: 0 and 1 the two ends of a track, 2 a via, 3 a pad; the how manieth of its kind it is) of the net's points on a layer, or all, as arrays
    #[pyo3(signature = (layer=None))]
    #[allow(clippy::type_complexity)]
    fn points<'py>(&self, py: Python<'py>, layer: Option<&str>) -> (Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<f64>>, Bound<'py, PyArray1<f64>>, Bound<'py, PyArray1<f64>>,
                                                                     Bound<'py, PyArray1<u8>>, Bound<'py, PyArray1<i64>>, Vec<String>) {
        let its: Vec<&Point> = self.points.iter().filter(|p| layer.is_none_or(|l| self.names[p.layer] == l)).collect();
        (its.iter().map(|p| p.id as i64).collect::<Vec<_>>().into_pyarray(py), its.iter().map(|p| p.x).collect::<Vec<_>>().into_pyarray(py),
         its.iter().map(|p| p.y).collect::<Vec<_>>().into_pyarray(py), its.iter().map(|p| p.size).collect::<Vec<_>>().into_pyarray(py),
         its.iter().map(|p| p.kind as u8).collect::<Vec<_>>().into_pyarray(py), its.iter().map(|p| p.of as i64).collect::<Vec<_>>().into_pyarray(py),
         if layer.is_none() { its.iter().map(|p| self.names[p.layer].clone()).collect() } else { vec![] })
    }

    /// The pairs of points are joined, one after the other
    fn join(&mut self, pairs: Vec<(u32, u32)>) {
        for (a, b) in pairs {
            self.union(a, b);
        }
    }

    /// All that touches is joined
    fn touch(&mut self) {
        let tolerance = self.tolerance;
        let mut found: Vec<(u32, u32)> = vec![];
        // Points near one another
        let most = self.points.iter().fold(0.0f64, |m, p| m.max(p.size));
        let reach = (most / 4.0).max(tolerance);
        let by_place = Cells::new((reach * 1.01).max(0.05), self.points.iter().enumerate().map(|(k, p)| (p.layer, p.x, p.y, k as u32)));
        for (k, a) in self.points.iter().enumerate() {
            let off_its_copper = |p: &Point, x: f64, y: f64| {
                // (a pad's own copper, by more than the thinnest track's half)
                p.kind == Kind::Pad && !self.pads[p.of as usize].copper.point && {
                    let pad = &self.pads[p.of as usize];
                    let on = self.copper.iter().position(|&c| c == p.layer).unwrap_or(usize::MAX);
                    !pad.on(on).holds(x, y, self.near_copper)
                }
            };
            by_place.near(a.layer, a.x, a.y, reach, |j| {
                let b = &self.points[j as usize];
                if j as usize <= k {
                    return;
                }
                let near = (a.size.max(b.size) / 4.0).max(tolerance);
                if (a.x - b.x).abs() < near && (a.y - b.y).abs() < near && !(off_its_copper(a, b.x, b.y) || off_its_copper(b, a.x, a.y)) {
                    found.push((a.id, b.id));
                }
            });
        }
        // Pads whose copper meets
        let with_copper: Vec<usize> = (0..self.pads.len()).filter(|&k| self.pads[k].layers != 0).collect();
        if with_copper.len() > 1 {
            let radius: Vec<f64> = self.pads.iter().map(|p| p.copper.radius()).collect();
            let widest = with_copper.iter().fold(0.0f64, |m, &k| m.max(radius[k]));
            let by_place = Cells::new(1.0, with_copper.iter().map(|&k| (0, self.pads[k].copper.x, self.pads[k].copper.y, k as u32)));
            for &k in &with_copper {
                let a = &self.pads[k];
                by_place.near(0, a.copper.x, a.copper.y, radius[k] + widest + tolerance, |j| {
                    let (j, b) = (j as usize, &self.pads[j as usize]);
                    if j <= k || (!a.drilled && !b.drilled && a.layers & b.layers == 0) {
                        return;
                    }
                    let (dx, dy, reach) = (a.copper.x - b.copper.x, a.copper.y - b.copper.y, radius[k] + radius[j] + tolerance);
                    if dx * dx + dy * dy <= reach * reach && a.copper.joins(&b.copper, tolerance, self.pads_meet) {
                        found.push((a.first, b.first));
                    }
                });
            }
        }
        // Vias in a pad's copper
        if !self.vias.is_empty() && !with_copper.is_empty() {
            let widest = self.vias.iter().fold(0.0f64, |m, v| m.max(v.size / 2.0));
            let by_place = Cells::new(1.0, self.vias.iter().enumerate().map(|(k, v)| (0, v.x, v.y, k as u32)));
            for &k in &with_copper {
                let p = &self.pads[k];
                by_place.near(0, p.copper.x, p.copper.y, p.copper.sx.max(p.copper.sy) / 2.0 + tolerance + widest, |j| {
                    let v = &self.vias[j as usize];
                    let shared = v.layers & p.layers;
                    if shared == 0 {
                        return;
                    }
                    let margin = self.via_margin.unwrap_or(v.size / 2.0 - 1e-6).max(tolerance);
                    if if shared & !p.hole_only == 0 { p.hole_reached(v.x, v.y, margin) } else { self.bits(shared & !p.hole_only).any(|l| p.on(l).holds(v.x, v.y, margin)) } {
                        found.push((p.first, v.first));
                    }
                });
            }
        }
        // Tracks that end in a pad's copper
        if !with_copper.is_empty() && !self.tracks.is_empty() {
            let ends = self.tracks.iter().enumerate().filter_map(|(k, t)| t.as_ref().map(|t| (k as u32, t))).filter(|(_, t)| self.names[t.layer].ends_with(".Cu"))
                .flat_map(|(k, t)| [(t.layer, t.line.0, t.line.1, 2 * k), (t.layer, t.line.2, t.line.3, 2 * k + 1)]);
            let by_place = Cells::new(1.0, ends);
            for &k in &with_copper {
                let p = &self.pads[k];
                for l in self.bits(p.layers) {
                    by_place.near(self.copper[l], p.copper.x, p.copper.y, p.copper.sx.max(p.copper.sy) / 2.0 + tolerance, |id| {
                        let t = self.tracks[id as usize / 2].as_ref().unwrap();
                        let (x, y) = if id % 2 == 0 { (t.line.0, t.line.1) } else { (t.line.2, t.line.3) };
                        let margin = (t.width / 2.0 - 1e-6).max(tolerance);
                        if if p.hole_only >> l & 1 != 0 { p.hole_reached(x, y, margin) } else { p.on(l).holds(x, y, margin) } {
                            found.push((p.first, id));
                        }
                    });
                }
            }
        }
        // Tracks across a pad
        let widest = self.tracks.iter().flatten().fold(0.0f64, |m, t| m.max(t.width));
        let lines = Lines::new((((most + widest) / 2.0).max(tolerance) * 1.01).max(0.05), &self.tracks);
        let track = |k: u32| self.tracks[k as usize].as_ref().unwrap();
        let mut its = vec![];
        if !self.tracks.is_empty() {
            for &k in &with_copper {
                let p = &self.pads[k];
                for l in self.bits(p.layers) {
                    if p.hole_only >> l & 1 != 0 {
                        let (h, r) = p.hole;
                        lines.near(self.copper[l], (h.0 + h.2) / 2.0, (h.1 + h.3) / 2.0, widest / 2.0 + r + exact_hypot(h.2 - h.0, h.3 - h.1) / 2.0,
                                   |t| segment_to_segment(&track(t).line, &h) <= track(t).width / 2.0 + r, &mut its);
                    } else {
                        lines.near(self.copper[l], p.copper.x, p.copper.y, widest / 2.0 + p.copper.radius(), |t| p.on(l).touched_by(&track(t).line, track(t).width, tolerance), &mut its);
                    }
                    found.extend(its.iter().map(|&t| (p.first, 2 * t)));
                }
            }
        }
        // Points on the body of a track
        let least = self.strict.unwrap_or(1e-6);
        for p in &self.points {
            lines.near(p.layer, p.x, p.y, ((p.size + widest) / 2.0).max(tolerance), |t| {
                if p.kind as u8 <= 1 && p.of == t {
                    return false;
                }
                let t = track(t);
                let reach = match p.kind {
                    Kind::Start | Kind::End => ((p.size + t.width) / 2.0 - least).max(tolerance),
                    Kind::Via => ((p.size + t.width) / 2.0 - least).max(p.size / 2.0).max(tolerance),
                    Kind::Pad => (t.width / 2.0).max(tolerance),
                };
                on_segment(p.x, p.y, &t.line, reach)
            }, &mut its);
            found.extend(its.iter().map(|&t| (p.id, 2 * t)));
        }
        for (a, b) in found {
            self.union(a, b);
        }
        self.join_crossings(&lines);
    }

    /// (how many points there are; each pad's point on each layer; {pad: its first point}; {via: its first point}; {via: all its points}; the joints)
    #[allow(clippy::type_complexity)]
    fn graph<'py>(&self, py: Python<'py>) -> PyResult<(u32, Bound<'py, PyDict>, Bound<'py, PyDict>, Bound<'py, PyDict>, Bound<'py, PyList>)> {
        let (pads, vias, via_points) = (PyDict::new(py), PyDict::new(py), PyDict::new(py));
        for (k, p) in self.pads.iter().enumerate().filter(|(_, p)| p.layers != 0) {
            pads.set_item(k, p.first)?;
        }
        for (k, v) in self.vias.iter().enumerate() {
            vias.set_item(k, v.first)?;
        }
        let mut of: Vec<Vec<u32>> = vec![vec![]; self.vias.len()];
        for p in self.points.iter().filter(|p| p.kind == Kind::Via) {
            of[p.of as usize].push(p.id);
        }
        for (k, its) in of.into_iter().enumerate() {
            via_points.set_item(k, its)?;
        }
        let edges = PyList::new(py, self.edges.iter().map(|&(a, b)| PyTuple::new(py, [a, b]).unwrap()))?;
        Ok((self.ids, pads, vias, via_points, edges))
    }

    /// (the ids of the pads' points, one for each layer; each one's pad; its layer's name; the part each is of)
    fn pad_points(&mut self) -> (Vec<u32>, Vec<u32>, Vec<String>, Vec<u32>) {
        let its: Vec<(u32, u32, usize)> = self.points.iter().filter(|p| p.kind == Kind::Pad).map(|p| (p.id, p.of, p.layer)).collect();
        let roots = its.iter().map(|p| self.parts.root(p.0)).collect();
        (its.iter().map(|p| p.0).collect(), its.iter().map(|p| p.1).collect(), its.iter().map(|p| self.names[p.2].clone()).collect(), roots)
    }

    /// The part each of the points is of
    fn roots(&mut self, ids: Vec<u32>) -> Vec<u32> {
        ids.into_iter().map(|k| self.parts.root(k)).collect()
    }
}

impl NetJoins {
    /// Tracks that cross where neither ends: a crossing lies in a cell of both boxes, and the cells were gone through in the order in which the tracks, one after the other,
    /// first came to them
    fn join_crossings(&mut self, lines: &Lines) {
        let of: Vec<u32> = (0..self.tracks.len() as u32).map(|k| if self.tracks[k as usize].is_some() { self.parts.root(2 * k) } else { u32::MAX }).collect();
        let mut some = of.iter().filter(|&&r| r != u32::MAX);
        let first = some.next();
        if some.all(|r| Some(r) == first) {
            return;
        }
        // (two tracks that cross share a cell their lines go through)
        let mut crossed: Vec<(u32, u32)> = vec![];
        let mut from = 0;
        while from < lines.at.len() {
            let cell = (lines.at[from].0, lines.at[from].1, lines.at[from].2);
            let to = from + lines.at[from..].partition_point(|c| (c.0, c.1, c.2) <= cell);
            for i in from..to {
                for j in i + 1..to {
                    let (a, b) = (lines.at[i].3, lines.at[j].3);
                    if of[a as usize] != of[b as usize] && cross(&self.tracks[a as usize].as_ref().unwrap().line, &self.tracks[b as usize].as_ref().unwrap().line) {
                        crossed.push((a, b));
                    }
                }
            }
            from = to;
        }
        crossed.sort_unstable();
        crossed.dedup();
        // (of each pair the cell that was come to first of those both boxes hold: by the first track to hold it, and where it stands in that one's box)
        let mut turn: Vec<((u32, i64, i64), u32, u32)> = crossed.into_iter().map(|(a, b)| {
            let (p, q, layer) = (lines.boxes[a as usize], lines.boxes[b as usize], self.tracks[a as usize].as_ref().unwrap().layer);
            let both = (p.0.max(q.0), p.1.max(q.1), p.2.min(q.2), p.3.min(q.3));
            let mut best = (a, both.0, both.1);
            for k in 0..a {
                let Some(t) = &self.tracks[k as usize] else { continue };
                let r = lines.boxes[k as usize];
                let here = (r.0.max(both.0), r.1.max(both.1));
                if t.layer == layer && here.0 <= r.2.min(both.2) && here.1 <= r.3.min(both.3) {
                    best = (k, here.0, here.1);
                    break;
                }
            }
            (best, a, b)
        }).collect();
        turn.sort_unstable();
        for (_, a, b) in turn {
            if self.parts.root(2 * a) != self.parts.root(2 * b) {
                self.union(2 * a, 2 * b);
            }
        }
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<NetJoins>()
}
