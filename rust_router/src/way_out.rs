//! THE WAY FROM A PAD THROUGH THE ROOM BETWEEN WHAT STANDS (awx/route_bus.py's cage question), looked for point by point. The tests of cage.rs read the whole
//! room of a view as a raster of a fortieth of a millimetre, every layer of it, and nearly every pad they are asked about has a way: here only the points on the
//! way to it are asked, each of what stands in its square of the board, by the true shapes.
//!
//! What is found is a way for those tests too. They measure a cell's room from its centre to the centres of the cells on copper, so what they read is off the
//! truth by half a cell's diagonal at either end; a point here keeps that much more, and so does every place between two points (`between`). Where none is found
//! nothing is said: the tests are asked.

use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use rustc_hash::FxHashMap as HashMap;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

type P2 = (f64, f64);

enum Shape {
    /// a track, a via or a hole (no length), a line of the board's edge: from, along, its length squared, half its width
    Line(f64, f64, f64, f64, f64, f64),
    /// a pad: its middle, half its sides less the corners' radius, that, and the cosine and sine it is turned back by
    Pad(f64, f64, f64, f64, f64, Option<P2>),
    /// an area and its holes
    Area(Vec<P2>, Vec<Vec<P2>>),
}

/// how far (x, y) stands off the line of `l2` squared from (x0, y0) along (dx, dy)
fn off_line(x: f64, y: f64, x0: f64, y0: f64, dx: f64, dy: f64, l2: f64) -> f64 {
    let t = if l2 > 1e-12 { (((x - x0) * dx + (y - y0) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (x - x0 - t * dx).hypot(y - y0 - t * dy)
}

fn inside(x: f64, y: f64, ring: &[P2]) -> bool {
    let (mut odd, mut b) = (false, ring[ring.len() - 1]);
    for &a in ring {
        if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
            odd = !odd;
        }
        b = a;
    }
    odd
}

fn off_ring(x: f64, y: f64, ring: &[P2]) -> f64 {
    let (mut best, mut b) = (f64::INFINITY, ring[ring.len() - 1]);
    for &a in ring {
        let (dx, dy) = (a.0 - b.0, a.1 - b.1);
        best = best.min(off_line(x, y, b.0, b.1, dx, dy, dx * dx + dy * dy));
        b = a;
    }
    best
}

impl Shape {
    /// how far (x, y) stands off its copper, below nothing inside it
    fn off(&self, x: f64, y: f64) -> f64 {
        match self {
            Shape::Line(x0, y0, dx, dy, l2, r) => off_line(x, y, *x0, *y0, *dx, *dy, *l2) - r,
            Shape::Pad(cx, cy, hx, hy, r, turn) => {
                let (x, y) = (x - cx, y - cy);
                let (x, y) = turn.map_or((x, y), |(c, s)| (x * c - y * s, x * s + y * c));
                let (ax, ay) = (x.abs() - hx, y.abs() - hy);
                ax.max(0.0).hypot(ay.max(0.0)) + ax.max(ay).min(0.0) - r
            }
            Shape::Area(ring, holes) => {
                let d = holes.iter().fold(off_ring(x, y, ring), |d, h| d.min(off_ring(x, y, h)));
                if inside(x, y, ring) && !holes.iter().any(|h| inside(x, y, h)) {
                    -d
                } else {
                    d
                }
            }
        }
    }

    fn round(&self) -> [f64; 4] {
        match self {
            Shape::Line(x, y, dx, dy, _, r) => [x.min(x + dx) - r, y.min(y + dy) - r, x.max(x + dx) + r, y.max(y + dy) + r],
            Shape::Pad(x, y, hx, hy, r, turn) => {
                let (a, b) = if turn.is_some() { let d = hx.hypot(*hy) + r; (d, d) } else { (hx + r, hy + r) };
                [x - a, y - b, x + a, y + b]
            }
            Shape::Area(ring, _) => ring.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY],
                                                     |b, p| [b[0].min(p.0), b[1].min(p.1), b[2].max(p.0), b[3].max(p.1)]),
        }
    }
}

/// (what a thing is: how much of each a point keeps, Sizes)
const TRACK: u8 = 0;
const VIA: u8 = 1;
const PAD: u8 = 2;
const HOLE: u8 = 3; // (with no copper)
const AREA: u8 = 4;
const EDGE: u8 = 5;
const KINDS: usize = 6;

struct Thing {
    shape: Shape,
    net: i64,
    kind: u8,
    /// which track or via it is, for who is a wall
    at: usize,
    /// what a pad asks beyond the clearance
    asks: f64,
    /// how wide the hole in it is, and the layers it is on
    drill: f64,
    on: u64,
}

const SQUARE: f64 = 0.8;

/// what stands on a board: its things, and by layer and square which of them come near it
#[pyclass]
pub struct WayOut {
    nl: usize,
    things: Vec<Thing>,
    first: Vec<u32>,
    its: Vec<u32>,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    reach: f64,
    pads: Vec<(usize, u64)>,
    runs: HashMap<i64, Vec<usize>>,
    board: Vec<Vec<P2>>,
    holes: Vec<Vec<P2>>,
}

/// how far the middle of a track of the way stands off each kind of wall, and that of a via; `deep`: how far inside its own copper a point counts as there; `g` from point to point;
/// `bare`: a point on its own copper has to keep that room too, but for the two it begins and ends at
struct Sizes {
    track: [f64; KINDS],
    via: [f64; KINDS],
    deep: f64,
    g: f64,
    bare: bool,
    /// how far a via's middle stands off the edge of a hole, its own net's too
    hole: f64,
    /// how far one that stands already has to be off what is a wall for a way to change layers at it
    stands: [f64; KINDS],
}

/// one pad's question
struct Ask<'a> {
    net: i64,
    wall: [&'a [bool]; 2],
    s: Sizes,
    view: [f64; 4],
}

/// where a way may end: the windows of pads [(x, y, half its side, layers)]; anywhere past a box; so deep in an area [(layer, outline)], with some points in them to go by
enum Goal<'a> {
    Pads(&'a [(f64, f64, f64, u64)]),
    Past([f64; 4]),
    In(&'a [(usize, Vec<P2>)], f64, &'a [P2]),
}

impl Goal<'_> {
    fn there(&self, l: usize, x: f64, y: f64) -> bool {
        match self {
            Goal::Pads(to) => to.iter().any(|w| w.3 >> l & 1 == 1 && (x - w.0).abs() <= w.2 && (y - w.1).abs() <= w.2),
            Goal::Past(b) => x <= b[0] || y <= b[1] || x >= b[2] || y >= b[3],
            Goal::In(its, deep, _) => its.iter().any(|(layer, ring)| *layer == l && inside(x, y, ring) && off_ring(x, y, ring) >= *deep),
        }
    }

    /// how far that is at the most, as the crow flies
    fn far(&self, x: f64, y: f64) -> f64 {
        match self {
            Goal::Pads(to) => to.iter().fold(f64::INFINITY, |d, w| d.min((x - w.0).hypot(y - w.1))),
            Goal::Past(b) => (x - b[0]).min(y - b[1]).min(b[2] - x).min(b[3] - y).max(0.0),
            Goal::In(_, _, by) => by.iter().fold(f64::INFINITY, |d, p| d.min((x - p.0).hypot(y - p.1))),
        }
    }
}

const FREE: u8 = 1;
const OWN: u8 = 2;
const NEAREST: f64 = 0.4; // (mm between the places looked at for the nearest of an area)
const ALONG: f64 = 0.0125; // (mm between the places asked of a step that leaves its own copper)

impl WayOut {
    fn near(&self, layer: usize, x: f64, y: f64) -> &[u32] {
        let (i, j) = (((x - self.x0) / SQUARE).floor(), ((y - self.y0) / SQUARE).floor());
        if i < 0.0 || j < 0.0 || i as usize >= self.nx || j as usize >= self.ny {
            return &[];
        }
        let k = (layer * self.ny + j as usize) * self.nx + i as usize;
        &self.its[self.first[k] as usize..self.first[k + 1] as usize]
    }

    /// whether a point keeps its room on `layer`: `need` off a wall of each kind, squared and `more` in the square of it
    fn clear(&self, q: &Ask, layer: usize, x: f64, y: f64, need: &[f64; KINDS], more: f64) -> bool {
        self.near(layer, x, y).iter().all(|&k| {
            let t = &self.things[k as usize];
            if t.net == q.net && t.net > 0 || t.kind <= VIA && t.at < q.wall[t.kind as usize].len() && !q.wall[t.kind as usize][t.at] {
                return true;
            }
            let (d, n) = (t.shape.off(x, y), need[t.kind as usize] + t.asks);
            d > 0.0 && d * d >= n * n + more
        })
    }

    /// whether a point lies `deep` in copper of the net's own there
    fn own(&self, q: &Ask, layer: usize, x: f64, y: f64, deep: f64) -> bool {
        self.near(layer, x, y).iter().any(|&k| {
            let t = &self.things[k as usize];
            t.net == q.net && t.kind <= PAD && t.shape.off(x, y) <= -deep
        })
    }

    fn is(&self, q: &Ask, layer: usize, x: f64, y: f64) -> u8 {
        if !(x >= q.view[0] && y >= q.view[1] && x <= q.view[2] && y <= q.view[3]) {
            return 0;
        }
        // (so much more that no place of a step between two such points, half a step's length from either, stands nearer than the need)
        let (free, own) = (self.clear(q, layer, x, y, &q.s.track, q.s.g * q.s.g / 2.0), self.own(q, layer, x, y, q.s.deep));
        u8::from(free) * FREE | u8::from(own) * OWN
    }

    /// whether the straight from a to b stays in its own copper or keeps its room, place by place
    fn between(&self, q: &Ask, layer: usize, a: P2, b: P2) -> bool {
        let n = ((b.0 - a.0).hypot(b.1 - a.1) / ALONG).ceil().max(1.0) as usize;
        (0..=n).all(|k| {
            let t = k as f64 / n as f64;
            let (x, y) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
            self.own(q, layer, x, y, q.s.deep + ALONG / 2.0) || self.clear(q, layer, x, y, &q.s.track.map(|n| n + ALONG / 2.0), 0.0)
        })
    }

    /// whether a via of the way may stand there
    fn may_stand(&self, q: &Ask, x: f64, y: f64) -> bool {
        (0..self.nl).all(|m| {
            self.clear(q, m, x, y, &q.s.via, 0.0)
                && (q.s.hole <= 0.0
                    || self.near(m, x, y).iter().all(|&k| {
                        let t = &self.things[k as usize];
                        t.drill <= 0.0 || t.net != q.net || self.middle(t).is_none_or(|(u, v)| (x - u).hypot(y - v) >= t.drill / 2.0 + q.s.hole)
                    }))
        })
    }

    fn middle(&self, t: &Thing) -> Option<P2> {
        match t.shape {
            Shape::Line(x, y, ..) | Shape::Pad(x, y, ..) => Some((x, y)),
            _ => None,
        }
    }

    /// THE COPPER OF ITS OWN NET THAT HANGS ON PAD `from`, the points of it on the search's own: [(layer, i, j)], each with a straight to it from the copper that stays in its room. A track hangs on by an end in
    /// the pad or on another's end, a via by its middle on a track's end and by it every layer's tracks -- where a via would have its room there, as it stands
    fn hangs_on(&self, q: &Ask, from: &[usize], on_layers: u64) -> Vec<(u8, i32, i32)> {
        let (g, mut out) = (q.s.g, Vec::new());
        let Some(runs) = self.runs.get(&q.net).filter(|r| r.len() <= 1000) else { return out };
        let mut left = runs.clone();
        let mut todo: Vec<(P2, u64, f64)> = Vec::new(); // (an end, the layers it is come to on, how far from it another counts as on it)
        let point = |out: &mut Vec<(u8, i32, i32)>, l: usize, p: P2| {
            let (i, j) = ((p.0 / g).round_ties_even() as i32, (p.1 / g).round_ties_even() as i32);
            if self.between(q, l, p, (i as f64 * g, j as f64 * g)) {
                out.push((l as u8, i, j));
            }
        };
        let mut first = true;
        while first || !todo.is_empty() {
            let at = if first { None } else { todo.pop() };
            first = false;
            left.retain(|&k| {
                let t = &self.things[k];
                let Shape::Line(x, y, dx, dy, _, r) = t.shape else { return false };
                let on = |p: P2| match at {
                    None => from.iter().map(|k| &self.things[self.pads[*k].0]).any(|pad| pad.shape.off(p.0, p.1) <= 0.0 && pad.on & on_layers & t.on != 0),
                    Some(((u, v), ls, r)) => ls & t.on != 0 && (p.0 - u).hypot(p.1 - v) <= r + 1e-3,
                };
                let (a, b) = ((x, y), (x + dx, y + dy));
                if !on(a) && !on(b) {
                    return true;
                }
                if t.kind == VIA {
                    if (0..self.nl).all(|m| self.clear(q, m, x, y, &q.s.stands, 0.0)) {
                        todo.push((a, t.on, r));
                        for m in (0..self.nl).filter(|m| t.on >> m & 1 == 1) {
                            point(&mut out, m, a);
                        }
                    }
                    return false;
                }
                let l = t.on.trailing_zeros() as usize;
                let n = ((dx.hypot(dy) / (g / 2.0)) as usize).max(1);
                for k in 0..=n {
                    let s = k as f64 / n as f64;
                    point(&mut out, l, (x + dx * s, y + dy * s));
                }
                todo.extend([(a, t.on, 0.0), (b, t.on, 0.0)]);
                false
            });
        }
        out
    }

    /// whether a way leads from the middle of pad `from` on `layers`, or with `ends` from the copper that hangs on it there, to `goal` or one of the points `ends`
    fn leads(&self, q: &Ask, from: usize, layers: u64, goal: &Goal, ends: Option<&HashMap<(u8, i32, i32), ()>>, most: usize) -> bool {
        let g = q.s.g;
        let Shape::Pad(cx, cy, ..) = self.things[self.pads[from].0].shape else { return false };
        let mut seen: HashMap<(u8, i32, i32), u8> = HashMap::default();
        let mut open: BinaryHeap<(Reverse<u64>, u8, i32, i32, u32)> = BinaryHeap::new();
        let rank = |x: f64, y: f64, gone: u32| Reverse(((goal.far(x, y) + 0.3 * g * gone as f64) * 1e6) as u64);
        for l in (0..self.nl).filter(|l| layers >> l & 1 == 1) {
            if !self.own(q, l, cx, cy, q.s.deep) {
                return false;
            }
            let (i0, j0) = ((cx / g).round_ties_even() as i32, (cy / g).round_ties_even() as i32);
            for (i, j) in [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)].into_iter().take(if q.s.bare { 1 } else { 5 }).map(|d| (i0 + d.0, j0 + d.1)) {
                let (x, y) = (i as f64 * g, j as f64 * g);
                let is = self.is(q, l, x, y);
                if is != 0 && self.between(q, l, (cx, cy), (x, y)) && seen.insert((l as u8, i, j), is).is_none() {
                    open.push((rank(x, y, 0), l as u8, i, j, 0));
                }
            }
        }
        let end = |p: &(u8, i32, i32)| ends.is_some_and(|e| e.contains_key(p));
        for (l, i, j) in if ends.is_some() { self.hangs_on(q, &[from], layers) } else { Vec::new() } {
            let (x, y) = (i as f64 * g, j as f64 * g);
            if let std::collections::hash_map::Entry::Vacant(e) = seen.entry((l, i, j)) {
                e.insert(self.is(q, l as usize, x, y) | OWN);
                open.push((rank(x, y, 0), l, i, j, 0));
            }
        }
        let middles: Vec<(i32, i32)> = if let Goal::Pads(to) = goal { to.iter().map(|w| ((w.0 / g).round_ties_even() as i32, (w.1 / g).round_ties_even() as i32)).collect() } else { Vec::new() };
        let mut asked = 0;
        while let Some((_, l, i, j, gone)) = open.pop() {
            let (lu, x, y, is) = (l as usize, i as f64 * g, j as f64 * g, seen[&(l, i, j)]);
            if goal.there(lu, x, y) || end(&(l, i, j)) {
                return true;
            }
            asked += 1;
            if asked > most {
                return false;
            }
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let to = (l, i + di, j + dj);
                if seen.get(&to).is_some_and(|s| *s != 0 && *s < 8) {
                    continue;
                }
                let (u, v) = (to.1 as f64 * g, to.2 as f64 * g);
                let other = match seen.get(&to) { Some(s) => *s & 7, None => self.is(q, lu, u, v) };
                if (other == 0 || q.s.bare && other & FREE == 0 && !middles.contains(&(to.1, to.2))) && !end(&to) {
                    seen.insert(to, 0);
                    continue;
                }
                if is & other & FREE == 0 && !self.between(q, lu, (x, y), (u, v)) {
                    seen.insert(to, other | 8);         // (there, but not by this step)
                    continue;
                }
                seen.insert(to, other);
                open.push((rank(u, v, gone + 1), l, to.1, to.2, gone + 1));
            }
            if (0..self.nl).any(|m| !matches!(seen.get(&(m as u8, i, j)), Some(s) if *s < 8 && *s != 0)) && self.may_stand(q, x, y) {
                for m in 0..self.nl {
                    if !matches!(seen.get(&(m as u8, i, j)), Some(s) if *s < 8 && *s != 0) {
                        seen.insert((m as u8, i, j), FREE);
                        open.push((rank(x, y, gone + 5), m as u8, i, j, gone + 5));
                    }
                }
            }
        }
        false
    }
}

#[pymethods]
impl WayOut {
    /// `segs` [x0, y0, x1, y1, half width] on `seg_layer` of `seg_net`, `vias` [x, y, radius] of `via_net`, `holes` [x0, y0, x1, y1, radius], `pads` and their outlines as cage.rs has them, `areas`
    /// [(layers, outline, holes)] no track crosses, `edge` the lines of the board's edge, `board` the rings that hold the board and `cuts` those cut out of it. `reach`: the most asked of a point
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(nl: usize, segs: PyReadonlyArray2<f64>, seg_layer: PyReadonlyArray1<i64>, seg_net: PyReadonlyArray1<i64>, vias: PyReadonlyArray2<f64>, via_net: PyReadonlyArray1<i64>, via_drill: PyReadonlyArray1<f64>,
           holes: PyReadonlyArray2<f64>, pads: PyReadonlyArray2<f64>, pad_mask: PyReadonlyArray1<i64>, pad_net: PyReadonlyArray1<i64>, pad_polys: Vec<(usize, Vec<P2>)>, pad_asks: PyReadonlyArray1<f64>, pad_drill: PyReadonlyArray1<f64>,
           areas: Vec<(i64, Vec<P2>, Vec<Vec<P2>>)>, edge: Vec<(f64, f64, f64, f64)>, board: Vec<Vec<P2>>, cuts: Vec<Vec<P2>>, reach: f64) -> PyResult<Self> {
        let all = if nl >= 63 { u64::MAX >> 1 } else { (1u64 << nl) - 1 };
        let line = |x0: f64, y0: f64, x1: f64, y1: f64, r: f64| Shape::Line(x0, y0, x1 - x0, y1 - y0, (x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0), r);
        let (mut things, mut on): (Vec<Thing>, Vec<u64>) = (Vec::new(), Vec::new());
        let mut runs: HashMap<i64, Vec<usize>> = HashMap::default();
        let (s, layer, net) = (segs.as_array(), seg_layer.as_array(), seg_net.as_array());
        for i in 0..s.nrows() {
            if layer[i] >= 0 && (layer[i] as usize) < nl {
                runs.entry(net[i]).or_default().push(things.len());
                things.push(Thing { shape: line(s[[i, 0]], s[[i, 1]], s[[i, 2]], s[[i, 3]], s[[i, 4]]), net: net[i], kind: TRACK, at: i, asks: 0.0, drill: 0.0, on: 0 });
                on.push(1u64 << layer[i]);
            }
        }
        let (v, net, via_drill) = (vias.as_array(), via_net.as_array(), via_drill.as_array());
        for i in 0..v.nrows() {
            runs.entry(net[i]).or_default().push(things.len());
            things.push(Thing { shape: line(v[[i, 0]], v[[i, 1]], v[[i, 0]], v[[i, 1]], v[[i, 2]]), net: net[i], kind: VIA, at: i, asks: 0.0, drill: via_drill[i], on: 0 });
            on.push(all);
        }
        for h in holes.as_array().rows() {
            things.push(Thing { shape: line(h[0], h[1], h[2], h[3], h[4]), net: 0, kind: HOLE, at: 0, asks: 0.0, drill: 0.0, on: 0 });
            on.push(all);
        }
        let (p, mask, net, more) = (pads.as_array(), pad_mask.as_array(), pad_net.as_array(), pad_asks.as_array());
        let drills = pad_drill.as_array();
        let mut outlines: HashMap<usize, Vec<Vec<P2>>> = HashMap::default();
        for (i, ring) in pad_polys {
            if ring.len() >= 3 {
                outlines.entry(i).or_default().push(ring);
            }
        }
        let mut its_pads = Vec::new();
        for i in 0..p.nrows() {
            its_pads.push((things.len(), mask[i] as u64));
            if let Some(rings) = outlines.remove(&i) {
                for ring in rings {
                    things.push(Thing { shape: Shape::Area(ring, Vec::new()), net: net[i], kind: PAD, at: 0, asks: more[i], drill: drills[i], on: 0 });
                    on.push(mask[i] as u64);
                }
                continue;
            }
            let r = p[[i, 8]].max(0.0).min(p[[i, 2]].min(p[[i, 3]]) / 2.0);
            let turn = (p[[i, 5]] != 0.0).then(|| (p[[i, 6]], p[[i, 7]]));
            things.push(Thing { shape: Shape::Pad(p[[i, 0]], p[[i, 1]], p[[i, 2]] / 2.0 - r, p[[i, 3]] / 2.0 - r, r, turn), net: net[i], kind: PAD, at: 0, asks: more[i], drill: drills[i], on: 0 });
            on.push(mask[i] as u64);
        }
        for (mask, ring, holes) in areas {
            if ring.len() >= 3 {
                things.push(Thing { shape: Shape::Area(ring, holes.into_iter().filter(|h| h.len() >= 3).collect()), net: -1, kind: AREA, at: 0, asks: 0.0, drill: 0.0, on: 0 });
                on.push(mask as u64);
            }
        }
        for (a, b, c, d) in edge {
            things.push(Thing { shape: line(a, b, c, d, 0.0), net: -1, kind: EDGE, at: 0, asks: 0.0, drill: 0.0, on: 0 });
            on.push(all);
        }
        things.iter_mut().zip(&on).for_each(|(t, on)| t.on = *on);
        let boxes: Vec<[f64; 4]> = things.iter().map(|t| (t.shape.round(), t.asks)).map(|(b, a)| [b[0] - a, b[1] - a, b[2] + a, b[3] + a]).collect();
        let b = boxes.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
        if things.is_empty() || !b.iter().all(|v| v.is_finite()) || !(reach >= 0.0) {
            return Err(PyValueError::new_err("WayOut: nothing stands there"));
        }
        let (x0, y0) = (b[0] - reach, b[1] - reach);
        let (nx, ny) = (((b[2] + reach - x0) / SQUARE) as usize + 1, ((b[3] + reach - y0) / SQUARE) as usize + 1);
        let squares = |b: &[f64; 4]| {
            let at = |v: f64, o: f64, n: usize| (((v - o) / SQUARE).floor().max(0.0) as usize).min(n - 1);
            (at(b[0] - reach, x0, nx), at(b[1] - reach, y0, ny), at(b[2] + reach, x0, nx), at(b[3] + reach, y0, ny))
        };
        let mut first = vec![0u32; nl * nx * ny + 1];
        let each = |f: &mut dyn FnMut(usize, usize)| {
            for (k, b) in boxes.iter().enumerate() {
                let (i0, j0, i1, j1) = squares(b);
                for l in (0..nl).filter(|l| on[k] >> l & 1 == 1) {
                    for j in j0..=j1 {
                        for i in i0..=i1 {
                            f((l * ny + j) * nx + i, k);
                        }
                    }
                }
            }
        };
        each(&mut |at, _| first[at + 1] += 1);
        for k in 1..first.len() {
            first[k] += first[k - 1];
        }
        let mut next = first.clone();
        let mut its = vec![0u32; first[first.len() - 1] as usize];
        each(&mut |at, k| {
            its[next[at] as usize] = k as u32;
            next[at] += 1;
        });
        Ok(WayOut { nl, things, first, its, x0, y0, nx, ny, reach, pads: its_pads, runs, board, holes: cuts })
    }

    /// For each pad of `balls` (rows of `pads`), of net `net`: 1 where a way leads from it to one of the pads `to` in the box `view`, 2 more where it leads out of the box `near` round the pad or to another
    /// pad of a net with no track or via in that box, from a pad on one layer (`out` begins on one). `track`, `via`: how far the middle of each stands off a wall -- a track, a via or a hole, a pad, an area, the board's edge --, `deep` how far in its own
    /// copper a point counts as there; `g` from point to point, `bare` whether those on its own copper keep their room too. `seg_wall`, `via_wall`: which are walls; `window`: how much smaller than a
    /// pad is where it is come to; `most` points are asked
    #[allow(clippy::too_many_arguments)]
    fn to(&self, py: Python, seg_wall: PyReadonlyArray1<bool>, via_wall: PyReadonlyArray1<bool>, net: i64, balls: Vec<usize>, to: Vec<usize>, view: [f64; 4], near: f64,
          track: [f64; KINDS], via: [f64; KINDS], stands: [f64; KINDS], hole: f64, deep: f64, g: f64, bare: bool, window: f64, most: usize) -> PyResult<Vec<u8>> {
        let (sw, vw) = (seg_wall.as_slice()?, via_wall.as_slice()?);
        self.fits(&balls, &to, &track, &via, g)?;
        py.detach(|| {
            let q = Ask { net, wall: [sw, vw], s: Sizes { track, via, deep, g, bare, hole, stands }, view };
            let mut ends = None; // (the copper that hangs on the far pads, once somebody has no way from pad to pad)
            let windows: Vec<(f64, f64, f64, u64)> = to
                .iter()
                .filter_map(|k| match self.things[self.pads[*k].0].shape {
                    Shape::Pad(x, y, hx, hy, r, _) => Some((x, y, (hx.min(hy) + r - window).max(0.0), self.pads[*k].1)),
                    _ => None,
                })
                .collect();
            Ok(balls
                .iter()
                .map(|&b| {
                    let Shape::Pad(x, y, ..) = self.things[self.pads[b].0].shape else { return 0 };
                    if !self.on_board(x, y) || windows.is_empty() {
                        return 0;
                    }
                    if !self.leads(&q, b, self.pads[b].1, &Goal::Pads(&windows), None, most) {
                        let ends = ends.get_or_insert_with(|| self.hangs_on(&q, &to, u64::MAX).into_iter().map(|p| (p, ())).collect::<HashMap<_, _>>());
                        if !self.runs.contains_key(&net) || !self.leads(&q, b, self.pads[b].1, &Goal::Pads(&windows), Some(ends), 2 * most) {
                            return 0;
                        }
                    }
                    // (every far pad out of the box: the way leaves it. Or nothing but pads of the net's in it, each by itself)
                    let apart = |t: usize| {
                        let b = self.things[t].shape.round();
                        b[0] > x + near || b[1] > y + near || b[2] < x - near || b[3] < y - near
                    };
                    let out = to.iter().all(|k| apart(self.pads[*k].0)) || self.runs.get(&net).is_none_or(|its| its.iter().all(|t| apart(*t)));
                    1 | if out && self.pads[b].1.count_ones() == 1 { 2 } else { 0 }
                })
                .collect())
        })
    }

    /// ...and whether a way leads from each of `balls`, on the layer `home` of each, out of the box `near` round it
    #[allow(clippy::too_many_arguments)]
    fn out(&self, py: Python, seg_wall: PyReadonlyArray1<bool>, via_wall: PyReadonlyArray1<bool>, net: i64, balls: Vec<usize>, home: Vec<usize>, near: f64, track: [f64; KINDS], via: [f64; KINDS],
           deep: f64, g: f64, most: usize) -> PyResult<Vec<bool>> {
        let (sw, vw) = (seg_wall.as_slice()?, via_wall.as_slice()?);
        self.fits(&balls, &[], &track, &via, g)?;
        if home.len() != balls.len() || home.iter().any(|l| *l >= self.nl) {
            return Err(PyValueError::new_err("WayOut.out: a layer for each pad"));
        }
        py.detach(|| {
            Ok(balls
                .iter()
                .zip(&home)
                .map(|(&b, l)| {
                    let Shape::Pad(x, y, ..) = self.things[self.pads[b].0].shape else { return false };
                    let past = near + 1.0;
                    let q = Ask { net, wall: [sw, vw], s: Sizes { track, via, deep, g, bare: false, hole: 0.0, stands: via }, view: [x - past, y - past, x + past, y + past] };
                    let out = Goal::Past([x - near, y - near, x + near, y + near]);
                    self.on_board(x, y) && (self.leads(&q, b, 1 << l, &out, None, most) || self.runs.contains_key(&net) && self.leads(&q, b, 1 << l, &out, Some(&HashMap::default()), most))
                })
                .collect())
        })
    }

    /// ...and whether a way leads from pad `ball` into one of `areas` [(layer, outline)], `within` from its edge, in the box `view`
    #[allow(clippy::too_many_arguments)]
    fn into(&self, py: Python, seg_wall: PyReadonlyArray1<bool>, via_wall: PyReadonlyArray1<bool>, net: i64, ball: usize, areas: Vec<(usize, Vec<P2>)>, within: f64, view: [f64; 4],
            track: [f64; KINDS], via: [f64; KINDS], stands: [f64; KINDS], deep: f64, g: f64, most: usize) -> PyResult<bool> {
        let (sw, vw) = (seg_wall.as_slice()?, via_wall.as_slice()?);
        self.fits(&[ball], &[], &track, &via, g)?;
        py.detach(|| {
            let q = Ask { net, wall: [sw, vw], s: Sizes { track, via, deep, g, bare: false, hole: 0.0, stands }, view };
            let areas: Vec<(usize, Vec<P2>)> = areas.into_iter().filter(|(l, ring)| *l < self.nl && ring.len() >= 3).collect();
            let Some((x, y)) = self.middle(&self.things[self.pads[ball].0]) else { return Ok(false) };
            // (the nearest places in them, ring by ring round the pad)
            let round = areas.iter().map(|(_, ring)| Shape::Area(ring.clone(), Vec::new()).round()).fold([x, y, x, y], |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
            let far = ((x - round[0]).max(y - round[1]).max(round[2] - x).max(round[3] - y) / NEAREST) as i32 + 1;
            let goes = |p: &P2| areas.iter().any(|(_, ring)| inside(p.0, p.1, ring) && off_ring(p.0, p.1, ring) >= within);
            let mut by: Vec<P2> = Vec::new();
            for k in 0..=far {
                let on = |i: i32, j: i32| (x + i as f64 * NEAREST, y + j as f64 * NEAREST);
                by.extend((-k..=k).flat_map(|i| (-k..=k).map(move |j| (i, j))).filter(|(i, j)| i.abs().max(j.abs()) == k).map(|(i, j)| on(i, j)).filter(goes));
                if by.len() >= 24 {
                    break;
                }
            }
            if by.is_empty() {
                return Ok(false);
            }
            let (goal, none) = (Goal::In(&areas, within, &by), HashMap::default());
            let found = [None, Some(&none)].into_iter().any(|ends| self.leads(&q, ball, self.pads[ball].1, &goal, ends, most));
            Ok(found)
        })
    }
}

impl WayOut {
    /// whether a point lies on the board, in none of what is cut out of it
    fn on_board(&self, x: f64, y: f64) -> bool {
        (self.board.is_empty() || self.board.iter().filter(|r| inside(x, y, r)).count() % 2 == 1) && !self.holes.iter().any(|r| inside(x, y, r))
    }

    fn fits(&self, balls: &[usize], to: &[usize], track: &[f64; KINDS], via: &[f64; KINDS], g: f64) -> PyResult<()> {
        let most = track.iter().map(|t| ((t + ALONG) * (t + ALONG) + g * g / 2.0).sqrt()).chain(via.iter().copied()).fold(0.0, f64::max);
        if balls.iter().chain(to).any(|k| *k >= self.pads.len()) || !(g > 0.0) || !(most <= self.reach) {
            return Err(PyValueError::new_err("WayOut: no such pad, or more asked of a point than the squares were made for"));
        }
        Ok(())
    }
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<WayOut>()?;
    Ok(())
}
