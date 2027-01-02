//! The fill of all pours of a board, as KiCad fills them: in the order of their priority, each beside the fill of the
//! higher ones of other nets, without the pieces that hang on no pad; and once more where a higher one lost such pieces.
//!
//! What a pour keeps clear of, how far, and how its pads are joined was measured on KiCad's own fills (10.0.6), one
//! question at a time; nothing of its source is here. `pour_ground` makes the fill of one pour from what is laid here.
//!
//! From Python: `pour_fill.fill_board` and `fill`. From Rust: `Board { .. }.fills()?`, and of each `Fill` its `pieces()`,
//! outline and holes, or its `islands()`, one ring each.
use crate::pour_ground::{capsule, corners_of, rounded, tangents_of, tidy, Ground, Off, Pt, Round, KEEP, NONE, PIECE, RELIEF, UPPER};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use numpy::{ndarray::Array2, PyArray2, PyReadonlyArray2};
use pyo3::exceptions::PyRuntimeError;
use pyo3::prelude::*;
use rustc_hash::{FxHashMap, FxHashSet};
use std::collections::{BTreeMap, BTreeSet};

/// An outline goes counterclockwise, a hole clockwise; nm.
pub(crate) type Ring = Vec<Pt>;
type Box4 = [f64; 4];

/// What KiCad adds to every clearance, nm.
const MORE: f64 = 500.0;
/// By how much a finished fill may come nearer than it should, nm: what rounding can do.
const NEARER: f64 = 100.0;
/// What is smaller is no copper: nm2, a square of a micrometre.
const SLIVER: f64 = 1e6;

// ---- the board -----------------------------------------------------------------------------------------------------

pub(crate) struct Track { pub(crate) a: Pt, pub(crate) b: Pt, pub(crate) h: f64, pub(crate) layer: u32, pub(crate) net: i32 }
pub(crate) struct Via { pub(crate) at: Pt, pub(crate) r: f64, pub(crate) hole: f64, pub(crate) net: i32, pub(crate) layers: u64 }
pub(crate) struct Pad {
    pub(crate) net: i32,
    /// its own clearance, 0: none
    pub(crate) own: f64,
    /// its drill hole, a capsule; no radius: none
    pub(crate) hole: (Pt, Pt, f64),
    pub(crate) hole_gap: f64,
    pub(crate) layers: u64,
    /// how a pour joins it: -1 as the pour says, 0 not at all, 1 by spokes, 2 solid, 3 by spokes where it is plated through (a pour too; TEARDROP)
    pub(crate) join: i32,
    /// its own relief and spokes; NaN: as the pour says
    pub(crate) gap: f64,
    pub(crate) width: f64,
    pub(crate) angle: f64,
    pub(crate) turn: f64,
    /// its angle as the file has it
    pub(crate) said: f64,
    pub(crate) round: bool,
    pub(crate) size: Pt,
    pub(crate) at: Pt,
    pub(crate) plated: bool,
    /// a via, as far as it concerns what hangs on a pad
    pub(crate) via: bool,
    /// the layers on which other nets find its ring: those it has in any case, and (`flash`) those where it is used; its own net's
    /// pours see it on all its layers
    pub(crate) ring: u64,
    /// the layers on which its own net's pours keep off it as the others do (`flash`)
    pub(crate) apart: u64,
    /// the layers on which it does not count (`twins`)
    pub(crate) twin: u64,
}
/// A piece of copper: a capsule, a rectangle (middle, half sides, direction, corner radius), or a ring of the board's list.
#[derive(Clone)]
pub(crate) enum Form { Cap(Pt, Pt, f64), Box(Pt, Pt, Pt, f64), Poly(usize) }
pub(crate) struct Zone {
    pub(crate) layer: u32,
    pub(crate) net: i32,
    pub(crate) rank: i64,
    pub(crate) clearance: f64,
    pub(crate) mw: f64,
    pub(crate) join: i32,
    pub(crate) gap: f64,
    pub(crate) width: f64,
    /// its islands: 0 go, 1 stay, 2 go where they are smaller than `least` mm2
    pub(crate) mode: i32,
    /// what goes by that is told apart, and the other pours stand beside it all the same
    pub(crate) hold: bool,
    pub(crate) least: f64,
    pub(crate) edge: f64,
    pub(crate) rings: Vec<Ring>,
    /// what rules of the board's own set in place of the clearances: by what (TRACK ..) and which net or pad
    pub(crate) asked: FxHashMap<(u32, i32), f64>,
}
pub(crate) const TEARDROP: i32 = 4;
pub(crate) const TRACK: u32 = 0;
pub(crate) const VIA: u32 = 1;
pub(crate) const VIA_HOLE: u32 = 2;
pub(crate) const POUR: u32 = 3;
pub(crate) const PAD: u32 = 4;
pub(crate) const PAD_HOLE: u32 = 5;
pub(crate) const TRACK_AT: u32 = 6;
pub(crate) const VIA_AT: u32 = 7;
pub(crate) const VIA_HOLE_AT: u32 = 8;
pub(crate) const POUR_AT: u32 = 9;

#[derive(Default)]
pub(crate) struct Board {
    pub(crate) tracks: Vec<Track>,
    pub(crate) vias: Vec<Via>,
    pub(crate) pads: Vec<Pad>,
    /// a pad's copper: pad, layers, form
    pub(crate) forms: Vec<(u32, u64, Form)>,
    pub(crate) rings: Vec<Ring>,
    /// filled copper drawings: ring, layers
    pub(crate) plates: Vec<(usize, u64)>,
    /// where no pour may be: its outline's ring, how many with those of its holes behind it, layers
    pub(crate) bans: Vec<(usize, usize, u64, bool)>,
    /// drawings that are copper of a net as well: 0 a track or 1 a plate, its number, the net
    pub(crate) free: FxHashSet<(u32, u32, i32)>,
    pub(crate) zones: Vec<Zone>,
    pub(crate) outlines: Vec<Ring>,
    pub(crate) cutouts: Vec<Ring>,
    pub(crate) edges: Vec<(Pt, Pt)>,
    pub(crate) net_gap: Vec<f64>,
    /// the largest clearance that anything on the board asks for
    pub(crate) widest: f64,
    pub(crate) least: f64,
    pub(crate) hole_gap: f64,
    pub(crate) e: f64,
}

// ---- rings ---------------------------------------------------------------------------------------------------------

fn bounds<'a>(it: impl Iterator<Item = &'a Pt>) -> Box4 {
    it.fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, p| [b[0].min(p.0), b[1].min(p.1), b[2].max(p.0), b[3].max(p.1)])
}

fn box_of(a: Pt, b: Pt, r: f64) -> Box4 { [a.0.min(b.0) - r, a.1.min(b.1) - r, a.0.max(b.0) + r, a.1.max(b.1) + r] }

fn meet(a: &Box4, b: &Box4, m: f64) -> bool { a[0] - m <= b[2] && b[0] - m <= a[2] && a[1] - m <= b[3] && b[1] - m <= a[3] }

fn area(r: &[Pt]) -> f64 { let n = r.len(); (0..n).map(|i| r[i].0 * r[(i + 1) % n].1 - r[(i + 1) % n].0 * r[i].1).sum::<f64>() / 2.0 }

fn ccw(r: &Ring) -> Ring { let mut r = r.clone(); if area(&r) < 0.0 { r.reverse(); } r }

fn cw(r: &Ring) -> Ring { let mut r = ccw(r); r.reverse(); r }

/// The distance of two segments.
fn seg_far(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
    let pt = |p: Pt, a: Pt, b: Pt| {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = dx * dx + dy * dy;
        let t = if l > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l).clamp(0.0, 1.0) } else { 0.0 };
        (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
    };
    let s = |a: Pt, b: Pt, p: Pt| (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
    if s(a, b, c) * s(a, b, d) < 0.0 && s(c, d, a) * s(c, d, b) < 0.0 { return 0.0; }
    pt(a, c, d).min(pt(b, c, d)).min(pt(c, a, b)).min(pt(d, a, b))
}

/// Whether copper as wide as r comes onto what lies d away. (Round copper that touches at one point does not, a straight side does.)
fn onto(d: f64, r: f64) -> bool { d < r || r == 0.0 && d == 0.0 }

fn inside(r: &[Pt], p: Pt) -> bool {
    let n = r.len();
    let mut c = false;
    for i in 0..n {
        let (a, b) = (r[i], r[(i + 1) % n]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) + a.0 { c = !c; }
    }
    c
}

/// Whether two outlines come within `m` of each other or one holds the other.
fn touch(a: &Ring, b: &Ring, m: f64) -> bool {
    let (ba, bb) = (bounds(a.iter()), bounds(b.iter()));
    if !meet(&ba, &bb, m) { return false; }
    for i in 0..a.len() {
        let (p, q) = (a[i], a[(i + 1) % a.len()]);
        let s = box_of(p, q, 0.0);
        if !meet(&s, &bb, m) { continue; }
        for j in 0..b.len() {
            let (u, v) = (b[j], b[(j + 1) % b.len()]);
            if meet(&s, &box_of(u, v, 0.0), m) && seg_far(p, q, u, v) <= m { return true; }
        }
    }
    inside(a, b[0]) || inside(b, a[0])
}

fn convex(p: &Ring) -> bool {
    let n = p.len();
    (0..n).all(|i| { let (a, b, c) = (p[i], p[(i + 1) % n], p[(i + 2) % n]); (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0) >= 0.0 })
}

/// The part of a convex polygon where n.x <= c.
fn cut(p: &[Pt], n: Pt, c: f64) -> Ring {
    let m = p.len();
    let mut out = Vec::with_capacity(m + 2);
    for i in 0..m {
        let (a, b) = (p[i], p[(i + 1) % m]);
        let (da, db) = (n.0 * a.0 + n.1 * a.1 - c, n.0 * b.0 + n.1 * b.1 - c);
        if da <= 0.0 { out.push(a); }
        if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
            let t = da / (da - db);
            out.push(((a.0 + (b.0 - a.0) * t).round(), (a.1 + (b.1 - a.1) * t).round()));
        }
    }
    out.dedup();
    out
}

// What a pour shares with others of its net, and a relief of an odd shape, are taken apart by i_overlay, in whole nm.
type Contour = Vec<IntPoint<i32>>;

fn whole(r: &[Pt]) -> Contour { r.iter().map(|p| IntPoint::new(p.0.round() as i32, p.1.round() as i32)).collect() }

fn overlay(subject: &[Contour], clip: &[Contour], rule: OverlayRule, fill: FillRule) -> Vec<Vec<Ring>> {
    let mut o = Overlay::<i32>::new(subject.iter().chain(clip).map(|c| c.len()).sum());
    for c in subject { o.add_contour(c, ShapeType::Subject); }
    for c in clip { o.add_contour(c, ShapeType::Clip); }
    o.overlay(rule, fill).iter().map(|s| s.iter().map(|c| c.iter().map(|p| (p.x as f64, p.y as f64)).collect()).collect()).collect()
}

/// What the outlines hold, less what runs out and back on itself: outlines counterclockwise, holes clockwise.
fn simple(rings: Vec<Contour>) -> Vec<Ring> { overlay(&rings, &[], OverlayRule::Subject, FillRule::Positive).into_iter().flatten().collect() }

/// A pour's outline counterclockwise, its cut-outs clockwise.
fn turned(rings: &[Ring]) -> Vec<Contour> { rings.iter().enumerate().map(|(k, q)| whole(&if k == 0 { ccw(q) } else { cw(q) })).collect() }

// ---- a fill's pieces -----------------------------------------------------------------------------------------------

/// A fill: its rings, the piece each belongs to (a hole to that of the ring its leftmost corner looks at to the left), and how many pieces.
/// `stray`: how many holes lie in no piece, and are left out; `mended`: in how many places the last look at it set something right.
pub(crate) struct Fill { rings: Vec<Ring>, of: Vec<u32>, n: usize, rows: Rows, cuts: Vec<Cut>, stray: usize, mended: usize }

/// Where a hole is cut open: from its leftmost corner to the side of another ring that lies left of it.
struct Cut { hole: u32, corner: u32, ring: u32, side: u32, at: Pt }

/// The sides of rings by the rows they cross: from, to, ring, which of its sides.
struct Rows { y0: f64, inv: f64, first: Vec<u32>, side: Vec<(Pt, Pt, u32, u32)> }

impl Rows {
    fn new(rings: &[Ring]) -> Rows {
        let n: usize = rings.iter().map(|r| r.len()).sum();
        if n == 0 { return Rows { y0: 0.0, inv: 1.0, first: vec![0, 0], side: vec![] }; }
        let b = bounds(rings.iter().flatten());
        let m = ((n as f64).sqrt() * 2.0).ceil().max(1.0);
        let (inv, m) = (m / (b[3] - b[1]).max(1.0), m as usize + 1);
        let row = |y: f64| (((y - b[1]) * inv) as usize).min(m - 1);
        let sides = || rings.iter().enumerate().flat_map(|(q, r)| (0..r.len()).map(move |i| (r[i], r[(i + 1) % r.len()], q as u32, i as u32)));
        let mut first = vec![0u32; m + 1];
        for (a, c, ..) in sides() { for k in row(a.1.min(c.1))..=row(a.1.max(c.1)) { first[k + 1] += 1; } }
        for k in 0..m { first[k + 1] += first[k]; }
        let mut at = first.clone();
        let mut side = vec![((0.0, 0.0), (0.0, 0.0), 0, 0); first[m] as usize];
        for s in sides() { for k in row(s.0.1.min(s.1.1))..=row(s.0.1.max(s.1.1)) { side[at[k] as usize] = s; at[k] += 1; } }
        Rows { y0: b[1], inv, first, side }
    }

    fn row(&self, y: f64) -> usize { (((y - self.y0) * self.inv).max(0.0) as usize).min(self.first.len() - 2) }

    /// The nearest side left of p that is not one of the ring `skip`: how far left, its ring, which side, whether it goes down.
    fn left(&self, p: Pt, skip: u32) -> Option<(f64, u32, u32, bool)> {
        let k = self.row(p.1);
        let mut best: Option<(f64, u32, u32, bool)> = None;
        let mut lean = 0.0;
        for &(a, b, q, i) in &self.side[self.first[k] as usize..self.first[k + 1] as usize] {
            if q == skip || (a.1 > p.1) == (b.1 > p.1) { continue; }
            let m = (b.0 - a.0) / (b.1 - a.1);
            let x = a.0 + (b.0 - a.0) * ((p.1 - a.1) / (b.1 - a.1));
            // (of two that meet at the height of p the one that is the nearer just past it)
            if x <= p.0 && best.map_or(true, |t| x > t.0 || x == t.0 && m > lean) { best = Some((x, q, i, a.1 > b.1)); lean = m; }
        }
        best
    }
}

impl Fill {
    fn new(rings: Vec<Ring>) -> Fill {
        let rows = Rows::new(&rings);
        let (mut of, mut n) = (vec![NONE; rings.len()], 0);
        let mut holes: Vec<(Pt, u32, u32)> = vec![];
        for (q, r) in rings.iter().enumerate() {
            if area(r) > 0.0 { of[q] = n as u32; n += 1; } else {
                let (i, p) = r.iter().enumerate().min_by(|x, y| x.1.partial_cmp(y.1).unwrap()).unwrap();
                holes.push((*p, q as u32, i as u32));
            }
        }
        holes.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let (mut cuts, mut stray) = (vec![], 0);
        for &(p, hole, corner) in &holes {
            // (the fill lies right of a side that goes down)
            match rows.left(p, hole) {
                Some((x, ring, side, true)) if of[ring as usize] != NONE => { of[hole as usize] = of[ring as usize]; cuts.push(Cut { hole, corner, ring, side, at: (x.round(), p.1) }); }
                _ => stray += (area(&rings[hole as usize]).abs() > 10.0 * SLIVER) as usize,
            }
        }
        Fill { rings, of, n, rows, cuts, stray, mended: 0 }
    }

    /// The piece that holds the place.
    fn at(&self, p: Pt) -> Option<u32> {
        // (an outline goes counterclockwise and a hole clockwise: the fill lies right of a side that goes down)
        self.rows.left(p, NONE).and_then(|(_, q, _, down)| Some(self.of[q as usize]).filter(|&k| down && k != NONE))
    }

    /// Every side whose box comes into the box: f(from, to, piece).
    fn near<F: FnMut(Pt, Pt, u32)>(&self, b: &Box4, mut f: F) {
        if self.rings.is_empty() { return; }
        for k in self.rows.row(b[1])..=self.rows.row(b[3]) {
            for &(a, c, q, _) in &self.rows.side[self.rows.first[k] as usize..self.rows.first[k + 1] as usize] {
                if meet(&box_of(a, c, 0.0), b, 0.0) && self.of[q as usize] != NONE { f(a, c, self.of[q as usize]); }
            }
        }
    }

    /// Each piece's rings, its outline first.
    pub(crate) fn pieces(&self) -> Vec<Vec<&Ring>> {
        let mut v: Vec<Vec<&Ring>> = vec![vec![]; self.n];
        for out in [true, false] { for (q, r) in self.rings.iter().enumerate() { if self.of[q] != NONE && (area(r) > 0.0) == out { v[self.of[q] as usize].push(r); } } }
        v
    }

    /// Each piece as one ring, its holes cut open to its outline, as KiCad stores a fill.
    pub(crate) fn islands(&self) -> Vec<Ring> {
        let cuts = self.cuts_by_side();
        (0..self.rings.len()).filter(|&q| self.of[q] != NONE && area(&self.rings[q]) > 0.0).map(|q| self.opened(&cuts, q, 0).into_iter().map(|p| p.0).collect()).collect()
    }

    /// For each ring the holes that are cut open to it, as they are come to round it.
    fn cuts_by_side(&self) -> Vec<Vec<&Cut>> {
        let mut cuts: Vec<Vec<&Cut>> = vec![vec![]; self.rings.len()];
        for c in &self.cuts { cuts[c.ring as usize].push(c); }
        for (q, v) in cuts.iter_mut().enumerate() {
            let far = |c: &Cut| { let a = self.rings[q][c.side as usize]; (c.at.0 - a.0).hypot(c.at.1 - a.1) };
            v.sort_by(|a, b| a.side.cmp(&b.side).then(far(a).partial_cmp(&far(b)).unwrap()));
        }
        cuts
    }

    /// Round the ring `q` from its corner `from` on, and where a hole is cut open to a side, over to it, round it and back. With each
    /// point the ring and the corner it is, none where it is the end of a cut.
    fn opened(&self, cuts: &[Vec<&Cut>], q: usize, from: usize) -> Vec<(Pt, Option<(usize, usize)>)> {
        struct Walk { ring: usize, from: usize, gone: usize, cut: usize, last: usize, back: Option<Pt> }
        let mut e = vec![];
        let mut way = vec![Walk { ring: q, from, gone: 0, cut: 0, last: 0, back: None }];
        while let Some(w) = way.last_mut() {
            let (r, c) = (&self.rings[w.ring], &cuts[w.ring]);
            if w.cut < w.last {
                let c = c[w.cut];
                w.cut += 1;
                e.push((c.at, None));
                way.push(Walk { ring: c.hole as usize, from: c.corner as usize, gone: 0, cut: 0, last: 0, back: Some(c.at) });
            } else if w.gone < r.len() {
                let i = (w.from + w.gone) % r.len();
                w.gone += 1;
                e.push((r[i], Some((w.ring, i))));
                (w.cut, w.last) = (c.partition_point(|c| (c.side as usize) < i), c.partition_point(|c| c.side as usize <= i));
            } else {
                if let Some(at) = w.back { e.push((r[w.from], None)); e.push((at, None)); }
                way.pop();
            }
        }
        e
    }

    /// The fill without what `bad` covers.
    fn clear_of(&self, bad: &[Contour]) -> Fill {
        let parts = overlay(&self.rings.iter().map(|q| whole(q)).collect::<Vec<_>>(), &[], OverlayRule::Subject, FillRule::Positive);
        let s = overlay(&parts.iter().flatten().map(|q| whole(q)).collect::<Vec<_>>(), bad, OverlayRule::Difference, FillRule::NonZero);
        Fill { mended: self.mended + self.stray + bad.len(), ..Fill::new(s.into_iter().flatten().filter(|r| r.len() > 2 && area(r).abs() > SLIVER).collect()) }
    }

    fn only(&self, keep: &[bool]) -> Fill {
        Fill { mended: self.mended, ..Fill::new(self.rings.iter().zip(&self.of).filter(|(_, &k)| k != NONE && keep[k as usize]).map(|(r, _)| r.clone()).collect()) }
    }
}

/// A pad's, a via's or a track's copper: its net, on which layers, whether it is a pad (`id` is its place among them), the box round it.
struct Item { net: i32, layers: u64, form: Form, pad: bool, id: u32, bx: Box4 }

/// The copper of the nets that have a pour, sorted by net, and what of it touches.
struct Copper { its: Vec<Item>, touch: Links }

impl Copper {
    fn of(&self, net: i32) -> &[Item] { &self.its[self.its.partition_point(|i| i.net < net)..self.its.partition_point(|i| i.net <= net)] }
}

/// What hangs together.
struct Links(Vec<u32>);

impl Links {
    fn find(&mut self, mut a: u32) -> u32 {
        while self.0[a as usize] != a { self.0[a as usize] = self.0[self.0[a as usize] as usize]; a = self.0[a as usize]; }
        a
    }
    fn join(&mut self, a: u32, b: u32) { let (a, b) = (self.find(a), self.find(b)); if a != b { self.0[a.max(b) as usize] = a.min(b); } }
}

// ---- one pour ------------------------------------------------------------------------------------------------------

/// One of the four spokes of a pad: which, its direction, half its width, its length from the copper's middle.
struct Spoke { s: usize, u: Pt, h: f64, l: f64, at: Pt, pad: u32 }

impl Spoke {
    fn quad(&self) -> Ring {
        let (u, v, h, l, at) = (self.u, (-self.u.1, self.u.0), self.h, self.l, self.at);
        vec![(at.0 + v.0 * h, at.1 + v.1 * h), (at.0 - v.0 * h, at.1 - v.1 * h), (at.0 + u.0 * l - v.0 * h, at.1 + u.1 * l - v.1 * h), (at.0 + u.0 * l + v.0 * h, at.1 + u.1 * l + v.1 * h)]
    }
}

impl Board {
    fn gap(&self, z: &Zone, what: u32, net: i32) -> f64 {
        if let Some(&g) = z.asked.get(&(what, net)) { return g; }
        let g = |n: i32| self.net_gap.get(n.max(0) as usize).copied().unwrap_or(0.0);
        z.clearance.max(g(z.net)).max(g(net)).max(self.least)
    }

    /// (A pad's own clearance goes before the pour's, the classes' and a rule's.)
    fn pad_gap(&self, z: &Zone, i: usize, p: &Pad) -> f64 {
        if p.own > 0.0 { p.own.max(self.least) } else { z.asked.get(&(PAD, i as i32)).copied().unwrap_or_else(|| self.gap(z, NONE, p.net)) }
    }

    /// Whether the pad is the pour's own, to be joined or not as the two say.
    fn mine(&self, z: &Zone, p: &Pad) -> bool { p.net == z.net && p.net > 0 && p.apart >> z.layer & 1 == 0 }

    /// How the pour joins a pad of its net: 0 not at all, 1 by spokes, 2 solid (a teardrop, whatever the pad says).
    fn joined(&self, z: &Zone, p: &Pad) -> i32 {
        match if p.join >= 0 && z.join != TEARDROP { p.join } else { z.join } { TEARDROP => 2, 3 => if p.plated { 1 } else { 2 }, m => m }
    }

    /// The form as segments and a radius round them.
    fn sides_of(&self, f: &Form) -> (Vec<(Pt, Pt)>, f64) {
        let ring = |r: &[Pt]| (0..r.len()).map(|i| (r[i], r[(i + 1) % r.len()])).collect::<Vec<_>>();
        match f {
            Form::Cap(a, b, r) => (vec![(*a, *b)], *r),
            Form::Box(c, h, u, rho) => (ring(&corners(*c, *h, *u, *rho)), *rho),
            Form::Poly(i) => (ring(&self.rings[*i]), 0.0),
        }
    }

    fn form_box(&self, f: &Form) -> Box4 {
        match f {
            Form::Cap(a, b, r) => box_of(*a, *b, *r),
            Form::Box(c, h, u, _) => { let (x, y) = (h.0 * u.0.abs() + h.1 * u.1.abs(), h.0 * u.1.abs() + h.1 * u.0.abs()); [c.0 - x, c.1 - y, c.0 + x, c.1 + y] }
            Form::Poly(i) => bounds(self.rings[*i].iter()),
        }
    }

    /// Whether the form comes onto a region, an outline and its holes.
    fn over(&self, f: &Form, region: &[Ring]) -> bool {
        let (o, r) = self.sides_of(f);
        let b = self.form_box(f);
        for q in region { for i in 0..q.len() {
            let (u, v) = (q[i], q[(i + 1) % q.len()]);
            if meet(&box_of(u, v, 0.0), &b, 0.0) && o.iter().any(|s| onto(seg_far(s.0, s.1, u, v), r)) { return true; }
        } }
        inside(&region[0], o[0].0) && !region[1..].iter().any(|q| inside(q, o[0].0))
    }

    fn meets(&self, a: &Form, b: &Form) -> bool {
        let ((oa, ra), (ob, rb)) = (self.sides_of(a), self.sides_of(b));
        let ring = |o: &[(Pt, Pt)]| o.iter().map(|s| s.0).collect::<Vec<_>>();
        // (most sides of an outline lie far off: told by their boxes)
        oa.iter().any(|s| { let b = box_of(s.0, s.1, ra + rb + 100.0); ob.iter().any(|t| meet(&box_of(t.0, t.1, 0.0), &b, 0.0) && onto(seg_far(s.0, s.1, t.0, t.1), ra + rb)) }) || (oa.len() > 1 && inside(&ring(&oa), ob[0].0)) || (ob.len() > 1 && inside(&ring(&ob), oa[0].0))
    }

    /// The fill of the pour `i` beside the fills `above` of the higher pours, its islands still in it. `drawn`: which of its
    /// spokes are; KiCad settles that the first time, and keeps it when it fills the pour again.
    fn fill(&self, i: usize, above: &[Option<Fill>], drawn: &mut Option<Vec<bool>>) -> Result<Fill, String> {
        let (mut why, mut near) = (String::new(), None);
        // (two corners on one place: once more with other hairs)
        for seed in 1..9 {
            match self.try_fill(i, above, seed, drawn) {
                Ok(f) => { let bad = self.too_near(&self.zones[i], &f, above); if bad.is_empty() && f.stray == 0 { return Ok(f); } if seed > 1 { near = Some((f, bad)); break; } }
                Err(e) => why = e,
            }
        }
        match near { Some((f, bad)) => Ok(f.clear_of(&bad)), None => Err(format!("pour {}: {}", i, why)) }
    }

    fn try_fill(&self, i: usize, above: &[Option<Fill>], seed: u64, drawn: &mut Option<Vec<bool>>) -> Result<Fill, String> {
        let z = &self.zones[i];
        if z.rings.is_empty() || z.rings[0].len() < 3 { return Ok(Fill::new(vec![])); }
        // the net's pours that touch this one are opened as one with it
        let friends: Vec<usize> = (0..self.zones.len()).filter(|&j| {
            let o = &self.zones[j];
            j != i && o.layer == z.layer && o.net == z.net && !o.rings.is_empty() && o.rings[0].len() > 2 && touch(&z.rings[0], &o.rings[0], 2.0)
        }).collect();
        let ground = simple(std::iter::once(i).chain(friends.iter().copied()).flat_map(|j| turned(&self.zones[j].rings)).collect());
        if ground.is_empty() { return Ok(Fill::new(vec![])); }
        // (of a ground far larger than the pour, a teardrop's on a plane, what lies round the pour)
        let (b, near) = (bounds(z.rings[0].iter()), 10.0 * z.mw);
        let b = [b[0] - near, b[1] - near, b[2] + near, b[3] + near];
        let (all, size) = (bounds(ground.iter().flatten()), |b: &Box4| (b[2] - b[0]) * (b[3] - b[1]));
        let ground = if friends.is_empty() || size(&all) < 4.0 * size(&b) { ground } else {
            let window = vec![(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])];
            overlay(&ground.iter().map(|q| whole(q)).collect::<Vec<_>>(), &[whole(&ccw(&window))], OverlayRule::Intersect, FillRule::NonZero).into_iter().flatten().collect()
        };
        let b = bounds(ground.iter().flatten());
        let bx = [b[0] - 1e4, b[1] - 1e4, b[2] + 1e4, b[3] + 1e4];
        let big = ((bx[2] - bx[0]) * (bx[3] - bx[1])).sqrt();
        let r = (z.mw / 2.0 - 1000.0).max(1.0);
        let mut g = Ground::new(bx, r, self.e, (big / 200.0).clamp(4e5, 2e6), seed);
        let (reliefs, drills, twice) = self.lay(z, &ground, above, &bx, r, &mut g);
        g.close(KEEP | RELIEF);
        let spokes = self.bridge(z, &reliefs, drawn, &mut g);
        g.close(KEEP | PIECE);
        let f = g.fill(KEEP | PIECE, z.mw, twice)?;
        let size = |f: &[Ring]| f.iter().map(|r| area(r)).sum::<f64>();
        let least = size(&f) - size(&drills.iter().map(ccw).collect::<Vec<_>>()) - 1e9;
        let f = bored(f, &drills);
        if size(&f) < least { return Err("copper was lost where the holes are cut".into()); }
        if friends.is_empty() { return Ok(Fill::new(f)); }
        // this pour's own share of the ground
        let positive = overlay(&f.iter().map(|q| whole(q)).collect::<Vec<_>>(), &[], OverlayRule::Subject, FillRule::Positive);
        let flat = |s: &[Vec<Ring>]| s.iter().flatten().map(|q| whole(q)).collect::<Vec<Contour>>();
        let mut s = overlay(&flat(&positive), &turned(&z.rings), OverlayRule::Intersect, FillRule::NonZero);
        // (a teardrop over it takes nothing away)
        let over: Vec<Contour> = friends.iter().filter(|&&j| self.zones[j].rank > z.rank && self.zones[j].join != TEARDROP).flat_map(|&j| turned(&self.zones[j].rings)).collect();
        if !over.is_empty() {
            // (but for the spokes that end in this share, which reach into the other's)
            let holds = |j: usize, p: Pt| { let q = &self.zones[j].rings; inside(&q[0], p) && !q[1..].iter().any(|h| inside(h, p)) };
            let mine: Vec<Contour> = spokes.iter().filter(|q| { let e = ((q[2].0 + q[3].0) / 2.0, (q[2].1 + q[3].1) / 2.0); holds(i, e) && !friends.iter().any(|&j| self.zones[j].rank > z.rank && self.zones[j].join != TEARDROP && holds(j, e)) })
                .map(|q| whole(&ccw(q))).collect();
            let over = flat(&overlay(&over, &mine, OverlayRule::Difference, FillRule::NonZero));
            s = overlay(&flat(&s), &over, OverlayRule::Difference, FillRule::NonZero);
        }
        // (without the slivers that two edges a nanometre apart leave)
        Ok(Fill::new(s.into_iter().filter(|p| area(&p[0]) > SLIVER).flatten().filter(|r| area(r).abs() > SLIVER).map(|mut r| { r.reverse(); tidy(r) }).filter(|r| r.len() > 2).collect()))
    }

    /// Everything of other nets, and every hole and line of the board's edge, that the pour keeps clear of: f(its form, how far, how
    /// many corners its round has at least).
    fn keeps(&self, z: &Zone, f: &mut dyn FnMut(&Form, f64, f64)) {
        let on = 1u64 << z.layer;
        let own = |net: i32| net == z.net && net > 0;
        // (a rule by a place holds for the thing itself)
        let placed = |what: u32, i: usize| z.asked.get(&(what, i as i32)).copied();
        for (i, t) in self.tracks.iter().enumerate() {
            if t.layer == z.layer && !own(t.net) && !(!self.free.is_empty() && self.free.contains(&(0, i as u32, z.net))) { f(&Form::Cap(t.a, t.b, t.h), placed(TRACK_AT, i).unwrap_or_else(|| self.gap(z, TRACK, t.net)), 8.0); }
        }
        for (i, v) in self.vias.iter().enumerate() {
            if v.layers & on == 0 || own(v.net) { continue; }
            let hole = if v.hole > 0.0 { v.hole + placed(VIA_HOLE_AT, i).or_else(|| z.asked.get(&(VIA_HOLE, v.net)).copied()).unwrap_or(self.hole_gap) } else { 0.0 };
            f(&Form::Cap(v.at, v.at, 0.0), (v.r + placed(VIA_AT, i).unwrap_or_else(|| self.gap(z, VIA, v.net))).max(hole), 8.0);
        }
        for &(a, b) in &self.edges { f(&Form::Cap(a, b, 0.0), z.edge, 8.0); }
        for (pi, p) in self.pads.iter().enumerate() {
            let (a, b, h) = p.hole;
            if h <= 0.0 || self.mine(z, p) || p.twin & on != 0 { continue; }
            let mut w = z.asked.get(&(PAD_HOLE, pi as i32)).copied().unwrap_or(p.hole_gap);
            if p.ring & on == 0 && p.plated { w = w.max(self.pad_gap(z, pi, p)); }
            f(&Form::Cap(a, b, h), w, 8.0);
        }
        for (pi, ls, form) in &self.forms {
            let p = &self.pads[*pi as usize];
            if ls & on != 0 && !self.mine(z, p) && p.ring & on != 0 && p.twin & on == 0 { f(form, self.pad_gap(z, *pi as usize, p), 16.0); }
        }
    }

    /// How far the pour stays from the pour `j`, of another net.
    fn apart(&self, z: &Zone, j: usize) -> f64 {
        let o = &self.zones[j];
        z.asked.get(&(POUR_AT, j as i32)).or_else(|| z.asked.get(&(POUR, o.net))).copied().unwrap_or_else(|| self.gap(z, NONE, o.net).max(o.clearance))
    }

    /// The form grown by w, into k, and what its round goes by; None for one that is not convex.
    fn grown(&self, f: &Form, w: f64, least: f64, k: &mut Ring) -> Option<Round> {
        Some(match f {
            Form::Cap(a, b, r) => { capsule(*a, *b, r + w, self.e, least, k); Round::Seg(*a, *b) }
            Form::Box(c, h, u, rho) => { rounded(&corners(*c, *h, *u, *rho), rho + w, self.e, k); Round::Box(*c, *u, half(*h, *rho)) }
            Form::Poly(q) => {
                let q = ccw(&self.rings[*q]);
                if !convex(&q) { return None; }
                rounded(&q, w, self.e, k);
                Round::Nothing
            }
        })
    }

    /// Looks at the fill itself: what of `keeps` and of the higher pours' fills `above` it comes nearer to than it may, or lies over,
    /// each grown by that distance. Nothing ever should; what does is cut out of it.
    fn too_near(&self, z: &Zone, f: &Fill, above: &[Option<Fill>]) -> Vec<Contour> {
        if f.n == 0 { return vec![]; }
        let b = bounds(f.rings.iter().flatten());
        let wide = |b: &Box4, w: f64| [b[0] - w, b[1] - w, b[2] + w, b[3] + w];
        let (mut bad, mut k): (Vec<Contour>, Ring) = (vec![], vec![]);
        self.keeps(z, &mut |form, w, least| {
            let bx = wide(&self.form_box(form), w);
            if !meet(&bx, &b, 0.0) { return; }
            let (sides, r) = self.sides_of(form);
            let mut hit = f.at(sides[0].0).is_some();
            f.near(&bx, |a, c, _| hit = hit || sides.iter().any(|s| seg_far(s.0, s.1, a, c) < r + w - NEARER));
            if !hit { return; }
            if self.grown(form, w + MORE, least, &mut k).is_none() { if let Form::Poly(q) = form { rounded(&ccw(&self.rings[*q]), w + MORE, self.e, &mut k); } }
            bad.push(whole(&ccw(&k)));
        });
        for (j, (o, h)) in self.zones.iter().zip(above).enumerate() {
            let Some(h) = h.as_ref().filter(|h| h.n > 0 && o.layer == z.layer && o.net != z.net && o.rank > z.rank) else { continue };
            let w = self.apart(z, j);
            let hb = wide(&bounds(h.rings.iter().flatten()), w);
            if !meet(&hb, &b, 0.0) { continue; }
            for (r, &q) in f.rings.iter().zip(&f.of) { if q != NONE {
                for i in 0..r.len() {
                    let (a, c) = (r[i], r[(i + 1) % r.len()]);
                    let bx = box_of(a, c, w);
                    if !meet(&bx, &hb, 0.0) { continue; }
                    h.near(&bx, |u, v, _| if seg_far(a, c, u, v) < w - NEARER { capsule(u, v, w + MORE, self.e, 8.0, &mut k); bad.push(whole(&ccw(&k))); });
                }
            } }
            // (a piece of the one wholly in a piece of the other)
            let over: FxHashSet<u32> = f.rings.iter().zip(&f.of).filter(|(_, &q)| q != NONE).filter_map(|(r, _)| h.at(r[0])).collect();
            for (i, p) in h.pieces().iter().enumerate() { if over.contains(&(i as u32)) || f.at(p[0][0]).is_some() { bad.extend(p.iter().map(|r| whole(r))); } }
        }
        bad
    }

    /// Lays everything the pour keeps clear of, and round its own pads the reliefs, which it gives back: the pad, the ring, whether the
    /// pad has spokes. And the holes of those pads that are still to be cut out of the fill, and whether the pour is opened twice.
    fn lay(&self, z: &Zone, ground: &[Ring], above: &[Option<Fill>], bx: &Box4, r: f64, g: &mut Ground) -> (Vec<(u32, Ring, bool)>, Vec<Ring>, bool) {
        let on = 1u64 << z.layer;
        let all = KEEP | RELIEF | PIECE;
        let higher: Vec<(usize, &Zone, &Fill)> = self.zones.iter().enumerate().filter(|(_, o)| o.layer == z.layer && o.net != z.net && o.rank > z.rank)
            .filter_map(|(j, o)| above[j].as_ref().filter(|f| !f.rings.is_empty()).map(|f| (j, o, f))).collect();
        let twice = higher.iter().any(|(_, o, _)| touch(&z.rings[0], &o.rings[0], z.mw + self.widest + self.e + MORE));
        let near = |b: &Box4, m: f64| meet(b, bx, m + r);
        let free = |kind: u32, i: usize| !self.free.is_empty() && self.free.contains(&(kind, i as u32, z.net));
        g.region(&ground.iter().map(|q| { let mut q = q.clone(); q.reverse(); q }).collect::<Vec<_>>(), Off::Nothing, true, all, true, 1);
        if !self.outlines.is_empty() {
            let mut o = simple(self.outlines.iter().map(|q| whole(&ccw(q))).collect());
            for q in o.iter_mut() { q.reverse(); }
            g.region(&o, Off::Nothing, true, all, true, 2);
        }
        let mut k: Ring = vec![];
        let mut id = 100u64;
        self.keeps(z, &mut |f, w, least| {
            let w = w + MORE;
            if !near(&self.form_box(f), w) { return; }
            if let Some(core) = self.grown(f, w, least, &mut k) { g.convex(&k, KEEP, core); } else if let Form::Poly(q) = f {
                id += 1;
                g.region(&simple(vec![whole(&ccw(&self.rings[*q]))]), Off::Outside(w, tangents_of(w, self.e)), false, KEEP, true, id);
            }
        });
        // (a pad of the pour's own net has a relief only where it comes onto the pour's outline)
        let mut reaches = vec![false; self.pads.len()];
        for (pi, ls, f) in &self.forms { if self.mine(z, &self.pads[*pi as usize]) && ls & on != 0 && self.over(f, &z.rings) { reaches[*pi as usize] = true; } }
        // (the hole of a pad on spokes is cut out of them once the thin parts are gone: of the fill, or between two openings)
        let mut drills: Vec<Ring> = vec![];
        for (pi, p) in self.pads.iter().enumerate() {
            let (a, b, h) = p.hole;
            if h <= 0.0 || !self.mine(z, p) || p.twin & on != 0 || p.layers & on == 0 || !reaches[pi] || self.joined(z, p) != 1 || !near(&box_of(a, b, h), 0.0) { continue; }
            let mut k = vec![];
            capsule(a, b, h, self.e, 8.0, &mut k);
            if twice { g.convex(&k, PIECE | UPPER, Round::Seg(a, b)); } else { drills.push(k); }
        }
        // the copper of its own pads
        let mut reliefs: Vec<(u32, Ring, bool)> = vec![];
        for (pi, ls, f) in &self.forms {
            let p = &self.pads[*pi as usize];
            if ls & on == 0 || !self.mine(z, p) || p.twin & on != 0 { continue; }
            // (one that is not joined is kept off; a spoke of another pad parts that as it parts a relief)
            let (w, spokes) = match self.joined(z, p) {
                2 => continue,
                1 if !reaches[*pi as usize] => continue,
                1 => (if p.gap.is_nan() { z.gap } else { p.gap }, true),
                _ => (z.clearance + MORE, false),
            };
            if !near(&self.form_box(f), w) { continue; }
            if let Some(core) = self.grown(f, w, 16.0, &mut k) {
                reliefs.push((*pi, k.clone(), spokes));
                g.convex(&k, RELIEF, core);
            } else if let Form::Poly(q) = f {
                // (an outline of its own, to be parted)
                id += 1;
                rounded(&ccw(&self.rings[*q]), w, self.e, &mut k);
                if let Some(c) = simple(vec![whole(&k)]).into_iter().next() { g.region(&[c.clone()], Off::Nothing, false, RELIEF, true, id); reliefs.push((*pi, c, spokes)); }
            }
        }
        for (i, (q, ls)) in self.plates.iter().enumerate() {
            if ls & on != 0 && !free(1, i) && near(&bounds(self.rings[*q].iter()), 0.0) { id += 1; g.region(&simple(vec![whole(&ccw(&self.rings[*q]))]), Off::Nothing, false, KEEP, true, id); }
        }
        for &(q, n, ls, far) in &self.bans {
            // (a drawing that is kept off as the edge: its own round may be a chord's sagitta short)
            let w = if far { z.edge + MORE + self.e } else { 0.0 };
            // (and a teardrop goes into an area that lets no pour in)
            if ls & on == 0 || !far && z.join == TEARDROP || !near(&bounds(self.rings[q].iter()), w) { continue; }
            id += 1;
            g.region(&simple(turned(&self.rings[q..q + n])), if far { Off::Outside(w, tangents_of(w, self.e)) } else { Off::Nothing }, false, KEEP, true, id);
        }
        for q in &self.cutouts { if near(&bounds(q.iter()), 0.0) { id += 1; g.region(&simple(vec![whole(&ccw(q))]), Off::Nothing, false, KEEP, true, id); } }
        // the fills of the higher pours of other nets
        for &(j, _, f) in &higher {
            let w = self.apart(z, j) + MORE + self.e;
            if meet(&bounds(f.rings.iter().flatten()), bx, w + r) { g.region(&f.rings, Off::Inside(w, corners_of(w, self.e).max(8.0)), false, KEEP | UPPER, true, 1_000_000 + j as u64); }
        }
        (reliefs, drills, twice)
    }

    /// The reliefs as they are cut: each less the spokes over it. A spoke is drawn where its end, half the least width past the
    /// relief, lies in the fill, or where it and one of another pad end in each other; those drawn are given back.
    fn bridge(&self, z: &Zone, reliefs: &[(u32, Ring, bool)], drawn: &mut Option<Vec<bool>>, g: &mut Ground) -> Vec<Ring> {
        let mut all: Vec<Spoke> = vec![];
        for (pi, ..) in reliefs.iter().filter(|r| r.2) {
            let p = &self.pads[*pi as usize];
            let width = (if p.width.is_nan() { z.width } else { p.width }).min(p.size.0).min(p.size.1);
            if width < z.mw { continue; }
            let a0 = p.turn + (if p.angle.is_nan() { if p.round { 45.0f64 } else { 90.0 } } else { p.angle }).to_radians();
            // (where its axis leaves the pad's own box, as much larger all round as the relief, half the least width and the chord error)
            let w = (if p.gap.is_nan() { z.gap } else { p.gap }) + z.mw / 2.0 + self.e;
            for s in 0..4 {
                let t = a0 + s as f64 * std::f64::consts::FRAC_PI_2;
                let (c, d) = ((t - p.turn).cos().abs(), (t - p.turn).sin().abs());
                let out = |h: f64, c: f64| if c > 1e-9 { (h / 2.0 + w) / c } else { f64::INFINITY };
                let l = if p.round { p.size.0 / 2.0 + w } else { out(p.size.0, c).min(out(p.size.1, d)) };
                all.push(Spoke { s, u: (t.cos(), t.sin()), h: width / 2.0, l, at: p.at, pad: *pi });
            }
        }
        let end = |k: &Spoke| (k.at.0 + k.u.0 * k.l, k.at.1 + k.u.1 * k.l);
        let holds = |o: &Spoke, e: Pt| {
            let (x, y) = (e.0 - o.at.0, e.1 - o.at.1);
            let (a, c) = (x * o.u.0 + y * o.u.1, x * o.u.1 - y * o.u.0);
            a >= 0.0 && a <= o.l && c.abs() <= o.h
        };
        let on: Vec<bool> = drawn.take().unwrap_or_else(|| all.iter().map(|k| g.filled(end(k), KEEP | RELIEF) || all.iter().any(|o| o.pad != k.pad && holds(o, end(k)) && holds(k, end(o)))).collect());
        let there: Vec<(&Spoke, Ring, Box4)> = all.iter().zip(&on).filter(|(_, d)| **d).map(|(k, _)| { let q = k.quad(); let b = bounds(q.iter()); (k, q, b) }).collect();
        *drawn = Some(on);
        let mut id = 10_000u64;
        let piece = |g: &mut Ground, p: &Ring| if p.len() > 2 { g.convex(p, PIECE, Round::Nothing); };
        for (pi, rel, _) in reliefs {
            let rel = ccw(rel);
            let bx = bounds(rel.iter());
            let own: Vec<&Spoke> = there.iter().filter(|t| t.0.pad == *pi).map(|t| t.0).collect();
            let others = there.iter().any(|t| t.0.pad != *pi && touch(&t.1, &rel, 0.0));
            if others || !convex(&rel) {
                // (a neighbour's spoke that reaches into it parts it as its own do)
                let q: Vec<Contour> = there.iter().filter(|t| meet(&t.2, &bx, 0.0)).map(|t| whole(&ccw(&t.1))).collect();
                for s in overlay(&[whole(&rel)], &q, OverlayRule::Difference, FillRule::NonZero) { id += 1; g.region(&s, Off::Nothing, false, PIECE, true, id); }
                continue;
            }
            let Some(first) = own.first() else { piece(g, &rel); continue };
            let (s0, u0, h, at) = (first.s, first.u, first.h, first.at);
            let has = |k: usize| own.iter().any(|q| q.s == (s0 + k) % 4);
            let dir = |k: usize| { let mut v = u0; for _ in 0..k % 4 { v = (-v.1, v.0); } v };
            let part = |p: &Ring, n: Pt, s: f64| cut(p, n, n.0 * at.0 + n.1 * at.1 + s);
            for k in 0..4 {
                let (a, b) = (dir(k), dir(k + 1));
                let (na, nb) = ((-a.0, -a.1), (-b.0, -b.1));
                if has(k) && has(k + 1) { piece(g, &part(&part(&rel, nb, -h), na, -h)); }
                if !has(k) {
                    piece(g, &part(&rel, na, if has(k + 1) || has(k + 3) { -h } else { 0.0 }));
                    if !has(k + 1) { piece(g, &part(&part(&rel, na, 0.0), nb, 0.0)); }
                }
            }
        }
        there.into_iter().map(|t| t.1).collect()
    }

    // ---- all pours ---------------------------------------------------------------------------------------------------

    /// The copper of the nets that have a pour, net after net and from left to right, and what of it touches.
    fn copper(&self) -> Copper {
        let poured: FxHashSet<i32> = self.zones.iter().map(|z| z.net).filter(|&n| n > 0).collect();
        let mut its: Vec<Item> = vec![];
        let mut n = self.pads.len() as u32;
        let mut add = |net: i32, layers: u64, form: Form, pad: Option<u32>| {
            let id = pad.unwrap_or_else(|| { n += 1; n - 1 });
            let bx = self.form_box(&form);
            its.push(Item { net, layers, form, pad: pad.is_some(), id, bx });
        };
        for (pi, ls, f) in &self.forms { let p = &self.pads[*pi as usize]; if poured.contains(&p.net) { add(p.net, *ls, f.clone(), Some(*pi)); } }
        for v in &self.vias { if poured.contains(&v.net) { add(v.net, v.layers, Form::Cap(v.at, v.at, v.r), None); } }
        for t in &self.tracks { if poured.contains(&t.net) { add(t.net, 1 << t.layer, Form::Cap(t.a, t.b, t.h), None); } }
        let mut l = Links((0..n).collect());
        its.sort_by(|a, b| a.net.cmp(&b.net).then(a.bx[0].partial_cmp(&b.bx[0]).unwrap()));
        for (i, a) in its.iter().enumerate() {
            for b in &its[i + 1..] {
                if b.net != a.net || b.bx[0] > a.bx[2] { break; }
                if a.layers & b.layers != 0 && b.bx[1] <= a.bx[3] && b.bx[3] >= a.bx[1] && a.id != b.id && self.meets(&a.form, &b.form) { l.join(a.id, b.id); }
            }
        }
        Copper { its, touch: l }
    }

    /// Which pieces of the fills hang on a pad, by their net's copper and by other pieces (of the net `net` alone, where one is given).
    fn hang(&self, copper: &Copper, fills: &[Option<Fill>], net: Option<i32>) -> Vec<Vec<bool>> {
        let mut l = Links(copper.touch.0.clone());
        let mut n = l.0.len() as u32;
        let first: Vec<u32> = fills.iter().map(|f| { let k = n; n += f.as_ref().map_or(0, |f| f.n as u32); k }).collect();
        l.0.extend(l.0.len() as u32..n);
        for (i, z) in self.zones.iter().enumerate() {
            let Some(f) = fills[i].as_ref().filter(|f| f.n > 0 && z.net > 0 && net.map_or(true, |m| m == z.net)) else { continue };
            let b = bounds(f.rings.iter().flatten());
            // the pieces and the copper they lie on
            for it in copper.of(z.net) {
                if it.layers >> z.layer & 1 == 0 || !meet(&it.bx, &b, 0.0) { continue; }
                // (a pad without its ring here holds nothing here)
                if it.pad && self.pads[it.id as usize].ring >> z.layer & 1 == 0 { continue; }
                let mid = match &it.form { Form::Cap(a, b, _) => ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0), Form::Box(c, ..) => *c, Form::Poly(q) => self.rings[*q][0] };
                if let Some(p) = f.at(mid) { l.join(first[i] + p, it.id); }
                f.near(&it.bx, |a, c, p| if l.find(first[i] + p) != l.find(it.id) && self.meets(&Form::Cap(a, c, 0.0), &it.form) { l.join(first[i] + p, it.id); });
            }
            // the pieces of two pours of one net that touch
            for (j, o) in self.zones.iter().enumerate().skip(i + 1) {
                if o.net != z.net || o.layer != z.layer { continue; }
                let Some(h) = fills[j].as_ref().filter(|h| h.n > 0 && meet(&bounds(h.rings.iter().flatten()), &b, 2.0)) else { continue };
                for (r, &q) in h.rings.iter().zip(&h.of) { if q != NONE { for s in 0..r.len() {
                    let (a, c) = (r[s], r[(s + 1) % r.len()]);
                    let bb = box_of(a, c, 2.0);
                    if !meet(&bb, &b, 0.0) { continue; }
                    f.near(&bb, |u, v, p| if seg_far(a, c, u, v) <= 2.0 { l.join(first[i] + p, first[j] + q); });
                    if let Some(p) = f.at(a) { l.join(first[i] + p, first[j] + q); }
                } } }
            }
        }
        let mut pad = vec![false; n as usize];
        for it in &copper.its { if it.pad && !self.pads[it.id as usize].via { let r = l.find(it.id); pad[r as usize] = true; } }
        fills.iter().enumerate().map(|(i, f)| (0..f.as_ref().map_or(0, |f| f.n as u32)).map(|p| { let r = l.find(first[i] + p); pad[r as usize] }).collect()).collect()
    }

    /// Leaves out of the fill of the pour `i` the pieces that go by its own rule, `on` saying which hang on a pad: whether there are any
    /// (where none hangs on one all stay). `whole` has the fill with all its pieces from then on, and which of them are left.
    fn settle(&self, i: usize, on: &[bool], fills: &mut [Option<Fill>], whole: &mut [Option<(Fill, Vec<bool>)>]) -> bool {
        let (z, f) = (&self.zones[i], fills[i].as_ref().unwrap());
        if z.mode == 1 || !on.iter().any(|&b| b) { return false; }
        let size: Vec<f64> = f.pieces().iter().map(|p| p.iter().map(|r| area(r)).sum::<f64>() / 1e12).collect();
        let keep: Vec<bool> = (0..f.n).map(|k| on[k] || z.mode == 2 && size[k] >= z.least).collect();
        if keep.iter().all(|&b| b) { return false; }
        let less = f.only(&keep);
        let all = fills[i].replace(less).unwrap();
        match &mut whole[i] {
            Some((_, left)) => { let mut k = keep.iter(); for b in left.iter_mut().filter(|b| **b) { *b = *k.next().unwrap(); } }
            w => *w = Some((all, keep)),
        }
        true
    }

    /// Of two pads of one net with the same copper in one place, turned alike, the first drawn alone counts for a pour: what the later one
    /// asks for, its hole too, does not.
    fn twins(&mut self) {
        let mut had: FxHashMap<(i32, [u64; 9]), (u64, u32)> = FxHashMap::default();
        for &(pi, ls, ref f) in &self.forms {
            let p = &mut self.pads[pi as usize];
            let key = match f { Form::Cap(a, b, r) => [a.0, a.1, b.0, b.1, *r, 0.0, 0.0, 0.0, p.said], Form::Box(c, h, u, rho) => [c.0, c.1, h.0, h.1, u.0, u.1, *rho, 1.0, p.said], Form::Poly(_) => continue };
            let e = had.entry((p.net, key.map(f64::to_bits))).or_insert((0, pi));
            if e.1 != pi { p.twin |= e.0 & ls; }
            *e = (e.0 | ls, pi);
        }
    }

    /// Gives a pad without its unused rings back those that are used: on every layer of a thing of its net that touches it, by its hole
    /// or by a ring it has in any case; and where the uppermost of the pours over its middle is its net's. On the layers without that
    /// pour its net's other pours do not join it, ring or none.
    fn flash(&mut self) {
        let has: Vec<u64> = self.pads.iter().map(|p| p.ring).collect();
        for i in 0..self.pads.len() {
            let p = &self.pads[i];
            let (bare, net) = (p.layers & !p.ring, p.net);
            if bare == 0 || net <= 0 || !p.plated { continue; }
            let hole = Form::Cap(p.hole.0, p.hole.1, p.hole.2);
            let its: Vec<(u64, &Form)> = self.forms.iter().filter(|f| f.0 as usize == i).map(|f| (f.1 & has[i], &f.2)).collect();
            let bx = its.iter().map(|f| self.form_box(f.1)).fold(self.form_box(&hole), |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
            let on = |f: &Form, ls: u64| meet(&self.form_box(f), &bx, 0.0) && (self.meets(f, &hole) || its.iter().any(|(l, g)| l & ls != 0 && self.meets(f, g)));
            let (mut ring, mut apart) = (0u64, 0u64);
            for t in &self.tracks { if t.net == net && bare >> t.layer & 1 == 1 && on(&Form::Cap(t.a, t.b, t.h), 1 << t.layer) { ring |= 1 << t.layer; } }
            for v in &self.vias { if v.net == net && v.layers & bare != 0 && on(&Form::Cap(v.at, v.at, v.r), v.layers) { ring |= v.layers; } }
            for (j, ls, f) in &self.forms {
                let ls = ls & has[*j as usize];
                if *j as usize != i && self.pads[*j as usize].net == net && ls & bare != 0 && on(f, ls) { ring |= ls; }
            }
            let mid = ((p.hole.0 .0 + p.hole.1 .0) / 2.0, (p.hole.0 .1 + p.hole.1 .1) / 2.0);
            for l in (0..64).filter(|l| bare >> l & 1 == 1) {
                let over = self.zones.iter().filter(|z| z.layer == l && !z.rings.is_empty() && inside(&z.rings[0], mid) && !z.rings[1..].iter().any(|q| inside(q, mid))).max_by_key(|z| z.rank);
                if over.is_some_and(|z| z.net == net) { ring |= 1 << l; } else { apart |= 1 << l; }
            }
            self.pads[i].ring |= ring & bare;
            self.pads[i].apart = apart;
        }
    }

    /// The fill of every pour, in the order of `zones`, and of each the pieces that went, for they hang on no pad. An error names the pour
    /// whose edge did not close, which none should.
    pub(crate) fn fills(&mut self) -> Result<(Vec<Fill>, Vec<Fill>), String> {
        self.twins();
        self.flash();
        let n = self.zones.len();
        let mut rank: Vec<usize> = (0..n).collect();
        rank.sort_by_key(|&i| -self.zones[i].rank);
        let mut fills: Vec<Option<Fill>> = (0..n).map(|_| None).collect();
        let mut drawn: Vec<Option<Vec<bool>>> = vec![None; n];
        for &i in &rank { let f = self.fill(i, &fills, &mut drawn[i])?; fills[i] = Some(f); }
        let copper = self.copper();
        let on = self.hang(&copper, &fills, None);
        let (mut lost, mut anew) = (vec![false; n], vec![false; n]);
        let mut whole: Vec<Option<(Fill, Vec<bool>)>> = (0..n).map(|_| None).collect();
        for i in 0..n { lost[i] = !self.zones[i].hold && self.settle(i, &on[i], &mut fills, &mut whole); }
        // what lies under a pour that lost a piece is filled again beside what is left of it
        for &i in &rank {
            let z = &self.zones[i];
            if !(0..n).any(|j| { let o = &self.zones[j]; lost[j] && o.layer == z.layer && o.net != z.net && o.rank > z.rank }) { continue; }
            let f = self.fill(i, &fills, &mut drawn[i])?;
            fills[i] = Some(f);
            let on = self.hang(&copper, &fills, Some(z.net));
            whole[i] = None;
            if !z.hold { self.settle(i, &on[i], &mut fills, &mut whole); }
            lost[i] = true;
            anew[i] = true;
        }
        // A piece that hung on nothing may hang on what another pour of its net has become since: it is judged again, where no pour has
        // been filled into its place. So are the pieces of two pours of one net, the first of which was settled beside what the second
        // had before.
        let same = |i: usize, j: usize| self.zones[i].net == self.zones[j].net;
        let under = |i: usize, j: usize| !same(i, j) && self.zones[i].layer == self.zones[j].layer && self.zones[j].rank < self.zones[i].rank;
        let mut again: BTreeSet<i32> = (0..n).filter(|&i| lost[i] && (0..n).any(|j| j != i && same(i, j) && self.zones[i].layer == self.zones[j].layer)).map(|i| self.zones[i].net).collect();
        for i in 0..n {
            if whole[i].is_some() && (0..n).any(|j| j != i && anew[j] && same(i, j)) && !(0..n).any(|j| anew[j] && under(i, j)) { fills[i] = whole[i].take().map(|w| w.0); again.insert(self.zones[i].net); }
        }
        for net in again {
            let on = self.hang(&copper, &fills, Some(net));
            for i in 0..n { if lost[i] && !self.zones[i].hold && self.zones[i].net == net { self.settle(i, &on[i], &mut fills, &mut whole); } }
        }
        // whatever became of a fill since it was made, no copper of another net lies in it or nearer than it may
        for &i in &rank {
            if !lost[i] { continue; }
            let bad = self.too_near(&self.zones[i], fills[i].as_ref().unwrap(), &fills);
            if !bad.is_empty() {
                fills[i] = fills[i].take().map(|f| f.clear_of(&bad));
                if !self.too_near(&self.zones[i], fills[i].as_ref().unwrap(), &fills).is_empty() { return Err(format!("pour {}: it lies on copper of another net", i)); }
            }
        }
        if self.zones.iter().any(|z| z.hold) {
            let on = self.hang(&copper, &fills, None);
            for i in 0..n { if self.zones[i].hold { self.settle(i, &on[i], &mut fills, &mut whole); } }
        }
        let gone = whole.into_iter().map(|w| w.map_or(Fill::new(vec![]), |(f, left)| f.only(&left.iter().map(|b| !b).collect::<Vec<_>>()))).collect();
        Ok((fills.into_iter().flatten().collect(), gone))
    }
}

/// The fill without the holes `drills` (counterclockwise): only the rings that come near one are taken apart, piece by piece (one may
/// lie in a hole of another).
fn bored(f: Vec<Ring>, drills: &[Ring]) -> Vec<Ring> {
    if drills.is_empty() { return f; }
    let f = Fill::new(f);
    let mut out: Vec<Ring> = vec![];
    let mut near = vec![false; f.rings.len()];
    // the drills that touch a ring of each piece
    let mut by: BTreeMap<u32, Vec<&Ring>> = BTreeMap::new();
    for d in drills {
        let b = bounds(d.iter());
        let mut of: Vec<u32> = vec![];
        for k in f.rows.row(b[1])..=f.rows.row(b[3]) {
            for &(a, c, q, _) in &f.rows.side[f.rows.first[k] as usize..f.rows.first[k + 1] as usize] {
                if meet(&box_of(a, c, 0.0), &b, 1.0) && (inside(d, a) || (0..d.len()).any(|i| seg_far(a, c, d[i], d[(i + 1) % d.len()]) < 1.0)) { near[q as usize] = true; if !of.contains(&f.of[q as usize]) { of.push(f.of[q as usize]); } }
            }
        }
        if of.is_empty() && f.at(d[0]).is_some() { out.push(cw(d)); }
        for p in of { by.entry(p).or_default().push(d); }
    }
    let mut rings: FxHashMap<u32, (Vec<Contour>, Vec<Contour>)> = FxHashMap::default();
    for (q, r) in f.rings.iter().enumerate() {
        if !near[q] { out.push(r.clone()); continue; }
        let its = rings.entry(f.of[q]).or_default();
        if area(r) > 0.0 { its.0.push(whole(r)); } else { its.1.push(whole(&ccw(r))); }
    }
    for (p, d) in by {
        let (edge, mut holes) = rings.remove(&p).unwrap_or_default();
        holes.extend(d.into_iter().map(|r| whole(r)));
        if edge.is_empty() {            // (its outline stays: the holes grown together, each turned into one again)
            out.extend(overlay(&holes, &[], OverlayRule::Subject, FillRule::NonZero).into_iter().flatten().map(|mut r| { r.reverse(); r }));
        } else {
            out.extend(overlay(&edge, &holes, OverlayRule::Difference, FillRule::NonZero).into_iter().flatten());
        }
    }
    out.into_iter().filter(|r| r.len() > 2 && area(r).abs() > SLIVER).collect()
}

/// The rings of a ground as KiCad has them in a row: its pieces from the bottom up, of those as low from left to right, and before each what
/// lies in its holes, hole after hole in the same order. Each piece begins after its topmost corner (of several as high the leftmost, and of a
/// flat top its right end), its holes cut open into it. With each point the ring and the corner it is, none where it is the end of a cut.
pub(crate) fn in_a_row(rings: &[Ring]) -> Vec<Vec<(Pt, Option<(usize, usize)>)>> {
    // (whole nm: each side has been shifted by a hair of its own, and what is as high or as far left as another has to be so to the letter)
    let f = Fill::new(rings.iter().map(|r| r.iter().map(|p| (p.0.round(), p.1.round())).collect()).collect());
    let n = f.rings.len();
    let low: Vec<(f64, f64)> = f.rings.iter().map(|r| {
        let y = r.iter().fold(f64::NEG_INFINITY, |m, p| m.max(p.1));
        (-y, r.iter().filter(|p| p.1 == y).fold(f64::INFINITY, |m, p| m.min(p.0)))
    }).collect();
    let mut by: Vec<usize> = (0..n).filter(|&q| f.of[q] != NONE).collect();
    by.sort_by(|&a, &b| low[a].partial_cmp(&low[b]).unwrap());
    // the hole that a piece lies in, n where in none: left of its leftmost corner comes that hole's edge, or another piece in it
    let piece = |q: usize| area(&f.rings[q]) > 0.0;
    let left = |q: usize| { let p = f.rings[q].iter().copied().min_by(|a, b| a.partial_cmp(b).unwrap()).unwrap(); f.rows.left(p, q as u32).map_or(n, |h| h.1 as usize) };
    let mut inside: Vec<Vec<usize>> = vec![vec![]; n + 1];
    for &q in by.iter().filter(|&&q| piece(q)) {
        let mut h = left(q);
        for _ in 0..n { if h == n || !piece(h) { break; } h = left(h); }
        inside[h].push(q);
    }
    let mut holes: Vec<Vec<usize>> = vec![vec![]; f.n];
    for &q in by.iter().filter(|&&q| !piece(q)) { holes[f.of[q] as usize].push(q); }
    // (each after what lies in its holes: the last of those first onto the pile)
    let cuts = f.cuts_by_side();
    let (mut out, mut pile) = (vec![], inside[n].iter().rev().map(|&q| (q, false)).collect::<Vec<_>>());
    while let Some((q, ready)) = pile.pop() {
        if ready {
            let r = &f.rings[q];
            let m = r.len();
            let high = r.iter().fold(f64::INFINITY, |m, p| m.min(p.1));
            // (the right end of a flat top is where the outline goes down from it)
            let top = (0..m).filter(|&i| r[i].1 == high && r[(i + 1) % m].1 != high).min_by(|&a, &b| r[a].0.partial_cmp(&r[b].0).unwrap()).unwrap_or(0);
            out.push(f.opened(&cuts, q, (top + 1) % m));
            continue;
        }
        pile.push((q, true));
        for &h in holes[f.of[q] as usize].iter().rev() { pile.extend(inside[h].iter().rev().map(|&q| (q, false))); }
    }
    out
}

/// Half the sides of the rectangle that a rounded one is drawn round (2 nm at least: a side has a direction).
fn half(h: Pt, rho: f64) -> Pt { ((h.0 - rho).max(1.0), (h.1 - rho).max(1.0)) }

fn corners(c: Pt, h: Pt, u: Pt, rho: f64) -> Ring {
    let (hx, hy) = half(h, rho);
    [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)].iter().map(|p| (c.0 + p.0 * u.0 - p.1 * u.1, c.1 + p.0 * u.1 + p.1 * u.0)).collect()
}

fn ring(a: &PyReadonlyArray2<f64>) -> Ring { a.as_array().rows().into_iter().map(|r| (r[0], r[1])).collect() }

/// The fills of a board's pours, whole nm; a pour by its place among them. And for each pad the layers without a ring of its own on
/// which a pour of its net joins it.
#[pyclass(frozen)]
pub struct Fills { of: Vec<Fill>, gone: Vec<Fill>, joined: Vec<u64> }

fn points<'py>(py: Python<'py>, r: &Ring) -> Bound<'py, PyArray2<i64>> {
    PyArray2::from_owned_array(py, Array2::from_shape_fn((r.len(), 2), |(i, k)| if k == 0 { r[i].0 as i64 } else { r[i].1 as i64 }))
}

/// A whole number of nm as KiCad writes mm.
fn mm(v: f64, out: &mut String) {
    use std::fmt::Write;
    let v = v as i64;
    let (a, b) = (v.unsigned_abs() / 1_000_000, v.unsigned_abs() % 1_000_000);
    let _ = write!(out, "{}{}", if v < 0 { "-" } else { "" }, a);
    if b > 0 { let _ = write!(out, ".{}", format!("{:06}", b).trim_end_matches('0')); }
}

#[pymethods]
impl Fills {
    fn __len__(&self) -> usize { self.of.len() }

    /// The pieces of a pour's fill: for each its rings as (N, 2) arrays, the outline first and then its holes.
    fn pieces<'py>(&self, py: Python<'py>, pour: usize) -> Vec<Vec<Bound<'py, PyArray2<i64>>>> {
        self.of[pour].pieces().iter().map(|p| p.iter().map(|r| points(py, r)).collect()).collect()
    }

    /// The same, each piece one ring with its holes cut open to its outline, as KiCad stores it.
    fn islands<'py>(&self, py: Python<'py>, pour: usize) -> Vec<Bound<'py, PyArray2<i64>>> { self.of[pour].islands().iter().map(|r| points(py, r)).collect() }

    /// In the same form the pieces that went, for they hang on no pad.
    fn gone<'py>(&self, py: Python<'py>, pour: usize) -> Vec<Bound<'py, PyArray2<i64>>> { self.gone[pour].islands().iter().map(|r| points(py, r)).collect() }

    /// For each pad the layers (as bits) on which its unused ring is there because a pour of its net joins it.
    fn joined(&self) -> Vec<u64> { self.joined.clone() }

    /// In how many places the last look at a pour's fill found other copper nearer than it may be, and cut it clear: none, if all is well.
    fn mended(&self, pour: usize) -> usize { self.of[pour].mended }

    /// The same as it stands in a board file, in the block of the pour: `layer` as it is written there, every line begun with `tab`.
    fn text(&self, pour: usize, layer: &str, tab: &str) -> String {
        let mut s = String::new();
        for r in self.of[pour].islands() {
            s += &format!("{tab}(filled_polygon\n{tab}\t(layer \"{layer}\")\n{tab}\t(pts\n");
            for line in r.chunks(4) {
                s += &format!("{tab}\t\t");
                for (i, p) in line.iter().enumerate() { s += if i > 0 { " (xy " } else { "(xy " }; mm(p.0, &mut s); s.push(' '); mm(p.1, &mut s); s.push(')'); }
                s.push('\n');
            }
            s += &format!("{tab}\t)\n{tab})\n");
        }
        s
    }
}

/// The fill of every pour of a board. The arrays, nm, are those of `pour_fill.board_arrays`, which says what stands in their columns.
#[pyfunction]
#[pyo3(signature = (tracks, vias, pads, forms, rings, plates, bans, free, zones, zone_rings, asked, outlines, cutouts, edges, net_gap, widest, least, hole_gap, max_error))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn fill_pours<'py>(
    py: Python<'py>, tracks: PyReadonlyArray2<'py, f64>, vias: PyReadonlyArray2<'py, f64>, pads: PyReadonlyArray2<'py, f64>, forms: PyReadonlyArray2<'py, f64>,
    rings: Vec<PyReadonlyArray2<'py, f64>>, plates: PyReadonlyArray2<'py, f64>, bans: PyReadonlyArray2<'py, f64>, free: PyReadonlyArray2<'py, f64>,
    zones: PyReadonlyArray2<'py, f64>, zone_rings: Vec<Vec<PyReadonlyArray2<'py, f64>>>, asked: PyReadonlyArray2<'py, f64>,
    outlines: Vec<PyReadonlyArray2<'py, f64>>, cutouts: Vec<PyReadonlyArray2<'py, f64>>, edges: PyReadonlyArray2<'py, f64>,
    net_gap: Vec<f64>, widest: f64, least: f64, hole_gap: f64, max_error: f64,
) -> PyResult<Fills> {
    let mut b = Board { net_gap, widest, least, hole_gap, e: max_error, ..Default::default() };
    for r in tracks.as_array().rows() { b.tracks.push(Track { a: (r[0], r[1]), b: (r[2], r[3]), h: r[4], layer: r[5] as u32, net: r[6] as i32 }); }
    for r in vias.as_array().rows() { b.vias.push(Via { at: (r[0], r[1]), r: r[2], hole: r[3], net: r[4] as i32, layers: r[5] as u64 }); }
    for r in pads.as_array().rows() {
        b.pads.push(Pad {
            net: r[0] as i32, own: r[1], hole: ((r[2], r[3]), (r[4], r[5]), r[6]), hole_gap: r[7], layers: r[8] as u64, ring: r[9] as u64, apart: 0, twin: 0, join: r[10] as i32,
            gap: r[11], width: r[12], angle: r[13], turn: r[14], round: r[15] != 0.0, size: (r[16], r[17]), at: (r[18], r[19]), plated: r[20] != 0.0, via: r[20] == 2.0, said: r[21],
        });
    }
    for r in forms.as_array().rows() {
        let f = match r[2] as i64 { 0 => Form::Cap((r[3], r[4]), (r[5], r[6]), r[7]), 1 => Form::Box((r[3], r[4]), (r[5], r[6]), (r[7], r[8]), r[9]), _ => Form::Poly(r[3] as usize) };
        b.forms.push((r[0] as u32, r[1] as u64, f));
    }
    b.rings = rings.iter().map(ring).collect();
    for r in plates.as_array().rows() { b.plates.push((r[0] as usize, r[1] as u64)); }
    for r in bans.as_array().rows() { b.bans.push((r[0] as usize, r[1] as usize, r[2] as u64, r[3] != 0.0)); }
    for r in free.as_array().rows() { b.free.insert((r[0] as u32, r[1] as u32, r[2] as i32)); }
    for (r, q) in zones.as_array().rows().into_iter().zip(&zone_rings) {
        b.zones.push(Zone {
            layer: r[0] as u32, net: r[1] as i32, rank: r[2] as i64, clearance: r[3], mw: r[4], join: r[5] as i32, gap: r[6], width: r[7], mode: r[8] as i32 & 3, hold: r[8] as i32 & 4 != 0, least: r[9], edge: r[10],
            rings: q.iter().map(ring).collect(), asked: FxHashMap::default(),
        });
    }
    for r in asked.as_array().rows() { b.zones[r[0] as usize].asked.insert((r[1] as u32, r[2] as i32), r[3]); }
    b.outlines = outlines.iter().map(ring).collect();
    b.cutouts = cutouts.iter().map(ring).collect();
    for r in edges.as_array().rows() { b.edges.push(((r[0], r[1]), (r[2], r[3]))); }
    let unused: Vec<u64> = b.pads.iter().map(|p| if p.plated && p.net > 0 { p.layers & !p.ring } else { 0 }).collect();
    let (of, gone) = py.detach(|| b.fills()).map_err(PyRuntimeError::new_err)?;
    Ok(Fills { of, gone, joined: b.pads.iter().zip(unused).map(|(p, u)| u & !p.apart).collect() })
}
