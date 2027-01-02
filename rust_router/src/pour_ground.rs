//! The fill of a pour, from what it keeps clear of.
//!
//! A pour is filled where a disc of (nearly) half its least width fits without touching anything it keeps clear of: its
//! ground less the knock-outs, rid of what is thinner than the least width. So with every knock-out K grown by that
//! half width r to G, the middles of those discs are the ground D outside all G, and the fill is D grown by r again:
//! its edge runs along the knock-outs' own edges, with an arc of r at each corner of D.
//!
//! D's edge is found edge by edge: the parts of each G's outline that no other G covers, asked of its neighbours alone.
//! Every shape is convex (an outline that is not, the pour's own or a higher pour's, is a strip along each of its
//! sides, a fan at each corner, and a count of how often a place lies inside). The parts are told apart exactly:
//! corners are whole numbers of 2^-16 nm, every shape is shifted by a hair of its own (under half a nanometre) so that
//! no side of one lies on a side of another, sides are judged in f64 with a bound on its error and in i128 where that
//! does not tell, and two places on one side are compared as fractions. What ends one part is then what begins the
//! next, and the parts close to rings; where they do not (two corners fell on one place after all) the caller shifts
//! the shapes anew.
use rustc_hash::{FxHashMap, FxHashSet};
use std::cmp::Ordering;
use std::f64::consts::PI;

pub type Pt = (f64, f64);
pub const NONE: u32 = u32::MAX;
/// Corners are even numbers of these a nanometre, the lines of the grid odd ones.
const U: f64 = 65536.0;
/// How far, nm, a strip along an outline's side reaches past a corner that turns in, and into the region.
const PAST: f64 = 500.0;
/// ... and past any other, nm: more than two shapes may be shifted apart.
const OVER: f64 = 3.0;

// ---- numbers ---------------------------------------------------------------------------------------------------

/// A place on a side, 0 to 1, exactly.
#[derive(Clone, Copy)]
struct Frac { n: u128, d: u128, f: f64 }

fn wide(a: u128, b: u128) -> (u128, u128) {
    const M: u128 = u64::MAX as u128;
    let (a1, a0, b1, b0) = (a >> 64, a & M, b >> 64, b & M);
    let (ll, lh, hl, hh) = (a0 * b0, a0 * b1, a1 * b0, a1 * b1);
    let mid = (ll >> 64) + (lh & M) + (hl & M);
    (hh + (lh >> 64) + (hl >> 64) + (mid >> 64), (ll & M) | (mid << 64))
}

impl Frac {
    const START: Frac = Frac { n: 0, d: 1, f: 0.0 };
    const END: Frac = Frac { n: 1, d: 1, f: 1.0 };
    fn new(n: u128, d: u128) -> Frac { Frac { n, d, f: n as f64 / d as f64 } }
    #[inline]
    fn cmp(&self, o: &Frac) -> Ordering {
        let e = self.f - o.f;
        if e.abs() > 2e-15 * (self.f + o.f) { return if e < 0.0 { Ordering::Less } else { Ordering::Greater }; }
        wide(self.n, o.d).cmp(&wide(o.n, self.d))
    }
}

/// Twice the area of a, b, p: above 0 where p lies left of a -> b.
#[inline]
fn exact(a: Pt, b: Pt, p: Pt) -> i128 {
    let (ax, ay) = (a.0 as i64, a.1 as i64);
    ((b.0 as i64 - ax) as i128) * ((p.1 as i64 - ay) as i128) - ((b.1 as i64 - ay) as i128) * ((p.0 as i64 - ax) as i128)
}

#[inline(always)]
fn side(a: Pt, b: Pt, p: Pt) -> f64 {
    let (l, r) = ((b.0 - a.0) * (p.1 - a.1), (b.1 - a.1) * (p.0 - a.0));
    let s = l - r;
    if s.abs() > 4e-16 * (l.abs() + r.abs()) { s } else { exact(a, b, p) as f64 }
}

// ---- KiCad's corners ---------------------------------------------------------------------------------------------

/// How many corners a whole circle of radius `r` takes at the chord error `e`.
pub fn corners_of(r: f64, e: f64) -> f64 {
    if r <= e * 0.5 { 1.0 } else { (PI / (1.0 - e / r).max(-1.0).acos()).round() }
}

/// A capsule's outline (a circle's, where both ends are one), its corners outside the true one, at half steps from its direction; counterclockwise.
pub fn capsule(a: Pt, b: Pt, r: f64, e: f64, least: f64, out: &mut Vec<Pt>) {
    out.clear();
    let n = ((corners_of(r, e) / 8.0).ceil() * 8.0).max(least) as i64;
    let step = 2.0 * PI / n as f64;
    let rv = r / (step / 2.0).cos();
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = dx.hypot(dy);
    let (ux, uy) = if l > 0.0 { (dx / l, dy / l) } else { (1.0, 0.0) };
    let (sd, cd) = step.sin_cos();
    let (mut s, mut c) = ((0.5 - (n / 4) as f64) * step).sin_cos();
    for k in 0..n {
        let m = if k < n / 2 { b } else { a };
        out.push(((m.0 + rv * (c * ux - s * uy)).round(), (m.1 + rv * (c * uy + s * ux)).round()));
        let t = c * cd - s * sd;
        s = s * cd + c * sd;
        c = t;
    }
}

/// How many corners a whole turn takes where an arc of `r` is drawn by its tangents.
pub fn tangents_of(r: f64, e: f64) -> f64 { corners_of(r, e).max(16.0) }

/// The corners round `b` of an outline moved out by `r`, where it turns by `turn` from the direction t0 on: tangents of the arc, a
/// `step` apart about its middle, between the two sides' own lines.
fn bend(b: Pt, t0: f64, turn: f64, r: f64, step: f64, out: &mut Vec<Pt>) {
    let k = (turn / step - 1e-7).ceil().max(1.0);
    let mut last = 0.0;
    for j in 0..=(k as usize) {
        let t = if j == k as usize { turn } else { turn / 2.0 + (j as f64 - (k - 1.0) / 2.0) * step };
        let (d, m) = ((t - last) / 2.0, t0 + (t + last) / 2.0);
        last = t;
        if d <= 1e-12 { continue; }
        let (s, c) = m.sin_cos();
        out.push(((b.0 + r / d.cos() * c).round(), (b.1 + r / d.cos() * s).round()));
    }
}

/// The polygon `p` (counterclockwise) with every side moved out by `r`, an arc of tangents where it turns out, and where it turns in
/// the sides' own ends with the corner between them (so that what winds the other way there is none of it).
pub fn rounded(p: &[Pt], r: f64, e: f64, out: &mut Vec<Pt>) {
    out.clear();
    let n = p.len();
    let step = 2.0 * PI / tangents_of(r, e);
    for i in 0..n {
        let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
        let (sin, cos) = (u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1);
        let turn = sin.atan2(cos);
        if turn > 1e-9 { bend(b, (-u.0).atan2(u.1), turn, r, step, out); continue; }
        if turn > -1e-9 { continue; }
        for (w, l) in [(u, u.0.hypot(u.1)), (v, v.0.hypot(v.1))] {
            if w == v { out.push(b); }
            out.push(((b.0 + r * w.1 / l).round(), (b.1 - r * w.0 / l).round()));
        }
    }
    out.dedup();
    if out.len() > 1 && out[0] == out[out.len() - 1] { out.pop(); }
}

/// The stretch of the side a -> b (whole numbers, shifted by o) that stands across from the side k (nm) of a knock-out it runs along.
fn stretch(a: Pt, b: Pt, k: [Pt; 2], at: Pt, o: Pt) -> Pt {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 == 0.0 { return (0.0, 1.0); }
    let t = |p: Pt| (((p.0 - at.0) * U + o.0 - a.0) * dx + ((p.1 - at.1) * U + o.1 - a.1) * dy) / l2;
    (t(k[0]), t(k[1]))
}

/// The ring cut to the box, or None where nothing of it is left: its corners outside drawn to the box's sides.
fn within(ring: &[Pt], b: &[f64; 4]) -> Option<Vec<Pt>> {
    let mut r = ring.to_vec();
    for (k, &c) in b.iter().enumerate() {
        let out = |p: Pt| match k { 0 => p.0 < c, 1 => p.1 < c, 2 => p.0 > c, _ => p.1 > c };
        if !r.iter().any(|&p| out(p)) { continue; }
        let n = r.len();
        let mut q = Vec::with_capacity(n + 4);
        for i in 0..n {
            let (a, b) = (r[i], r[(i + 1) % n]);
            if !out(a) { q.push(a); }
            if out(a) != out(b) {
                let c = c.round();
                q.push(if k % 2 == 0 { (c, (a.1 + (b.1 - a.1) * (c - a.0) / (b.0 - a.0)).round()) } else { ((a.0 + (b.0 - a.0) * (c - a.1) / (b.1 - a.1)).round(), c) });
            }
        }
        r = q;
        if r.len() < 3 { return None; }
    }
    Some(r)
}

// ---- the shapes ------------------------------------------------------------------------------------------------------

/// What a shape's reach can be told from without its corners: a segment or a rectangle, and how near and how far its outline lies.
#[derive(Clone, Copy)]
enum Core { None, Seg { a: Pt, d: Pt, l2: f64 }, Box { c: Pt, u: Pt, h: Pt } }

impl Core {
    fn corners(&self) -> Vec<Pt> {
        match *self {
            Core::None => vec![],
            Core::Seg { a, d, .. } => vec![a, (a.0 + d.0, a.1 + d.1)],
            Core::Box { c, u, h } => [(-h.0, -h.1), (h.0, -h.1), (h.0, h.1), (-h.0, h.1)].iter().map(|p| (c.0 + p.0 * u.0 - p.1 * u.1, c.1 + p.0 * u.1 + p.1 * u.0)).collect(),
        }
    }
    #[inline]
    fn far2(&self, p: Pt) -> f64 {
        match *self {
            Core::None => f64::NAN,
            Core::Seg { a, d, l2 } => {
                let (vx, vy) = (p.0 - a.0, p.1 - a.1);
                let t = if l2 > 0.0 { ((vx * d.0 + vy * d.1) / l2).clamp(0.0, 1.0) } else { 0.0 };
                let (ex, ey) = (vx - t * d.0, vy - t * d.1);
                ex * ex + ey * ey
            }
            Core::Box { c, u, h } => {
                let (vx, vy) = (p.0 - c.0, p.1 - c.1);
                let ex = ((vx * u.0 + vy * u.1).abs() - h.0).max(0.0);
                let ey = ((vy * u.0 - vx * u.1).abs() - h.1).max(0.0);
                ex * ex + ey * ey
            }
        }
    }
}

/// How far a pour keeps off a region: to its edge, or so far (nm), with so many corners a turn inside the true arcs or as tangents outside.
#[derive(Clone, Copy)]
pub enum Off { Nothing, Inside(f64, f64), Outside(f64, f64) }

/// What a knock-out is drawn round, nm: nothing that helps, a segment, or a rectangle (middle, direction, half sides).
pub enum Round { Nothing, Seg(Pt, Pt), Box(Pt, Pt, Pt) }

/// Classes of shapes: what a question is asked of.
pub const KEEP: u8 = 1;
pub const RELIEF: u8 = 2;
pub const PIECE: u8 = 4;
/// (with KEEP) a higher pour's fill: what is taken out between the two openings of a pour that has one beside it
pub const UPPER: u8 = 8;

#[derive(Clone, Copy)]
struct Shape {
    first: u32,
    n: u32,
    class: u8,
    bx: [f64; 4],
    core: Core,
    near2: f64,
    far: f64,
    /// the shapes that the outline of a region goes on with, and comes from; NONE: the shape is a knock-out by itself
    after: u32,
    before: u32,
}

/// A side: from its corner to the next of its shape.
#[derive(Clone, Copy)]
struct Side {
    at: Pt,
    /// the corner it ends at
    end: u32,
    of: u32,
    /// the side the outline goes on with at its end; NONE: none of it does (the end is always covered)
    next: u32,
    /// whether it is part of an outline at all
    bare: bool,
    /// the knock-out's own edge it stands off from, nm, and the stretch of this side (0 to 1) that lies along it: a strip goes on past it
    k: [Pt; 2],
    kt: Pt,
    /// the end of a strip or the edge of a fan: no edge of a knock-out, only the way from one shape of an outline to the next
    link: bool,
}

impl Side {
    /// the place on the knock-out's edge that the place t of this side stands off from
    fn kept(&self, t: f64) -> Pt {
        let t = if self.kt.1 > self.kt.0 { ((t - self.kt.0) / (self.kt.1 - self.kt.0)).clamp(0.0, 1.0) } else { 0.0 };
        (self.k[0].0 + (self.k[1].0 - self.k[0].0) * t, self.k[0].1 + (self.k[1].1 - self.k[0].1) * t)
    }
}

/// A part of D's edge: on a side, from the place t0 to t1, which it begins and ends at by the sides `from` and `to` (NONE: the side's own ends).
#[derive(Clone, Copy)]
struct Piece { side: u32, t0: f64, t1: f64, from: u32, to: u32 }

struct Cells { x0: f64, y0: f64, inv: f64, h: f64, nx: i64, ny: i64 }

impl Cells {
    #[inline]
    fn col(&self, x: f64) -> i64 { (((x - self.x0) * self.inv).floor() as i64).clamp(0, self.nx - 1) }
    #[inline]
    fn row(&self, y: f64) -> i64 { (((y - self.y0) * self.inv).floor() as i64).clamp(0, self.ny - 1) }
    /// every cell the convex polygon may lie in
    fn each<F: FnMut(usize)>(&self, sides: &[Side], bx: &[f64; 4], mut f: F) {
        let (i0, i1, j0, j1) = (self.col(bx[0]), self.col(bx[2]), self.row(bx[1]), self.row(bx[3]));
        if (i1 - i0) * (j1 - j0) < 6 {
            for j in j0..=j1 { for i in i0..=i1 { f((j * self.nx + i) as usize); } }
            return;
        }
        let m = (j1 - j0 + 1) as usize;
        let mut lo = vec![f64::INFINITY; m];
        let mut hi = vec![f64::NEG_INFINITY; m];
        let n = sides.len();
        for k in 0..n {
            let (mut a, mut b) = (sides[k].at, sides[(k + 1) % n].at);
            if a.1 > b.1 { std::mem::swap(&mut a, &mut b); }
            for j in self.row(a.1)..=self.row(b.1) {
                // (the outermost rows go on without end, as the outermost columns do)
                let y0 = if j == 0 { f64::NEG_INFINITY } else { self.y0 + j as f64 * self.h };
                let y1 = if j == self.ny - 1 { f64::INFINITY } else { self.y0 + (j + 1) as f64 * self.h };
                let at = |y: f64| if b.1 > a.1 { a.0 + (b.0 - a.0) * ((y.clamp(a.1, b.1) - a.1) / (b.1 - a.1)) } else { a.0 };
                let (p, q) = (at(y0), at(y1));
                let g = (j - j0) as usize;
                let (p, q) = if a.1 == b.1 { (a.0, b.0) } else { (p, q) };
                lo[g] = lo[g].min(p.min(q));
                hi[g] = hi[g].max(p.max(q));
            }
        }
        for g in 0..m {
            if lo[g] > hi[g] { continue; }
            let j = j0 + g as i64;
            for i in self.col(lo[g] - 1.0)..=self.col(hi[g] + 1.0) { f((j * self.nx + i) as usize); }
        }
    }
}

#[derive(Default)]
struct Lists { head: Vec<u32>, next: Vec<u32>, item: Vec<u32> }

impl Lists {
    fn add(&mut self, c: usize, it: u32) {
        self.next.push(self.head[c]);
        self.item.push(it);
        self.head[c] = self.next.len() as u32 - 1;
    }
}

/// One side cut by one shape, or by the inside of the outlines: covered from t0 to t1, which it enters and leaves through the sides e0 and e1 (NONE: at the side's own ends).
#[derive(Clone, Copy)]
struct Cover { t0: Frac, t1: Frac, e0: u32, e1: u32 }

/// A corner of D that turns less than this (radians) is a bend of its edge, and points at nothing.
const BEND: f64 = 0.35;

/// The outlines' inside.
const INSIDE: u32 = u32::MAX - 1;

/// A corner q of D, where the part `part` ends, between sides of G with the normals n1 and n2; `to`: the corner across a neck that the edge
/// goes on through; `waist`: its way there where only the ends of the fill round the two overlap.
struct Tip { q: Pt, part: u32, n1: Pt, n2: Pt, turn: f64, to: u32, waist: Option<Vec<Pt>> }

/// A corner of D cut off, or some that follow each other (`of`): the parts of D's edge that go with it, where the last one before it ends
/// and the first one after it starts, the corners that there are in its place, and the fill's edge from the one to the other.
struct Cut { of: Vec<u32>, lost: Vec<u32>, end: (u32, f64), start: (u32, f64), spots: Vec<Spot>, path: Vec<Pt> }

/// A chord of the arc of r round the corner q, which its end comes before: the direction it lies in, how far it passes q when it is moved in
/// by r, and from where to where along it, from its middle back, it is the fill's edge.
struct Chord { to: Pt, q: Pt, r: f64, over: f64, from: f64, till: f64 }

impl Chord {
    /// How far p lies past it, once it is moved in, and where along it.
    fn past(&self, p: Pt) -> f64 { (p.0 - self.q.0) * self.to.0 + (p.1 - self.q.1) * self.to.1 + self.over }
    fn along(&self, p: Pt) -> f64 { (p.1 - self.q.1) * self.to.0 - (p.0 - self.q.0) * self.to.1 }

    /// The place on the chord itself that lies s along it.
    fn at(&self, s: f64) -> Pt { let d = self.r - self.over; (self.q.0 + d * self.to.0 - s * self.to.1, self.q.1 + d * self.to.1 + s * self.to.0) }

    /// From where to where the segment a - b is nearer to it than r, in parts of it.
    fn cuts(&self, a: Pt, b: Pt) -> Option<(f64, f64)> {
        let mut all = stretch_of(&[(self.past(a), self.past(b)), (self.along(a) - self.from, self.along(b) - self.from), (self.till - self.along(a), self.till - self.along(b))]);
        for s in [self.from, self.till] {
            let (v, d) = (self.at(s), (b.0 - a.0, b.1 - a.1));
            let (w, l) = ((a.0 - v.0, a.1 - v.1), d.0 * d.0 + d.1 * d.1);
            let h = w.0 * d.0 + w.1 * d.1;
            let q = h * h - l * (w.0 * w.0 + w.1 * w.1 - self.r * self.r);
            if q <= 0.0 || l == 0.0 { continue; }
            let (f, t) = (((-h - q.sqrt()) / l).max(0.0), ((-h + q.sqrt()) / l).min(1.0));
            if f < t { all = Some(all.map_or((f, t), |o| (o.0.min(f), o.1.max(t)))); }
        }
        all
    }

    /// The direction from p to the nearest place on the chord.
    fn toward(&self, p: Pt) -> Pt {
        let v = self.at(self.along(p).clamp(self.from, self.till));
        let l = (v.0 - p.0).hypot(v.1 - p.1);
        ((v.0 - p.0) / l, (v.1 - p.1) / l)
    }

    /// What lies r off it is a line along it and an arc round either end. How far along that p lies, from the line's beginning at `till`.
    fn gone(&self, p: Pt) -> f64 {
        let s = self.along(p);
        let end = s.clamp(self.from, self.till);
        self.till - end + self.r * (end - s).atan2(self.r - self.past(p))
    }

    /// The place on that which lies so far along it.
    fn round(&self, t: f64) -> Pt {
        let l = self.till - self.from;
        let (v, w) = (self.at(self.till - t.clamp(0.0, l)), turned(self.to, (t - t.clamp(0.0, l)) / self.r));
        (v.0 - self.r * w.0, v.1 - self.r * w.1)
    }

    /// Where that, from t on, first comes nearer to another chord than r.
    fn enters(&self, o: &Chord, t: f64) -> Option<f64> {
        let l = self.till - self.from;
        let near = |t: f64| { let p = self.round(t); let v = o.at(o.along(p).clamp(o.from, o.till)); (p.0 - v.0).hypot(p.1 - v.1) < self.r - 1.0 };
        // (an arc in small steps, and the one on which it gets there cut in two again and again)
        let arc = |from: f64, to: f64| {
            let n = ((to - from) / (0.05 * self.r)).ceil() as usize;
            let k = (0..=n).find(|&k| near(from + (to - from) * k as f64 / n.max(1) as f64))?;
            let (mut a, mut b) = (from + (to - from) * (k.max(1) - 1) as f64 / n.max(1) as f64, from + (to - from) * k as f64 / n.max(1) as f64);
            while b - a > 1.0 { let m = (a + b) / 2.0; if near(m) { b = m; } else { a = m; } }
            Some(b)
        };
        if t < 0.0 { if let Some(t) = arc(t, 0.0) { return Some(t); } }
        let from = t.max(0.0);
        if from < l { if let Some((f, g)) = o.cuts(self.round(from), self.round(l)) { if near(from + (f + g) / 2.0 * (l - from)) { return Some(from + f * (l - from)); } } }
        arc(t.max(l), (l + self.r * PI / 2.0).max(t))
    }
}

/// From where to where of a segment, in parts of it, all of some values are above nothing, each given at its two ends.
fn stretch_of(all: &[(f64, f64)]) -> Option<(f64, f64)> {
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for &(f, g) in all {
        if f <= 0.0 && g <= 0.0 { return None; }
        if f < 0.0 { from = from.max(f / (f - g)); }
        if g < 0.0 { to = to.min(f / (f - g)); }
    }
    Some((from, to)).filter(|q| q.0 < q.1)
}

/// Where D's edge comes out of what is cut off: the part, the place on it, the point; by which chord (none where nothing is cut off: it is the
/// corner itself); and the parts that go whole before it.
struct Exit { part: u32, at: f64, x: Pt, by: Option<usize>, lost: Vec<u32> }

/// As many parts of D's edge, or corners, as are looked at from a corner that is cut off.
const FAR: usize = 8;

/// A corner as necks are looked for: where it is, between sides of which normals, how far it turns, and the `Tip` it stands for.
#[derive(Clone, Copy)]
struct Spot { q: Pt, n1: Pt, n2: Pt, turn: f64, tip: u32 }

/// Where the segments a - b and c - d meet, to a nanometre or two.
fn crossing(a: Pt, b: Pt, c: Pt, d: Pt) -> Option<Pt> {
    let ((ux, uy), (vx, vy)) = ((b.0 - a.0, b.1 - a.1), (d.0 - c.0, d.1 - c.1));
    for (p, q, r) in [(a, c, d), (b, c, d), (c, a, b), (d, a, b)] { if seg_far2(p, q, r) < 4.0 { return Some(p); } }
    let w = ux * vy - uy * vx;
    if w == 0.0 { return None; }
    let (s, t) = (((c.0 - a.0) * vy - (c.1 - a.1) * vx) / w, ((c.0 - a.0) * uy - (c.1 - a.1) * ux) / w);
    if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) { Some((a.0 + ux * s, a.1 + uy * s)) } else { None }
}

/// u turned counterclockwise.
fn turned(u: Pt, by: f64) -> Pt { let (s, c) = by.sin_cos(); (u.0 * c - u.1 * s, u.0 * s + u.1 * c) }

/// The square of the distance of p from the segment a - b.
fn seg_far2(p: Pt, a: Pt, b: Pt) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l = dx * dx + dy * dy;
    let t = if l > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l).clamp(0.0, 1.0) } else { 0.0 };
    (p.0 - a.0 - t * dx).powi(2) + (p.1 - a.1 - t * dy).powi(2)
}

/// A fill is round of r and never turns back on itself: a spur shorter than this, nm, is the way to a corner of a knock-out that
/// another one, nearly the same there, goes on from a little before it.
const SPUR: f64 = 8000.0;

/// The ring (the fill on its right) in whole nm, turned round, without corners on one place, spurs, or corners on the line between their neighbours.
pub fn tidy(mut r: Vec<Pt>) -> Vec<Pt> {
    for p in r.iter_mut() { *p = (p.0.round(), p.1.round()); }
    r.dedup_by(|a, b| (a.0 - b.0).abs() + (a.1 - b.1).abs() < 3.0);
    let mut i = 0;
    let mut good = 0;
    while good < r.len() && r.len() > 3 {
        let n = r.len();
        let (a, b, c) = (r[(i + n - 1) % n], r[i % n], r[(i + 1) % n]);
        let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
        let (l, m, dot) = (u.0.hypot(u.1), v.0.hypot(v.1), u.0 * v.0 + u.1 * v.1);
        // (it turns by more than 150 degrees, and it is a corner the fill puts out, not one of a knock-out that reaches into it; or there is nothing between the two ways)
        if l == 0.0 || l.min(m) < SPUR && dot < -0.866 * l * m && (u.0 * v.1 - u.1 * v.0 <= 0.0 || (c.0 - a.0).hypot(c.1 - a.1) < 50.0) { r.remove(i % n); good = 0; i = (i + n - 2) % (n - 1); continue; }
        // (the side before a short one and the side after it cross: where they do is the corner)
        if m < SPUR { if let Some(x) = crossing(a, b, c, r[(i + 2) % n]) {
            r[i % n] = (x.0.round(), x.1.round());
            r.remove((i + 1) % n);
            (good, i) = (0, (i + n - 2) % (n - 1));
            continue;
        } }
        (good, i) = (good + 1, (i + 1) % n);
    }
    let mut q: Vec<Pt> = Vec::with_capacity(r.len());
    let flat = |a: Pt, b: Pt, c: Pt| {
        let (dx, dy) = (c.0 - a.0, c.1 - a.1);
        let l = dx.hypot(dy);
        l > 0.0 && (dx * (b.1 - a.1) - dy * (b.0 - a.0)).abs() <= 0.5 * l && (b.0 - a.0) * dx + (b.1 - a.1) * dy >= 0.0 && (c.0 - b.0) * dx + (c.1 - b.1) * dy >= 0.0
    };
    for p in r {
        if q.last().map_or(false, |l| (l.0 - p.0).abs() + (l.1 - p.1).abs() < 3.0) { continue; }
        while q.len() > 1 && flat(q[q.len() - 2], q[q.len() - 1], p) { q.pop(); }
        q.push(p);
    }
    while q.len() > 2 && ((q[0].0 - q[q.len() - 1].0).abs() + (q[0].1 - q[q.len() - 1].1).abs() < 3.0 || flat(q[q.len() - 2], q[q.len() - 1], q[0])) { q.pop(); }
    q.reverse();
    q
}

pub struct Ground {
    r: f64,
    /// corners a turn of the arcs of r
    arc: f64,
    at: Pt,
    seed: u64,
    cells: Cells,
    shapes: Vec<Shape>,
    sides: Vec<Side>,
    lists: Lists,
    // the sides of the outlines, region on the left, each with its region's class; what is asked at present (`close`), and how often
    // each corner of the grid lies inside the regions of that
    soup: Vec<(Pt, Pt, u8)>,
    asked: u8,
    soup_lists: Lists,
    base: i32,
    inside: Vec<i32>,
    // scratch
    stamp: Vec<u32>,
    now: u32,
    soup_stamp: Vec<u32>,
    soup_now: u32,
    had: FxHashSet<u64>,
}

fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9e3779b97f4a7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
    z ^ (z >> 31)
}

impl Ground {
    /// A ground over the box (nm) with the disc radius `r`, arcs at the chord error `e`; `seed` decides the hairs.
    pub fn new(bx: [f64; 4], r: f64, e: f64, cell: f64, seed: u64) -> Ground {
        let at = (((bx[0] + bx[2]) / 2.0).round(), ((bx[1] + bx[3]) / 2.0).round());
        let h = (cell * U / 2.0).round() * 2.0;
        let (x0, y0) = (((bx[0] - at.0) * U / 2.0).floor() * 2.0 - 1.0 - h, ((bx[1] - at.1) * U / 2.0).floor() * 2.0 - 1.0 - h);
        let (nx, ny) = ((((bx[2] - at.0) * U - x0) / h).ceil() as i64 + 1, (((bx[3] - at.1) * U - y0) / h).ceil() as i64 + 1);
        let n = (nx * ny) as usize;
        let lists = || Lists { head: vec![NONE; n], ..Default::default() };
        Ground { r, arc: corners_of(r, e).max(8.0), at, seed, cells: Cells { x0, y0, inv: 1.0 / h, h, nx, ny }, shapes: vec![], sides: vec![],
                 lists: lists(), soup: vec![], asked: 0, soup_lists: lists(), base: 0, inside: vec![], stamp: vec![], now: 0, soup_stamp: vec![], soup_now: 0, had: Default::default() }
    }

    fn hair(&self, what: u64) -> Pt {
        let h = mix(what ^ self.seed.wrapping_mul(0x632be59bd9b4e019));
        ((((h & 0x7fff) as f64) - 16384.0) * 2.0, ((((h >> 16) & 0x7fff) as f64) - 16384.0) * 2.0)
    }

    #[inline]
    fn put(&self, p: Pt, o: Pt) -> Pt {
        (((p.0 - self.at.0) * (U / 2.0)).round() * 2.0 + o.0, ((p.1 - self.at.1) * (U / 2.0)).round() * 2.0 + o.1)
    }

    fn back(&self, p: Pt) -> Pt { (p.0 / U + self.at.0, p.1 / U + self.at.1) }

    /// The corner `v` of a knock-out, between sides with the outward normals n1 and n2 (counterclockwise), as its outline grown by r
    /// has it: cut across at r from v. Two corners, each a little past the end of the side beside it: how far comes back.
    fn turn(&self, v: Pt, n1: Pt, n2: Pt, out: &mut Vec<(Pt, Pt)>) -> f64 {
        let turn = (n1.0 * n2.1 - n1.1 * n2.0).atan2(n1.0 * n2.0 + n1.1 * n2.1).max(0.0);
        let past = self.r * (turn / 4.0).tan();
        out.push(((v.0 + self.r * n1.0 - past * n1.1, v.1 + self.r * n1.1 + past * n1.0), v));
        out.push(((v.0 + self.r * n2.0 + past * n2.1, v.1 + self.r * n2.1 - past * n2.0), v));
        past
    }

    fn lay(&mut self, pts: &[(Pt, Pt)], o: Pt, class: u8, core: Core, strip: bool) -> Option<u32> {
        let id = self.shapes.len() as u32;
        let first = self.sides.len() as u32;
        let mut p: Vec<(Pt, Pt)> = pts.iter().map(|p| (self.put(p.0, o), p.1)).collect();
        // Convex it must be, exactly: corners on top of one another, or that no longer turn left once they are whole numbers, go.
        let mut k = 0;
        let mut good = 0;
        while !strip && good < p.len() {
            let n = p.len();
            if n < 3 { return None; }
            let (a, b, c) = (p[(k + n - 1) % n].0, p[k % n].0, p[(k + 1) % n].0);
            let near = |a: Pt, b: Pt| (a.0 - b.0).abs() + (a.1 - b.1).abs() < 2.0 * U;
            if near(a, b) || side(a, b, c) <= 0.0 { p.remove(k % n); good = 0; k = (k + n - 1) % n; if k >= p.len() { k = 0; } if k > 0 { k -= 1; } } else { good += 1; k = (k + 1) % n; }
        }
        let n = p.len() as u32;
        let mut bx = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for k in 0..p.len() {
            let at = p[k].0;
            bx = [bx[0].min(at.0), bx[1].min(at.1), bx[2].max(at.0), bx[3].max(at.1)];
            let nx = first + (k as u32 + 1) % n;
            // (a strip's fourth side lies inside its region)
            self.sides.push(Side { at, end: nx, of: id, next: nx, bare: !strip || k < 3, k: [p[k].1, p[(k + 1) % p.len()].1], kt: (0.0, 1.0), link: strip && k != 1 });
            let f = first as usize + k;
            self.sides[f].kt = stretch(p[k].0, p[(k + 1) % p.len()].0, self.sides[f].k, self.at, o);
        }
        // how near and how far the outline lies from the core
        let (mut near2, mut far) = (0.0, 0.0f64);
        let points = core.corners();
        if !points.is_empty() {
            near2 = f64::INFINITY;
            for k in 0..n {
                let (a, b) = (self.sides[(first + k) as usize].at, self.sides[(first + (k + 1) % n) as usize].at);
                let d = core.far2(a);
                far = far.max(d.sqrt());
                near2 = points.iter().map(|&p| seg_far2(p, a, b)).fold(near2.min(d), f64::min);
            }
            near2 = ((near2.sqrt() - 4.0).max(0.0)).powi(2);
            far += 4.0;
        }
        self.shapes.push(Shape { first, n, class, bx, core, near2, far, after: NONE, before: NONE });
        self.stamp.push(0);
        let (cells, lists) = (&self.cells, &mut self.lists);
        cells.each(&self.sides[first as usize..], &bx, |c| lists.add(c, id));
        Some(id)
    }

    /// The convex knock-out `k` (counterclockwise, whole nm).
    pub fn convex(&mut self, k: &[Pt], class: u8, core: Round) -> Option<u32> {
        let mut h = 0xcbf29ce484222325u64 ^ class as u64;
        for p in k { h = mix(h ^ (p.0.to_bits().rotate_left(17) ^ p.1.to_bits())); }
        if !self.had.insert(h) { return None; }        // (the same again: two vias on one place)
        let o = self.hair(h);
        // without corners that do not turn
        let mut p: Vec<Pt> = Vec::with_capacity(k.len());
        for &q in k { if p.last() != Some(&q) { p.push(q); } }
        while p.len() > 2 && p[0] == p[p.len() - 1] { p.pop(); }
        loop {
            let n = p.len();
            if n < 3 { return None; }
            let bad = (0..n).find(|&i| {
                let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
                (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0) <= 0.0
            });
            match bad { Some(i) => { p.remove(i); } None => break }
        }
        let n = p.len();
        let norm: Vec<Pt> = (0..n).map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let l = dx.hypot(dy);
            (dy / l, -dx / l)
        }).collect();
        let mut pts = Vec::with_capacity(2 * n + 8);
        for i in 0..n { self.turn(p[i], norm[(i + n - 1) % n], norm[i], &mut pts); }
        let core = match core {
            Round::Nothing => Core::None,
            Round::Seg(a, b) => {
                let (a, b) = (self.put(a, o), self.put(b, o));
                let d = (b.0 - a.0, b.1 - a.1);
                Core::Seg { a, d, l2: d.0 * d.0 + d.1 * d.1 }
            }
            Round::Box(c, u, h) => Core::Box { c: self.put(c, o), u, h: (h.0 * U, h.1 * U) },
        };
        self.lay(&pts, o, class, core, false)
    }

    /// A region with the rings `rings` (inside on the left; a region that is all but an outline has its rings turned
    /// round and `outside`) that the pour keeps off as `off` says.
    pub fn region(&mut self, rings: &[Vec<Pt>], off: Off, outside: bool, class: u8, strips: bool, what: u64) {
        let (g, steps, tangents) = match off { Off::Nothing => (0.0, 8.0, false), Off::Inside(g, n) => (g, n, false), Off::Outside(g, n) => (g, n, true) };
        let o = self.hair(mix(what) ^ 0x5bd1e995);
        if outside { self.base += 1; }
        let w = g + self.r;
        let gstep = 2.0 * PI / steps.max(1.0);
        // (only what comes into the box: outside it nothing is asked)
        let far = w + 2e4;
        let bx = [self.cells.x0 / U + self.at.0 - far, self.cells.y0 / U + self.at.1 - far,
                  (self.cells.x0 + self.cells.nx as f64 * self.cells.h) / U + self.at.0 + far, (self.cells.y0 + self.cells.ny as f64 * self.cells.h) / U + self.at.1 + far];
        for ring in rings {
            let Some(ring) = within(ring, &bx) else { continue };
            let mut p: Vec<Pt> = Vec::with_capacity(ring.len());
            let same = |a: Pt, b: Pt| (a.0 - b.0).abs() + (a.1 - b.1).abs() < 20.0;
            for &q in &ring { if p.last().map_or(true, |&l| !same(l, q)) { p.push(q); } }
            while p.len() > 2 && same(p[0], p[p.len() - 1]) { p.pop(); }
            let n = p.len();
            if n < 3 { continue; }
            for i in 0..n {
                let (a, b) = (self.put(p[i], o), self.put(p[(i + 1) % n], o));
                let id = self.soup.len() as u32;
                self.soup.push((a, b, class));
                self.soup_stamp.push(0);
                let bx = [a.0.min(b.0), a.1.min(b.1), a.0.max(b.0), a.1.max(b.1)];
                let two = [(a, 1), (b, 0)].map(|(at, end)| Side { at, end, of: 0, next: NONE, bare: false, k: [at, at], kt: (0.0, 1.0), link: false });
                let (cells, lists) = (&self.cells, &mut self.soup_lists);
                cells.each(&two, &bx, |c| lists.add(c, id));
            }
            if !strips { continue; }
            let norm: Vec<Pt> = (0..n).map(|i| {
                let (a, b) = (p[i], p[(i + 1) % n]);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let l = dx.hypot(dy);
                (dy / l, -dx / l)
            }).collect();
            // A strip along each side, from a little way inside the region out to w, and a fan round each corner that turns
            // out. Each goes a hair past its ends, and has a hair's shift of its own, so that they overlap and share nothing;
            // where the outline turns in, or hardly turns, there is no fan and the strips run on past the corner.
            let turns: Vec<f64> = (0..n).map(|i| {
                let (n1, n2) = (norm[(i + n - 1) % n], norm[i]);
                (n1.0 * n2.1 - n1.1 * n2.0).atan2(n1.0 * n2.0 + n1.1 * n2.1)
            }).collect();
            let crossed = |t: f64| t <= 0.0 || w * (t / 2.0).tan() < PAST / 2.0;
            let (mut strip, mut fan) = (vec![NONE; n], vec![NONE; n]);
            let out = |q: Pt| q.0 <= bx[0] || q.0 >= bx[2] || q.1 <= bx[1] || q.1 >= bx[3];
            for i in 0..n {
                let (a, b, m) = (p[i], p[(i + 1) % n], norm[i]);
                if out(a) && out(b) && (a.0 == b.0 || a.1 == b.1) { continue; }       // (along the box itself)
                let d = (-m.1, m.0);
                let (sa, sb) = (if crossed(turns[i]) { PAST } else { OVER }, if crossed(turns[(i + 1) % n]) { PAST } else { OVER });
                let off = |v: Pt, g: f64| (v.0 + g * m.0, v.1 + g * m.1);
                let (ka, kb) = (off(a, g), off(b, g));
                let (a, b) = ((a.0 - sa * d.0, a.1 - sa * d.1), (b.0 + sb * d.0, b.1 + sb * d.1));
                let h = self.hair(mix(mix(mix(what) ^ i as u64 ^ 1 << 32) ^ a.0.to_bits() ^ a.1.to_bits().rotate_left(21)));
                strip[i] = self.lay(&[(off(a, -1.5 * PAST), ka), (off(a, w), ka), (off(b, w), kb), (off(b, -1.5 * PAST), kb)], h, class, Core::None, true).unwrap_or(NONE);
            }
            for i in 0..n {
                let (v, n1, n2, turn) = (p[i], norm[(i + n - 1) % n], norm[i], turns[i]);
                if crossed(turn) || out(v) { continue; }
                let (k1, k2) = ((v.0 + g * n1.0, v.1 + g * n1.1), (v.0 + g * n2.0, v.1 + g * n2.1));
                let mut pts = vec![(v, k1), ((v.0 + w * n1.0, v.1 + w * n1.1), k1)];
                if g > 0.0 {
                    let mut k: Vec<Pt> = vec![];
                    if tangents { bend(v, n1.1.atan2(n1.0), turn, g, gstep, &mut k); } else {
                        let m = (turn / gstep - 1e-9).ceil().max(1.0) as usize;
                        for i in 0..=m { let u = if i < m { turned(n1, i as f64 * gstep) } else { n2 }; k.push((v.0 + g * u.0, v.1 + g * u.1)); }
                    }
                    let mut last = n1;
                    for j in 0..k.len() {
                        let nx = if j + 1 < k.len() {
                            let (dx, dy) = (k[j + 1].0 - k[j].0, k[j + 1].1 - k[j].1);
                            let l = dx.hypot(dy);
                            (dy / l, -dx / l)
                        } else { n2 };
                        self.turn(k[j], last, nx, &mut pts);
                        last = nx;
                    }
                } else {
                    self.turn(v, n1, n2, &mut pts);
                }
                pts.push(((v.0 + w * n2.0, v.1 + w * n2.1), k2));
                // (in order round the corner: where that hardly turns, rounding puts one before the other)
                let mut fanned: Vec<(Pt, Pt)> = Vec::with_capacity(pts.len());
                for p in pts {
                    while fanned.len() > 2 && { let a = fanned[fanned.len() - 1].0; (a.0 - v.0) * (p.0 .1 - v.1) - (a.1 - v.1) * (p.0 .0 - v.0) <= 0.0 } { fanned.pop(); }
                    fanned.push(p);
                }
                let pts = fanned;
                let h = self.hair(mix(mix(mix(what) ^ i as u64) ^ v.0.to_bits().rotate_left(3) ^ v.1.to_bits().rotate_left(29)));
                if let Some(j) = self.lay(&pts, h, class, Core::None, false) {
                    let (f, n) = (self.shapes[j as usize].first as usize, self.shapes[j as usize].n as usize);
                    // (the corner itself is the first unless it was taken out)
                    self.sides[f].link = true;
                    self.sides[f + n - 1].link = true;
                    fan[i] = j;
                }
            }
            for i in 0..n {
                let to = (i + 1) % n;
                if strip[i] != NONE { self.shapes[strip[i] as usize].after = if fan[to] != NONE { fan[to] } else { strip[to] }; }
                if fan[i] != NONE { self.shapes[fan[i] as usize].after = strip[i]; }
            }
            for &j in strip.iter().chain(&fan) {
                let to = if j != NONE { self.shapes[j as usize].after } else { NONE };
                if to != NONE { self.shapes[to as usize].before = j; }
            }
        }
    }

    /// Counts how often each corner of the grid lies inside the regions of `mask`: after the last of them, before anything is asked of
    /// the shapes of these classes.
    pub fn close(&mut self, mask: u8) {
        self.asked = mask;
        let (nx, ny) = (self.cells.nx, self.cells.ny);
        self.inside = vec![self.base; ((nx + 1) * (ny + 1)) as usize];
        if self.soup.is_empty() { return; }
        let mut cross: Vec<Vec<(f64, i32, u32)>> = vec![Vec::new(); (ny + 1) as usize];
        for (id, &(a, b, class)) in self.soup.iter().enumerate() {
            if class & mask == 0 { continue; }
            let (lo, hi, up) = if a.1 < b.1 { (a, b, true) } else { (b, a, false) };
            let j0 = ((lo.1 - self.cells.y0) * self.cells.inv).ceil().max(0.0) as i64;
            let j1 = (((hi.1 - self.cells.y0) * self.cells.inv).floor() as i64).min(ny);
            for j in j0..=j1 {
                let y = self.cells.y0 + j as f64 * self.cells.h;
                if y < lo.1 || y > hi.1 || lo.1 == hi.1 { continue; }
                let x = lo.0 + (hi.0 - lo.0) * ((y - lo.1) / (hi.1 - lo.1));
                cross[j as usize].push((x, if up { -1 } else { 1 }, id as u32));
            }
        }
        for (j, c) in cross.iter_mut().enumerate() {
            c.sort_by(|p, q| p.0.partial_cmp(&q.0).unwrap());
            let (mut k, mut w) = (0, self.base);
            let y = self.cells.y0 + j as f64 * self.cells.h;
            for i in 0..=nx {
                let x = self.cells.x0 + i as f64 * self.cells.h;
                while k < c.len() {
                    let (cx, dw, id) = c[k];
                    let before = if (cx - x).abs() > 1.0 { cx < x } else {
                        // (too near to tell: on which side of it does the corner lie?)
                        let (a, b, _) = self.soup[id as usize];
                        let s = side(a, b, (x, y));
                        if a.1 < b.1 { s < 0.0 } else { s > 0.0 }
                    };
                    if !before { break; }
                    w += dw;
                    k += 1;
                }
                self.inside[j * (nx + 1) as usize + i as usize] = w;
            }
        }
    }

    /// How often the place lies inside the regions.
    fn depth(&mut self, p: Pt) -> i32 {
        if self.soup.is_empty() { return self.base; }
        let (i, j) = (self.cells.col(p.0), self.cells.row(p.1));
        let c = (self.cells.x0 + i as f64 * self.cells.h, self.cells.y0 + j as f64 * self.cells.h);
        let mut w = self.inside[(j * (self.cells.nx + 1) + i) as usize];
        // from the cell's corner along to below p, and up to it
        let m = (p.0, c.1);
        let mut e = self.soup_lists.head[(j * self.cells.nx + i) as usize];
        while e != NONE {
            let (a, b, class) = self.soup[self.soup_lists.item[e as usize] as usize];
            e = self.soup_lists.next[e as usize];
            if class & self.asked == 0 { continue; }
            if (a.1 > c.1) != (b.1 > c.1) {
                let up = a.1 < b.1;
                let (s0, s1) = (side(a, b, c), side(a, b, m));
                if (s0 >= 0.0) != (s1 >= 0.0) {
                    // (going right: out of the region over a side that goes up)
                    w += if c.0 <= m.0 { if up { -1 } else { 1 } } else if up { 1 } else { -1 };
                }
            }
            if (a.0 > p.0) != (b.0 > p.0) {
                let (s0, s1) = (side(a, b, m), side(a, b, p));
                if (s0 >= 0.0) != (s1 >= 0.0) {
                    w += if s1 >= 0.0 { 1 } else { -1 };
                }
            }
        }
        w
    }

    /// Where the side p -> q lies strictly inside the shape `j`.
    fn clip(&mut self, p: Pt, q: Pt, j: u32) -> Option<Cover> {
        let s = self.shapes[j as usize];
        let (mut t0, mut t1) = (Frac::START, Frac::END);
        let (mut e0, mut e1) = (NONE, NONE);
        let n = s.n as usize;
        let sides = &self.sides[s.first as usize..s.first as usize + n];
        let mut a = sides[n - 1].at;
        for k in 0..n {
            let b = sides[k].at;
            let (sp, sq) = (side(a, b, p), side(a, b, q));
            if sp < 0.0 && sq < 0.0 { return None; }
            if sp < 0.0 || sq < 0.0 {
                let (ep, eq) = (exact(a, b, p).unsigned_abs(), exact(a, b, q).unsigned_abs());
                let t = Frac::new(ep, ep + eq);
                let id = s.first + ((k + n - 1) % n) as u32;
                if sp < 0.0 {
                    if e0 == NONE || t.cmp(&t0) == Ordering::Greater { t0 = t; e0 = id; }
                } else if e1 == NONE || t.cmp(&t1) == Ordering::Less { t1 = t; e1 = id; }
                if e0 != NONE && e1 != NONE && t0.cmp(&t1) != Ordering::Less { return None; }
            }
            a = b;
        }
        Some(Cover { t0, t1, e0, e1 })
    }

    fn near(&mut self, i: u32, mask: u8, out: &mut Vec<u32>) {
        out.clear();
        self.now += 1;
        let s = self.shapes[i as usize];
        let (now, stamp, shapes, lists) = (self.now, &mut self.stamp, &self.shapes, &self.lists);
        stamp[i as usize] = now;
        self.cells.each(&self.sides[s.first as usize..(s.first + s.n) as usize], &s.bx, |c| {
            let mut e = lists.head[c];
            while e != NONE {
                let j = lists.item[e as usize];
                e = lists.next[e as usize];
                if stamp[j as usize] == now { continue; }
                stamp[j as usize] = now;
                let o = &shapes[j as usize];
                if o.class & mask != 0 && o.bx[0] < s.bx[2] && o.bx[2] > s.bx[0] && o.bx[1] < s.bx[3] && o.bx[3] > s.bx[1] { out.push(j); }
            }
        });
    }

    /// The parts of the side p -> q that nothing in `near` covers, nor the regions, which hold p `w` times: added to `out`; and how often they hold q.
    fn parts(&mut self, e: u32, p: Pt, q: Pt, near: &[u32], soup: bool, w: i32, cov: &mut Vec<Cover>, out: &mut Vec<Piece>) -> i32 {
        cov.clear();
        let bx = [p.0.min(q.0), p.1.min(q.1), p.0.max(q.0), p.1.max(q.1)];
        let half = (q.0 - p.0).hypot(q.1 - p.1) * 0.5;
        let mut whole = false;
        for &j in near {
            let s = &self.shapes[j as usize];
            if s.bx[0] >= bx[2] || s.bx[2] <= bx[0] || s.bx[1] >= bx[3] || s.bx[3] <= bx[1] { continue; }
            if !matches!(s.core, Core::None) {
                let (dp, dq) = (s.core.far2(p), s.core.far2(q));
                if dp < s.near2 && dq < s.near2 { whole = true; if !soup { return w; } break; }
                let reach = s.far + half;
                if dp > reach * reach && dq > reach * reach { continue; }
            }
            if let Some(c) = self.clip(p, q, j) {
                if c.e0 == NONE && c.e1 == NONE { whole = true; if !soup { return w; } break; }
                cov.push(c);
            }
        }
        let mut w1 = w;
        if soup {
            // the sides of the regions it crosses
            self.soup_now += 1;
            let mut cut: Vec<(Frac, i32)> = vec![];
            let (i0, i1, j0, j1) = (self.cells.col(bx[0]), self.cells.col(bx[2]), self.cells.row(bx[1]), self.cells.row(bx[3]));
            for j in j0..=j1 { for i in i0..=i1 {
                let mut l = self.soup_lists.head[(j * self.cells.nx + i) as usize];
                while l != NONE {
                    let id = self.soup_lists.item[l as usize] as usize;
                    l = self.soup_lists.next[l as usize];
                    if self.soup_stamp[id] == self.soup_now { continue; }
                    self.soup_stamp[id] = self.soup_now;
                    let (a, b, class) = self.soup[id];
                    if class & self.asked == 0 { continue; }
                    if a.0.min(b.0) > bx[2] || a.0.max(b.0) < bx[0] || a.1.min(b.1) > bx[3] || a.1.max(b.1) < bx[1] { continue; }
                    let (s1, s2) = (side(a, b, p), side(a, b, q));
                    if (s1 >= 0.0) == (s2 >= 0.0) { continue; }
                    let (s3, s4) = (side(p, q, a), side(p, q, b));
                    if (s3 >= 0.0) == (s4 >= 0.0) { continue; }
                    let (ep, eq) = (exact(a, b, p).unsigned_abs(), exact(a, b, q).unsigned_abs());
                    cut.push((Frac::new(ep, ep + eq), if s1 < 0.0 { 1 } else { -1 }));
                }
            } }
            cut.sort_by(|x, y| x.0.cmp(&y.0));
            let mut from = if w > 0 { Some((Frac::START, NONE)) } else { None };
            for (t, d) in cut {
                let was = w1;
                w1 += d;
                if was <= 0 && w1 > 0 { from = Some((t, INSIDE)); }
                if was > 0 && w1 <= 0 {
                    let (t0, e0) = from.take().unwrap();
                    cov.push(Cover { t0, t1: t, e0, e1: INSIDE });
                }
            }
            if let Some((t0, e0)) = from { if e0 == NONE { whole = true; } cov.push(Cover { t0, t1: Frac::END, e0, e1: NONE }); }
        }
        if whole { return w1; }
        if cov.len() > 1 { cov.sort_by(|x, y| x.t0.cmp(&y.t0)); }
        let (mut at, mut from, mut open) = (Frac::START, NONE, true);
        for c in cov.iter() {
            if c.e0 == NONE { if open && from == NONE { from = INSIDE - 1; } }
            else if open && c.t0.cmp(&at) == Ordering::Greater { out.push(Piece { side: e, t0: at.f, t1: c.t0.f, from, to: c.e0 }); }
            if c.e1 == NONE { open = false; break; }
            if c.t1.cmp(&at) == Ordering::Greater { at = c.t1; from = c.e1; }
        }
        if open { out.push(Piece { side: e, t0: at.f, t1: 1.0, from, to: NONE }); }
        w1
    }

    /// Whether any region has a side near the box, and how often they hold its first corner otherwise.
    fn soup_near(&self, i: u32) -> bool {
        if self.soup.is_empty() { return false; }
        let s = &self.shapes[i as usize];
        let mut any = false;
        self.cells.each(&self.sides[s.first as usize..(s.first + s.n) as usize], &s.bx, |c| any |= self.soup_lists.head[c] != NONE);
        any
    }

    /// The bare parts of the outline of the shape `i` among the shapes of `mask`.
    fn outline(&mut self, i: u32, mask: u8, near: &mut Vec<u32>, cov: &mut Vec<Cover>, out: &mut Vec<Piece>) {
        let s = self.shapes[i as usize];
        let soup = self.soup_near(i);
        let mut w = 0;
        let mut known = false;
        if !soup {
            w = self.depth(self.sides[s.first as usize].at);
            if w > 0 { return; }
            known = true;
        }
        self.near(i, mask, near);
        for k in 0..s.n {
            let e = s.first + k;
            let d = self.sides[e as usize];
            if !d.bare { known = !soup; continue; }
            if !known { w = self.depth(d.at); known = true; }
            let q = self.sides[d.end as usize].at;
            w = self.parts(e, d.at, q, near, soup, w, cov, out);
        }
    }

    /// Whether the place (nm) is free of every shape of `mask` and of the regions.
    pub fn free(&mut self, p: Pt, mask: u8) -> bool {
        let p = self.put(p, (0.0, 0.0));
        if self.depth(p) > 0 { return false; }
        let c = (self.cells.row(p.1) * self.cells.nx + self.cells.col(p.0)) as usize;
        let mut e = self.lists.head[c];
        while e != NONE {
            let j = self.lists.item[e as usize];
            e = self.lists.next[e as usize];
            if self.shapes[j as usize].class & mask != 0 && self.holds(j, p) { return false; }
        }
        true
    }

    fn holds(&self, j: u32, p: Pt) -> bool {
        let s = &self.shapes[j as usize];
        if p.0 <= s.bx[0] || p.0 >= s.bx[2] || p.1 <= s.bx[1] || p.1 >= s.bx[3] { return false; }
        let n = s.n as usize;
        let sides = &self.sides[s.first as usize..s.first as usize + n];
        (0..n).all(|k| side(sides[k].at, sides[(k + 1) % n].at, p) >= 0.0)
    }

    /// Whether the place (nm) lies in the fill that the shapes of `mask` leave, its corners squared off (KiCad asks a spoke's end so).
    pub fn filled(&mut self, p: Pt, mask: u8) -> bool {
        if self.free(p, mask) { return true; }
        let q = self.put(p, (0.0, 0.0));
        let r = self.r * U;
        let (i0, i1, j0, j1) = (self.cells.col(q.0 - r), self.cells.col(q.0 + r), self.cells.row(q.1 - r), self.cells.row(q.1 + r));
        let mut its: Vec<u32> = vec![];
        for j in j0..=j1 { for i in i0..=i1 {
            let mut e = self.lists.head[(j * self.cells.nx + i) as usize];
            while e != NONE { its.push(self.lists.item[e as usize]); e = self.lists.next[e as usize]; }
        } }
        its.sort_unstable();
        its.dedup();
        let (mut near, mut cov, mut out) = (vec![], vec![], vec![]);
        for i in its {
            let s = self.shapes[i as usize];
            if s.class & mask == 0 || s.bx[0] > q.0 + r || s.bx[2] < q.0 - r || s.bx[1] > q.1 + r || s.bx[3] < q.1 - r { continue; }
            out.clear();
            self.outline(i, mask, &mut near, &mut cov, &mut out);
            for m in &out {
                // along a part of D's edge: within r of it, straight across
                let (a, b) = (self.place(m.side, m.t0), self.place(m.side, m.t1));
                let n1 = self.normal(m.side);
                let d1 = (-n1.1, n1.0);
                let (v, l) = ((q.0 - a.0, q.1 - a.1), (b.0 - a.0) * d1.0 + (b.1 - a.1) * d1.1);
                let (along, off) = (v.0 * d1.0 + v.1 * d1.1, -(v.0 * n1.0 + v.1 * n1.1));
                if along >= 0.0 && along <= l && off >= 0.0 && off <= r { return true; }
                if m.to >= INSIDE - 1 { continue; }
                // round its corner: the two sides' lines moved out by r, cut across at r from the corner
                let n2 = self.normal(m.to);
                let d2 = (-n2.1, n2.0);
                let v = (q.0 - b.0, q.1 - b.1);
                let (bx, by) = (-n1.0 - n2.0, -n1.1 - n2.1);
                let l = bx.hypot(by);
                if l < 1e-9 || n1.0 * n2.1 - n1.1 * n2.0 >= 0.0 { continue; }
                if v.0 * d1.0 + v.1 * d1.1 >= 0.0 && v.0 * d2.0 + v.1 * d2.1 <= 0.0 && -(v.0 * n1.0 + v.1 * n1.1) <= r && -(v.0 * n2.0 + v.1 * n2.1) <= r
                    && (v.0 * bx + v.1 * by) / l <= r { return true; }
            }
        }
        false
    }

    /// The fill: rings in nm, outlines counterclockwise and holes clockwise; `least`: the smallest box of a piece of D along one side;
    /// `twice`: opened once without the higher pours and once more beside them. An error where the parts do not close.
    pub fn fill(&mut self, mask: u8, least: f64, twice: bool) -> Result<Vec<Vec<Pt>>, String> {
        let (mut near, mut cov) = (vec![], vec![]);
        let mut pieces: Vec<Piece> = Vec::with_capacity(self.sides.len() / 2);
        let mut first = vec![(0u32, 0u32); self.sides.len()];
        for i in 0..self.shapes.len() as u32 {
            if self.shapes[i as usize].class & mask == 0 { continue; }
            let n0 = pieces.len();
            self.outline(i, mask, &mut near, &mut cov, &mut pieces);
            for m in n0..pieces.len() {
                let f = &mut first[pieces[m].side as usize];
                if f.1 == 0 { f.0 = m as u32; }
                f.1 += 1;
            }
        }
        // what each part goes on with
        let mut next = vec![NONE; pieces.len()];
        let mut had = vec![false; pieces.len()];
        for m in 0..pieces.len() {
            let p = pieces[m];
            let (e, from) = if p.to == NONE { (self.sides[p.side as usize].next, NONE) } else { (p.to, p.side) };
            let open = |p: &Piece| { let c = self.back(self.place(p.side, p.t1)); format!("the edge is open at ({:.0}, {:.0}) nm", c.0, c.1) };
            if e >= INSIDE - 1 { return Err(open(&p)); }
            let (f, c) = first[e as usize];
            let Some(k) = (f..f + c).find(|&k| pieces[k as usize].from == from) else { return Err(open(&p)) };
            if had[k as usize] { return Err(open(&p)); }
            had[k as usize] = true;
            next[m] = k;
        }
        // rings of D; those that bound too small a piece go
        let mut seen = vec![false; pieces.len()];
        let mut rings: Vec<(u32, bool, bool)> = vec![];       // (one of its parts, whether it stays, whether it goes round a piece of D and not a hole)
        for m in 0..pieces.len() as u32 {
            if seen[m as usize] { continue; }
            let (mut k, mut area) = (m, 0.0);
            let mut bx = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
            let o = self.sides[pieces[m as usize].side as usize].at;
            loop {
                seen[k as usize] = true;
                let p = &pieces[k as usize];
                let (a, b) = (self.place(p.side, p.t0), self.place(p.side, p.t1));
                bx = [bx[0].min(a.0), bx[1].min(a.1), bx[2].max(a.0), bx[3].max(a.1)];
                area += (a.0 - o.0) * (b.1 - o.1) - (b.0 - o.0) * (a.1 - o.1);
                k = next[k as usize];
                if k == m { break; }
            }
            // (the shapes lie on the left: a ring round a piece of D goes clockwise; to the nanometre, as KiCad has it)
            let small = area < 0.0 && (bx[2] - bx[0]).max(bx[3] - bx[1]) < (least - 1.5) * U;
            rings.push((m, !small, area < 0.0));
        }
        self.edge(&pieces, &next, &rings, least, twice)
    }

    #[inline]
    fn place(&self, e: u32, t: f64) -> Pt {
        let d = &self.sides[e as usize];
        let (a, b) = (d.at, self.sides[d.end as usize].at);
        (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
    }

    /// The fill's edge along the stretch `run` of a part of D's edge, added to `e`; `ends`: whether it begins and ends at a corner of D.
    /// Grown by r the sides of a knock-out run on past its corners, to where those are squared off. Along the knock-out's own edge the
    /// fill's edge is that. A part that ends past it ends across from there; but one that only leads from there to the next side
    /// (the turn of the same knock-out) has no share, as that side reaches deeper.
    fn along(&self, p: &Piece, run: (f64, f64), ends: (bool, bool), e: &mut Vec<Pt>) {
        if self.past(p, run, ends) != 0 { return; }
        let d = &self.sides[p.side as usize];
        let (t0, t1) = (p.t0 + (p.t1 - p.t0) * run.0, p.t0 + (p.t1 - p.t0) * run.1);
        let n = self.normal(p.side);
        let across = |t: f64| if d.k[0] != d.k[1] && t >= d.kt.0 && t <= d.kt.1 { d.kept(t) } else { let q = self.back(self.place(p.side, t)); (q.0 - self.r * n.0, q.1 - self.r * n.1) };
        e.push(if ends.0 { across(t0) } else { d.kept(t0) });
        e.push(if ends.1 { across(t1) } else { d.kept(t1) });
    }

    /// Whether a part only leads from a corner of D past the end of the knock-out's own edge on to the next side (1), or from the
    /// side before it to a corner of D before that edge begins (-1).
    fn past(&self, p: &Piece, run: (f64, f64), ends: (bool, bool)) -> i8 {
        let d = &self.sides[p.side as usize];
        let (t0, t1) = (p.t0 + (p.t1 - p.t0) * run.0, p.t0 + (p.t1 - p.t0) * run.1);
        if ends.0 && !ends.1 && t0 > d.kt.1 { 1 } else if ends.1 && !ends.0 && t1 < d.kt.0 { -1 } else { 0 }
    }

    /// The side that the outline of a knock-out goes on with after the side `s` (or comes from): one of the same shape, or of the next
    /// along a region's edge.
    fn onward(&self, s: u32, on: bool) -> u32 {
        let h = &self.shapes[self.sides[s as usize].of as usize];
        let (last, e) = if on { (h.first + h.n - 1, s + 1) } else { (h.first, s.wrapping_sub(1)) };
        let to = if on { h.after } else { h.before };
        if h.after == NONE && h.before == NONE { return if s != last { e } else if on { h.first } else { h.first + h.n - 1 }; }
        if s != last && !self.sides[e as usize].link { return e; }
        if to == NONE { return NONE; }
        let a = &self.shapes[to as usize];
        let mut its = a.first..a.first + a.n;
        if on { its.find(|&k| !self.sides[k as usize].link) } else { its.rev().find(|&k| !self.sides[k as usize].link) }.unwrap_or(NONE)
    }

    /// The corners that lead through a neck from the end of the part `a` to the start of the part `b` on its other side: round the one
    /// knock-out both stand off from, or along that of `a` to where that of `b` meets it. Never longer than `most`: the two tips of a neck
    /// are nearer than the least width, and what is longer leads round the knock-out the other way.
    fn way(&self, a: &Piece, b: &Piece, most: f64) -> Option<Vec<Pt>> {
        let (from, to) = (self.sides[a.side as usize].kept(a.t1), self.sides[b.side as usize].kept(b.t0));
        let short = |way: Vec<Pt>| {
            let mut all = vec![from];
            all.extend(&way);
            all.push(to);
            if all.windows(2).map(|p| (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1)).sum::<f64>() <= most { Some(way) } else { None }
        };
        let (mut s, mut out) = (a.side, vec![]);
        for _ in 0..200 {
            if s == b.side { if let Some(way) = short(out) { return Some(way); } break; }
            s = self.onward(s, true);
            if s == NONE { break; }
            let d = &self.sides[s as usize];
            out.push(d.k[0]);
            if s != b.side { out.push(d.k[1]); }
        }
        let line = |p: &Piece, on: bool| {
            let (d, i) = (&self.sides[p.side as usize], on as usize);
            let (mut s, mut v) = (p.side, vec![d.kept(if on { p.t1 } else { p.t0 }), d.k[i]]);
            for _ in 0..8 { s = self.onward(s, on); if s == NONE { break; } let d = &self.sides[s as usize]; v.push(d.k[1 - i]); v.push(d.k[i]); }
            v
        };
        let (u, v) = (line(a, true), line(b, false));
        for i in 0..u.len() - 1 { for j in 0..v.len() - 1 {
            let Some(x) = crossing(u[i], u[i + 1], v[j], v[j + 1]) else { continue };
            let mut out = u[1..=i].to_vec();
            out.push(x);
            out.extend(v[1..=j].iter().rev());
            return short(out);
        } }
        None
    }

    fn normal(&self, e: u32) -> Pt {
        let d = &self.sides[e as usize];
        let (a, b) = (d.at, self.sides[d.end as usize].at);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = dx.hypot(dy);
        (dy / l, -dx / l)
    }

    /// The fill's edge from that of D: along the knock-outs' own sides, an arc round each corner of D. Where two corners of D
    /// point at each other from less than `least` (nm) away, a neck a little too thin for D, KiCad joins them: the neck is fill from
    /// side to side, and the edge goes on along the one knock-out past it, and back along the other.
    fn edge(&mut self, pieces: &[Piece], next: &[u32], rings: &[(u32, bool, bool)], least: f64, twice: bool) -> Result<Vec<Vec<Pt>>, String> {
        // the parts that have a length, in order (between two that hardly touch lies a step of less than a hair's shift, no corner)
        let mut succ = vec![NONE; pieces.len()];
        let mut pred = vec![NONE; pieces.len()];
        let mut long: Vec<u32> = vec![];
        let mut outlines: Vec<Vec<u32>> = vec![];            // (each with the ground on its right, as KiCad goes round it)
        let mut tips: Vec<Tip> = vec![];
        let mut tip = vec![NONE; pieces.len()];
        for &(m, on, _) in rings {
            if !on { continue; }
            let from = long.len();
            let mut k = m;
            loop {
                let p = &pieces[k as usize];
                let (a, b) = (self.place(p.side, p.t0), self.place(p.side, p.t1));
                if (a.0 - b.0).abs() + (a.1 - b.1).abs() > 8.0 * U && !self.sides[p.side as usize].link { long.push(k); }
                k = next[k as usize];
                if k == m { break; }
            }
            let n = long.len() - from;
            if n > 0 { outlines.push(long[from..].iter().rev().copied().collect()); }
            for i in 0..n {
                let (k, nx) = (long[from + i], long[from + (i + 1) % n]);
                succ[k as usize] = nx;
                pred[nx as usize] = k;
                let p = &pieces[k as usize];
                if p.to == NONE && next[k as usize] == nx { continue; }
                let (n1, n2) = (self.normal(p.side), self.normal(pieces[nx as usize].side));
                let turn = (n2.0 * n1.1 - n2.1 * n1.0).atan2(n1.0 * n2.0 + n1.1 * n2.1);
                if turn <= 1e-6 { continue; }           // (the ground D turns in there)
                tip[k as usize] = tips.len() as u32;
                tips.push(Tip { q: self.back(self.place(p.side, p.t1)), part: k, n1, n2, turn, to: NONE, waist: None });
            }
        }
        let upper = |k: u32| self.shapes[self.sides[pieces[k as usize].side as usize].of as usize].class & UPPER != 0;
        // (the first of two openings knows no higher pour)
        let plain: Vec<bool> = tips.iter().map(|t| !twice || !upper(t.part) && !upper(succ[t.part as usize])).collect();
        let ends_at = |k: u32| { let p = &pieces[k as usize]; self.back(self.place(p.side, p.t1)) };
        let list = outlines.iter().map(|o| o.iter().map(|&k| (ends_at(k), Some(tip[k as usize]).filter(|&t| t != NONE && plain[t as usize]).map(|t| { let a = &tips[t as usize]; Spot { q: a.q, n1: a.n1, n2: a.n2, turn: a.turn, tip: t } }))).collect()).collect();
        let whole: Vec<Vec<Pt>> = if twice { vec![] } else { tips.iter().map(|t| self.end_of(t)).collect() };
        let ends = |t: u32| whole[t as usize].clone();
        self.join(pieces, &succ, &pred, list, &mut tips, least, if twice { None } else { Some(&ends) });
        let mut done = vec![false; pieces.len()];
        // the stretch of each part that the edge runs along, and what lies between two of them at a corner rounded twice
        let mut run = vec![(0.0, 1.0); pieces.len()];
        // (and whether it begins or ends at such a corner, be it where the part itself does)
        let mut bare = vec![(false, false); pieces.len()];
        // Opened twice: the arc of a corner that no neck led on from was a polygon, and its sides moved in again cut the corner off. KiCad
        // looks for necks once more then, among the corners there are now: what it finds this time is joined, and nothing else.
        let mut cuts: Vec<Option<Cut>> = vec![];
        let mut cut = vec![NONE; tips.len()];
        if twice {
            let held: Vec<bool> = tips.iter().map(|t| t.to != NONE).collect();
            let sharp = |t: u32| t != NONE && !held[t as usize] && plain[t as usize];
            // how far the cut of each corner alone reaches, back and on
            let alone: Vec<[Option<Exit>; 2]> = (0..tips.len() as u32).map(|i| if sharp(i) {
                let (chords, t) = (self.chords(pieces, &succ, &pred, &tip, &tips[i as usize]), &tips[i as usize]);
                [self.exit(pieces, &succ, &pred, &tip, &chords, t.part, false), self.exit(pieces, &succ, &pred, &tip, &chords, succ[t.part as usize], true)]
            } else { [None, None] }).collect();
            // the corner after t whose cut and that of t touch: the two are cut as one
            let after = |t: u32| -> Option<u32> {
                let (mut k, on) = (succ[tips[t as usize].part as usize], alone[t as usize][1].as_ref());
                for _ in 0..FAR {
                    if tip[k as usize] != NONE {
                        let u = tip[k as usize];
                        let back = if sharp(u) { alone[u as usize][0].as_ref() } else { return None };
                        let apart = on.zip(back).is_some_and(|(a, b)| if a.part == b.part { a.at < b.at } else { let mut k = a.part; while k != b.part && tip[k as usize] == NONE { k = succ[k as usize]; } k == b.part });
                        return Some(u).filter(|_| !apart);
                    }
                    k = succ[k as usize];
                }
                None
            };
            let next_to: Vec<Option<u32>> = (0..tips.len() as u32).map(|t| if sharp(t) { after(t) } else { None }).collect();
            let mut follows = vec![false; tips.len()];
            for t in next_to.iter().flatten() { follows[*t as usize] = true; }
            for i in 0..tips.len() {
                if !sharp(i as u32) || follows[i] { continue; }
                let of: Vec<u32> = std::iter::successors(Some(i as u32), |&t| next_to[t as usize]).take(FAR).collect();
                let Some(c) = self.cut(pieces, &succ, &pred, &tip, &tips, &of) else { continue };
                if c.lost.iter().any(|&k| run[k as usize] != (0.0, 1.0)) || c.end.1 <= run[c.end.0 as usize].0 || c.start.1 >= run[c.start.0 as usize].1 { continue; }
                for &k in &c.lost { run[k as usize] = (1.0, 0.0); }
                (run[c.end.0 as usize].1, bare[c.end.0 as usize].1) = (c.end.1, true);
                (run[c.start.0 as usize].0, bare[c.start.0 as usize].0) = (c.start.1, true);
                for &t in &c.of { cut[t as usize] = cuts.len() as u32; }
                cuts.push(Some(c));
            }
            // what is left of a piece of D may have become too small: it goes
            for &(m, on, _) in rings {
                if !on { continue; }
                let mut bx = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
                let mut grow = |p: Pt| bx = [bx[0].min(p.0), bx[1].min(p.1), bx[2].max(p.0), bx[3].max(p.1)];
                let Some(from) = std::iter::successors(Some(m), |&k| Some(next[k as usize]).filter(|&k| k != m)).find(|&k| succ[k as usize] != NONE) else { continue };
                let mut k = from;
                loop {
                    let p = &pieces[k as usize];
                    let (a, b) = run[k as usize];
                    if a < b { for t in [a, b] { grow(self.back(self.place(p.side, p.t0 + (p.t1 - p.t0) * t))); } }
                    if tip[k as usize] != NONE && cut[tip[k as usize] as usize] != NONE { for v in &cuts[cut[tip[k as usize] as usize] as usize].as_ref().unwrap().spots { grow(v.q); } }
                    k = succ[k as usize];
                    if k == from { break; }
                }
                if (bx[2] - bx[0]).max(bx[3] - bx[1]) >= least - 1.5 { continue; }
                loop {
                    done[k as usize] = true;
                    k = succ[k as usize];
                    if k == from { break; }
                }
            }
            // the corners there are now: those that came in the place of one where the last part before it ends
            let mut instead: FxHashMap<u32, u32> = FxHashMap::default();
            let mut gone = vec![false; pieces.len()];
            for (n, c) in cuts.iter().enumerate() {
                let c = c.as_ref().unwrap();
                instead.insert(c.end.0, n as u32);
                let mut k = succ[c.end.0 as usize];
                while k != c.start.0 { gone[k as usize] = true; k = succ[k as usize]; }
            }
            let list = outlines.iter().filter(|o| !done[o[0] as usize]).map(|o| {
                let mut v: Vec<(Pt, Option<Spot>)> = vec![];
                for &k in o {
                    if let Some(&n) = instead.get(&k) { v.extend(cuts[n as usize].as_ref().unwrap().spots.iter().rev().map(|&s| (s.q, Some(s)))); }
                    else if !gone[k as usize] { v.push((ends_at(k), Some(tip[k as usize]).filter(|&t| t != NONE).map(|t| { let a = &tips[t as usize]; Spot { q: a.q, n1: a.n1, n2: a.n2, turn: a.turn, tip: t } }))); }
                }
                v
            }).collect();
            for t in &mut tips { t.to = NONE; }
            let whole: Vec<Vec<Pt>> = tips.iter().zip(&cut).map(|(t, &c)| if c == NONE { self.end_of(t) } else { let c = cuts[c as usize].as_ref().unwrap(); self.end(&c.spots[0], &c.spots[c.spots.len() - 1], &c.path) }).collect();
            self.join(pieces, &succ, &pred, list, &mut tips, least, Some(&|t| whole[t as usize].clone()));
        }
        // What leads through each neck, along the knock-outs on that side of it. A corner may stand behind another one on the way to its own:
        // then the neck is between the two that stand nearest to each other. One without such a way stays shut.
        let mut ways: Vec<Vec<Pt>> = vec![vec![]; tips.len()];
        for i in 0..tips.len() {
            let j = tips[i].to as usize;
            if tips[i].to == NONE || j < i || tips[i].waist.is_some() { continue; }
            let apart = |a: usize, b: usize| (tips[a].q.0 - tips[b].q.0).hypot(tips[a].q.1 - tips[b].q.1);
            let on_the_way = |t: usize, o: usize| {
                let mut all = vec![t];
                for on in [false, true] {
                    let mut k = tips[t].part;
                    for _ in 0..FAR {
                        k = if on { succ[k as usize] } else { pred[k as usize] };
                        let u = tip[k as usize] as usize;
                        if tip[k as usize] == NONE { continue; }
                        if apart(u, o) >= apart(t, o) || seg_far2(tips[u].q, tips[t].q, tips[o].q) > self.r * self.r / 4.0 { break; }
                        if tips[u].to == NONE { all.push(u); }
                    }
                }
                all
            };
            let way = |a: usize, b: usize| self.way(&pieces[tips[a].part as usize], &pieces[succ[tips[b].part as usize] as usize], 4.0 * least);
            let both = |a: usize, b: usize| way(a, b).zip(way(b, a)).map(|w| (a, b, w));
            let found = both(i, j).or_else(|| {
                // (they point at each other as those two do: the way from each leads out of D over both its sides; and they are no bend of one edge)
                let bend = |a: usize, b: usize| [false, true].iter().any(|&on| { let mut k = tips[a].part; (0..2 * FAR).any(|_| { k = if on { succ[k as usize] } else { pred[k as usize] }; tip[k as usize] == b as u32 }) });
                let out_of = |a: usize, b: usize| { let (t, d, l) = (&tips[a], (tips[b].q.0 - tips[a].q.0, tips[b].q.1 - tips[a].q.1), 0.02 * apart(a, b)); d.0 * t.n1.0 + d.1 * t.n1.1 < l && d.0 * t.n2.0 + d.1 * t.n2.1 < l };
                let mut all: Vec<(usize, usize)> = on_the_way(i, j).into_iter().flat_map(|a| on_the_way(j, i).into_iter().map(move |b| (a, b))).skip(1).filter(|&(a, b)| out_of(a, b) && out_of(b, a) && !bend(a, b)).collect();
                all.sort_by(|a, b| apart(a.0, a.1).partial_cmp(&apart(b.0, b.1)).unwrap());
                all.into_iter().find_map(|(a, b)| both(a, b))
            });
            (tips[i].to, tips[j].to) = (NONE, NONE);
            if let Some((a, b, w)) = found { (tips[a].to, tips[b].to, ways[a], ways[b]) = (b as u32, a as u32, w.0, w.1); }
        }
        // (one that a neck leads on from is no longer cut off)
        for c in &mut cuts {
            if !c.as_ref().unwrap().of.iter().any(|&t| tips[t as usize].to != NONE && tips[t as usize].waist.is_none()) { continue; }
            let c = c.take().unwrap();
            for &k in &c.lost { run[k as usize] = (0.0, 1.0); }
            (run[c.end.0 as usize].1, bare[c.end.0 as usize].1) = (1.0, false);
            (run[c.start.0 as usize].0, bare[c.start.0 as usize].0) = (0.0, false);
            for &t in &c.of { cut[t as usize] = NONE; }
        }
        // (a corner of D that no neck leads on from)
        let open = |t: u32| t != NONE && (tips[t as usize].to == NONE || tips[t as usize].waist.is_some());
        let ends = |k: u32| { let ((a, b), (c, d)) = (run[k as usize], bare[k as usize]); (a > 0.0 || c || open(tip[pred[k as usize] as usize]), b < 1.0 || d || open(tip[k as usize])) };
        let past = |k: u32| self.past(&pieces[k as usize], run[k as usize], ends(k));
        // Round the corner of a knock-out that stands into D goes the edge of the fill, unless a corner of D comes before it: then the
        // arc of that is met first, by the line along the side before (or after), or, where both sides end so, by the other's arc.
        // Where, between the part k and the next.
        let meet = |k: u32| -> Option<Pt> {
            let j = succ[k as usize];
            let (from, to) = (past(k) == 1, past(j) == -1);
            if !from && !to { return None; }
            let (p, q) = (&pieces[k as usize], &pieces[j as usize]);
            let r = self.r;
            let a = self.back(self.place(p.side, p.t0 + (p.t1 - p.t0) * run[k as usize].0));
            let b = self.back(self.place(q.side, q.t0 + (q.t1 - q.t0) * run[j as usize].1));
            let (n, m) = (self.normal(p.side), self.normal(q.side));
            if from && to {
                let (d, l) = ((b.0 - a.0, b.1 - a.1), (b.0 - a.0).hypot(b.1 - a.1));
                if l < 1.0 || l >= 2.0 * r { return None; }
                let mut u = (-d.1 / l, d.0 / l);
                if u.0 * (n.0 + m.0) + u.1 * (n.1 + m.1) > 0.0 { u = (-u.0, -u.1); }
                let h = (r * r - l * l / 4.0).sqrt();
                return Some(((a.0 + b.0) / 2.0 + u.0 * h, (a.1 + b.1) / 2.0 + u.1 * h));
            }
            // (from the knock-out's corner v on along the side that reaches it, to the arc round c, and no further than that side goes)
            if run[k as usize].1 < 1.0 || run[j as usize].0 > 0.0 { return None; }
            let corner = self.back(self.place(p.side, p.t1));
            let (v, u, c) = if to { (self.sides[p.side as usize].kept(p.t1), (-n.1, n.0), b) } else { (self.sides[q.side as usize].kept(q.t0), (m.1, -m.0), a) };
            let w = (v.0 - c.0, v.1 - c.1);
            let (half, left) = (w.0 * u.0 + w.1 * u.1, w.0 * w.0 + w.1 * w.1 - r * r);
            if left <= 0.0 || half * half < left { return None; }
            let s = -half - (half * half - left).sqrt();
            if s <= 0.0 || s > (corner.0 - v.0) * u.0 + (corner.1 - v.1) * u.1 { return None; }
            Some((v.0 + s * u.0, v.1 + s * u.1))
        };
        // how far the arc of a corner q begins or ends before the normal n, where it meets the edge at x
        let before = |x: Pt, q: Pt, n: Pt| (-((x.0 - q.0) * n.0 + (x.1 - q.1) * n.1) / self.r).clamp(-1.0, 1.0).acos();
        let mut out = vec![];
        for &m in &long {
            if done[m as usize] { continue; }
            let mut e: Vec<Pt> = vec![];
            let mut k = m;
            while !done[k as usize] {
                done[k as usize] = true;
                let p = &pieces[k as usize];
                let (a, b) = run[k as usize];
                let nx = succ[k as usize];
                let t = tip[k as usize];
                if a < b { self.along(p, (a, b), ends(k), &mut e); }
                if let Some(x) = meet(k) { e.push(x); }
                if t == NONE { k = nx; continue; }
                if let Some(v) = &tips[t as usize].waist { e.extend_from_slice(v); k = succ[tips[tips[t as usize].to as usize].part as usize]; continue; }
                if cut[t as usize] != NONE { if let Some(c) = cuts[cut[t as usize] as usize].as_ref().filter(|c| c.of[0] == t) { e.extend_from_slice(&c.path); } k = nx; continue; }
                if tips[t as usize].to != NONE { e.append(&mut ways[t as usize]); k = succ[tips[tips[t as usize].to as usize].part as usize]; continue; }
                let t = &tips[t as usize];
                let (mut u, mut turn) = ((-t.n2.0, -t.n2.1), t.turn);
                if past(nx) == 1 { if let Some(x) = meet(nx) { turn -= before(x, t.q, t.n2); u = ((x.0 - t.q.0) / self.r, (x.1 - t.q.1) / self.r); } }
                if past(k) == -1 { if let Some(x) = meet(pred[k as usize]) { turn -= before(x, t.q, t.n1); } }
                self.round(t.q, u, turn, &mut e);
                k = nx;
            }
            let e = tidy(e);
            if e.len() > 2 { out.push(e); }
        }
        // D grown by r is no larger than D, a strip of r along its edge, a sector at each corner and the necks. What is went a wrong way
        // round somewhere, over another net's copper, and is not given out.
        let (mut ground, mut round) = (0.0, 0.0);
        for &(m, on, _) in rings {
            if !on { continue; }
            let mut k = m;
            loop {
                let p = &pieces[k as usize];
                let (a, b) = (self.place(p.side, p.t0), self.place(p.side, p.t1));
                ground -= (a.0 * b.1 - b.0 * a.1) / 2.0 / (U * U);
                round += (b.0 - a.0).hypot(b.1 - a.1) / U;
                k = next[k as usize];
                if k == m { break; }
            }
        }
        let made: f64 = out.iter().map(|q| (0..q.len()).map(|i| { let (a, b) = (q[i], q[(i + 1) % q.len()]); (a.0 - self.at.0) * (b.1 - self.at.1) - (b.0 - self.at.0) * (a.1 - self.at.1) }).sum::<f64>() / 2.0).sum();
        let corners: f64 = tips.iter().map(|t| if t.to == NONE { self.r * self.r * t.turn / 2.0 } else { 2.0 * least * least }).sum();
        let most = ground + self.r * round + corners + 1e9;
        if made > most { return Err(format!("it came out {:.3} mm2 too large", (made - most) / 1e12)); }
        Ok(out)
    }

    /// The corners between the ends of the arc of r round q that turns by `turn` and ends at the direction u (KiCad goes round the fill: they are counted from there).
    fn round(&self, q: Pt, u: Pt, turn: f64, e: &mut Vec<Pt>) {
        let step = 2.0 * PI / self.arc;
        let n = (turn / step - 1e-9).ceil().max(1.0) as usize;
        for j in (1..n).rev() { let w = turned(u, j as f64 * step); e.push((q.0 + self.r * w.0, q.1 + self.r * w.1)); }
    }

    /// The chords of the arc round the corner t, from its end back. Where D's edge bends in close to the corner, what lies along it
    /// reaches over the ends of the arc: a chord is the fill's edge as far as it is not covered so.
    fn chords(&self, pieces: &[Piece], succ: &[u32], pred: &[u32], tip: &[u32], t: &Tip) -> Vec<Chord> {
        let (r, step) = (self.r, 2.0 * PI / self.arc);
        let n = (t.turn / step - 1e-9).ceil().max(1.0) as usize;
        let mut all: Vec<Chord> = (0..n).map(|j| {
            let (a, b) = (j as f64 * step, if j + 1 == n { t.turn } else { (j + 1) as f64 * step });
            let h = (b - a) / 2.0;
            Chord { to: turned((-t.n2.0, -t.n2.1), a + h), q: t.q, r, over: r * (1.0 - h.cos()), from: -r * h.sin(), till: r * h.sin() }
        }).collect();
        for ahead in [false, true] {
            let (mut k, mut gone, mut beside) = (if ahead { succ[t.part as usize] } else { t.part }, 0.0, vec![]);
            for i in 0..FAR {
                let p = &pieces[k as usize];
                let (a, b, w) = (self.back(self.place(p.side, p.t0)), self.back(self.place(p.side, p.t1)), self.normal(p.side));
                let l = (b.0 - a.0).hypot(b.1 - a.1);
                if i > 0 && l > 0.0 { beside.push((a, ((b.0 - a.0) / l, (b.1 - a.1) / l), l, w)); }
                gone += l;
                if gone > r || tip[if ahead { k } else { pred[k as usize] } as usize] != NONE { break; }
                k = if ahead { succ[k as usize] } else { pred[k as usize] };
            }
            for c in &mut all {
                // (each part covers what lies out from it, along the whole of it, as far as r; 1 nm is nothing)
                let of = |c: &Chord, s: f64, &(a, d, l, w): &(Pt, Pt, f64, Pt)| { let v = c.at(s); let v = (v.0 - a.0, v.1 - a.1); let (on, out) = (v.0 * d.0 + v.1 * d.1, -v.0 * w.0 - v.1 * w.1); [on + 1.0, l + 1.0 - on, out + 1.0, r + 1.0 - out] };
                while let Some(s) = beside.iter().filter_map(|p| {
                    let (f, g) = (of(c, c.from, p), of(c, c.till, p));
                    let (f, g) = stretch_of(&[(f[0], g[0]), (f[1], g[1]), (f[2], g[2]), (f[3], g[3])])?;
                    if ahead { Some(g * (c.till - c.from)).filter(|_| f <= 0.0) } else { Some((1.0 - f) * (c.till - c.from)).filter(|_| g >= 1.0) }
                }).filter(|&s| s > 1.0).max_by(|a, b| a.partial_cmp(b).unwrap()) {
                    if ahead { c.from += s; } else { c.till -= s; }
                    if c.from >= c.till { break; }
                }
            }
        }
        all
    }

    /// Along D's edge from a corner, where its part k begins (`ahead`) or ends, to where none of the `chords` cuts it off any more.
    /// None where that is past another corner.
    #[allow(clippy::too_many_arguments)]
    fn exit(&self, pieces: &[Piece], succ: &[u32], pred: &[u32], tip: &[u32], chords: &[Chord], mut k: u32, ahead: bool) -> Option<Exit> {
        let (mut lost, mut by) = (vec![], None);
        for _ in 0..FAR {
            let p = &pieces[k as usize];
            let (a, b) = (self.back(self.place(p.side, p.t0)), self.back(self.place(p.side, p.t1)));
            let (a, b) = if ahead { (a, b) } else { (b, a) };
            let mut s = 0.0;
            // (each cuts off one stretch of the part, and where one ends another may go on)
            while let Some((t, j)) = chords.iter().enumerate().filter(|c| c.1.from < c.1.till).filter_map(|(j, c)| c.cuts(a, b).filter(|q| q.0 <= s + 1e-9 && q.1 > s + 1e-9).map(|q| (q.1, j))).max_by(|x, y| x.0.partial_cmp(&y.0).unwrap()) { (s, by) = (t, Some(j)); }
            if s < 1.0 {
                let x = (a.0 + (b.0 - a.0) * s, a.1 + (b.1 - a.1) * s);
                return Some(Exit { part: k, at: if ahead { s } else { 1.0 - s }, x, by, lost });
            }
            lost.push(k);
            if ahead { if tip[k as usize] != NONE { return None; } k = succ[k as usize]; } else { k = pred[k as usize]; if tip[k as usize] != NONE { return None; } }
        }
        None
    }

    /// The corner `of[0]` of D after a second opening, or some that follow each other so close that they are cut as one. Its arc was a
    /// polygon, and nothing of D stays that is nearer to a chord of it than r: what is left are corners of their own, each with its arc.
    fn cut(&self, pieces: &[Piece], succ: &[u32], pred: &[u32], tip: &[u32], tips: &[Tip], of: &[u32]) -> Option<Cut> {
        let r = self.r;
        let chords: Vec<Chord> = of.iter().rev().flat_map(|&t| self.chords(pieces, succ, pred, tip, &tips[t as usize])).collect();
        let (first, last) = (tips[of[0] as usize].part, tips[of[of.len() - 1] as usize].part);
        let (a, b) = (self.exit(pieces, succ, pred, tip, &chords, first, false)?, self.exit(pieces, succ, pred, tip, &chords, succ[last as usize], true)?);
        let (by_a, by_b) = (a.by?, b.by?);
        let mut lost: Vec<u32> = std::iter::successors(Some(succ[first as usize]), |&k| Some(succ[k as usize])).take_while(|&k| k != succ[last as usize]).collect();
        lost.extend(a.lost.iter().chain(&b.lost));
        // the way from a to b, r off the chords: its corners, and along which chord it goes on from each
        let mut met = vec![(a.x, by_a)];
        loop {
            let (x, c) = met[met.len() - 1];
            let t = chords[c].gone(x);
            let next = (0..chords.len()).filter(|&j| j != c && chords[j].from < chords[j].till).filter_map(|j| chords[c].enters(&chords[j], t).map(|t| (t, j))).min_by(|a, b| a.partial_cmp(b).unwrap());
            match next {
                Some((t, j)) if c != by_b || t < chords[c].gone(b.x) - 1.0 => met.push((chords[c].round(t), j)),
                _ if c == by_b => break,
                _ => return None,
            }
            if met.len() > 2 * chords.len() { return None; }
        }
        let angle = |w1: Pt, w2: Pt| (w2.0 * w1.1 - w2.1 * w1.0).atan2(w1.0 * w2.0 + w1.1 * w2.1);
        let back = |m: Pt| (-m.0, -m.1);
        let (mut path, mut spots, n) = (vec![], vec![], met.len());
        for (i, q) in met.iter().map(|m| m.0).chain([b.x]).enumerate() {
            // (the directions in which the edge lies from the corner before and after it)
            let m = if i == 0 { back(self.normal(pieces[a.part as usize].side)) } else { chords[met[i - 1].1].toward(q) };
            let o = if i == n { back(self.normal(pieces[b.part as usize].side)) } else { chords[met[i].1].toward(q) };
            let turn = angle(m, o);
            if turn < -1e-3 { return None; }
            if i > 0 { path.push((q.0 + r * m.0, q.1 + r * m.1)); }
            self.round(q, o, turn, &mut path);
            if i < n { path.push((q.0 + r * o.0, q.1 + r * o.1)); }
            spots.push(Spot { q, n1: back(m), n2: back(o), turn, tip: of[0] });
        }
        Some(Cut { of: of.to_vec(), lost, end: (a.part, a.at), start: (b.part, b.at), spots, path })
    }

    /// The end of the fill round a corner of D.
    fn end_of(&self, t: &Tip) -> Vec<Pt> {
        let (s, mut arc) = (Spot { q: t.q, n1: t.n1, n2: t.n2, turn: t.turn, tip: NONE }, vec![]);
        self.round(t.q, (-t.n2.0, -t.n2.1), t.turn, &mut arc);
        self.end(&s, &s, &arc)
    }

    /// The end of the fill round a corner of D, or round the corners that came in its place: from the side before the corner a, round by
    /// `path`, to the side after the corner b, with a piece of the edge on either side.
    fn end(&self, a: &Spot, b: &Spot, path: &[Pt]) -> Vec<Pt> {
        let at = |q: Pt, n: Pt| (q.0 - self.r * n.0, q.1 - self.r * n.1);
        let (from, to) = (at(a.q, a.n1), at(b.q, b.n2));
        let mut e = vec![at(from, (-a.n1.1, a.n1.0)), from];
        e.extend_from_slice(path);
        e.extend([to, at(to, (b.n2.1, -b.n2.0))]);
        e
    }

    /// Whether two ends of the fill that point at each other lie one over the other; and where what goes round alone does, the fill's edge
    /// from the one to the other: a's as far as it meets b's, and b's from there on.
    fn waist(a: &[Pt], b: &[Pt]) -> Option<Option<Vec<Pt>>> {
        for i in 0..a.len() - 1 { for j in (0..b.len() - 1).rev() {
            let Some(x) = crossing(a[i], a[i + 1], b[j], b[j + 1]) else { continue };
            if i == 0 || j + 2 == b.len() { return Some(None); }
            return Some(Some(a[2..=i.max(1)].iter().copied().chain([x]).chain(b[j + 1..b.len() - 2].iter().copied()).collect()));
        } }
        None
    }

    /// Finds the corners of D that point at each other from less than `least` (nm) away, each with the nearest, and pairs them.
    /// KiCad goes through them in the order of `pour_fill::in_a_row`, a closed circle of all outlines. Two that follow each other there are
    /// never joined, though they stand on two outlines, and of a corner that begins its outline the one before it in the circle, the last of
    /// another, counts for the side it has there; what it joins it does not touch again, nor the corners before and after. What is
    /// passed over so grows together all the same where the `ends` of the fill round the two overlap, if that is the last opening, which has
    /// them: another would part it again. (Measured on rows of necks along a wall, in all four directions, along one ground and between
    /// closed cells, and on one neck between two pieces turned all the way round and with a third piece beside them.)
    #[allow(clippy::too_many_arguments)]
    fn join(&self, pieces: &[Piece], succ: &[u32], pred: &[u32], list: Vec<Vec<(Pt, Option<Spot>)>>, tips: &mut [Tip], least: f64, ends: Option<&dyn Fn(u32) -> Vec<Pt>>) {
        let w = least;
        let cell = |q: Pt| ((q.0 / w).floor() as i64, (q.1 / w).floor() as i64);
        let dot = |a: Pt, b: Pt| a.0 * b.0 + a.1 * b.1;
        // the outlines as KiCad has them in a row
        let list: Vec<Vec<(Pt, Option<Spot>)>> = list.into_iter().filter(|o| !o.is_empty()).collect();
        let list: Vec<Vec<(Pt, Option<Spot>)>> = crate::pour_fill::in_a_row(&list.iter().map(|o| o.iter().map(|p| p.0).collect()).collect::<Vec<_>>()).into_iter()
            .map(|o| o.into_iter().map(|(p, of)| (p, of.and_then(|(q, i)| list[q][i].1))).collect()).collect();
        // where in the circle each corner stands, and the normal of its side to the one before it: before the first of an outline that is the
        // last of the outline before (but not in the first of two openings: KiCad makes that without the higher pours, and its outlines are
        // others than these where one of those stands)
        let all: usize = list.iter().map(|o| o.len()).sum();
        let (mut spots, mut seen, mut at, mut n): (Vec<Spot>, Vec<Pt>, Vec<usize>, usize) = (vec![], vec![], vec![], 0);
        for (k, o) in list.iter().enumerate() {
            let m = o.len();
            for (i, s) in o.iter().enumerate() {
                let Some(s) = s.1.filter(|s| s.turn > BEND) else { continue };
                spots.push(s);
                seen.push(if i == 0 && ends.is_some() { let p = list[(k + list.len() - 1) % list.len()].last().unwrap().0; let l = (p.0 - s.q.0).hypot(p.1 - s.q.1).max(1.0); ((p.1 - s.q.1) / l, -(p.0 - s.q.0) / l) } else { s.n2 });
                at.push(n + i);
            }
            n += m;
        }
        let mut by: Vec<(i64, i64, u32)> = spots.iter().enumerate().map(|(i, a)| { let c = cell(a.q); (c.0, c.1, i as u32) }).collect();
        by.sort_unstable();
        let mut used = vec![false; all];
        let beside = |m: usize| [(m + all - 1) % all, m, (m + 1) % all];
        let mut own: Vec<u32> = vec![];
        // the nearest corner that the corner i points at and that points at it, less than `far` away, among those that `may`
        let mut nearest = |tips: &[Tip], seen: &[Pt], i: usize, far: f64, may: &dyn Fn(usize) -> bool| -> Option<usize> {
            let t = &spots[i];
            let c = cell(t.q);
            // (whether d leads out of D from the corner, over its side to the one before it in the circle: of the two corners of a neck that is
            // the one wall and the other)
            let out_of = |i: usize, d: Pt, e: f64| dot(d, seen[i]) < e;
            let mut best = (far, None);
            own.clear();
            for dx in -1..=1 { for dy in -1..=1 {
                let from = by.partition_point(|b| (b.0, b.1) < (c.0 + dx, c.1 + dy));
                for b in &by[from..] {
                    if (b.0, b.1) != (c.0 + dx, c.1 + dy) { break; }
                    let (j, o) = (b.2 as usize, &spots[b.2 as usize]);
                    if o.tip == t.tip || tips[o.tip as usize].to != NONE || !may(j) { continue; }
                    let d = (o.q.0 - t.q.0, o.q.1 - t.q.1);
                    // nearer than any so far, and each out of D from the other (or along a straight side of the neck)
                    let l = dot(d, d).sqrt();
                    let e = 0.02 * l;
                    if l >= best.0 || !out_of(i, d, e) || !out_of(j, (-d.0, -d.1), e) { continue; }
                    // (a bend of the same edge is no neck: D's edge from here on, both ways, as far as it stays as near as that)
                    if own.is_empty() {
                        for back in [true, false] {
                            let part = tips[t.tip as usize].part;
                            let mut k = if back { part } else { succ[part as usize] };
                            for _ in 0..1000 {
                                let p = &pieces[k as usize];
                                let (a, b) = (self.back(self.place(p.side, p.t0)), self.back(self.place(p.side, p.t1)));
                                if seg_far2(t.q, a, b) > w * w { break; }
                                own.push(k);
                                k = if back { pred[k as usize] } else { succ[k as usize] };
                            }
                        }
                    }
                    if !own.contains(&tips[o.tip as usize].part) { best = (l, Some(j)); }
                }
            } }
            best.1
        };
        for i in 0..spots.len() {
            if used[at[i]] || tips[spots[i].tip as usize].to != NONE { continue; }
            let Some(j) = nearest(tips, &seen, i, w, &|j| !used[at[j]] && !beside(at[i]).contains(&at[j])) else { continue };
            tips[spots[i].tip as usize].to = spots[j].tip;
            tips[spots[j].tip as usize].to = spots[i].tip;
            for m in [at[i], at[j]] { for m in beside(m) { used[m] = true; } }
        }
        let Some(ends) = ends else { return };
        let as_it_is: Vec<Pt> = spots.iter().map(|s| s.n2).collect();
        for i in 0..spots.len() {
            let t = spots[i].tip;
            if tips[t as usize].to != NONE { continue; }
            let round = ends(t);
            let Some(j) = nearest(tips, &as_it_is, i, 2.0 * self.r, &|j| Self::waist(&round, &ends(spots[j].tip)).is_some()) else { continue };
            let (o, other) = (spots[j].tip, ends(spots[j].tip));
            (tips[t as usize].to, tips[o as usize].to) = (o, t);
            if let (Some(Some(v)), Some(Some(w))) = (Self::waist(&round, &other), Self::waist(&other, &round)) { (tips[t as usize].waist, tips[o as usize].waist) = (Some(v), Some(w)); }
        }
    }
}
