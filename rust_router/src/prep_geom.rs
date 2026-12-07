//! THE GROUP'S ARRAYS' COPPER TEST (awx/group_ends.py: drop_hits, array_rows' tie runs; awx/ghit.py): joint_escape._hit
//! -- can two options' copper not both be laid, each item at its own size -- for pieces registered once (legs on
//! layers, vias, own balls), asked one against many in a batch. The same arithmetic as the Python: math.hypot is
//! CPython's own (vector_norm, its fma'd double-length sums), np.hypot the C library's, so every comparison sees the
//! same doubles and every answer is the Python's, bit for bit -- a model built with it is the model built without.

use numpy::{IntoPyArray, PyArray1, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::prelude::*;

const BOX_EPS: f64 = 1e-9;
const SHARE_TOL: f64 = 1e-3;

#[inline]
fn frexp_e(x: f64) -> i32 {
    // the exponent e of x = m 2^e, m in [0.5, 1) (x finite, > 0)
    let b = x.to_bits();
    let ex = ((b >> 52) & 0x7ff) as i32;
    if ex == 0 {
        // subnormal: scaled up first
        let y = x * f64::from_bits(((1023 + 64) as u64) << 52);
        return frexp_e(y) - 64;
    }
    ex - 1022
}

#[inline]
fn ldexp1(e: i32) -> f64 {
    // 2^e for e in the normal range
    f64::from_bits(((1023 + e) as u64) << 52)
}

#[inline]
fn dl_mul(x: f64, y: f64) -> (f64, f64) {
    let z = x * y;
    (z, x.mul_add(y, -z))
}

#[inline]
fn dl_fast_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    (x, (a - x) + b)
}

fn vector_norm2(v0: f64, v1: f64, max: f64) -> f64 {
    if max.is_infinite() {
        return max;
    }
    if max == 0.0 {
        return max;
    }
    let max_e = frexp_e(max);
    if max_e < -1023 {
        let dm = f64::MIN_POSITIVE;
        return dm * vector_norm2(v0 / dm, v1 / dm, max / dm);
    }
    let scale = ldexp1(-max_e);
    let (mut csum, mut frac1, mut frac2) = (1.0f64, 0.0f64, 0.0f64);
    for &x0 in &[v0, v1] {
        let x = x0 * scale;
        let pr = dl_mul(x, x);
        let sm = dl_fast_sum(csum, pr.0);
        csum = sm.0;
        frac1 += pr.1;
        frac2 += sm.1;
    }
    let mut h = (csum - 1.0 + (frac1 + frac2)).sqrt();
    let pr = dl_mul(-h, h);
    let sm = dl_fast_sum(csum, pr.0);
    csum = sm.0;
    frac1 += pr.1;
    frac2 += sm.1;
    let x = csum - 1.0 + (frac1 + frac2);
    h += x / (2.0 * h);
    h / scale
}

/// CPython's math.hypot(x, y)
#[inline]
fn py_hypot(x: f64, y: f64) -> f64 {
    let ax = x.abs();
    let ay = y.abs();
    let mut max = 0.0f64;
    if ax > max {
        max = ax;
    }
    if ay > max {
        max = ay;
    }
    if max.is_infinite() {
        return max;
    }
    if ax.is_nan() || ay.is_nan() {
        return f64::NAN;
    }
    vector_norm2(ax, ay, max)
}

/// numpy's np.hypot: the C library's
#[inline]
fn c_hypot(x: f64, y: f64) -> f64 {
    x.hypot(y)
}

#[inline]
fn pt_seg(c: (f64, f64), u: (f64, f64), v: (f64, f64)) -> f64 {
    let ux = v.0 - u.0;
    let uy = v.1 - u.1;
    let l2 = ux * ux + uy * uy;
    let t = if l2 == 0.0 {
        0.0
    } else {
        let w = ((c.0 - u.0) * ux + (c.1 - u.1) * uy) / l2;
        // max(0.0, min(1.0, w)) as Python evaluates it
        let m = if 1.0 < w { 1.0 } else { w };
        if m > 0.0 { m } else { 0.0 }
    };
    py_hypot(c.0 - (u.0 + t * ux), c.1 - (u.1 + t * uy))
}

#[inline]
fn cross(o: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

#[inline]
fn pymin(a: f64, b: f64) -> f64 {
    // Python's min(a, b): the first unless the second is smaller
    if b < a { b } else { a }
}

fn seg_seg(p: (f64, f64), q: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let d1 = cross(a, b, p);
    let d2 = cross(a, b, q);
    let d3 = cross(p, q, a);
    let d4 = cross(p, q, b);
    if ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0)) && d1 != 0.0 && d2 != 0.0 && d3 != 0.0 && d4 != 0.0 {
        return 0.0;
    }
    pymin(pymin(pymin(pt_seg(p, a, b), pt_seg(q, a, b)), pt_seg(a, p, q)), pt_seg(b, p, q))
}

#[derive(Clone)]
struct Leg {
    a: (f64, f64),
    b: (f64, f64),
    layer: i32,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
}

struct Piece {
    legs: Vec<Leg>,           // in the piece's own order
    vias: Vec<(f64, f64, f64, f64)>, // (x, y, r, dr)
    balls: Vec<(f64, f64)>,
    bx: Option<(f64, f64, f64, f64)>, // the legs' box
}

struct Store {
    pieces: Vec<Piece>,
    tw2: f64,
    cl: f64,
    h2h: f64,
    d_seg: f64,
    r_home: f64,
    run: i32,
}

fn pmin(a: f64, b: f64) -> f64 {
    // Python's min of two: the first unless the second is smaller
    if b < a { b } else { a }
}
fn pmax(a: f64, b: f64) -> f64 {
    if b > a { b } else { a }
}

fn make_leg(a: (f64, f64), b: (f64, f64), layer: i32) -> Leg {
    Leg { a, b, layer, x0: pmin(a.0, b.0), y0: pmin(a.1, b.1), x1: pmax(a.0, b.0), y1: pmax(a.1, b.1) }
}

impl Store {
    fn hit(&self, pi: usize, qi: usize, same: bool, q_run_as: i32) -> bool {
        let p = &self.pieces[pi];
        let q0 = &self.pieces[qi];
        // (Q's legs on RUN read on layer q_run_as, where one is given: the tie-run test's piece)
        let qlegs_owned: Vec<Leg>;
        let qlegs: &Vec<Leg> = if q_run_as >= 0 && q0.legs.iter().any(|l| l.layer == self.run) {
            qlegs_owned = q0.legs.iter().map(|l| {
                let mut m = l.clone();
                if m.layer == self.run {
                    m.layer = q_run_as;
                }
                m
            }).collect();
            &qlegs_owned
        } else {
            &q0.legs
        };
        let (tw2, cl) = (self.tw2, self.cl);
        let mut shared: Vec<((f64, f64), f64)> = Vec::new();
        for &(cx, cy, r, dr) in &p.vias {
            for &(cx2, cy2, r2, dr2) in &q0.vias {
                let dd = py_hypot(cx - cx2, cy - cy2);
                if same && dd < SHARE_TOL && (r - r2).abs() < 1e-9 && (dr - dr2).abs() < 1e-9 {
                    shared.push(((cx, cy), r + tw2 + cl));
                    continue;
                }
                if dd < dr + dr2 + self.h2h - 1e-6 || (!same && dd < r + r2 + cl - 1e-6) {
                    return true;
                }
            }
        }
        let ds = self.d_seg - 1e-6;
        let dsx = ds + BOX_EPS;
        if !same {
            for lp in &p.legs {
                for lq in qlegs.iter() {
                    if lq.layer != lp.layer {
                        continue;
                    }
                    if lq.x0 - lp.x1 > dsx || lp.x0 - lq.x1 > dsx || lq.y0 - lp.y1 > dsx || lp.y0 - lq.y1 > dsx {
                        continue;
                    }
                    if seg_seg(lp.a, lp.b, lq.a, lq.b) < ds {
                        return true;
                    }
                }
            }
            // (each piece's vias against the other's legs, every layer)
            for (vs, legs, bx) in [(&p.vias, qlegs, &q0.bx), (&q0.vias, &p.legs, &p.bx)] {
                if vs.is_empty() || bx.is_none() {
                    continue;
                }
                let (bx0, by0, bx1, by1) = bx.unwrap();
                for &(cx, cy, r, _d) in vs.iter() {
                    let bar = r + tw2 + cl - 1e-6;
                    let m = bar + BOX_EPS;
                    if cx < bx0 - m || cx > bx1 + m || cy < by0 - m || cy > by1 + m {
                        continue;
                    }
                    for l in legs.iter() {
                        if cx < l.x0 - m || cx > l.x1 + m || cy < l.y0 - m || cy > l.y1 + m {
                            continue;
                        }
                        if pt_seg((cx, cy), l.a, l.b) < bar {
                            return true;
                        }
                    }
                }
            }
            return false;
        }
        let rh = self.r_home;
        let pl: &Vec<Leg> = &p.legs;
        for (xlegs, xballs, ylegs, yv) in [(pl, &p.balls, qlegs, &q0.vias), (qlegs, &q0.balls, pl, &p.vias)] {
            let yvias: Vec<((f64, f64), f64)> = yv.iter().map(|&(cx, cy, r, _d)| ((cx, cy), r + tw2 + cl - 1e-6)).collect();
            for lx in xlegs.iter() {
                let (a, b) = (lx.a, lx.b);
                let (x0, y0, x1, y1) = (lx.x0, lx.y0, lx.x1, lx.y1);
                let near_l: Vec<&Leg> = ylegs.iter().filter(|u| u.layer == lx.layer
                    && !(u.x0 - x1 > dsx || x0 - u.x1 > dsx || u.y0 - y1 > dsx || y0 - u.y1 > dsx)).collect();
                let near_v: Vec<&((f64, f64), f64)> = yvias.iter().filter(|(c, k)| !(c.0 < x0 - k - BOX_EPS
                    || c.0 > x1 + k + BOX_EPS || c.1 < y0 - k - BOX_EPS || c.1 > y1 + k + BOX_EPS)).collect();
                if near_l.is_empty() && near_v.is_empty() {
                    continue;
                }
                let nn = (py_hypot(b.0 - a.0, b.1 - a.1) / 0.02) as i64;
                let n = if nn > 2 { nn } else { 2 };
                let nf = n as f64;
                let mut px: Vec<f64> = Vec::with_capacity(n as usize + 1);
                let mut py: Vec<f64> = Vec::with_capacity(n as usize + 1);
                for i in 0..=n {
                    let ii = i as f64;
                    let x = a.0 + (b.0 - a.0) * ii / nf;
                    let y = a.1 + (b.1 - a.1) * ii / nf;
                    let mut keep = true;
                    for o in xballs.iter() {
                        if c_hypot(x - o.0, y - o.1) < rh {
                            keep = false;
                            break;
                        }
                    }
                    if keep {
                        for (c, k) in shared.iter() {
                            if c_hypot(x - c.0, y - c.1) < *k {
                                keep = false;
                                break;
                            }
                        }
                    }
                    if keep {
                        px.push(x);
                        py.push(y);
                    }
                }
                if px.is_empty() {
                    continue;
                }
                for u in near_l.iter() {
                    let ux = u.b.0 - u.a.0;
                    let uy = u.b.1 - u.a.1;
                    let l2 = ux * ux + uy * uy;
                    for j in 0..px.len() {
                        let t = if l2 == 0.0 {
                            0.0
                        } else {
                            let w = ((px[j] - u.a.0) * ux + (py[j] - u.a.1) * uy) / l2;
                            // np.clip(w, 0, 1)
                            if w < 0.0 { 0.0 } else if w > 1.0 { 1.0 } else { w }
                        };
                        if c_hypot(px[j] - (u.a.0 + t * ux), py[j] - (u.a.1 + t * uy)) < ds {
                            return true;
                        }
                    }
                }
                for (c, k) in near_v.iter() {
                    for j in 0..px.len() {
                        if c_hypot(px[j] - c.0, py[j] - c.1) < *k {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
}


fn make_piece(legs: Vec<Leg>, vias: Vec<(f64, f64, f64, f64)>, balls: Vec<(f64, f64)>) -> Piece {
    let bx = if legs.is_empty() {
        None
    } else {
        // (min over every end's x, as Python's min of the list -- the first smallest)
        let mut xs: Vec<f64> = Vec::new();
        let mut ys: Vec<f64> = Vec::new();
        for g in &legs {
            xs.push(g.a.0);
            xs.push(g.b.0);
            ys.push(g.a.1);
            ys.push(g.b.1);
        }
        let f = |v: &Vec<f64>, mn: bool| v.iter().skip(1).fold(v[0], |m, &x| if mn { pmin(m, x) } else { pmax(m, x) });
        Some((f(&xs, true), f(&ys, true), f(&xs, false), f(&ys, false)))
    };
    Piece { legs, vias, balls, bx }
}

/// one array's pieces at its sizes (joint_escape._sizes'): `run` the layer code of a run on no one layer yet
#[pyclass]
pub struct PrepHits {
    s: Store,
}

#[pymethods]
impl PrepHits {
    #[new]
    fn new(tw: f64, cl: f64, h2h: f64, d_seg: f64, r_home: f64, run: i32) -> Self {
        PrepHits { s: Store { pieces: Vec::new(), tw2: tw / 2.0, cl, h2h, d_seg, r_home, run } }
    }

    /// a piece: legs (n, 4) -- ax, ay, bx, by -- on `layers` (n) by code, vias (m, 4) -- x, y, r, drill r -- and its own
    /// balls (b, 2); its id
    fn add(&mut self, legs: PyReadonlyArray2<f64>, layers: PyReadonlyArray1<i32>, vias: PyReadonlyArray2<f64>,
           balls: PyReadonlyArray2<f64>) -> PyResult<i32> {
        let l = legs.as_array();
        let ly = layers.as_array();
        let v = vias.as_array();
        let b = balls.as_array();
        if l.nrows() != ly.len() || (l.nrows() > 0 && l.ncols() != 4) || (v.nrows() > 0 && v.ncols() != 4)
            || (b.nrows() > 0 && b.ncols() != 2) {
            return Err(pyo3::exceptions::PyValueError::new_err("PrepHits.add: legs (n, 4) with n layers, vias (m, 4), balls (b, 2)"));
        }
        let legs_: Vec<Leg> = (0..l.nrows()).map(|i| make_leg((l[[i, 0]], l[[i, 1]]), (l[[i, 2]], l[[i, 3]]), ly[i]))
            .collect();
        let vias_ = (0..v.nrows()).map(|i| (v[[i, 0]], v[[i, 1]], v[[i, 2]], v[[i, 3]])).collect();
        let balls_ = (0..b.nrows()).map(|i| (b[[i, 0]], b[[i, 1]])).collect();
        self.s.pieces.push(make_piece(legs_, vias_, balls_));
        Ok((self.s.pieces.len() - 1) as i32)
    }

    /// for each pair (ps[i] as P, qs[i] as Q, same[i]), Q's runs read on layer run_as[i] (-1: as they are): 1 where
    /// the two cannot both be laid (joint_escape._hit(P, Q, same, sz))
    fn hits<'py>(&self, py: Python<'py>, ps: PyReadonlyArray1<i32>, qs: PyReadonlyArray1<i32>,
                 same: PyReadonlyArray1<u8>, run_as: PyReadonlyArray1<i32>) -> PyResult<Bound<'py, PyArray1<u8>>> {
        let ps = ps.as_array();
        let qs = qs.as_array();
        let sm = same.as_array();
        let ra = run_as.as_array();
        let n = ps.len();
        if qs.len() != n || sm.len() != n || ra.len() != n {
            return Err(pyo3::exceptions::PyValueError::new_err("PrepHits.hits: four arrays of one length"));
        }
        let np_ = self.s.pieces.len() as i32;
        let mut out: Vec<u8> = Vec::with_capacity(n);
        for i in 0..n {
            if ps[i] < 0 || ps[i] >= np_ || qs[i] < 0 || qs[i] >= np_ {
                return Err(pyo3::exceptions::PyIndexError::new_err("PrepHits.hits: no such piece"));
            }
            out.push(self.s.hit(ps[i] as usize, qs[i] as usize, sm[i] != 0, ra[i]) as u8);
        }
        Ok(out.into_pyarray(py))
    }
}

/// CPython's math.hypot(x, y), as the copper test computes it
#[pyfunction]
pub fn prep_hypot(x: f64, y: f64) -> f64 {
    py_hypot(x, y)
}
