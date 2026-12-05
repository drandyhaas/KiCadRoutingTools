//! The bus step's ends on the ball lattice: ONE LANE'S WAY OUT of an array (awx/lattice_ends.py, route()), ported
//! exactly.
//!
//! Dijkstra over (layer, lattice point) from the lane's ball to the array's edge: a step along a row or column on a
//! layer, the ball's first step on the pads' layer also on the diagonal, a via from the pads' layer to each other
//! layer; a step's price its length, a layer's dearness, the ring's, and what standing there costs (another lane's
//! track or via in the way, a pattern's site another ball wants, a track between two vias); the lane's end priced by
//! the caller's `exit_cost(layer, (i, j))`, asked of each edge point the search reaches, in the order it reaches them.
//!
//! EXACT: every cost is formed from the same operations in the same order as the Python, so the same doubles; the heap
//! orders entries as Python's tuples (d, layer, (i, j)) do, the steps are tried in the Python's order and a point's
//! way is replaced only by a strictly cheaper one, so the same points are settled in the same order and the same path
//! comes back. The array's live state -- each layer's tracks, the vias, the kept supply sites -- is read off the
//! Python's own dicts at each call, so nothing here can fall out of step with it.

use numpy::{PyReadonlyArray1, PyReadwriteArray1};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyString};
use rustc_hash::FxHashMap;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

const ORTH: [(i32, i32); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
const DIAG: [(i32, i32); 4] = [(1, 1), (1, -1), (-1, 1), (-1, -1)];
/// a cut step's bit in a point's mask: the step (DIR8[k]) out of that point does not clear a pad (Array.cut)
const DIR8: [(i32, i32); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];

#[derive(Clone, Copy)]
struct Entry {
    d: f64,
    li: usize,
    i: i32,
    j: i32,
}

impl PartialEq for Entry {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Entry {
    // reversed: BinaryHeap is a max-heap, the search pops the least (d, layer, (i, j)) as Python's heapq does
    fn cmp(&self, o: &Self) -> Ordering {
        o.d.partial_cmp(&self.d)
            .unwrap_or(Ordering::Equal)
            .then_with(|| o.li.cmp(&self.li))
            .then_with(|| o.i.cmp(&self.i))
            .then_with(|| o.j.cmp(&self.j))
    }
}

/// what a lane makes of another owner's copper: hard (in its way, no going through), soft (a price to go through)
#[derive(Clone, Copy)]
struct Owner {
    leg: bool,
    hard: bool,
    soft: f64,
}

struct Grid {
    ni: i32,
    nj: i32,
}

impl Grid {
    #[inline]
    fn at(&self, i: i32, j: i32) -> Option<usize> {
        if 0 <= i && i < self.ni && 0 <= j && j < self.nj {
            Some((i * self.nj + j) as usize)
        } else {
            None
        }
    }
}

fn point(k: &Bound<'_, PyAny>, g: &Grid) -> PyResult<usize> {
    let (i, j): (i32, i32) = k.extract()?;
    g.at(i, j).ok_or_else(|| PyValueError::new_err(format!("lattice_route: a point off the lattice: ({i}, {j})")))
}

/// One lane's cheapest way out of the array (lattice_ends.route): None, or (its cost, its points [(layer index, i, j)],
/// its via (i, j) or None, its exit (layer index, i, j)). `lay` the route's layers (the pads' first), `layers` every
/// layer (a via's tests read them in this order). `free` / `cut`: layer -> the array's fixed points a track may stand
/// on (u8 a point) / the steps out of a point that do not clear a pad (a bit of DIR8 a point); `pat`: the flat index of
/// the ball a point is the pattern's site of, else -1. `vcache`: this net's via sites, 0 not yet asked, 1 a via may
/// stand there, 2 not -- filled here from `valid(point, net)`. `occ`, `vias`, `matched`: the array's live dicts.
#[pyfunction]
#[pyo3(signature = (ni, nj, ball, lay, layers, free, cut, pat, vcache, valid, net, occ, vias, matched, forbid, keep,
                    leg, push, tight, vnear, step, dear, ring, soft_c, rip, sitec, via_c, inpad, pat_c, pat_site,
                    via_beside, exit_cost))]
#[allow(clippy::too_many_arguments)]
pub fn lattice_route<'py>(
    py: Python<'py>,
    ni: i32,
    nj: i32,
    ball: (i32, i32),
    lay: Vec<String>,
    layers: Vec<String>,
    free: &Bound<'py, PyDict>,
    cut: &Bound<'py, PyDict>,
    pat: PyReadonlyArray1<'py, i32>,
    mut vcache: PyReadwriteArray1<'py, u8>,
    valid: &Bound<'py, PyAny>,
    net: i64,
    occ: &Bound<'py, PyDict>,
    vias: &Bound<'py, PyDict>,
    matched: &Bound<'py, PyDict>,
    forbid: &Bound<'py, PyAny>,
    keep: &Bound<'py, PyAny>,
    leg: &str,
    push: bool,
    tight: bool,
    vnear: Vec<(i32, i32)>,
    step: f64,
    dear: Vec<f64>,
    ring: f64,
    soft_c: f64,
    rip: f64,
    sitec: f64,
    via_c: f64,
    inpad: f64,
    pat_c: f64,
    pat_site: (i32, i32),
    via_beside: bool,
    exit_cost: &Bound<'py, PyAny>,
) -> PyResult<Option<(f64, Vec<(usize, i32, i32)>, Option<(i32, i32)>, (usize, i32, i32))>> {
    let g = Grid { ni, nj };
    let ncell = (ni * nj) as usize;
    let nl = lay.len();
    let pat = pat.as_slice()?;
    let vc = vcache.as_slice_mut()?;
    if pat.len() != ncell || vc.len() != ncell {
        return Err(PyValueError::new_err("lattice_route: pat / vcache not the lattice's size"));
    }
    // ---- the owners: what each is to this lane (hard, soft -- lattice_ends.route's hard() and soft())
    let bus = !leg.starts_with('#');
    let mut keep_s: Vec<String> = Vec::new();
    for k in keep.try_iter()? {
        keep_s.push(k?.extract::<String>()?);
    }
    let mut owners: Vec<Owner> = Vec::new();
    let mut ids: FxHashMap<String, i32> = FxHashMap::default();
    let mut own_id = |v: &Bound<'py, PyAny>| -> PyResult<i32> {
        let cow = v.downcast::<PyString>()?.to_cow()?;
        let s: &str = cow.as_ref();
        if let Some(&id) = ids.get(s) {
            return Ok(id);
        }
        let is_leg = s == leg;
        let other = s.starts_with('#');
        let hard = !is_leg && (keep_s.iter().any(|k| k == s) || !(bus && (push || other)));
        let soft = if !bus || is_leg {
            0.0
        } else if other {
            1.0
        } else if push {
            rip / soft_c
        } else {
            0.0
        };
        let id = owners.len() as i32;
        owners.push(Owner { leg: is_leg, hard, soft });
        ids.insert(s.to_owned(), id);
        Ok(id)
    };
    // ---- the live state, read off the dicts: a track's owner a layer, a via's, the kept sites
    let mut lname: Vec<String> = layers.clone();
    for l in &lay {
        if !lname.contains(l) {
            lname.push(l.clone());
        }
    }
    let lidx = |n: &str| lname.iter().position(|x| x == n).unwrap();
    let mut occ_a: Vec<Vec<i32>> = vec![vec![-1; ncell]; lname.len()];
    for (k, l) in lname.iter().enumerate() {
        if let Some(d) = occ.get_item(l)? {
            for (p, v) in d.downcast::<PyDict>()?.iter() {
                occ_a[k][point(&p, &g)?] = own_id(&v)?;
            }
        }
    }
    let mut via_a: Vec<i32> = vec![-1; ncell];
    for (p, v) in vias.iter() {
        via_a[point(&p, &g)?] = own_id(&v)?;
    }
    let mut mat_a: Vec<bool> = vec![false; ncell];
    for (p, _v) in matched.iter() {
        mat_a[point(&p, &g)?] = true;
    }
    let mut forb: Vec<bool> = vec![false; ncell];
    for p in forbid.try_iter()? {
        let (i, j): (i32, i32) = p?.extract()?;
        if let Some(f) = g.at(i, j) {
            forb[f] = true; // (a point off the lattice is never asked)
        }
    }
    // ---- the fixed facts of the route's layers
    let mut free_l: Vec<PyReadonlyArray1<'py, u8>> = Vec::with_capacity(nl);
    let mut cut_l: Vec<PyReadonlyArray1<'py, u8>> = Vec::with_capacity(nl);
    for l in &lay {
        free_l.push(
            free.get_item(l)?
                .ok_or_else(|| PyValueError::new_err(format!("lattice_route: no free points for {l}")))?
                .extract()?,
        );
        cut_l.push(
            cut.get_item(l)?
                .ok_or_else(|| PyValueError::new_err(format!("lattice_route: no cut steps for {l}")))?
                .extract()?,
        );
    }
    let free_s: Vec<&[u8]> = free_l.iter().map(|a| a.as_slice()).collect::<Result<_, _>>()?;
    let cut_s: Vec<&[u8]> = cut_l.iter().map(|a| a.as_slice()).collect::<Result<_, _>>()?;
    let lay_k: Vec<usize> = lay.iter().map(|l| lidx(l)).collect();
    let all_k: Vec<usize> = layers.iter().map(|l| lidx(l)).collect();
    let lay_py: Vec<Bound<'py, PyString>> = lay.iter().map(|l| PyString::new(py, l)).collect();
    let fball = g.at(ball.0, ball.1).ok_or_else(|| PyValueError::new_err("lattice_route: the ball off the lattice"))?;

    let ow = |id: i32| -> Option<&Owner> { if id < 0 { None } else { Some(&owners[id as usize]) } };
    let hard = |id: i32| ow(id).map_or(false, |o| o.hard);
    let soft = |id: i32| ow(id).map_or(0.0, |o| o.soft);
    let not_leg = |id: i32| ow(id).map_or(false, |o| !o.leg);
    let via_at_cell = |i: i32, j: i32| g.at(i, j).map_or(-1, |f| via_a[f]);
    let mat_at = |i: i32, j: i32| g.at(i, j).map_or(false, |f| mat_a[f]);
    let occ_at = |k: usize, i: i32, j: i32| g.at(i, j).map_or(-1, |f| occ_a[k][f]);

    // (None where a track of this lane cannot stand on m of the route's layer li; else what standing there costs more)
    let cell = |li: usize, mi: i32, mj: i32, f: usize| -> Option<f64> {
        if forb[f] || free_s[li][f] == 0 {
            return None;
        }
        let (o, v) = (occ_a[lay_k[li]][f], via_a[f]);
        let mut x = if o < 0 && v < 0 {
            0.0
        } else if hard(o) || hard(v) {
            return None;
        } else {
            soft_c * (soft(o) + soft(v))
        };
        if pat[f] >= 0 && pat[f] != fball as i32 {
            x += sitec;
        }
        if tight {
            for ((a1, b1), (a2, b2)) in [((mi + 1, mj), (mi - 1, mj)), ((mi, mj + 1), (mi, mj - 1))] {
                let w1 = via_at_cell(a1, b1);
                if !((w1 >= 0 && not_leg(w1)) || mat_at(a1, b1)) {
                    continue;
                }
                let w2 = via_at_cell(a2, b2);
                let v2 = (w2 >= 0 && not_leg(w2)) || mat_at(a2, b2);
                if v2 {
                    if hard(w1) && hard(w2) {
                        return None;
                    }
                    let m1 = if mat_at(a1, b1) { 1.0 } else { 0.0 };
                    let m2 = if mat_at(a2, b2) { 1.0 } else { 0.0 };
                    x += soft_c * (soft(w1) + soft(w2) + m1 + m2) + 0.0;
                    if (hard(w1) && !(mat_at(a2, b2) || soft(w2) != 0.0))
                        || (hard(w2) && !(mat_at(a1, b1) || soft(w1) != 0.0))
                    {
                        return None;
                    }
                }
            }
        }
        Some(x)
    };

    let mut dist: Vec<f64> = vec![1e18; nl * ncell];
    let mut prev: Vec<i64> = vec![-1; nl * ncell];
    let mut hq: BinaryHeap<Entry> = BinaryHeap::new();
    dist[fball] = 0.0;
    hq.push(Entry { d: 0.0, li: 0, i: ball.0, j: ball.1 });
    let mut best: Option<(f64, usize, i32, i32)> = None;
    let (ni1, nj1) = (ni - 1, nj - 1);
    while let Some(Entry { d, li, i, j }) = hq.pop() {
        let f = (i * nj + j) as usize;
        if d > dist[li * ncell + f] + 1e-12 {
            continue;
        }
        if let Some(b) = best {
            if d >= b.0 {
                break;
            }
        }
        if i == 0 || i == ni1 || j == 0 || j == nj1 {
            let c = d + exit_cost.call1((&lay_py[li], (i, j)))?.extract::<f64>()?;
            if best.map_or(true, |b| c < b.0) {
                best = Some((c, li, i, j));
            }
            continue;
        }
        let base = step + dear[li];
        let mut steps: Vec<(usize, i32, i32, f64)> = ORTH.iter().map(|&(a, c)| (li, i + a, j + c, base)).collect();
        if ring != 0.0 {
            let dp = i.min(ni1 - i).min(j).min(nj1 - j);
            if dp <= 1 {
                for s in steps.iter_mut() {
                    let dm = s.1.min(ni1 - s.1).min(s.2).min(nj1 - s.2);
                    s.3 += if dm == dp { ring } else { 0.0 };
                }
            }
        }
        if li == 0 && (i, j) == ball {
            for &(a, c) in DIAG.iter() {
                steps.push((0, i + a, j + c, step * 1.4));
            }
        }
        for (lj, mi, mj, w0) in steps {
            let mf = match g.at(mi, mj) {
                Some(x) => x,
                None => continue,
            };
            let k = DIR8.iter().position(|&dd| dd == (mi - i, mj - j)).unwrap();
            if cut_s[lj][f] & (1u8 << k) != 0 {
                continue;
            }
            let cx = match cell(lj, mi, mj, mf) {
                Some(x) => x,
                None => continue,
            };
            let w = w0 + cx;
            let s = lj * ncell + mf;
            if d + w < dist[s] {
                dist[s] = d + w;
                prev[s] = (li * ncell + f) as i64;
                hq.push(Entry { d: d + w, li: lj, i: mi, j: mj });
            }
        }
        if li == 0 {
            // ---- the lane's via here: None where it cannot stand on p; else what it costs more
            let vx: Option<f64> = (|| {
                if forb[f] {
                    return Ok::<Option<f64>, PyErr>(None);
                }
                if vc[f] == 0 {
                    vc[f] = if valid.call1(((i, j), net))?.is_truthy()? { 1 } else { 2 };
                }
                if vc[f] != 1 || hard(via_a[f]) {
                    return Ok(None);
                }
                let mut x = soft_c * soft(via_a[f]);
                for &k in &all_k {
                    let o = occ_a[k][f];
                    if hard(o) {
                        return Ok(None);
                    }
                    x += soft_c * soft(o);
                }
                for &(a, c) in &vnear {
                    let w = via_at_cell(i + a, j + c);
                    if hard(w) {
                        return Ok(None);
                    }
                    x += soft_c * (soft(w) + if mat_at(i + a, j + c) { 1.0 } else { 0.0 });
                }
                if tight {
                    for &(a, c) in ORTH.iter() {
                        let (bi, bj) = (i + a, j + c);
                        let (fi, fj) = (i + 2 * a, j + 2 * c);
                        let squeezed = via_beside && (via_at_cell(fi, fj) >= 0 || mat_at(fi, fj));
                        for &k in &all_k {
                            let o = occ_at(k, bi, bj);
                            if hard(o) && (squeezed || !via_beside) {
                                return Ok(None);
                            }
                            x += soft_c * (soft(o) + if hard(o) { 1.0 } else { 0.0 });
                        }
                    }
                }
                Ok(Some(x))
            })()?;
            if let Some(vx) = vx {
                let w = via_c + (if (i, j) == ball { inpad } else { 0.0 }) + vx
                    + (if pat_c != 0.0 && (i, j) != pat_site { pat_c } else { 0.0 });
                for lj in 1..nl {
                    let s = lj * ncell + f;
                    if d + w < dist[s] {
                        dist[s] = d + w;
                        prev[s] = f as i64; // (from layer 0 at this point)
                        hq.push(Entry { d: d + w, li: lj, i, j });
                    }
                }
            }
        }
    }
    let (cost, bl, bi, bj) = match best {
        None => return Ok(None),
        Some(b) => b,
    };
    let mut pts: Vec<(usize, i32, i32)> = Vec::new();
    let mut k: i64 = (bl * ncell + (bi * nj + bj) as usize) as i64;
    while k >= 0 {
        let (kl, kf) = ((k as usize) / ncell, (k as usize) % ncell);
        pts.push((kl, (kf as i32) / nj, (kf as i32) % nj));
        k = prev[k as usize];
    }
    pts.reverse();
    let via = pts.windows(2).find(|w| w[0].0 != w[1].0).map(|w| (w[1].1, w[1].2));
    Ok(Some((cost, pts, via, (bl, bi, bj))))
}
