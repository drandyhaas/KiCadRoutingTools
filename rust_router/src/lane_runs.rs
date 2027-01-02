//! The lanes of a part's lattice past its boundary (awx/lattice_qfn.py): each runs from its exit round the boundary to where it is headed, some mm of it on. Which two
//! of them cross on one layer, and where the room in front of the part cannot hold them all -- what a lane's exit is priced by, asked of every edge point for every
//! lane that is laid. The same operations in the same order as the numpy they stand for, so the same answers.

use numpy::{IntoPyArray, PyArray1, PyArray2, PyArrayMethods, PyReadonlyArray1};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

/// Python's and numpy's a % p for a p above zero (the C library's `fmod` gives the same, slowly, for what is within two times round)
#[inline]
fn wrapped(a: f64, p: f64) -> f64 {
    if a >= 0.0 {
        return if a < p { a } else if a < 2.0 * p { a - p } else { a % p };
    }
    let m = if a > -p { a } else if a > -2.0 * p { a + p } else { a % p };
    if m < 0.0 { m + p } else { 0.0 }
}

/// Which of the runs a (a row's) cross which of the runs b (a column's) on one layer, P mm round the boundary: `s` the exits, `d` the mm on round it, with their
/// sign, `r` how far past the boundary each ends, `lane` a lane's pitch, `tie` what is no distance. They leave in one order and arrive in the other (o), or their
/// stretches interleave (i): with both they cross; with o alone one lies in the other, and the outer has to end a lane deeper; with i alone one overtakes the other,
/// and has to pass it a lane deep.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn runs_cross<'py>(py: Python<'py>, p: f64, sa: PyReadonlyArray1<f64>, da: PyReadonlyArray1<f64>, ra: PyReadonlyArray1<f64>, sb: PyReadonlyArray1<f64>,
                       db: PyReadonlyArray1<f64>, rb: PyReadonlyArray1<f64>, lane: f64, tie: f64) -> PyResult<Bound<'py, PyArray2<bool>>> {
    let (sa, da, ra, sb, db, rb) = (sa.as_array(), da.as_array(), ra.as_array(), sb.as_array(), db.as_array(), rb.as_array());
    let (n, m) = (sa.len(), sb.len());
    if [da.len(), ra.len()] != [n; 2] || [db.len(), rb.len()] != [m; 2] || !(p > 0.0) {
        return Err(PyValueError::new_err("the runs' exits, lengths and ends are of different numbers"));
    }
    let inside = |x: f64, lo: f64, ln: f64| {
        let u = wrapped(x - lo, p);
        u > tie && u < ln - tie
    };
    let ends = |s: f64, d: f64| (wrapped(s.min(s + d), p), d.abs(), wrapped(s + d, p));
    let b: Vec<_> = (0..m).map(|j| { let (l, w, e) = ends(sb[j], db[j]); (sb[j], db[j], rb[j], l, w, e, wrapped(l + w, p)) }).collect();
    let mut out = Vec::with_capacity(n * m);
    for k in 0..n {
        let (s, d, r, (la, na, ea)) = (sa[k], da[k], ra[k], ends(sa[k], da[k]));
        let la1 = wrapped(la + na, p);
        for &(s2, d2, r2, lb, nb, _e, lb1) in &b {
            let (dl, dd) = (wrapped(s - s2, p), d - d2);
            let o = dd < -dl - tie || dd > p - dl + tie;
            let i = (inside(lb, la, na) ^ inside(lb1, la, na)) | (inside(la, lb, nb) ^ inside(la1, lb, nb));
            out.push(match (o, i) {
                (true, true) => true,
                (true, false) => !(if na >= nb { r >= r2 + lane } else { r2 >= r + lane }),
                (false, true) => !(if inside(ea, lb, nb) { r >= lane } else { r2 >= lane }),
                (false, false) => false,
            });
        }
    }
    out.into_pyarray(py).reshape([n, m])
}

/// The place of each of V in the sorted S: before those equal to it, or (`after`) behind them
#[inline]
fn place(s: &[f64], v: f64, after: bool) -> usize {
    s.partition_point(|&x| if after { x <= v } else { x < v })
}

/// Of each run of `of` (s, d) on a layer: whether the room in front of the part does not hold it -- at some edge point that it passes the runs `on` the layer and it are
/// more than the `room` there. `s`: the edge points' places round the boundary, in order, `room` in that order; `among`: those of `of` are `on` the layer themselves.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn runs_over<'py>(py: Python<'py>, p: f64, tie: f64, s: PyReadonlyArray1<f64>, room: PyReadonlyArray1<f64>, on: Vec<(f64, f64)>, of_s: PyReadonlyArray1<f64>,
                      of_d: PyReadonlyArray1<f64>, among: bool) -> PyResult<Bound<'py, PyArray1<bool>>> {
    let (s, room, of_s, of_d) = (s.as_slice()?, room.as_slice()?, of_s.as_array(), of_d.as_array());
    let n = s.len();
    if room.len() != n || of_s.len() != of_d.len() || !(p > 0.0) {
        return Err(PyValueError::new_err("not a room for each edge point, or not a length for each run"));
    }
    // (a run's stretch: its first point, the one past its last, and whether it passes the boundary's start)
    let stretch = |s0: f64, d: f64| {
        let (a, b) = if d > 0.0 { (s0, s0 + d) } else { (s0 + d, s0) };
        let (a, b) = (wrapped(a, p), wrapped(b, p));
        (place(s, a, false), place(s, b, true), a > b)
    };
    let mut more = vec![0i32; n + 1];
    for (s0, d) in on {
        if d.abs() <= tie {
            continue;
        }
        let (i, j, past) = stretch(s0, d);
        more[i] += 1;
        more[j] -= 1;
        if past {
            more[n] -= 1;
            more[0] += 1;
        }
    }
    let (mut there, mut short) = (if among { 0 } else { 1 }, Vec::with_capacity(n + 1));
    short.push(0i32);
    for k in 0..n {
        there += more[k];
        short.push(short[k] + (there as f64 > room[k] + 1e-9) as i32);
    }
    Ok(of_s.iter().zip(of_d.iter()).map(|(&s0, &d)| {
        if d.abs() <= tie {
            return false;
        }
        let (i, j, past) = stretch(s0, d);
        (if past { short[n] - short[i] + short[j] } else { short[j] - short[i] }) > 0
    }).collect::<Vec<_>>().into_pyarray(py))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(runs_cross, m)?)?;
    m.add_function(wrap_pyfunction!(runs_over, m)?)?;
    Ok(())
}
