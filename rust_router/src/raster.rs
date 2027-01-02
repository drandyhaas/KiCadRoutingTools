//! A REGION ON THE GRID: which cells' middles lie inside a closed outline, and how far those near it lie from its sides (py_router/obstacle_map.py,
//! `_scanline_inside_rows` and `_banded_edge_distance_rows`): every keep-out, mask opening, cut-out and pour of a board, and its edge, is drawn on each map by these.
//! The same sums in the same order as the numpy they replace, so the same cells and the same distances to the last bit.
//!
//! And what the board's own edge closes, its outline and its cut-outs (`ring_columns`), column by column and not cell by cell: what is nearer to one side than a reach is one
//! piece of a column, and what lies within a closed line is between the places where it crosses the column, two by two. The opening between the halves of a split keyboard is
//! a hundred million cells on the finest grid of a pad's taps, and eight thousand columns.

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use std::collections::HashMap;

/// A side of the outline: x and y of its two ends
type Side = (f64, f64, f64, f64);

fn sides(x1: PyReadonlyArray1<f64>, y1: PyReadonlyArray1<f64>, x2: PyReadonlyArray1<f64>, y2: PyReadonlyArray1<f64>) -> PyResult<Vec<Side>> {
    let (x1, y1, x2, y2) = (x1.as_array(), y1.as_array(), x2.as_array(), y2.as_array());
    if [y1.len(), x2.len(), y2.len()] != [x1.len(); 3] {
        return Err(PyValueError::new_err("the sides' ends are of different numbers"));
    }
    Ok((0..x1.len()).map(|k| (x1[k], y1[k], x2[k], y2[k])).collect())
}

/// A row for each of `py` and a column for each of `px`: whether that place lies inside the outline, by the number of its sides to the right of the place
#[pyfunction]
pub fn inside_rows<'py>(py: Python<'py>, px_axis: PyReadonlyArray1<f64>, py_axis: PyReadonlyArray1<f64>, x1: PyReadonlyArray1<f64>, y1: PyReadonlyArray1<f64>,
                        x2: PyReadonlyArray1<f64>, y2: PyReadonlyArray1<f64>) -> PyResult<Bound<'py, PyArray2<bool>>> {
    let (px, rows, sides) = (px_axis.as_array().to_vec(), py_axis.as_array().to_vec(), sides(x1, y1, x2, y2)?);
    let (wide, rising) = (px.len(), px.windows(2).all(|w| w[0] <= w[1]));
    let (mut out, mut cross) = (vec![false; wide * rows.len()], Vec::new());
    for (j, &y) in rows.iter().enumerate() {
        cross.clear();
        cross.extend(sides.iter().filter(|s| (s.1 > y) != (s.3 > y)).map(|s| (s.2 - s.0) * (y - s.1) / (s.3 - s.1) + s.0));
        if cross.is_empty() {
            continue;
        }
        cross.sort_unstable_by(f64::total_cmp);
        let (row, mut past) = (&mut out[j * wide..(j + 1) * wide], 0);
        for (to, &x) in row.iter_mut().zip(&px) {
            if rising {
                while past < cross.len() && cross[past] <= x {
                    past += 1;
                }
            } else {
                past = cross.partition_point(|&c| c <= x);
            }
            *to = (cross.len() - past) % 2 == 1;
        }
    }
    Ok(Array2::from_shape_vec((rows.len(), wide), out).unwrap().into_pyarray(py))
}

/// ...and how far each place is from the nearest side: right where that is less than `threshold`, else some number no less than it. The places rise along both axes.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn side_distance_rows<'py>(py: Python<'py>, px_axis: PyReadonlyArray1<f64>, py_axis: PyReadonlyArray1<f64>, x1: PyReadonlyArray1<f64>, y1: PyReadonlyArray1<f64>,
                               x2: PyReadonlyArray1<f64>, y2: PyReadonlyArray1<f64>, threshold: f64) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let (px, rows, sides) = (px_axis.as_array().to_vec(), py_axis.as_array().to_vec(), sides(x1, y1, x2, y2)?);
    let wide = px.len();
    let mut out = vec![f64::INFINITY; wide * rows.len()];
    for (ax, ay, bx, by) in sides {
        let (i0, i1) = (px.partition_point(|&v| v < ax.min(bx) - threshold), px.partition_point(|&v| v <= ax.max(bx) + threshold));
        let (j0, j1) = (rows.partition_point(|&v| v < ay.min(by) - threshold), rows.partition_point(|&v| v <= ay.max(by) + threshold));
        let (dx, dy) = (bx - ax, by - ay);
        let l2 = dx * dx + dy * dy;
        for j in j0..j1 {
            let y = rows[j];
            let along = (y - ay) * dy;
            for (to, &x) in out[j * wide + i0..j * wide + i1.max(i0)].iter_mut().zip(&px[i0..]) {
                let (u, v) = if l2 < 1e-10 {
                    (x - ax, y - ay)
                } else {
                    let t = (((x - ax) * dx + along) / l2).clamp(0.0, 1.0);
                    (x - (ax + t * dx), y - (ay + t * dy))
                };
                let d = u * u + v * v;
                if d < *to {
                    *to = d;
                }
            }
        }
    }
    out.iter_mut().for_each(|d| *d = d.sqrt());
    Ok(Array2::from_shape_vec((rows.len(), wide), out).unwrap().into_pyarray(py))
}

/// Which cells of a table of `rows` along x and `columns` along y, each `h` mm wide and the first one's corner at (`x0`, `y0`), have their middle inside an odd number of the closed
/// lines `rings`: the crossings of a row turn it on and off (py_router/ground_ties.py, `_parity`)
#[pyfunction]
pub fn inside_by_turns<'py>(py: Python<'py>, rings: Vec<PyReadonlyArray2<f64>>, x0: f64, y0: f64, h: f64, rows: usize, columns: usize) -> Bound<'py, PyArray2<bool>> {
    let mut on = vec![false; rows * columns];
    let first = |v: f64, from: f64, most: usize| ((v - from) / h - 0.5).ceil().clamp(0.0, most as f64) as usize;
    for ring in &rings {
        let at = ring.as_array();
        for k in 0..at.nrows() {
            let n = (k + 1) % at.nrows();
            let (ax, ay, bx, by) = (at[[k, 0]], at[[k, 1]], at[[n, 0]], at[[n, 1]]);
            for i in first(ax.min(bx), x0, rows)..first(ax.max(bx), x0, rows) {
                let y = ay + (x0 + (i as f64 + 0.5) * h - ax) * (by - ay) / (bx - ax);
                let j = first(y, y0, columns);
                if j < columns {
                    on[i * columns + j] ^= true;
                }
            }
        }
    }
    for row in on.chunks_exact_mut(columns.max(1)) {
        let mut within = false;
        for cell in row {
            within ^= *cell;
            *cell = within;
        }
    }
    Array2::from_shape_vec((rows, columns), on).unwrap().into_pyarray(py)
}

/// The rows of the column at `x` whose cells' middles are nearer to a side than `near` (the first, the last)
fn rows_near(&(ax, ay, bx, by): &Side, x: f64, near: f64, step: f64) -> Option<(i64, i64)> {
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let point = l2 < 1e-10;
    // (the piece's two ends, by the arcs round the side's ends and the line beside it on either hand)
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for (ex, ey) in [(ax, ay), (ax + dx, ay + dy)] {
        let arc = near * near - (x - ex) * (x - ex);
        if arc > 0.0 {
            (low, high) = (low.min(ey - arc.sqrt()), high.max(ey + arc.sqrt()));
        }
    }
    for hand in if point { [].iter() } else { [1.0, -1.0].iter() } {
        let to = near / l2.sqrt();
        let (lx, ly) = (ax + hand * to * dy, ay - hand * to * dx);
        if lx.min(lx + dx) <= x && x <= lx.max(lx + dx) {
            let y = ly + if dx == 0.0 { 0.0 } else { ((x - lx) / dx).clamp(0.0, 1.0) * dy };
            (low, high) = (low.min(y), high.max(y));
        }
    }
    if low > high {
        return None;
    }
    // (whether a cell at either end is in it is asked of its own distance, as a test cell by cell has it)
    let is_near = |row: i64| {
        let y = row as f64 * step;
        let t = if point { 0.0 } else { (((x - ax) * dx + (y - ay) * dy) / l2).clamp(0.0, 1.0) };
        let (u, v) = (x - (ax + t * dx), y - (ay + t * dy));
        (u * u + v * v).sqrt() < near
    };
    let (mut first, mut last) = ((low / step).ceil() as i64, (high / step).floor() as i64);
    while is_near(first - 1) {
        first -= 1;
    }
    while first <= last && !is_near(first) {
        first += 1;
    }
    while is_near(last + 1) {
        last += 1;
    }
    while first <= last && !is_near(last) {
        last -= 1;
    }
    (first <= last).then_some((first, last))
}

/// What closed lines close of a grid of `step` mm, as columns of cells (x, y from, y to), by x and y and in as few as there are: the cells whose middle is nearer to one of
/// them than `near`, and with `fill` 1 those within one, with -1 those within none. Of the `window` (x from, y from, x to, y to) alone; without one of all there is
#[pyfunction]
#[pyo3(signature = (rings, step, near, fill, window=None))]
pub fn ring_columns<'py>(py: Python<'py>, rings: Vec<PyReadonlyArray2<f64>>, step: f64, near: f64, fill: i32, window: Option<(i64, i64, i64, i64)>) -> PyResult<Bound<'py, PyArray2<i32>>> {
    if fill < 0 && window.is_none() {
        return Err(PyValueError::new_err("what lies outside has no end without a window"));
    }
    let (x0, y0, x1, y1) = window.unwrap_or((i64::MIN / 4, i64::MIN / 4, i64::MAX / 4, i64::MAX / 4));
    let (mut shut, mut within): (Vec<(i64, i64, i64)>, Vec<(i64, i64, i64)>) = (vec![], vec![]);
    for ring in &rings {
        let at: Vec<(f64, f64)> = ring.as_array().rows().into_iter().map(|p| (p[0], p[1])).collect();
        if at.len() < 3 {
            continue;
        }
        let mut crossed: Vec<(i64, f64)> = vec![];
        for (k, &(ax, ay)) in at.iter().enumerate() {
            let (bx, by) = at[(k + 1) % at.len()];
            let side = (ax, ay, bx, by);
            let over = |low: f64, high: f64| ((low / step).floor() as i64).max(x0)..=((high / step).ceil() as i64).min(x1);
            if near > 0.0 {
                for i in over(ax.min(bx) - near, ax.max(bx) + near) {
                    shut.extend(rows_near(&side, i as f64 * step, near, step).map(|(a, b)| (i, a, b)));
                }
            }
            if fill != 0 {
                for i in over(ax.min(bx), ax.max(bx)) {
                    let x = i as f64 * step;
                    if (ax > x) != (bx > x) {
                        crossed.push((i, (by - ay) * (x - ax) / (bx - ax) + ay));
                    }
                }
            }
        }
        crossed.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        // (a cell on the line itself is in or out as its row has it, `inside_rows`: a box on the grid has its corners so. {a row: where the line crosses it})
        let mut rows: HashMap<i64, Vec<f64>> = HashMap::new();
        let mut on_the_line = |i: i64, j: i64| {
            let its = rows.entry(j).or_insert_with(|| {
                let y = j as f64 * step;
                let mut its: Vec<f64> = (0..at.len()).map(|k| (at[k], at[(k + 1) % at.len()])).filter(|(a, b)| (a.1 > y) != (b.1 > y))
                    .map(|(a, b)| (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0).collect();
                its.sort_unstable_by(f64::total_cmp);
                its
            });
            (its.len() - its.partition_point(|&c| c <= i as f64 * step)) % 2 == 1
        };
        for p in crossed.chunks_exact(2) {
            let (i, low, high) = (p[0].0, p[0].1 / step, p[1].1 / step);
            let (from, to) = (low.round(), high.round());
            let first = if (low - from).abs() > 1e-6 { low.ceil() as i64 } else { from as i64 + !on_the_line(i, from as i64) as i64 };
            let last = if (high - to).abs() > 1e-6 { high.floor() as i64 } else { to as i64 - !on_the_line(i, to as i64) as i64 };
            within.push((i, first, last));
        }
    }
    if fill > 0 {
        shut.append(&mut within);
    } else if fill < 0 {
        within.retain(|p| p.1 <= p.2);
        within.sort_unstable();
        let mut its = within.into_iter().peekable();
        for i in x0..=x1 {
            let mut from = y0;
            while let Some(&(_, a, b)) = its.peek().filter(|p| p.0 == i) {
                shut.push((i, from, a - 1));
                from = from.max(b + 1);
                its.next();
            }
            shut.push((i, from, y1));
        }
    }
    shut.iter_mut().for_each(|p| *p = (p.0, p.1.max(y0), p.2.min(y1)));
    shut.retain(|p| p.1 <= p.2);
    shut.sort_unstable();
    let mut out: Vec<(i64, i64, i64)> = Vec::with_capacity(shut.len());
    for p in shut {
        match out.last_mut() {
            Some(last) if last.0 == p.0 && p.1 <= last.2 + 1 => last.2 = last.2.max(p.2),
            _ => out.push(p),
        }
    }
    let flat: Vec<i32> = out.iter().flat_map(|p| [p.0 as i32, p.1 as i32, p.2 as i32]).collect();
    Ok(Array2::from_shape_vec((out.len(), 3), flat).unwrap().into_pyarray(py))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(ring_columns, m)?)?;
    m.add_function(wrap_pyfunction!(inside_by_turns, m)?)?;
    m.add_function(wrap_pyfunction!(inside_rows, m)?)?;
    m.add_function(wrap_pyfunction!(side_distance_rows, m)?)?;
    Ok(())
}
