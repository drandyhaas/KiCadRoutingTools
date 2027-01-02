//! A REGION ON THE GRID: which cells' middles lie inside a closed outline, and how far those near it lie from its sides (py_router/obstacle_map.py,
//! `_scanline_inside_rows` and `_banded_edge_distance_rows`): every keep-out, mask opening, cut-out and pour of a board, and its edge, is drawn on each map by these.
//! The same sums in the same order as the numpy they replace, so the same cells and the same distances to the last bit.

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArray1};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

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

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(inside_rows, m)?)?;
    m.add_function(wrap_pyfunction!(side_distance_rows, m)?)?;
    Ok(())
}
