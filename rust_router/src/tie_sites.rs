//! WHERE A TIE OF THE GROUND MAY STAND (py_router/ground_ties.py, `Ground.sites`): a place in each four of the cells where its fill lies deep enough on two layers, asked of the
//! router's own map of places for a via.

use numpy::PyReadonlyArray2;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::obstacle_map::GridObstacleMap;

/// One of them: x, y, the cell it stands for, which of the layers it joins, and the number of its cell on each (copper_ways.rs)
type Site = (f64, f64, i64, i64, Vec<usize>, Vec<u32>);

/// Of the cells of `part` (i from, i to, j from, j to) of tables a layer: those that are `deep` on two layers and more and hang (`hung`) on one where they are deep, of each square of four
/// the first where a via may stand, the cells with both numbers even before the others. Cell (i, j) stands for the point of the grid of `step` mm (`inverse`: 1 / `step`, as the
/// grid has it) nearest to its middle, `cell` mm wide as it is, from (`x0`, `y0`) on. A via may stand where the map's cells round the point are open, inside `bounds`, and where
/// `also`, if it is given, says so too. The cells are numbered as those of the part `whole` of the board are, each table being the one of layer `layers` there
#[pyfunction]
#[pyo3(signature = (map, deep, hung, layers, part, whole, x0, y0, cell, step, inverse, bounds=None, also=None))]
#[allow(clippy::too_many_arguments)]
pub fn tie_sites(map: PyRef<GridObstacleMap>, deep: Vec<PyReadonlyArray2<bool>>, hung: Vec<PyReadonlyArray2<bool>>, layers: Vec<usize>, part: (usize, usize, usize, usize),
                 whole: (usize, usize, usize, usize), x0: f64, y0: f64, cell: f64, step: f64, inverse: f64, bounds: Option<(f64, f64, f64, f64)>, also: Option<Bound<'_, PyAny>>) -> PyResult<Vec<Site>> {
    let (deep, hung): (Vec<_>, Vec<_>) = (deep.iter().map(|a| a.as_array()).collect(), hung.iter().map(|a| a.as_array()).collect());
    let (i0, i1, j0, j1) = part;
    if deep.len() != hung.len() || deep.len() != layers.len() || whole.0 > i0 || whole.2 > j0 || deep.iter().chain(&hung).any(|a| a.nrows() < i1 || a.ncols() < j1) {
        return Err(PyValueError::new_err("the layers' tables are not of one size"));
    }
    let (i1, j1) = (i1.max(i0), j1.max(j0));
    let wide = (j1 + 1) / 2 - j0 / 2 + 1;
    let (mut out, mut taken) = (vec![], vec![false; ((i1 + 1) / 2 - i0 / 2 + 1) * wide]);
    let point = |from: f64, k: usize| ((from + (k as f64 + 0.5) * cell) / step).round_ties_even() * step;
    for odd in 0..3 {
        for i in i0..i1 {
            let x = point(x0, i);
            for j in j0..j1 {
                let square = (i / 2 - i0 / 2) * wide + j / 2 - j0 / 2;
                if i % 2 + j % 2 != odd || taken[square] {
                    continue;
                }
                let on: Vec<usize> = (0..deep.len()).filter(|&l| deep[l][[i, j]]).collect();
                if on.len() < 2 || !on.iter().any(|&l| hung[l][[i, j]]) {
                    continue;
                }
                let y = point(y0, j);
                if bounds.is_some_and(|b| !(b.0 <= x && x <= b.2 && b.1 <= y && y <= b.3)) {
                    continue;
                }
                // (the cells round the point, one, two or four)
                let round = |v: f64| [(v * inverse + 1e-6).floor() as i32, (v * inverse - 1e-6).ceil() as i32];
                if round(x).iter().any(|&a| round(y).iter().any(|&b| map.is_via_blocked(a, b))) {
                    continue;
                }
                if let Some(ask) = &also {
                    if !ask.call1((x, y))?.is_truthy()? {
                        continue;
                    }
                }
                taken[square] = true;
                let number = |l: usize| ((layers[l] * (whole.1 - whole.0) + i - whole.0) * (whole.3 - whole.2) + j - whole.2) as u32;
                let numbers = on.iter().map(|&l| number(l)).collect();
                out.push((x, y, i as i64, j as i64, on, numbers));
            }
        }
    }
    Ok(out)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(tie_sites, m)?)
}
