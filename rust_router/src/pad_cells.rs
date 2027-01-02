//! The cells of the grid that a pad keeps a track's or a via's middle off (py_router/routing_utils.py, `pad_blocked_cells_array`), as columns of them about the
//! pad's own cell. The same operations in the same order as the numpy they stand for, so the same cells.

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray2};
use pyo3::prelude::*;

/// what two distances may differ by and count as one (routing_utils.GRID_TIE_EPS)
const TIE: f64 = 1e-6;

/// (x, y from, y to) of each column of cells that a pad shuts: the rectangle of the half sides `half` with corners of `radius`, turned by `turn` degrees, whose middle
/// stands `off` from the middle of its cell. A cell is shut where its middle is nearer than `margin` to it, `corner` more at its corners; and, for the `steps`
/// ((1, 0), (0, 1) ..) that a search takes on their two end cells alone, where one of them passes a corner nearer than that: of its ends the one nearer the pad, both
/// where they are as near. Along a flat side the two ends are enough, for the distance changes evenly from one to the other. Round a corner they are not: of two points
/// that stand R = margin + radius from the corner's centre, L apart, the middle stands at sqrt(R * R - L * L / 4): with R = 0.25 mm and L from corner to corner of a
/// cell 0.0102 mm nearer than its ends on a 0.1 mm grid, 0.0025 on 0.05. A via takes no step: what stands on its cell is as near as the cell.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn pad_columns<'py>(py: Python<'py>, half: (f64, f64), margin: f64, grid: f64, radius: f64, corner: f64, off: (f64, f64), turn: f64, steps: Vec<(usize, i32)>)
                        -> Bound<'py, PyArray2<i32>> {
    let (hw, hh) = half;
    let turned = turn.abs() > 1e-9 && (turn.abs() - 180.0).abs() > 1e-9;
    let (c, s) = if turned { (turn.to_radians().cos(), turn.to_radians().sin()) } else { (1.0, 0.0) };
    let (ex, ey) = if turned { ((hw * c).abs() + (hh * s).abs(), (hw * s).abs() + (hh * c).abs()) } else { (hw, hh) };
    // (a cell more, so that the box still holds the disc once it is shifted by less than half a cell)
    let reach = |e: f64| ((e + margin + corner) / grid).ceil() as i64 + 1;
    let (nx, ny) = (reach(ex), reach(ey));
    let (near, near_corner) = (margin * margin, (margin + corner) * (margin + corner));
    let edge = if radius == 0.0 { grid / 2.0 } else { 0.0 };
    let (cw, ch) = (hw - radius - edge, hh - radius - edge);
    let (iw, ih) = (hw - radius, hh - radius);
    // a margin of nothing shuts the cells at the corners alone: those columns and rows are asked, not the pad (a shield drawn as one pad has millions)
    let corners_alone = margin == 0.0 && !turned && steps.is_empty();
    let line = |n: i64, off: f64, c: f64| -> Vec<(i32, f64)> {
        (-n..=n).map(|k| (k as i32, k as f64 * grid - off)).filter(|&(_k, v)| !corners_alone || v.abs() > c).collect()
    };
    let (xs, ys) = (line(nx, off.0, cw), line(ny, off.1, ch));
    let (n0, n1) = (xs.len(), ys.len());
    // a cell's middle in the pad's own frame, how far off the pad it is, squared, and whether it is shut
    let cell = |gx: f64, gy: f64| {
        let (x, y) = if turned { (gx * c + gy * s, -gx * s + gy * c) } else { (gx, gy) };
        let (ax, ay) = (x.abs(), y.abs());
        let off2 = if radius > 0.0 && ax > iw && ay > ih {
            let (dx, dy) = (ax - iw, ay - ih);
            let d = (dx * dx + dy * dy).sqrt() - radius;
            if d > 0.0 { d * d } else { 0.0 }
        } else {
            let (dx, dy) = (x - (-hw).max(x.min(hw)), y - (-hh).max(y.min(hh)));
            dx * dx + dy * dy
        };
        (x, y, off2, off2 < if ax > cw && ay > ch { near_corner } else { near })
    };
    let mut out: Vec<i32> = Vec::new();
    let mut column = |i: usize, shut: &dyn Fn(usize) -> bool| {
        let mut last = None;
        for j in (0..n1).filter(|&j| shut(j)) {
            let y = ys[j].0;
            if last == Some(y - 1) {
                *out.last_mut().unwrap() = y;
            } else {
                out.extend([xs[i].0, y, y]);
            }
            last = Some(y);
        }
    };
    if steps.is_empty() || n0 < 2 || n1 < 2 {
        for (i, &(_i, gx)) in xs.iter().enumerate() {
            column(i, &|j| cell(gx, ys[j].1).3);
        }
    } else {
        let mut its: Vec<_> = xs.iter().flat_map(|&(_i, gx)| ys.iter().map(move |&(_j, gy)| (gx, gy))).map(|(gx, gy)| cell(gx, gy)).collect();
        let far = |a: usize, b: usize| (its[b].0 - its[a].0).hypot(its[b].1 - its[a].1);
        let most = margin + far(0, n1).max(far(0, 1));
        let asked: Vec<bool> = its.iter().map(|q| !q.3 && q.2.sqrt() < most).collect();
        let mut more = vec![];
        for (di, dj) in steps {
            for i in 0..n0.saturating_sub(di) {
                for j in (-dj).max(0) as usize..n1 - dj.max(0) as usize {
                    let (a, b) = (i * n1 + j, (i + di) * n1 + (j as i64 + dj as i64) as usize);
                    if !(asked[a] && asked[b]) {
                        continue;
                    }
                    let ((ax, ay, da, _), (bx, by, db, _)) = (its[a], its[b]);
                    let (dx, dy, da, db) = (bx - ax, by - ay, da.sqrt(), db.sqrt());
                    let mut got = f64::INFINITY;
                    for (qx, qy) in [(iw, ih), (iw, -ih), (-iw, ih), (-iw, -ih)] {
                        let u = (((qx - ax) * dx + (qy - ay) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
                        got = got.min((ax + u * dx - qx).hypot(ay + u * dy - qy));
                    }
                    // (or from side to side of a pad thinner than the step is long)
                    let through = ax.abs().max(bx.abs()) <= iw && ay * by < 0.0 || ay.abs().max(by.abs()) <= ih && ax * bx < 0.0;
                    if through || got - radius < margin - TIE {
                        if da <= db + TIE {
                            more.push(a);
                        }
                        if db <= da + TIE {
                            more.push(b);
                        }
                    }
                }
            }
        }
        more.into_iter().for_each(|k| its[k].3 = true);
        (0..n0).for_each(|i| column(i, &|j| its[i * n1 + j].3));
    }
    Array2::from_shape_vec((out.len() / 3, 3), out).unwrap().into_pyarray(py)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(pad_columns, m)?)?;
    Ok(())
}
