//! One ball's way out of a ball array under its pads (py_router/bga_fanout/underpad.py, `astar`): a search over the cells of the array's lattice, a layer each, from
//! the ball to the first cell outside the array, or to one cell there. The same states in the same order at the same costs as the Python it stands for: the sums are
//! formed in the same order, and two states of one cost are taken by their number, column, row and layer.

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyDict;
use rustc_hash::{FxHashMap, FxHashSet};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// the steps in the order they are tried, those along the rows and columns first: cheaper, so that a way stays straight
const STEPS: [(i32, i32, f64); 8] =
    [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.6), (-1, 1, 1.6), (1, -1, 1.6), (1, 1, 1.6)];
/// what a cell of a part's pads that may yet be moved costs (a soft keep-out)
const SOFT: f64 = 4.0;

type Found = (Option<(Vec<(i32, i32, usize)>, f64)>, Vec<(i32, i32)>);

/// What the search knows of a state: the cheapest cost it was come to at, from which state (itself: the first), and at which cost it was gone on from
struct State {
    g: f64,
    from: u32,
    spread: f64,
}

/// `size` the lattice (columns, rows), `grid` what is taken on each layer, a cell a byte by column * rows + row; `box_` the array's first and last column and row
/// (x0, y0, x1, y1), `start` (column, row, layer). `home`: the cells of the ball's own ground, open to it though they are taken, but for `shut` and, a layer, `shut_on`.
/// `on`: the layers it may run on. `side`: the one side it may leave the array by; `goal`: the one cell outside it may end on. `owned`: a layer's stamps and, of each
/// stamp, whether the ball's net is among its owners. `soft`: a layer's soft keep-outs and the dict of who owns each, `net` the ball's net. `dearer`: a layer's price of
/// each cell more. `via`: its price and who says whether one may stand at a cell of the ball's ground, None: none at all. `way`: asked after `ask_at` states whether
/// there is a way at all. `reach`: whether the cells outside that a step could have come to, `goal` apart, are wanted.
/// Returns ((the way, its cost) or None, those cells).
#[pyfunction]
#[pyo3(signature = (size, grid, box_, start, home, shut, shut_on, on, side, goal, owned, soft, net, dearer, via, way, ask_at, reach))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn escape_search<'py>(
    size: (i32, i32),
    grid: Vec<PyReadonlyArray1<'py, u8>>,
    box_: (i32, i32, i32, i32),
    start: (i32, i32, usize),
    home: &Bound<'py, PyAny>,
    shut: &Bound<'py, PyAny>,
    shut_on: Option<&Bound<'py, PyDict>>,
    on: Vec<usize>,
    side: Option<&str>,
    goal: Option<(i32, i32)>,
    owned: Option<(Vec<PyReadonlyArray1<'py, u16>>, Vec<bool>)>,
    soft: Option<(Vec<PyReadonlyArray1<'py, u8>>, Bound<'py, PyDict>)>,
    net: i64,
    dearer: FxHashMap<usize, PyReadonlyArray1<'py, f64>>,
    via: Option<(f64, Bound<'py, PyAny>)>,
    way: &Bound<'py, PyAny>,
    ask_at: u64,
    reach: bool,
) -> PyResult<Found> {
    let ((nx, ny), nl) = (size, grid.len());
    let cells = nx as usize * ny as usize;
    let grid: Vec<&[u8]> = grid.iter().map(|g| g.as_slice()).collect::<Result<_, _>>()?;
    let (stamps, ours) = match &owned {
        Some((s, ours)) => (Some(s.iter().map(|g| g.as_slice()).collect::<Result<Vec<_>, _>>()?), ours.as_slice()),
        None => (None, &[][..]),
    };
    let (softs, owner) = match &soft {
        Some((s, d)) => (Some(s.iter().map(|g| g.as_slice()).collect::<Result<Vec<_>, _>>()?), Some(d)),
        None => (None, None),
    };
    let dearer: FxHashMap<usize, &[f64]> = dearer.iter().map(|(&l, a)| Ok::<_, PyErr>((l, a.as_slice()?))).collect::<Result<_, _>>()?;
    let sized = |its: &Vec<&[u8]>| its.len() == nl && its.iter().all(|g| g.len() == cells);
    if nl == 0 || nl > 63 || nl * cells > u32::MAX as usize || !sized(&grid) || softs.as_ref().is_some_and(|s| !sized(s)) || dearer.values().any(|a| a.len() != cells)
        || stamps.as_ref().is_some_and(|s| s.len() != nl || s.iter().any(|g| g.len() != cells)) || on.iter().any(|&l| l >= nl) || start.2 >= nl {
        return Err(PyValueError::new_err("the layers' cells are not the lattice's"));
    }
    let hm = match (goal, side) {
        (Some(_), _) => 0,
        (None, Some("left")) => 1,
        (None, Some("right")) => 2,
        (None, Some("up")) => 3,
        (None, Some("down")) => 4,
        (None, Some(s)) if !s.is_empty() => return Err(PyValueError::new_err(format!("no side of an array: {s}"))),
        _ => 5,
    };
    let sided = matches!(side, Some(s) if !s.is_empty());
    let (x0, y0, x1, y1) = box_;
    let out = |x: i32, y: i32| !(x0 <= x && x <= x1 && y0 <= y && y <= y1);
    let left_on = |x: i32, y: i32| match side {
        Some("left") => x < x0,
        Some("right") => x > x1,
        Some("up") => y < y0,
        _ => y > y1,
    };
    let rim = |x: i32, y: i32| 0.max((x - x0).min(x1 - x).min(y - y0).min(y1 - y)) as f64;
    let (gx, gy) = goal.unwrap_or((0, 0));
    let before = |x: i32, y: i32| match hm {
        0 => {
            let (a, b) = ((x - gx).abs(), (y - gy).abs());
            1.6 * a.min(b) as f64 + (a - b).abs() as f64
        }
        1 => 0.max(x - x0) as f64,
        2 => 0.max(x1 - x) as f64,
        3 => 0.max(y - y0) as f64,
        4 => 0.max(y1 - y) as f64,
        _ => rim(x, y),
    };
    // (the ball's ground: the layers, a bit each, on which a taken cell of it is open)
    let at = |x: i32, y: i32| (x * ny + y) as usize;
    let mut ground: FxHashMap<(i32, i32), u64> = FxHashMap::default();
    for c in home.try_iter()? {
        ground.insert(c?.extract()?, u64::MAX);
    }
    for c in shut.try_iter()? {
        if let Some(g) = ground.get_mut(&c?.extract()?) {
            *g = 0;
        }
    }
    if let Some(its) = shut_on {
        for (l, its) in its.iter() {
            let l: usize = l.extract()?;
            for c in its.try_iter()? {
                if let Some(g) = ground.get_mut(&c?.extract()?) {
                    *g &= !(1u64 << l.min(63));
                }
            }
        }
    }
    let open = |l: usize, x: i32, y: i32| ground.get(&(x, y)).is_some_and(|g| g >> l & 1 != 0);
    let barred = |s: &[u16], f: usize| s[f] != 0 && !ours.get(s[f] as usize).copied().unwrap_or(false);

    let number = |x: i32, y: i32, l: usize| (at(x, y) * nl + l) as u32;
    let first = number(start.0, start.1, start.2);
    let mut seen: FxHashMap<u32, State> = FxHashMap::default();
    let mut heap: BinaryHeap<Reverse<(u64, u32)>> = BinaryHeap::new();
    seen.insert(first, State { g: 0.0, from: first, spread: f64::NAN });
    heap.push(Reverse((before(start.0, start.1).to_bits(), first)));
    let mut sites: FxHashMap<usize, bool> = FxHashMap::default();
    let (mut pops, mut reached) = (0u64, FxHashSet::default());
    while let Some(Reverse((f, cur))) = heap.pop() {
        pops += 1;
        if pops == ask_at && goal.is_none() && !way.call0()?.is_truthy()? {
            return Ok((None, Vec::new()));
        }
        let cg = {
            let s = seen.get_mut(&cur).unwrap();
            if s.spread == s.g {
                continue;
            }
            s.spread = s.g;
            s.g
        };
        let (cell, l) = (cur as usize / nl, cur as usize % nl);
        let (cx, cy) = ((cell / ny as usize) as i32, (cell % ny as usize) as i32);
        if match goal {
            Some(c) => (cx, cy) == c,
            None => out(cx, cy) && (!sided || left_on(cx, cy)),
        } {
            let mut its = vec![(cx, cy, l)];
            let mut k = cur;
            while k != first {
                k = seen[&k].from;
                let (c, l) = (k as usize / nl, k as usize % nl);
                its.push(((c / ny as usize) as i32, (c % ny as usize) as i32, l));
            }
            its.reverse();
            return Ok((Some((its, f64::from_bits(f))), Vec::new()));
        }
        if on.contains(&l) {
            let taken = grid[l];
            for (dx, dy, step) in STEPS {
                let (x, y) = (cx + dx, cy + dy);
                if !(0 <= x && x < nx && 0 <= y && y < ny) {
                    continue;
                }
                let next = number(x, y, l);
                let was = seen.get(&next).map_or(1e18, |s| s.g);
                if !(cg + step < was) {
                    continue;
                }
                if hm != 0 && sided && out(x, y) && !left_on(x, y) {
                    continue;
                }
                // (no cutting of corners: a step across two taken cells passes nearer to them than either of its ends)
                let corner = dx != 0 && dy != 0 && (taken[at(x, cy)] != 0 && !open(l, x, cy) || taken[at(cx, y)] != 0 && !open(l, cx, y));
                if hm == 0 && (x, y) != (gx, gy) && out(x, y) {
                    if reach && !corner {
                        reached.insert((x, y));
                    }
                    continue;
                }
                if corner {
                    continue;
                }
                let f = at(x, y);
                if let Some(s) = &stamps {
                    if barred(s[l], f) || dx != 0 && dy != 0 && (barred(s[l], at(x, cy)) || barred(s[l], at(cx, y))) {
                        continue;
                    }
                }
                if taken[f] != 0 && !open(l, x, y) {
                    continue;
                }
                let mut step = step;
                if let (Some(s), Some(d)) = (&softs, owner) {
                    if s[l][f] != 0 && !ground.contains_key(&(x, y)) && d.get_item((l, f))?.map_or(Ok(None), |n| n.extract::<Option<i64>>())? != Some(net) {
                        step += SOFT;
                    }
                }
                if let Some(a) = dearer.get(&l) {
                    step += a[f];
                }
                let g = cg + step;
                if g < was {
                    seen.insert(next, State { g, from: cur, spread: f64::NAN });
                    heap.push(Reverse(((g + before(x, y)).to_bits(), next)));
                }
            }
        }
        // the one via, in the ball's own ground
        let Some((price, may)) = &via else { continue };
        if !ground.contains_key(&(cx, cy)) {
            continue;
        }
        let fits = match sites.get(&cell) {
            Some(&b) => b,
            None => {
                let b = may.call1((cx, cy))?.is_truthy()?;
                sites.insert(cell, b);
                b
            }
        };
        if !fits {
            continue;
        }
        for &l2 in &on {
            // (off the ball's middle the cell it comes to has to be clear: the ground is open there though another ball's via stands by)
            if l2 == l || (cx, cy) != (start.0, start.1) && grid[l2][cell] != 0 {
                continue;
            }
            let (next, g) = (number(cx, cy, l2), cg + price);
            if g < seen.get(&next).map_or(1e18, |s| s.g) {
                seen.insert(next, State { g, from: cur, spread: f64::NAN });
                heap.push(Reverse(((g + rim(cx, cy)).to_bits(), next)));
            }
        }
    }
    Ok((None, reached.into_iter().collect()))
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(escape_search, m)?)?;
    Ok(())
}
