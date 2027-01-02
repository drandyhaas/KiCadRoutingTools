//! What of the parties of the one search stands on no lattice, as it stands (awx/one_buses.py, one_parties.py): the lanes' ways
//! between the parts of their buses, the tracks of pads beside them, and vias out there. Python tells the book of whoever is
//! laid or taken off; who goes across whom is asked here, of those alone whose box comes near.

use crate::lane_ways::{across, apart, box_of, over, stand_across, Seg, P2};
use numpy::{PyReadonlyArray2, PyUntypedArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

/// some pieces on one layer, and the box round them
struct Pieces {
    layer: usize,
    its: Vec<Seg>,
    round: Seg,
}

impl Pieces {
    fn new(layer: usize, its: Vec<Seg>) -> Self {
        let round = box_of(&its);
        Pieces { layer, its, round }
    }
}

#[derive(Default)]
struct Party {
    nets: Vec<i64>,
    lane: bool,
    pad: bool,
    /// its way from edge to edge, and the same from a step inside its parts
    ways: Vec<(Pieces, Pieces)>,
    lines: Vec<Pieces>,
    vias: Vec<(P2, f64)>,
}

#[pyclass]
pub struct WayBook {
    its: Vec<Party>,
}

/// one_parties.seg_near: whether the straights l and s come nearer each other than `bar`
fn near(l: &Seg, s: &Seg, bar: f64) -> bool {
    let (a, b, c, d) = ([l[0], l[1]], [l[2], l[3]], [s[0], s[1]], [s[2], s[3]]);
    for i in 0..2 {
        if a[i].min(b[i]) - c[i].max(d[i]) >= bar || c[i].min(d[i]) - a[i].max(b[i]) >= bar {
            return false;
        }
    }
    let far = |q: P2, u: P2, v: P2| {
        let (x, y) = (v[0] - u[0], v[1] - u[1]);
        let t = if x != 0.0 || y != 0.0 { (((q[0] - u[0]) * x + (q[1] - u[1]) * y) / (x * x + y * y)).max(0.0).min(1.0) } else { 0.0 };
        (q[0] - u[0] - t * x).hypot(q[1] - u[1] - t * y)
    };
    let turn = |u: P2, v: P2, w: P2| (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]);
    turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0 || far(a, c, d).min(far(b, c, d)).min(far(c, a, b)).min(far(d, a, b)) < bar - 1e-9
}

fn seg(l: &(P2, P2)) -> Seg {
    [l.0[0], l.0[1], l.1[0], l.1[1]]
}

fn pieces(a: &PyReadonlyArray2<f64>) -> PyResult<Vec<Seg>> {
    if a.shape()[1] != 4 {
        return Err(PyValueError::new_err("WayBook: pieces of four numbers"));
    }
    Ok(a.as_array().rows().into_iter().map(|s| [s[0], s[1], s[2], s[3]]).collect())
}

/// the straights from point to point of a line
fn along(a: &PyReadonlyArray2<f64>) -> PyResult<Vec<Seg>> {
    if a.shape()[1] != 2 {
        return Err(PyValueError::new_err("WayBook: points of two numbers"));
    }
    let a = a.as_array();
    Ok((1..a.nrows()).map(|i| [a[[i - 1, 0]], a[[i - 1, 1]], a[[i, 0]], a[[i, 1]]]).collect())
}

/// (two that come nearer each other than `bar` have boxes, each grown by a hundredth of a millimetre (box_of), that stand no farther apart)
fn grown(b: Seg, bar: f64) -> Seg {
    [b[0] - bar, b[1] - bar, b[2] + bar, b[3] + bar]
}

#[pymethods]
impl WayBook {
    #[new]
    fn new() -> Self {
        WayBook { its: Vec::new() }
    }

    /// party number n as it stands: its nets, is it a lane, a pad of another part; its `ways` between the parts [(layer, the pieces of it from edge to edge, those from a step inside its parts)], its
    /// `lines` on no lattice [(layer, [(from, to)])], its `vias` on none [(where, how near another may come)]
    #[allow(clippy::too_many_arguments)]
    fn put(
        &mut self,
        n: usize,
        nets: Vec<i64>,
        lane: bool,
        pad: bool,
        ways: Vec<(usize, PyReadonlyArray2<f64>, PyReadonlyArray2<f64>)>,
        lines: Vec<(usize, Vec<(P2, P2)>)>,
        vias: Vec<(P2, f64)>,
    ) -> PyResult<()> {
        if self.its.len() <= n {
            self.its.resize_with(n + 1, Party::default);
        }
        let ways = ways.iter().map(|(l, a, b)| Ok((Pieces::new(*l, pieces(a)?), Pieces::new(*l, pieces(b)?)))).collect::<PyResult<_>>()?;
        let lines = lines.into_iter().map(|(l, its)| Pieces::new(l, its.iter().map(seg).collect())).collect();
        self.its[n] = Party { nets, lane, pad, ways, lines, vias };
        Ok(())
    }

    /// party number n stands there no more
    fn off(&mut self, n: usize) {
        if let Some(p) = self.its.get_mut(n) {
            (p.ways, p.lines, p.vias) = (Vec::new(), Vec::new(), Vec::new());
        }
    }

    /// Parties.crosses: those of another net than `net` with a line on layer `layer` nearer one of `mine` than `bar`, or -- where a pad asks (`pad`) -- with a via on no lattice too near one; of the
    /// lines a pad's alone where no pad asks
    fn beside(&self, layer: usize, mine: Vec<(P2, P2)>, bar: f64, but: i64, net: i64, pad: bool) -> Vec<usize> {
        let mine: Vec<Seg> = mine.iter().map(seg).collect();
        let round = box_of(&mine);
        let wide = grown(round, bar);
        let one = |(n, p): (usize, &Party)| {
            if n as i64 == but || p.nets.first() == Some(&net) || !(pad || p.pad) {
                return None;
            }
            let hit = p.lines.iter().any(|q| q.layer == layer && !apart(&q.round, &wide) && mine.iter().any(|u| q.its.iter().any(|v| near(u, v, bar))))
                || pad && p.vias.iter().any(|(at, r)| mine.iter().any(|u| near(&[at[0], at[1], at[0], at[1]], u, *r)));
            hit.then_some(n)
        };
        self.its.iter().enumerate().filter_map(one).collect()
    }

    /// ...the pads of another net one of whose lines, on whatever layer, comes nearer the point `at` than `r`
    fn pads_beside(&self, at: P2, r: f64, but: i64, net: i64) -> Vec<usize> {
        let l = [at[0], at[1], at[0], at[1]];
        let one = |(n, p): (usize, &Party)| {
            (n as i64 != but && p.pad && p.nets.first() != Some(&net) && p.lines.iter().any(|q| q.its.iter().any(|v| near(&l, v, r)))).then_some(n)
        };
        self.its.iter().enumerate().filter_map(one).collect()
    }

    /// Buses.posts: those of other nets than `nets` of whose vias on no lattice one stands nearer one of `lines` [[n, 2]] than it lets a lane come
    fn posts(&self, lines: Vec<PyReadonlyArray2<f64>>, nets: Vec<i64>) -> PyResult<Vec<usize>> {
        let lines = lines.iter().map(along).collect::<PyResult<Vec<_>>>()?;
        let off = |at: &P2, l: &Seg| {
            let (dx, dy) = (l[2] - l[0], l[3] - l[1]);
            let t = (((at[0] - l[0]) * dx + (at[1] - l[1]) * dy) / (dx * dx + dy * dy).max(1e-18)).max(0.0).min(1.0);
            let (x, y) = (at[0] - l[0] - t * dx, at[1] - l[1] - t * dy);
            (x * x + y * y).sqrt()
        };
        let one = |(n, p): (usize, &Party)| {
            let hit = !p.nets.first().is_some_and(|q| nets.contains(q)) && p.vias.iter().any(|(at, r)| lines.iter().flatten().any(|l| off(at, l) < r - 1e-6));
            hit.then_some(n)
        };
        Ok(self.its.iter().enumerate().filter_map(one).collect())
    }

    /// Buses.tracks_over: the pads of other nets than `nets` whose track on layer `layer` lies across the line through `pts`
    fn tracks_over(&self, layer: usize, pts: PyReadonlyArray2<f64>, nets: Vec<i64>) -> PyResult<Vec<usize>> {
        let line = along(&pts)?;
        let round = box_of(&line);
        let one = |(n, p): (usize, &Party)| {
            let hit = p.pad
                && !p.nets.first().is_some_and(|q| nets.contains(q))
                && p.lines.iter().any(|q| q.layer == layer && !apart(&q.round, &round) && line.iter().any(|l| q.its.iter().any(|s| across(l, s))));
            hit.then_some(n)
        };
        Ok(self.its.iter().enumerate().filter_map(one).collect())
    }

    /// Buses.ways_over: the lanes of another net than `net` whose way between the parts on layer `layer` one of `lines` lies across
    fn ways_over(&self, layer: usize, lines: Vec<(P2, P2)>, net: i64) -> Vec<usize> {
        let lines: Vec<Seg> = lines.iter().map(seg).collect();
        let round = box_of(&lines);
        let one = |(n, p): (usize, &Party)| {
            let hit = p.lane
                && !p.nets.contains(&net)
                && p.ways.iter().any(|(q, _)| q.layer == layer && !apart(&q.round, &round) && lines.iter().any(|l| q.its.iter().any(|s| across(l, s))));
            hit.then_some(n)
        };
        self.its.iter().enumerate().filter_map(one).collect()
    }

    /// Buses.met: whose way on layer `layer` the line through `pts` goes over, both from a step inside their parts where they have one; `inside`: it is asked whether the two change sides
    /// (lane_ways.gone_over)
    fn met(&self, layer: usize, pts: PyReadonlyArray2<f64>, inside: bool) -> PyResult<Vec<usize>> {
        let line = along(&pts)?;
        let round = box_of(&line);
        let one = |(n, p): (usize, &Party)| {
            let hit = p.ways.iter().any(|(_, q)| {
                if q.layer != layer || apart(&q.round, &round) || line.is_empty() {
                    return false;
                }
                if !inside {
                    return line.iter().any(|l| q.its.iter().any(|s| across(l, s)));
                }
                // (an odd number of times, or as they stand)
                let (o, mut odd, mut stand) = ([line[0][0], line[0][1]], false, false);
                for l in &line {
                    for s in q.its.iter().filter(|s| over(l, s, o)) {
                        odd = !odd;
                        stand = stand || stand_across(l, s);
                    }
                }
                odd || stand
            });
            hit.then_some(n)
        };
        Ok(self.its.iter().enumerate().filter_map(one).collect())
    }
}

/// this file's part of the module
pub fn add(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<WayBook>()?;
    Ok(())
}
