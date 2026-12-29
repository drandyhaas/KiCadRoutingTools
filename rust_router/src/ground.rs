//! WHETHER TWO GROUPS OF CELLS HAVE ANY WAY BETWEEN THEM AT ALL.
//!
//! A search that finds nothing has gone through all the ground it could reach
//! before it says so, a cell at a time and each from the open set: most of the
//! router's steps are spent that way. Here the free ground of the map is taken
//! as runs of cells, column by column on each layer; runs that touch, straight
//! or cornerwise, and runs that a via may join are one piece of ground, and the
//! answer is whether the two groups stand on or beside one piece.
//!
//! Its answer is that of a search with as many steps as it likes: the moves of
//! one are the joints of the runs, for a wide track what it sweeps too.

use pyo3::prelude::*;
use rustc_hash::FxHashSet;

use crate::obstacle_map::GridObstacleMap;
use crate::router::TrackMarginArg;

/// The pieces of ground: for each run the one it is part of, and how many cells it has
struct Pieces {
    of: Vec<u32>,
    cells: Vec<u32>,
}

impl Pieces {
    fn new_one(&mut self, cells: i32) -> u32 {
        self.of.push(self.of.len() as u32);
        self.cells.push(cells as u32);
        self.of.len() as u32 - 1
    }

    fn root(&mut self, mut i: u32) -> u32 {
        while self.of[i as usize] != i {
            let up = self.of[self.of[i as usize] as usize];
            self.of[i as usize] = up;
            i = up;
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.root(a), self.root(b));
        if a != b {
            self.of[a.max(b) as usize] = a.min(b);
        }
    }
}

/// A run of free cells of a column: from, to (bits of the column), its piece
type Run = (i32, i32, u32);

/// The runs of clear bits of `column`, each as (from, to)
fn clear_runs(column: &[u64], mut f: impl FnMut(i32, i32)) {
    let n = column.len() * 64;
    let next = |from: usize, flip: u64| -> usize {
        let mut k = from >> 6;
        if k >= column.len() {
            return n;
        }
        let mut w = (column[k] ^ flip) & (!0u64 << (from & 63));
        while w == 0 {
            k += 1;
            if k == column.len() {
                return n;
            }
            w = column[k] ^ flip;
        }
        (k << 6) + w.trailing_zeros() as usize
    };
    let mut at = 0;
    loop {
        let lo = next(at, !0);          // (the next clear bit)
        if lo >= n {
            return;
        }
        let hi = next(lo, 0);           // (the next set one)
        f(lo as i32, hi as i32 - 1);
        at = hi;
    }
}

/// `src` with every set bit widened by `h` cells either way, OR-ed into `dst`
fn widened(src: &[u64], h: i32, dst: &mut [u64], buf: &mut Vec<u64>) {
    buf.clear();
    buf.extend_from_slice(src);
    let mut left = h;
    while left > 0 {
        // (a step as wide as all steps before it and one)
        let s = left.min(h - left + 1).clamp(1, 63) as u32;
        let (mut up, n) = (0u64, buf.len());
        for k in 0..n {
            let w = buf[k];
            let down = if k + 1 < n { buf[k + 1] } else { 0 };
            buf[k] = w | w << s | up >> (64 - s) | w >> s | down << (64 - s);
            up = w;
        }
        left -= s as i32;
    }
    for (d, s) in dst.iter_mut().zip(buf.iter()) {
        *d |= *s;
    }
}

/// (whether a search from `sources` would reach `targets`, or one from `targets` the `sources`, in as many steps as it likes; the cells of the ground
/// the sources may come to, and of the targets'): over `obstacles` as they are, on the layers not `forbidden`, for a track that keeps `track_margin`
/// cells past the stamps and the via of `via_rung`. None where the map cannot tell (it holds cells far outside its window).
#[pyfunction]
#[pyo3(signature = (obstacles, sources, targets, forbidden=vec![], track_margin=TrackMarginArg::Scalar(0.0), via_rung=0))]
pub fn ground_between(
    obstacles: &GridObstacleMap,
    sources: Vec<(i32, i32, u8)>,
    targets: Vec<(i32, i32, u8)>,
    forbidden: Vec<bool>,
    track_margin: TrackMarginArg,
    via_rung: usize,
) -> Option<(bool, u64, u64)> {
    let layers = obstacles.num_layers;
    let open: Vec<usize> = (0..layers).filter(|&l| !forbidden.get(l).copied().unwrap_or(false)).collect();
    let reach = open.iter().map(|&l| track_margin.at(l).max(0.0).ceil() as i32).max().unwrap_or(0);
    // The cells a move out of a seed comes to, those beside it and those a via takes it to (1: a source's, 2: a target's); and its own, which
    // a search from the other side has to enter (4 and 8 more). A seed is left whatever lies on it, and entered only as any cell is.
    let mut asked: Vec<(i32, i32, usize, u8)> = Vec::new();
    for (seeds, side) in [(&sources, 1u8), (&targets, 2u8)] {
        for &(x, y, l) in seeds.iter() {
            let on = l as usize;
            if on >= layers {
                continue;
            }
            if open.contains(&on) {
                let r = track_margin.at(on);
                for (dx, dy) in (-1..=1).flat_map(|dx| (-1..=1).map(move |dy| (dx, dy))) {
                    if !obstacles.segment_blocked(x, y, x + dx, y + dy, on, r) {
                        asked.push((x + dx, y + dy, on, if (dx, dy) == (0, 0) { side * 5 } else { side }));
                    }
                }
            }
            if obstacles.is_free_via(x, y) || !obstacles.is_via_blocked_rung(x, y, via_rung) {
                asked.extend(open.iter().filter(|&&k| k != on).map(|&k| (x, y, k, side)));
            }
        }
    }
    let here: FxHashSet<(i32, i32, u8)> = sources.iter().copied().collect();
    let met = targets.iter().any(|t| here.contains(t));
    asked.sort_unstable();
    asked.dedup();
    // The box past which nothing is blocked, with a free rim round it; its columns begin at a multiple of 64 (as the via counts' tiles do).
    let (mut x0, mut y0, mut x1, mut y1) = obstacles.blocked_box(via_rung)?;
    for &(x, y, ..) in &asked {
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let rim = reach + 2;
    (x0, y0, x1, y1) = (x0 - rim, (y0 - rim) & !63, x1 + rim, y1 + rim);
    let words = ((y1 - y0) as usize >> 6) + 1;
    let columns = (x1 - x0 + 1) as usize;
    let mut pieces = Pieces { of: Vec::new(), cells: Vec::new() };
    let mut before: Vec<Vec<Run>> = vec![Vec::new(); layers];
    let mut now: Vec<Vec<Run>> = vec![Vec::new(); layers];
    let mut held = obstacles.ground_columns(&open, via_rung, y0, words);
    // For a wide track the columns either side as well: a ring of them for each layer.
    let ring = 2 * reach as usize + 1;
    let mut raw = vec![vec![0u64; words * ring]; if reach > 0 { layers } else { 0 }];
    let half: Vec<Vec<i32>> = (0..layers).map(|l| {
        let r = track_margin.at(l).max(0.0);
        (0..=r.ceil() as i32).filter(|&d| d as f64 <= r).map(|d| (r * r - (d * d) as f64).sqrt().floor() as i32).collect()
    }).collect();
    let (mut column, mut buf, mut via) = (vec![0u64; words], Vec::new(), vec![0u64; words]);
    let mut spans: Vec<(i32, i32, u32)> = Vec::new();
    let mut next = 0;
    let mut hits: Vec<(u32, u8)> = Vec::new();
    if reach > 0 {
        for d in 0..reach {
            for &l in &open {
                held.track_column(x0 + d, l, &mut raw[l][d as usize * words..(d as usize + 1) * words]);
            }
        }
    }
    for c in 0..columns {
        let x = x0 + c as i32;
        for &l in &open {
            column.fill(0);
            if reach > 0 {
                let k = (c + reach as usize) % ring;
                let its = &mut raw[l][k * words..(k + 1) * words];
                its.fill(0);
                held.track_column(x + reach, l, its);
                for (d, &h) in half[l].iter().enumerate() {
                    for at in [c as i64 - d as i64, c as i64 + d as i64] {
                        if at >= 0 {
                            let k = at as usize % ring;
                            widened(&raw[l][k * words..(k + 1) * words], h, &mut column, &mut buf);
                        }
                        if d == 0 {
                            break;
                        }
                    }
                }
            } else {
                held.track_column(x, l, &mut column);
            }
            let (was, runs, r) = (&before[l], &mut now[l], track_margin.at(l));
            runs.clear();
            let mut k = 0;
            // (a step straight on sweeps what the discs round its two cells hold; one cornerwise a little more, where a track is wide)
            let corner = |a: i32, b: i32| r <= 0.0 || !obstacles.segment_blocked(x - 1, y0 + a, x, y0 + b, l, r);
            clear_runs(&column, |lo, hi| {
                let me = pieces.new_one(hi - lo + 1);
                while k < was.len() && was[k].1 < lo - 1 {
                    k += 1;
                }
                let mut j = k;
                while j < was.len() && was[j].0 <= hi + 1 {
                    let (a, b, its) = was[j];
                    if a <= hi && b >= lo || (if b < lo { corner(b, lo) } else { corner(a, hi) }) {
                        pieces.join(its, me);
                    }
                    j += 1;
                }
                runs.push((lo, hi, me));
            });
        }
        // (runs of several layers that a via may join: they share a cell of a run of its)
        if open.len() > 1 {
            via.fill(0);
            held.via_column(x, &mut via);
            let mut from = vec![0usize; layers];
            clear_runs(&via, |lo, hi| {
                spans.clear();
                for &l in &open {
                    let runs = &now[l];
                    while from[l] < runs.len() && runs[from[l]].1 < lo {
                        from[l] += 1;
                    }
                    let mut j = from[l];
                    while j < runs.len() && runs[j].0 <= hi {
                        spans.push((runs[j].0.max(lo), runs[j].1.min(hi), runs[j].2));
                        j += 1;
                    }
                }
                if spans.len() > 1 {
                    spans.sort_unstable();
                    let (mut far, mut of) = (spans[0].1, spans[0].2);
                    for &(a, b, p) in &spans[1..] {
                        if a <= far {
                            pieces.join(of, p);
                        }
                        if b > far {
                            (far, of) = (b, p);
                        }
                    }
                }
            });
        }
        while next < asked.len() && asked[next].0 == x {
            let (_, y, l, side) = asked[next];
            let runs = &now[l];
            let at = y - y0;
            let k = runs.partition_point(|r| r.1 < at);
            if k < runs.len() && runs[k].0 <= at {
                hits.push((runs[k].2, side));
            }
            next += 1;
        }
        std::mem::swap(&mut before, &mut now);
    }
    let mut sides = vec![0u8; pieces.of.len()];
    for (p, side) in hits {
        sides[pieces.root(p) as usize] |= side;
    }
    let mut cells = [0u64; 2];
    for i in 0..sides.len() {
        let of = sides[pieces.root(i as u32) as usize];
        for k in 0..2 {
            if of >> k & 1 != 0 {
                cells[k] += pieces.cells[i] as u64;
            }
        }
    }
    // (from a source into a target, or from a target into a source)
    Some((met || sides.iter().any(|s| s & 9 == 9 || s & 6 == 6), cells[0], cells[1]))
}
