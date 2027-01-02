//! The moves of `py_placer/placement/simple_anneal.py` and the loop that makes
//! them: one arrangement (`place_model::Live`) annealed on one thread, the
//! interpreter's lock given back while it runs. What each move is, why, and
//! what is done before and after the run is said in `simple_anneal.py`, which
//! holds the run together and owns every number that shapes it but those below.

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyDict;

use crate::place_model::{at, follow, grow, lap, spin, turned, Ask, Board, Live, Pose, Spec, R4};

const KINDS: usize = 9;
const SHIFT: usize = 0;
const TURN: usize = 1;
const SWAP: usize = 2;
const JUMP: usize = 3;
const DOCK: usize = 4;
const GROUP_SHIFT: usize = 5;
const GROUP_TURN: usize = 6;
const GROUP_SWAP: usize = 7;
const INF: f64 = f64::INFINITY;
const EPS: f64 = 1e-6;

/// A part held on a board edge (`edge_seat.EdgeSeat`).
#[derive(FromPyObject)]
#[pyo3(from_item_all)]
struct SeatIn {
    part: usize,
    /// 0: it slides along x
    axis: usize,
    /// (turn, distance from the edge, the stretches it may use)
    lines: Vec<(usize, f64, Vec<(f64, f64)>)>,
}

#[derive(FromPyObject)]
#[pyo3(from_item_all)]
struct Moves {
    movable: Vec<usize>,
    /// each group's movable members, and the groups no fixed part holds
    groups: Vec<Vec<usize>>,
    free: Vec<Vec<usize>>,
    /// per part, the others it can change places with
    twins: Vec<Vec<usize>>,
    /// the parts every quarter turn leaves the same
    alike: Vec<usize>,
    seats: Vec<SeatIn>,
    /// the weight each kind is drawn with, in the order above, `escape` last
    weights: [f64; KINDS],
    /// random places an escape looks at; the most parts one shove pushes; the
    /// gap it leaves; the passes of a repair; the overlap that counts as none
    tries: usize,
    shove: usize,
    shove_gap: f64,
    rounds: usize,
    clean: f64,
    /// the anneal's last temperature, its overlap weight from first to last, the
    /// share of moves taken uphill at the start
    cold: f64,
    lam: (f64, f64),
    accept: f64,
}

/// xoshiro256++ (Blackman and Vigna, public domain), seeded by splitmix64.
#[derive(Clone)]
struct Rng([u64; 4]);

impl Rng {
    fn new(seed: u64) -> Rng {
        let mut z = seed;
        let mut next = || {
            z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut v = z;
            v = (v ^ (v >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            v = (v ^ (v >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            v ^ (v >> 31)
        };
        Rng([next(), next(), next(), next()])
    }

    #[inline]
    fn next(&mut self) -> u64 {
        let s = &mut self.0;
        let out = s[0].wrapping_add(s[3]).rotate_left(23).wrapping_add(s[0]);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        out
    }

    /// In [0, 1).
    #[inline]
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }

    #[inline]
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    #[inline]
    fn below(&mut self, n: usize) -> usize {
        ((self.next() as u128 * n as u128) >> 64) as usize
    }

    #[inline]
    fn pick(&mut self, v: &[u32]) -> usize {
        v[self.below(v.len())] as usize
    }
}

struct Seat {
    along_x: bool,
    lines: Vec<(u16, f64, Vec<(f64, f64)>)>,
}

impl Seat {
    /// `p` moved onto the edge: its turn when the seat has it, else `now`'s,
    /// else the seat's first; its place along the edge in the nearest free
    /// stretch (`edge_seat.project`).
    fn project(&self, p: Pose, now: u16) -> Pose {
        let line = |a: u16| self.lines.iter().find(|l| l.0 == a);
        let l = line(p.a).or_else(|| line(now)).unwrap_or(&self.lines[0]);
        let a = if self.along_x { p.x } else { p.y };
        let mut best = (INF, a);
        for &(f0, f1) in &l.2 {
            let v = a.max(f0).min(f1);
            if (v - a).abs() < best.0 {
                best = ((v - a).abs(), v);
            }
        }
        if self.along_x {
            Pose { x: best.1, y: l.1, a: l.0 }
        } else {
            Pose { x: l.1, y: best.1, a: l.0 }
        }
    }
}

type Move = Vec<(u32, Pose)>;

/// The run: how dear the arrangement is, how much it overlaps, the best one
/// without an overlap seen, and the moves tried and taken by kind.
#[derive(Clone)]
struct Run {
    cost: f64,
    over: f64,
    best: f64,
    poses: Option<Vec<Pose>>,
    tried: [u64; KINDS],
    kept: [u64; KINDS],
    /// the moves drawn that there was something to weigh in
    made: u64,
}

/// One placement being annealed.
#[pyclass(module = "grid_router")]
pub struct Placement {
    b: Board,
    v: Live,
    rng: Rng,
    lam: f64,
    run: Run,
    movable: Vec<u32>,
    free: Vec<bool>,
    groups: Vec<Vec<u32>>,
    free_groups: Vec<Vec<u32>>,
    twins: Vec<Vec<u32>>,
    alike: Vec<bool>,
    seats: Vec<Option<Seat>>,
    /// long seated parts whose way round is settled: never a half turn
    no_flip: Vec<bool>,
    /// per part, its decap cluster and place in it
    cap: Vec<Option<(usize, usize)>>,
    /// per net, whether a part is drawn to it (not one that is everywhere)
    drawn: Vec<bool>,
    m: Moves,
}

impl Placement {
    fn pose(&self, r: usize) -> Pose {
        self.v.pose[r]
    }

    /// The turn a quarter turn lattice's `k`-th place has.
    fn quarter(&mut self) -> u16 {
        self.rng.below(4) as u16
    }

    fn reach(&self) -> f64 {
        let i = &self.b.inner;
        (i[2] - i[0]).max(i[3] - i[1]) / 6.0
    }

    fn centre(&self, m: &[u32]) -> (f64, f64) {
        let h = m.iter().fold([INF, INF, -INF, -INF], |h: R4, &r| {
            let q = self.v.court(r as usize);
            [h[0].min(q[0]), h[1].min(q[1]), h[2].max(q[2]), h[3].max(q[3])]
        });
        ((h[0] + h[2]) / 2.0, (h[1] + h[3]) / 2.0)
    }

    // -- where a part wants to be ----------------------------------------------
    /// Its claimed partner's pins, else the supply pin its decap site has, else
    /// where its wires are shortest, else the board's middle (`simple.target`).
    fn target(&self, r: usize) -> (f64, f64) {
        let (b, v) = (&self.b, &self.v);
        if let Some(c) = b.parts[r].claims.iter().map(|&c| &b.claims[c as usize]).find(|c| c.a == r) {
            let pts: Vec<[f64; 2]> = c.legs.iter().flat_map(|l| l.1.iter().map(|&q| v.pad(b, c.b, q))).collect();
            if !pts.is_empty() {
                let n = pts.len() as f64;
                return (pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n);
            }
        }
        if let Some((k, i)) = self.cap[r] {
            let (s, p) = (&b.clusters[k].sites, self.pose(r));
            let first = v.site(k, i);
            for j in std::iter::once(first).chain(0..s.len()) {
                let near = s.get(j).into_iter().flatten().map(|&(ic, pad)| v.pad(b, ic, pad)).min_by(|a, c| {
                    let d = |q: &[f64; 2]| (q[0] - p.x).hypot(q[1] - p.y);
                    d(a).total_cmp(&d(c))
                });
                if let Some(q) = near {
                    return (q[0], q[1]);
                }
            }
        }
        self.wired(r).unwrap_or((b.centre[0], b.centre[1]))
    }

    /// Where `r` adds the least wire to its nets, each joined at its nearest
    /// pad: the mean of those pads, then the point
    /// with the least sum of distances to them.
    fn wired(&self, r: usize) -> Option<(f64, f64)> {
        let (b, v) = (&self.b, &self.v);
        let mut votes: Vec<Vec<(f64, f64)>> = Vec::new();
        for &m in b.parts[r].nets.iter().filter(|&&m| self.drawn[m as usize]) {
            let p: Vec<(f64, f64)> = v.net_pads(b, m as usize).filter(|q| q.2 != r).map(|q| (q.0, q.1)).collect();
            if !p.is_empty() {
                votes.push(p);
            }
        }
        if votes.is_empty() {
            return None;
        }
        let n = votes.len() as f64;
        let near = |p: &Vec<(f64, f64)>, x: f64, y: f64| {
            let d = |q: &(f64, f64)| (q.0 - x) * (q.0 - x) + (q.1 - y) * (q.1 - y);
            *p.iter().min_by(|a, c| d(a).total_cmp(&d(c))).unwrap()
        };
        let mean = |p: &Vec<(f64, f64)>, f: fn(&(f64, f64)) -> f64| p.iter().map(f).sum::<f64>() / p.len() as f64;
        let mut tx = votes.iter().map(|p| mean(p, |q| q.0)).sum::<f64>() / n;
        let mut ty = votes.iter().map(|p| mean(p, |q| q.1)).sum::<f64>() / n;
        for _ in 0..20 {
            let (mut x, mut y) = (0.0, 0.0);
            for p in &votes {
                let q = near(p, tx, ty);
                x += q.0;
                y += q.1;
            }
            let (x, y) = (x / n, y / n);
            let moved = (x - tx).hypot(y - ty);
            (tx, ty) = (x, y);
            if moved < 1e-3 {
                break;
            }
        }
        for _ in 0..50 {
            let (mut w, mut sx, mut sy, mut rx, mut ry, mut on, mut now) = (0.0, 0.0, 0.0, 0.0f64, 0.0, 0.0, 0.0);
            for p in &votes {
                let q = near(p, tx, ty);
                let d = (q.0 - tx).hypot(q.1 - ty);
                now += d;
                if d < 1e-6 {
                    on += 1.0;
                    continue;
                }
                w += 1.0 / d;
                sx += q.0 / d;
                sy += q.1 / d;
                rx += (q.0 - tx) / d;
                ry += (q.1 - ty) / d;
            }
            if w <= 0.0 || (on > 0.0 && rx.hypot(ry) <= on) {
                break;
            }
            let (x, y) = (sx / w, sy / w);
            let new: f64 = votes.iter().map(|p| near(p, x, y)).map(|q| (q.0 - x).hypot(q.1 - y)).sum();
            if new > now - 1e-9 {
                break;
            }
            let moved = (x - tx).hypot(y - ty);
            (tx, ty) = (x, y);
            if moved < 1e-3 {
                break;
            }
        }
        Some((tx, ty))
    }

    // -- proposals ----------------------------------------------------------------
    /// A move of `kind`, its parts moved together onto the board, or None.
    fn propose(&mut self, kind: usize, reach: f64) -> Option<Move> {
        let mut new = self.draw(kind, reach)?;
        if new.is_empty() {
            return None;
        }
        if matches!(kind, SHIFT | TURN | JUMP | DOCK) {
            self.carry(&mut new);
        }
        let b = &self.b;
        if new.iter().any(|&(r, p)| !b.has(r as usize, p.a)) {
            return None;
        }
        let mut h: R4 = [INF, INF, -INF, -INF];
        for &(r, p) in new.iter().filter(|q| self.seats[q.0 as usize].is_none()) {
            let q = b.rect(r as usize, p);
            h = [h[0].min(q[0]), h[1].min(q[1]), h[2].max(q[2]), h[3].max(q[3])];
        }
        let (mut dx, mut dy) = (0.0, 0.0);
        if h[0] < INF {
            let i = &b.inner;
            if h[2] - h[0] > i[2] - i[0] || h[3] - h[1] > i[3] - i[1] {
                return None;
            }
            dx = (i[0] - h[0]).max(0.0) - (h[2] - i[2]).max(0.0);
            dy = (i[1] - h[1]).max(0.0) - (h[3] - i[3]).max(0.0);
        }
        for (r, p) in new.iter_mut() {
            let r = *r as usize;
            let now = self.v.pose[r].a;
            if let Some(s) = &self.seats[r] {
                let mut q = *p;
                if self.no_flip[r] && q.a == turned(now, 2) {
                    q.a = now;
                }
                *p = s.project(q, now);
            } else {
                p.x += dx;
                p.y += dy;
            }
            if self.alike[r] {
                p.a = now;
            }
        }
        Some(new)
    }

    /// One part's move with the parts that hold a limit at it, each at its
    /// offset and turned with it: the caps its move alone would pull past their
    /// limits, the parts whose claim on it it would worsen, its template's.
    fn carry(&self, new: &mut Move) {
        let (r, p) = (new[0].0 as usize, new[0].1);
        if !self.b.has(r, p.a) {
            return;
        }
        let part = &self.b.parts[r];
        if part.limits.is_empty() && part.claimed.is_empty() && part.anchors.is_empty() {
            return;
        }
        let was = self.pose(r);
        let mut with: Vec<usize> = self.caps_held(r, p);
        with.extend(self.claims_held(r, p));
        with.extend(part.anchors.iter().map(|&t| self.b.templates[t as usize].1));
        for c in with {
            if c != r && self.free[c] && !new.iter().any(|q| q.0 as usize == c) {
                new.push((c as u32, follow(was, p, self.pose(c))));
            }
        }
    }

    /// The caps a move of `r` alone to `p` would pull past a decap limit they
    /// hold (`Model.tethered`).
    fn caps_held(&self, r: usize, p: Pose) -> Vec<usize> {
        let (b, v) = (&self.b, &self.v);
        let mut out = vec![];
        for &l in &b.parts[r].limits {
            let l = l as usize;
            let (t, (value, pairs)) = (&b.limits[l], v.limit(l));
            let most = t.most + EPS;
            if value > most {
                continue;
            }
            let Some(near) = (0..pairs.len())
                .filter(|&m| pairs[m] < INF)
                .min_by(|&m, &n| (pairs[m], t.members[m].0).partial_cmp(&(pairs[n], t.members[n].0)).unwrap())
            else {
                continue;
            };
            let other = |m: usize| v.pose[t.members[m].0];
            if t.kind == 0 && t.anchor == r {
                // every pair moves with the pin
                let held = (0..pairs.len()).any(|m| v.limit_pair_at(b, l, m, p, other(m)) <= most);
                if !held {
                    out.push(t.members[near].0);
                }
            } else if t.kind == 1 && t.members[near].0 == r {
                let mut now = pairs.to_vec();
                for m in (0..now.len()).filter(|&m| t.members[m].0 == r) {
                    now[m] = v.limit_pair_at(b, l, m, v.pose[t.anchor], p);
                }
                if v.limit_value(b, l, &now) > most {
                    out.push(t.anchor);
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The parts whose claim on `r` a move of `r` alone to `p` would put further
    /// past its limit, and theirs in turn (`Model.claim_tethered`).
    fn claims_held(&self, r: usize, p: Pose) -> Vec<usize> {
        let (b, v) = (&self.b, &self.v);
        let was = self.pose(r);
        let mut moved = vec![(r, p)];
        let mut k = 0;
        while k < moved.len() {
            let (a, pa) = moved[k];
            k += 1;
            for &c in &b.parts[a].claimed {
                let s = b.claims[c as usize].a;
                if b.parts[s].locked || b.claims[c as usize].most.is_none() || moved.iter().any(|q| q.0 == s) {
                    continue;
                }
                if v.claim_over_at(b, c as usize, self.pose(s), pa) > v.claim(c as usize).1 + EPS {
                    moved.push((s, follow(was, p, self.pose(s))));
                }
            }
        }
        moved[1..].iter().map(|q| q.0).collect()
    }

    fn draw(&mut self, kind: usize, reach: f64) -> Option<Move> {
        if self.movable.is_empty() {
            return None;
        }
        match kind {
            SHIFT => {
                let r = self.rng.pick(&self.movable);
                let p = self.pose(r);
                let (dx, dy) = (self.rng.between(-reach, reach), self.rng.between(-reach, reach));
                Some(vec![(r as u32, Pose { x: p.x + dx, y: p.y + dy, a: p.a })])
            }
            TURN => {
                let r = self.rng.pick(&self.movable);
                let p = self.pose(r);
                let turns: Vec<u16> = match &self.seats[r] {
                    Some(s) => s.lines.iter().map(|l| l.0).collect(),
                    None => (0..4).collect(),
                };
                let turns: Vec<u16> =
                    turns.into_iter().filter(|&a| a != p.a && !(self.no_flip[r] && a == turned(p.a, 2))).collect();
                if turns.is_empty() {
                    return None;
                }
                let a = turns[self.rng.below(turns.len())];
                Some(vec![(r as u32, Pose { a, ..p })])
            }
            SWAP => {
                let r = self.rng.pick(&self.movable);
                if self.twins[r].is_empty() {
                    return None;
                }
                let o = self.rng.pick(&self.twins[r]);
                Some(vec![(r as u32, self.pose(o)), (o as u32, self.pose(r))])
            }
            JUMP => {
                let r = self.rng.pick(&self.movable);
                let b = &self.b;
                if let Some(&t) = b.parts[r].templates.iter().find(|&&t| b.templates[t as usize].1 == r) {
                    return Some(vec![(r as u32, self.v.template_pose(b, t as usize))]);
                }
                let (tx, ty) = self.target(r);
                let a = self.quarter();
                let c = self.b.tab(r, a).rect;
                Some(vec![(r as u32, Pose { x: tx - (c[0] + c[2]) / 2.0, y: ty - (c[1] + c[3]) / 2.0, a })])
            }
            DOCK => self.dock(),
            GROUP_SHIFT => {
                if self.groups.is_empty() {
                    return None;
                }
                let g = self.rng.below(self.groups.len());
                let (dx, dy) = (self.rng.between(-reach, reach), self.rng.between(-reach, reach));
                Some(
                    self.groups[g]
                        .iter()
                        .map(|&r| {
                            let p = self.pose(r as usize);
                            (r, Pose { x: p.x + dx, y: p.y + dy, a: p.a })
                        })
                        .collect(),
                )
            }
            GROUP_TURN => {
                if self.groups.is_empty() {
                    return None;
                }
                let g = self.rng.below(self.groups.len());
                let q = 1 + self.rng.below(3) as u16;
                let (cx, cy) = self.centre(&self.groups[g]);
                Some(
                    self.groups[g]
                        .iter()
                        .map(|&r| {
                            let p = self.pose(r as usize);
                            let (x, y) = spin(p.x - cx, p.y - cy, q);
                            (r, Pose { x: cx + x, y: cy + y, a: turned(p.a, q) })
                        })
                        .collect(),
                )
            }
            GROUP_SWAP => {
                let n = self.free_groups.len();
                if n < 2 {
                    return None;
                }
                let i = self.rng.below(n);
                let j = (i + 1 + self.rng.below(n - 1)) % n;
                let (a, c) = (&self.free_groups[i], &self.free_groups[j]);
                let (ca, cc) = (self.centre(a), self.centre(c));
                let mut out = Move::with_capacity(a.len() + c.len());
                for (m, f, t) in [(a, ca, cc), (c, cc, ca)] {
                    for &r in m {
                        let p = self.pose(r as usize);
                        // two groups can share no part: each part has one place
                        if !out.iter().any(|q| q.0 == r) {
                            out.push((r, Pose { x: p.x + t.0 - f.0, y: p.y + t.1 - f.1, a: p.a }));
                        }
                    }
                }
                Some(out)
            }
            _ => {
                let r = self.rng.pick(&self.movable);
                self.escape(r, false, false)
            }
        }
    }

    /// A part against the part its nearest partner pad is on, on one of its
    /// nets: on one of its four sides, the two pads in line.
    fn dock(&mut self) -> Option<Move> {
        let r = self.rng.pick(&self.movable);
        let nets: Vec<u32> = self.b.parts[r].nets.iter().copied().filter(|&m| (m as usize) < self.b.signals).collect();
        if nets.is_empty() {
            return None;
        }
        let m = nets[self.rng.below(nets.len())] as usize;
        let (a, side) = (self.quarter(), self.rng.below(4));
        let (b, v) = (&self.b, &self.v);
        let mine = v.net_pads(b, m).find(|q| q.2 == r)?;
        let (x, y, q) = v.net_pads(b, m).filter(|q| q.2 != r).min_by(|p, q| {
            let d = |q: &(f64, f64, usize)| (q.0 - mine.0).abs() + (q.1 - mine.1).abs();
            d(p).total_cmp(&d(q))
        })?;
        let other = v.court(q);
        let t = b.tab(r, a);
        let c = t.rect;
        let k = b.nets[m].pads.iter().map(|&g| g as usize).find(|&g| b.pad_part[g] as usize == r)? - b.parts[r].pad0;
        let o = t.pads[k];
        let gap = b.clearance + 1e-3;
        let (x, y) = match side {
            0 => (other[2] + gap - c[0], y - o[1]),
            1 => (other[0] - gap - c[2], y - o[1]),
            2 => (x - o[0], other[3] + gap - c[1]),
            _ => (x - o[0], other[1] - gap - c[3]),
        };
        Some(vec![(r as u32, Pose { x, y, a })])
    }

    // -- out of an overlap -----------------------------------------------------------
    /// The place of least overlap of `r` among some drawn over the board. Where
    /// Python has a say in the overlap it is asked in the order of what is known
    /// without it, until no place left can be better.
    fn somewhere(&mut self, r: usize) -> (f64, Pose) {
        let i = self.b.inner;
        let now = self.pose(r).a;
        let (mut best, mut open) = ((INF, self.pose(r)), vec![]);
        for _ in 0..self.m.tries {
            let a = self.quarter();
            let c = self.b.tab(r, a).rect;
            let (w, h) = (c[2] - c[0], c[3] - c[1]);
            let x = self.rng.between(i[0] + w / 2.0, (i[0] + w / 2.0).max(i[2] - w / 2.0));
            let y = self.rng.between(i[1] + h / 2.0, (i[1] + h / 2.0).max(i[3] - h / 2.0));
            let mut p = Pose { x: x - (c[0] + c[2]) / 2.0, y: y - (c[1] + c[3]) / 2.0, a };
            if let Some(s) = &self.seats[r] {
                p = s.project(p, now);
            }
            let (v, more) = self.v.overlap_at(&self.b, r, p);
            if more {
                open.push((v, p));
            } else if v < best.0 {
                best = (v, p);
            }
        }
        open.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (v, p) in open {
            if v >= best.0 {
                break;
            }
            let v = self.v.overlap_whole(&self.b, r, p);
            if v < best.0 {
                best = (v, p);
            }
        }
        best
    }

    /// `r` out of an overlap small steps cannot leave: the least-overlap place of
    /// some drawn at random, or with `shove`, when none of those is clear, the
    /// shove that lowers the overlap more; `local`, a shove or nothing.
    fn escape(&mut self, r: usize, shove: bool, local: bool) -> Option<Move> {
        let before = self.v.overlap(&self.b, &[r as u32]);
        if before <= self.m.clean {
            return None;
        }
        if local {
            return self.shove_best(r).map(|q| q.1);
        }
        let (v, p) = self.somewhere(r);
        if shove && v > self.m.clean {
            if let Some((gain, new)) = self.shove_best(r) {
                if gain < v - before {
                    return Some(new);
                }
            }
        }
        Some(vec![(r as u32, p)])
    }

    fn onto(&self, r: usize, p: Pose) -> Pose {
        let (c, i) = (self.b.rect(r, p), &self.b.inner);
        Pose {
            x: p.x + (i[0] - c[0]).max(0.0) - (c[2] - i[2]).max(0.0),
            y: p.y + (i[1] - c[1]).max(0.0) - (c[3] - i[3]).max(0.0),
            a: p.a,
        }
    }

    /// `r` moved by (dx, dy), and each movable part it then overlaps pushed out
    /// of its way by the shortest straight step that clears it on the board --
    /// one clear of the fixed parts and of `r` first -- and so on.
    fn shove(&mut self, r: usize, dx: f64, dy: f64) -> Option<Move> {
        let p = self.pose(r);
        let first = self.onto(r, Pose { x: p.x + dx, y: p.y + dy, a: p.a });
        let mut was = vec![(r as u32, p)];
        self.v.stand(&self.b, r, first);
        let (mut queue, mut pushes, mut k, e) = (vec![r], 0, 0, self.m.shove_gap);
        let mut ok = true;
        'push: while k < queue.len() {
            let a = queue[k];
            k += 1;
            let here = self.pose(a);
            let g = self.v.grown(a);
            for q in self.v.hits(&self.b, a, here) {
                let q = q as usize;
                if q == r || !self.free[q] {
                    continue;
                }
                let (o, c) = (self.pose(q), self.v.grown(q));
                let mut best: Option<((bool, bool, f64), Pose)> = None;
                for (sx, sy) in
                    [(g[2] - c[0] + e, 0.0), (g[0] - c[2] - e, 0.0), (0.0, g[3] - c[1] + e), (0.0, g[1] - c[3] - e)]
                {
                    let p = self.onto(q, Pose { x: o.x + sx, y: o.y + sy, a: o.a });
                    let h = grow(&self.b.rect(q, p), self.b.half);
                    let fixed: f64 = self
                        .v
                        .hits(&self.b, q, p)
                        .into_iter()
                        .filter(|&f| f as usize == r || !self.free[f as usize])
                        .map(|f| lap(&h, &self.v.grown(f as usize)))
                        .sum();
                    let key = (lap(&g, &h) > self.m.clean, fixed > self.m.clean, sx.abs() + sy.abs());
                    if best.as_ref().is_none_or(|b| key < b.0) {
                        best = Some((key, p));
                    }
                }
                if !was.iter().any(|w| w.0 as usize == q) {
                    was.push((q as u32, o));
                }
                self.v.stand(&self.b, q, best?.1);
                queue.push(q);
                pushes += 1;
                if was.len() > self.m.shove || pushes > 4 * self.m.shove {
                    ok = false;
                    break 'push;
                }
            }
        }
        let new: Move = was.iter().map(|w| (w.0, self.pose(w.0 as usize))).collect();
        for &(q, p) in &was {
            self.v.stand(&self.b, q as usize, p);
        }
        if ok {
            Some(new)
        } else {
            None
        }
    }

    /// Of the straight steps that clear each part or cutout `r` overlaps, the
    /// shove that lowers the overlap and is the cheapest as the trial weighs it.
    fn shove_best(&mut self, r: usize) -> Option<(f64, Move)> {
        let (here, g, e) = (self.pose(r), self.v.grown(r), self.m.shove_gap);
        let mut steps: Vec<(f64, f64)> = vec![];
        let hit = self.v.hits(&self.b, r, here);
        let holes = self.b.cutout_boxes();
        let boxes = hit.iter().map(|&q| self.v.grown(q as usize)).chain(holes.into_iter().filter(|c| lap(c, &g) > 0.0));
        for c in boxes {
            steps.extend([
                (c[0] - g[2] - e, 0.0),
                (c[2] - g[0] + e, 0.0),
                (0.0, c[1] - g[3] - e),
                (0.0, c[3] - g[1] + e),
            ]);
        }
        steps.sort_by(|a, b| a.partial_cmp(b).unwrap());
        steps.dedup();
        let mut best: Option<(f64, f64, Move)> = None;
        for (dx, dy) in steps {
            let Some(new) = self.shove(r, dx, dy) else { continue };
            let w = self.v.weigh(&self.b, &new, self.lam, INF, false);
            if w.over >= -self.m.clean {
                continue;
            }
            let d = w.cost + self.lam * w.over;
            if best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, w.over, new));
            }
        }
        best.map(|b| (b.1, b.2))
    }

    // -- the run ------------------------------------------------------------------------
    /// The most a move may cost to be taken at temperature `t`: the one draw.
    #[inline]
    fn cut(&mut self, t: f64) -> f64 {
        if t > 0.0 {
            -t * (1.0 - self.rng.unit()).ln()
        } else {
            0.0
        }
    }

    fn anneal(&mut self, from: usize, to: usize, moves: usize, t0: f64, late: usize) {
        let mut w = self.m.weights;
        if from >= late {
            w[GROUP_TURN] = 0.0;
            w[GROUP_SWAP] = 0.0;
        }
        let (l0, l1) = self.m.lam;
        let reach0 = self.reach();
        for k in from..to {
            let frac = k as f64 / moves as f64;
            let t = t0 * (self.m.cold / t0).powf(frac);
            self.lam = l0 * (l1 / l0).powf(frac);
            let reach = (reach0 * (1.0 - frac) * (1.0 - frac)).max(0.1);
            if k == late {
                w[GROUP_TURN] = 0.0;
                w[GROUP_SWAP] = 0.0;
            }
            let mut u = self.rng.unit() * w.iter().sum::<f64>();
            let mut kind = 0;
            while kind < KINDS - 1 && u >= w[kind] {
                u -= w[kind];
                kind += 1;
            }
            self.run.tried[kind] += 1;
            let Some(new) = self.propose(kind, reach) else { continue };
            self.run.made += 1;
            if new.iter().all(|q| self.v.pose[q.0 as usize] == q.1) {
                self.run.kept[kind] += 1; // a turn that changes nothing
                continue;
            }
            let cut = self.cut(t);
            let got = self.v.weigh(&self.b, &new, self.lam, cut, true);
            if got.kept {
                let r = &mut self.run;
                r.kept[kind] += 1;
                r.cost += got.cost;
                r.over = (r.over + got.over).max(0.0);
                if r.over < self.m.clean && r.cost < r.best - 1e-9 {
                    r.best = r.cost;
                    match &mut r.poses {
                        Some(p) => p.copy_from_slice(&self.v.pose),
                        None => r.poses = Some(self.v.pose.clone()),
                    }
                }
            }
        }
    }

    fn turn(&self, a: f64) -> PyResult<u16> {
        let n = a.rem_euclid(360.0);
        self.b
            .turns
            .iter()
            .position(|t| (t - n).abs() < 1e-6 || (t - n).abs() > 360.0 - 1e-6)
            .map(|k| k as u16)
            .ok_or_else(|| PyValueError::new_err(format!("no part is drawn at {a} degrees")))
    }

    fn checked(&self, r: usize, x: f64, y: f64, a: f64) -> PyResult<(u32, Pose)> {
        let a = self.turn(a)?;
        if r >= self.b.parts.len() || !self.b.has(r, a) {
            return Err(PyValueError::new_err(format!("part {r} is not drawn at that turn")));
        }
        Ok((r as u32, Pose { x, y, a }))
    }
}

type Place = (f64, f64, f64);

#[pymethods]
impl Placement {
    /// The board (`place_model.Spec`, `Moves`: two dicts `simple.Model` and
    /// `simple_anneal.Annealer` fill), every part's place, and the two questions
    /// only Python answers: `band(part, x, y, turn)` mm into a rule area's band,
    /// `heights(part, x, y, turn, part, x, y, turn)` a pair's verdict.
    #[new]
    #[pyo3(signature = (spec, moves, poses, band=None, heights=None))]
    fn new(
        spec: Spec,
        moves: Moves,
        poses: Vec<Place>,
        band: Option<Py<PyAny>>,
        heights: Option<Py<PyAny>>,
    ) -> PyResult<Placement> {
        let drawn = spec.nets.iter().map(|q| q.3).collect();
        let b = Board::new(spec, Ask { band, heights })?;
        let n = b.parts.len();
        if poses.len() != n || moves.twins.len() != n {
            return Err(PyValueError::new_err("one place and one list of twins for each part"));
        }
        let mut cap = vec![None; n];
        for (k, c) in b.clusters.iter().enumerate() {
            for (i, q) in c.caps.iter().enumerate() {
                cap[q.0] = Some((k, i));
            }
        }
        let on = |v: &[usize]| {
            let mut f = vec![false; n];
            v.iter().for_each(|&r| f[r] = true);
            f
        };
        let small =
            |v: &[Vec<usize>]| -> Vec<Vec<u32>> { v.iter().map(|m| m.iter().map(|&r| r as u32).collect()).collect() };
        let mut seats: Vec<Option<Seat>> = (0..n).map(|_| None).collect();
        for s in &moves.seats {
            if s.lines.is_empty() {
                return Err(PyValueError::new_err("a seat without a line"));
            }
            seats[s.part] = Some(Seat {
                along_x: s.axis == 0,
                lines: s.lines.iter().map(|l| (l.0 as u16, l.1, l.2.clone())).collect(),
            });
        }
        let first: Vec<Pose> = vec![Pose { x: 0.0, y: 0.0, a: 0 }; n];
        let mut p = Placement {
            v: Live::new(&b, &first),
            rng: Rng::new(0),
            lam: moves.lam.0,
            run: Run { cost: 0.0, over: 0.0, best: INF, poses: None, tried: [0; KINDS], kept: [0; KINDS], made: 0 },
            movable: moves.movable.iter().map(|&r| r as u32).collect(),
            free: on(&moves.movable),
            groups: small(&moves.groups),
            free_groups: small(&moves.free),
            twins: small(&moves.twins),
            alike: on(&moves.alike),
            seats,
            no_flip: vec![false; n],
            cap,
            drawn,
            m: moves,
            b,
        };
        p.put(poses)?;
        Ok(p)
    }

    /// Every part put where `poses` says, (x, y, degrees) each, and everything
    /// weighed anew.
    fn put(&mut self, poses: Vec<Place>) -> PyResult<()> {
        if poses.len() != self.b.parts.len() {
            return Err(PyValueError::new_err("one place for each part"));
        }
        for (r, &(x, y, a)) in poses.iter().enumerate() {
            self.v.pose[r] = self.checked(r, x, y, a)?.1;
        }
        self.v.rebuild(&self.b);
        Ok(())
    }

    fn poses(&self) -> Vec<Place> {
        self.v.pose.iter().map(|p| (p.x, p.y, self.b.turns[p.a as usize])).collect()
    }

    /// The best arrangement without an overlap the run has seen, or None.
    fn best(&self) -> Option<Vec<Place>> {
        let p = self.run.poses.as_ref()?;
        Some(p.iter().map(|p| (p.x, p.y, self.b.turns[p.a as usize])).collect())
    }

    /// The cost by term, as `simple.Model.total` names them.
    fn totals<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let t = self.v.totals(&self.b);
        let d = PyDict::new(py);
        // a sum of nothing is -0.0
        let sum = |v: &[f64]| v.iter().sum::<f64>() + 0.0;
        d.set_item("wire", t.wire)?;
        d.set_item("crossings", t.crossings)?;
        d.set_item("claims", t.claims + 0.0)?;
        d.set_item("decaps", t.decaps + 0.0)?;
        d.set_item("groups", sum(&t.groups))?;
        d.set_item("per_group", t.groups)?;
        d.set_item("hints", sum(&t.hints))?;
        d.set_item("per_hint", t.hints)?;
        d.set_item("halo", t.halo)?;
        d.set_item("congestion", t.congestion)?;
        d.set_item("pad_hits", t.pad_hits as f64)?;
        d.set_item("decap_limits", t.limits + 0.0)?;
        d.set_item("claim_limits", t.claim_limits + 0.0)?;
        d.set_item("template", t.templates + 0.0)?;
        d.set_item("keep_away", t.keep)?;
        d.set_item("keep_away_broken", self.v.keep_broken(&self.b))?;
        d.set_item("cost", t.cost)?;
        Ok(d)
    }

    /// Per claim: its distance and its mm past its limit; per pad it names, the
    /// gap to its partner.
    fn claims(&self) -> Vec<(f64, f64, Vec<f64>)> {
        (0..self.b.claims.len())
            .map(|c| {
                let (d, o) = self.v.claim(c);
                (d, o, self.v.claim_gaps(&self.b, c))
            })
            .collect()
    }

    /// Per decap limit: its value and its distance to each member (None: no
    /// pads to measure).
    fn limits(&self) -> Vec<(f64, Vec<Option<f64>>)> {
        (0..self.b.limits.len())
            .map(|l| {
                let (v, p) = self.v.limit(l);
                (v, p.iter().map(|&d| (d < INF).then_some(d)).collect())
            })
            .collect()
    }

    /// mm past each decap limit and claim limit the parts of `new` have a share
    /// in: where they stand, and where `new` puts them.
    fn past_limits(&self, new: Vec<(usize, f64, f64, f64)>) -> PyResult<Vec<(f64, f64)>> {
        let new = new.into_iter().map(|q| self.checked(q.0, q.1, q.2, q.3)).collect::<PyResult<Move>>()?;
        Ok(self.v.past_limits(&self.b, &new))
    }

    /// Per hint, its gap.
    fn gaps(&self) -> Vec<f64> {
        (0..self.b.hints.len()).map(|h| self.v.hint_now(h)).collect()
    }

    /// Where part `r` wants to be.
    fn wants(&self, r: usize) -> (f64, f64) {
        self.target(r)
    }

    /// The overlap (mm2) of every pair with a part of `parts` (all that may
    /// move when None), each once, and what each is charged by itself.
    #[pyo3(signature = (parts=None))]
    fn overlap(&mut self, parts: Option<Vec<u32>>) -> f64 {
        let mut mine = parts.unwrap_or_else(|| self.movable.clone());
        mine.sort_unstable();
        self.v.overlap(&self.b, &mine)
    }

    /// What moving these parts there would change: (the cost, the overlap).
    fn weigh(&mut self, new: Vec<(usize, f64, f64, f64)>) -> PyResult<(f64, f64)> {
        let new = new.into_iter().map(|q| self.checked(q.0, q.1, q.2, q.3)).collect::<PyResult<Move>>()?;
        let w = self.v.weigh(&self.b, &new, self.lam, INF, false);
        Ok((w.cost, w.over))
    }

    /// These parts moved there, if it costs less than `most` (the overlap at its
    /// present weight) or nothing at all: what it changed, or None.
    #[pyo3(signature = (new, most=None))]
    fn step(&mut self, new: Vec<(usize, f64, f64, f64)>, most: Option<f64>) -> PyResult<Option<(f64, f64)>> {
        let new = new.into_iter().map(|q| self.checked(q.0, q.1, q.2, q.3)).collect::<PyResult<Move>>()?;
        let w = self.v.weigh(&self.b, &new, self.lam, most.unwrap_or(INF), true);
        Ok(w.kept.then_some((w.cost, w.over)))
    }

    /// The random stream begun anew from `seed`.
    fn seed(&mut self, seed: u64) {
        self.rng = Rng::new(seed);
    }

    /// The stream as it stands, and put back.
    fn stream(&self) -> [u64; 4] {
        self.rng.0
    }

    fn resume(&mut self, stream: [u64; 4]) {
        self.rng = Rng(stream);
    }

    /// The seated parts that no longer turn half round.
    fn hold(&mut self, parts: Vec<usize>) {
        self.no_flip.fill(false);
        parts.iter().for_each(|&r| self.no_flip[r] = true);
    }

    /// The overlap's weight, as it stands or set.
    #[pyo3(signature = (value=None))]
    fn weight(&mut self, value: Option<f64>) -> f64 {
        self.lam = value.unwrap_or(self.lam);
        self.lam
    }

    /// The temperature at which a shift that changes the cost by the median
    /// amount, either way, is taken uphill as often as `accept` says. The
    /// overlap is left out: from a scatter most moves lower it.
    fn start_temperature(&mut self, samples: usize) -> f64 {
        let reach = self.reach();
        let mut d = vec![];
        for _ in 0..if self.movable.is_empty() { 0 } else { samples } {
            let r = self.rng.pick(&self.movable);
            let p = self.pose(r);
            let (dx, dy) = (self.rng.between(-reach, reach), self.rng.between(-reach, reach));
            let mut q = Pose { x: p.x + dx, y: p.y + dy, a: p.a };
            if let Some(s) = &self.seats[r] {
                q = s.project(q, p.a);
            }
            let c = self.v.weigh(&self.b, &[(r as u32, q)], 0.0, INF, false).cost.abs();
            if c > 1e-9 {
                d.push(c);
            }
        }
        if d.is_empty() {
            return 1.0;
        }
        d.sort_by(f64::total_cmp);
        d[d.len() / 2] / -self.m.accept.ln()
    }

    /// A run begun where the parts stand: its cost and its overlap.
    fn begin(&mut self) -> (f64, f64) {
        let cost = self.v.totals(&self.b).cost;
        let over = self.v.overlap(&self.b, &self.movable.clone());
        let clean = over < self.m.clean;
        self.run = Run {
            cost,
            over,
            best: if clean { cost } else { INF },
            poses: clean.then(|| self.v.pose.clone()),
            ..self.run.clone()
        };
        (cost, over)
    }

    /// Moves `from` to `to` of `moves`, from temperature `t0` down; from move
    /// `late` on no group turns or changes places. Returns the cost, the
    /// overlap, the best cost without one, and the moves made and kept so far.
    fn run(
        &mut self,
        py: Python<'_>,
        from: usize,
        to: usize,
        moves: usize,
        t0: f64,
        late: usize,
    ) -> (f64, f64, f64, u64, u64) {
        py.detach(|| self.anneal(from, to, moves, t0, late));
        let r = &self.run;
        (r.cost, r.over, r.best, r.made, r.kept.iter().sum())
    }

    /// The moves tried and kept by kind, and the counts begun anew.
    fn counts(&mut self) -> Vec<(u64, u64)> {
        let out = self.run.tried.iter().copied().zip(self.run.kept).collect();
        self.run.tried = [0; KINDS];
        self.run.kept = [0; KINDS];
        self.run.made = 0;
        out
    }

    /// An arrangement that never came clean mended where it stands
    /// (`Annealer.repair`): each part of `parts` still overlapping escapes, with
    /// a shove or, `local`, by a shove alone, kept by the run's own rule at
    /// temperature `t`. `guard(moves, taken)` is asked before each: the move, and
    /// the places taken since it was last asked. Returns the overlap left.
    #[pyo3(signature = (t, parts=None, local=false, guard=None))]
    fn repair(
        &mut self,
        py: Python<'_>,
        t: f64,
        parts: Option<Vec<u32>>,
        local: bool,
        guard: Option<Py<PyAny>>,
    ) -> PyResult<f64> {
        let mut pick = parts.unwrap_or_else(|| self.movable.clone());
        pick.retain(|&r| self.free[r as usize]);
        pick.sort_unstable();
        let mut taken: Vec<(u32, f64, f64, f64)> = vec![];
        let named = |p: &Placement, m: &Move| -> Vec<(u32, f64, f64, f64)> {
            m.iter().map(|q| (q.0, q.1.x, q.1.y, p.b.turns[q.1.a as usize])).collect()
        };
        for _ in 0..self.m.rounds {
            let stuck: Vec<u32> =
                pick.iter().copied().filter(|&r| self.v.overlap(&self.b, &[r]) > self.m.clean).collect();
            if stuck.is_empty() {
                break;
            }
            for r in stuck {
                let Some(new) = self.escape(r as usize, true, local) else { continue };
                if let Some(g) = &guard {
                    let ok: bool = g.call1(py, (named(self, &new), std::mem::take(&mut taken)))?.extract(py)?;
                    if !ok {
                        continue;
                    }
                }
                let cut = self.cut(t);
                if self.v.weigh(&self.b, &new, self.lam, cut, true).kept {
                    taken.extend(named(self, &new));
                }
            }
        }
        Ok(self.v.overlap(&self.b, &self.movable.clone()))
    }
}

impl Board {
    /// The cutouts' boxes, as near as the outline lets a courtyard come.
    fn cutout_boxes(&self) -> Vec<R4> {
        let (m, c) = self.cutouts();
        c.iter()
            .map(|c| {
                let h = c.iter().fold([INF, INF, -INF, -INF], |h: R4, p| {
                    [h[0].min(p[0]), h[1].min(p[1]), h[2].max(p[0]), h[3].max(p[1])]
                });
                grow(&at(&h, 0.0, 0.0), m + self.half)
            })
            .collect()
    }
}
