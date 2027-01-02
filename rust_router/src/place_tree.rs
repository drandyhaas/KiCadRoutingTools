//! The trees of a placement's nets of many pads (place_model.rs); a rail has
//! hundreds on a large board.
//!
//! `big_tree` is the whole tree from nothing. `Trunk` keeps a rail's tree as it
//! stands and says how long it would be with one of its pads somewhere else: the
//! tree without that pad, its pieces joined again by the shortest ways between
//! them, and the pad put back in by one pass up the tree.

type R4 = [f64; 4];

const NOWHERE: R4 = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];

/// Room to work in.
#[derive(Clone, Default)]
pub struct Work {
    // `big_tree`: the points still outside, how near the tree each is and to
    // which that joined; and those that joined, in that order
    xs: Vec<u16>,
    ys: Vec<u16>,
    pad: Vec<u32>,
    to: Vec<u16>,
    low: Vec<u16>,
    gone: Vec<u16>,
    joined: Vec<u32>,
    // `Trunk::moved`: each point's piece, its new place in the order; the points
    // of the joined pieces, each after the one it hangs on
    piece: Vec<u16>,
    place: Vec<u16>,
    x: Vec<f32>,
    y: Vec<f32>,
    on: Vec<u16>,
    l: Vec<f32>,
    far: Vec<f32>,
    out: Vec<(u16, u16, f32)>,
    spot: Vec<u16>,
}

/// A net of this many pads has its tree by `big_tree`.
pub const MANY: usize = 8;

/// The tree of a net of many pads (a rail has hundreds on a large board): its
/// length and box, its edges added to `ep`, each from a pad already in the tree
/// to one that joins. Prim, the points swapped out of the way as they join; what
/// is nearer is decided on a grid of some 65,000 steps across the net, the length
/// is its edges' own.
pub fn big_tree(pads: &[u32], x: &[f64], y: &[f64], s: &mut Work, ep: &mut Vec<[u32; 2]>) -> (f64, R4) {
    let mut bx = NOWHERE;
    for &g in pads {
        let (u, v) = (x[g as usize], y[g as usize]);
        bx = [bx[0].min(u), bx[1].min(v), bx[2].max(u), bx[3].max(v)];
    }
    let step = 65000.0 / (bx[2] - bx[0] + bx[3] - bx[1]).max(1e-3);
    let mut k = pads.len() - 1;
    for (v, of, o) in [(&mut s.xs, x, bx[0]), (&mut s.ys, y, bx[1])] {
        v.clear();
        v.extend(pads.iter().map(|&g| ((of[g as usize] - o) * step) as u16));
    }
    // eight at a time: a place no point outside is in (`gone`) stays at `FAR`
    const L: usize = 8;
    const FAR: u16 = u16::MAX;
    let all = pads.len().next_multiple_of(L);
    for v in [&mut s.xs, &mut s.ys] {
        v.resize(all, 0);
    }
    s.pad.clear();
    s.pad.extend_from_slice(pads);
    s.low.clear();
    s.low.resize(all, FAR);
    s.to.clear();
    s.to.resize(all, 0);
    s.gone.clear();
    s.gone.resize(k, 0);
    s.gone.resize(all, FAR);
    // the tree's points, in the order they join
    s.joined.clear();
    s.joined.resize(pads.len(), 0);
    s.joined[0] = s.pad[k];
    ep.reserve(k);
    let (mut tx, mut ty) = (s.xs[k], s.ys[k]);
    let mut total = 0.0;
    for t in 0..pads.len() - 1 {
        let up = k.next_multiple_of(L);
        let (low, to, xs, ys) = (&mut s.low[..up], &mut s.to[..up], &mut s.xs[..up], &mut s.ys[..up]);
        let gone = &mut s.gone[..up];
        for ((((low, to), x), y), gone) in low.iter_mut().zip(to.iter_mut()).zip(xs.iter()).zip(ys.iter()).zip(gone.iter()) {
            let v = (x.abs_diff(tx) + y.abs_diff(ty)) | gone;
            // by a mask, not a choice: a store that may not happen keeps the
            // compiler from taking many at a time
            let nearer = ((v < *low) as u16).wrapping_neg();
            *low = v.min(*low);
            *to = (*to & !nearer) | (t as u16 & nearer);
        }
        let d = low.iter().fold(FAR, |d, &v| d.min(v));
        let mut j = 0;
        for c in low.chunks_exact(L) {
            if c.iter().fold(false, |hit, &v| hit | (v == d)) {
                j += c.iter().position(|&v| v == d).unwrap_or(0);
                break;
            }
            j += L;
        }
        let (f, g) = (s.joined[to[j] as usize], s.pad[j]);
        let (p, q) = ((x[f as usize], y[f as usize]), (x[g as usize], y[g as usize]));
        total += (q.0 - p.0).abs() + (q.1 - p.1).abs();
        ep.push([f, g]);
        s.joined[t + 1] = g;
        (tx, ty) = (xs[j], ys[j]);
        k -= 1;
        (xs[j], ys[j], low[j], to[j]) = (xs[k], ys[k], low[k], to[k]);
        (low[k], gone[k]) = (FAR, FAR);
        s.pad[j] = s.pad[k];
    }
    (total, bx)
}

/// A rail of this many pads is kept as a `Trunk`.
pub const KEPT: usize = 24;

/// A rail's tree as it stands: its pads in an order in which each comes after the
/// one it hangs on, where they are, that one's place, and the length between.
#[derive(Clone, Default)]
pub struct Trunk {
    g: Vec<u32>,
    x: Vec<f32>,
    y: Vec<f32>,
    on: Vec<u16>,
    l: Vec<f32>,
}

/// The nearest of the points `xs`, `ys` to (x, y), and how far.
#[inline]
fn nearest(xs: &[f32], ys: &[f32], x: f32, y: f32) -> (f32, usize) {
    const L: usize = 8;
    let (mut best, mut at) = ([f32::INFINITY; L], [0u32; L]);
    let (cx, cy) = (xs.chunks_exact(L), ys.chunks_exact(L));
    let (rx, ry, whole) = (cx.remainder(), cy.remainder(), xs.len() - xs.len() % L);
    for (c, (p, q)) in cx.zip(cy).enumerate() {
        for l in 0..L {
            let v = (p[l] - x).abs() + (q[l] - y).abs();
            let less = v < best[l];
            best[l] = if less { v } else { best[l] };
            at[l] = if less { (c * L + l) as u32 } else { at[l] };
        }
    }
    let (mut d, mut j) = (f32::INFINITY, 0);
    for l in 0..L {
        if best[l] < d {
            (d, j) = (best[l], at[l] as usize);
        }
    }
    for (i, (p, q)) in rx.iter().zip(ry).enumerate() {
        let v = (p - x).abs() + (q - y).abs();
        if v < d {
            (d, j) = (v, whole + i);
        }
    }
    (d, j)
}

impl Trunk {
    /// The tree `ep`, each edge from a pad already in it to one that joins; the
    /// pads at `x`, `y`, kept as offsets from `o`.
    pub fn keep(&mut self, ep: &[[u32; 2]], x: &[f64], y: &[f64], o: [f64; 2], s: &mut Work) {
        for v in [&mut self.x, &mut self.y, &mut self.l] {
            v.clear();
        }
        self.g.clear();
        self.on.clear();
        let Some(first) = ep.first() else { return };
        s.spot.resize(x.len(), 0);
        for (i, (f, g)) in std::iter::once((first[0], first[0])).chain(ep.iter().map(|q| (q[0], q[1]))).enumerate() {
            s.spot[g as usize] = i as u16;
            let on = s.spot[f as usize];
            let (u, v) = ((x[g as usize] - o[0]) as f32, (y[g as usize] - o[1]) as f32);
            self.g.push(g);
            self.x.push(u);
            self.y.push(v);
            self.on.push(on);
            self.l.push((u - self.x[on as usize]).abs() + (v - self.y[on as usize]).abs());
        }
    }

    /// Its length with pad `g` at (x, y), an offset as the others are.
    pub fn moved(&self, g: u32, x: f32, y: f32, s: &mut Work) -> f64 {
        const GONE: u16 = u16::MAX;
        let n = self.g.len();
        let r = self.g.iter().position(|&q| q == g).expect("a pad of the rail");
        // the pieces the tree falls into without the pad
        s.piece.clear();
        let mut sizes = [0u32; 64];
        let mut pieces = 0;
        for i in 0..n {
            let on = self.on[i] as usize;
            let c = if i == r {
                GONE
            } else if i == 0 || on == r {
                pieces += 1;
                pieces - 1
            } else {
                s.piece[on]
            };
            s.piece.push(c);
            if c != GONE {
                sizes[c as usize % 64] += 1;
            }
        }
        let base = (0..pieces as usize).max_by_key(|&c| sizes[c % 64]).unwrap_or(0) as u16;
        for v in [&mut s.x, &mut s.y, &mut s.l] {
            v.clear();
        }
        s.on.clear();
        s.place.clear();
        s.place.resize(n, 0);
        s.out.clear();
        let join = |s: &mut Work, i: usize, on: u16, l: f32| {
            s.place[i] = s.x.len() as u16;
            s.x.push(self.x[i]);
            s.y.push(self.y[i]);
            s.on.push(on);
            s.l.push(l);
        };
        // the largest piece first, as it is
        for i in 0..n {
            if s.piece[i] == base {
                let top = i == 0 || self.on[i] as usize == r;
                let (on, l) = if top { (0, 0.0) } else { (s.place[self.on[i] as usize], self.l[i]) };
                join(s, i, on, l);
            } else if i != r {
                s.out.push((i as u16, 0, f32::INFINITY));
            }
        }
        // then whichever of the others is nearest to those joined, hung on by the
        // point where it is
        let mut from = 0;
        while !s.out.is_empty() {
            let mut least = (f32::INFINITY, 0);
            for k in 0..s.out.len() {
                let i = s.out[k].0 as usize;
                let (d, j) = nearest(&s.x[from..], &s.y[from..], self.x[i], self.y[i]);
                if d < s.out[k].2 {
                    (s.out[k].1, s.out[k].2) = ((from + j) as u16, d);
                }
                if s.out[k].2 < least.0 {
                    least = (s.out[k].2, k);
                }
            }
            let (mut i, on, l) = s.out[least.1];
            let c = s.piece[i as usize];
            from = s.x.len();
            // from there up to its top, each way turned round
            let (mut on, mut l) = (on, l);
            loop {
                let k = i as usize;
                join(s, k, on, l);
                s.piece[k] = GONE;
                if k == 0 || self.on[k] as usize == r {
                    break;
                }
                (on, l, i) = (s.place[k], self.l[k], self.on[k]);
            }
            let out = std::mem::take(&mut s.out);
            for q in &out {
                let k = q.0 as usize;
                if s.piece[k] == c {
                    let on = s.place[self.on[k] as usize];
                    join(s, k, on, self.l[k]);
                }
            }
            s.out = out;
            let piece = &s.piece;
            s.out.retain(|q| piece[q.0 as usize] != c && piece[q.0 as usize] != GONE);
        }
        // the pad back in: `far` is the longest step on the best way from a point
        // to it through what hangs on that point
        s.far.clear();
        s.far.extend(s.x.iter().zip(&s.y).map(|(u, v)| (u - x).abs() + (v - y).abs()));
        let mut total = 0.0f64;
        for i in (1..s.far.len()).rev() {
            let (t, l, p) = (s.far[i], s.l[i], s.on[i] as usize);
            total += t.min(l) as f64;
            s.far[p] = s.far[p].min(t.max(l));
        }
        total + s.far.first().map_or(0.0, |&t| t as f64)
    }
}
