//! The two lines of a differential pair where they run side by side: is the gap between them what the board asks.

use super::board::*;
use super::checks::*;
use super::geom::*;
use super::rules::*;

/// Two tracks side by side: the stretch of each that faces the other, and how far apart those stretches are, copper to copper
struct Facing {
    p: (P, P),
    n: (P, P),
    gap: f64,
}

fn facing(t: &Track, u: &Track) -> Option<Facing> {
    let (d, e) = ((t.b.x as f64 - t.a.x as f64, t.b.y as f64 - t.a.y as f64), (u.b.x as f64 - u.a.x as f64, u.b.y as f64 - u.a.y as f64));
    let (l2, m2) = (d.0 * d.0 + d.1 * d.1, e.0 * e.0 + e.1 * e.1);
    if l2 <= 2.0 || m2 <= 2.0 {
        return None;
    }
    // side by side: their lines meet nowhere a board could reach
    let c = d.0 * e.1 - d.1 * e.0;
    if c != 0.0 {
        let s = ((u.a.x as f64 - t.a.x as f64) * e.1 - (u.a.y as f64 - t.a.y as f64) * e.0) / c;
        let (x, y) = (t.a.x as f64 + s * d.0, t.a.y as f64 + s * d.1);
        if x.abs() < i32::MAX as f64 && y.abs() < i32::MAX as f64 {
            return None;
        }
    }
    let along = |q: P, a: P, v: (f64, f64), v2: f64| ((q.x as f64 - a.x as f64) * v.0 + (q.y as f64 - a.y as f64) * v.1) / v2;
    let (s0, s1) = (along(u.a, t.a, d, l2), along(u.b, t.a, d, l2));
    let (lo, hi) = (s0.min(s1).max(0.0), s0.max(s1).min(1.0));
    if lo >= hi {
        return None;
    }
    let at = |s: f64| p((t.a.x as f64 + s * d.0).round() as i32, (t.a.y as f64 + s * d.1).round() as i32);
    let (c0, c1) = (at(lo), at(hi));
    let (n0, n1) = (foot(c0, u.a, u.b), foot(c1, u.a, u.b));
    let off = lines_off2(c0, c1, n0, n1).sqrt().floor();
    Some(Facing { p: (c0, c1), n: (n0, n1), gap: off - ((t.w + u.w) / 2) as f64 })
}

impl Checks<'_> {
    pub fn pair_gaps(&mut self) {
        let b = self.b;
        // the positive line of each pair, its partner's tracks beside it
        let mut of: rustc_hash::FxHashMap<u32, Vec<u32>> = Default::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Track && i.net != 0 && self.r.partner[i.net as usize] != 0 {
                of.entry(i.net).or_default().push(k as u32);
            }
        }
        let mut nets: Vec<u32> = of.keys().copied().filter(|&n| self.r.positive(n)).collect();
        nets.sort();
        for p_net in nets {
            let Some(other) = of.get(&self.r.partner[p_net as usize]) else { continue };
            for &k in &of[&p_net] {
                let i = &b.items[k as usize];
                let t = &b.tracks[i.of as usize];
                for &m in other {
                    let j = &b.items[m as usize];
                    let u = &b.tracks[j.of as usize];
                    if u.layer != t.layer {
                        continue;
                    }
                    let (ti, tj) = (Thing::Item(k, i), Thing::Item(m, j));
                    let (mut lo, mut hi) = (Limit { min: self.r.mins.clearance, from: From::Board }, None);
                    if let Some((r, c)) = self.r.said(b, K::PairGap, &ti, Some(&tj), Some(t.layer)) {
                        if let Some(v) = c.min {
                            lo = Limit { min: v, from: From::Rule(r) };
                        }
                        hi = c.max.map(|v| Limit { min: v, from: From::Rule(r) });
                    }
                    // (a wide gap is only wrong where the two belong together at all: nearer than any other copper, which is not looked at here)
                    let far = hi.as_ref().map_or(lo.min, |h: &Limit| (3.0 * h.min).max(lo.min));
                    if !i.bx.grown(far.ceil() as i32).meets(&j.bx) {
                        continue;
                    }
                    let Some(f) = facing(t, u) else { continue };
                    let (lim, word) = if lo.min > 0.0 && f.gap < lo.min - PLAY {
                        (lo, "minimum")
                    } else if let Some(h) = hi.filter(|h| f.gap > h.min + PLAY) {
                        (h, "maximum")
                    } else {
                        continue;
                    };
                    if self.between(k, m, &f, t.layer) {
                        continue;
                    }
                    let from = match lim.from {
                        From::Board => format!("netclass '{}' (diff pair)", self.r.gap_of(p_net)),
                        From::Rule(k) => self.r.rules[k as usize].name.clone(),
                        _ => self.origin(&lim),
                    };
                    let (a, c) = told(lim.min, f.gap);
                    let words = format!("Differential pair gap out of range ({from} {word} gap {a}; actual {c})");
                    self.say("diff_pair_gap_out_of_range", words, vec![Who::Item(k), Who::Item(m)], f.p.0, t.layer, lim.from);
                }
            }
        }
    }

    /// does other copper stand between the two where they face each other
    fn between(&mut self, k: u32, m: u32, f: &Facing, l: u8) -> bool {
        let b = self.b;
        let (a, c) = {
            let mut best = (f64::MAX, f.p.0, f.n.0);
            for (x, y) in [(f.p.0, foot(f.p.0, f.n.0, f.n.1)), (f.p.1, foot(f.p.1, f.n.0, f.n.1)), (foot(f.n.0, f.p.0, f.p.1), f.n.0), (foot(f.n.1, f.p.0, f.p.1), f.n.1)] {
                if x.to2(y) < best.0 {
                    best = (x.to2(y), x, y);
                }
            }
            (best.1, best.2)
        };
        let line = [Prim::line(a, c, 0)];
        let ends = [f.p.0, f.p.1, f.n.0, f.n.1];
        let mut hit = false;
        for j in self.in_box(&line[0].bx) {
            let i = &b.items[j as usize];
            if j == k || j == m || i.cu >> l & 1 == 0 {
                continue;
            }
            let shape = b.shape_on(i, l);
            let holds = |q: P| gaps(&b.pool, &[Prim::disc(q, 0)], shape, 0.0).is_some();
            let passes = match i.kind {
                Kind::Pad => [k, m].iter().any(|&t| {
                    let t = &b.tracks[b.items[t as usize].of as usize];
                    holds(t.a) != holds(t.b)
                }),
                Kind::Drawn => false,
                _ => ends.iter().any(|&q| holds(q)),
            };
            hit |= !passes && touch(&b.pool, &line, shape);
        }
        hit
    }
}
