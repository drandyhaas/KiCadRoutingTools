//! The spokes by which pads hang in the pours of their net: are there enough of them.

use super::board::*;
use super::checks::*;
use super::geom::*;
use super::links::*;
use super::rules::*;

/// How many sides KiCad gives a round line of radius R (measured: a multiple of 8, 16 at least, each side less than 0.02 mm off)
fn sides(r: f64) -> usize {
    let least = if r > 20_000.0 { (std::f64::consts::PI / (1.0 - 20_000.0 / r).acos()).round() as usize } else { 0 };
    least.div_ceil(8).max(2) * 8
}

/// The line FAR round a shape as KiCad draws it: straight sides that touch the true line from outside, each in its middle.
/// None for a shape of several pieces or with a corner that goes in.
fn line_round(pool: &[P], shape: &[Prim], far: f64) -> Option<Vec<P>> {
    use std::f64::consts::{PI, TAU};
    let [s] = shape else { return None };
    let r = s.r as f64 + far;
    let n = sides(r);
    let step = TAU / n as f64;
    // the sides: which way each looks, and the corner it stands off
    let mut way: Vec<(f64, P)> = Vec::new();
    match s.core {
        Core::Point => way.extend((0..n).map(|k| (k as f64 * step, s.a))),
        Core::Line => {
            let to = (s.b.y as f64 - s.a.y as f64).atan2(s.b.x as f64 - s.a.x as f64);
            way.extend((0..n / 2).map(|k| (to - PI / 2.0 + k as f64 * step, s.b)));
            way.extend((0..n / 2).map(|k| (to + PI / 2.0 + k as f64 * step, s.a)));
        }
        Core::Poly => {
            let mut ring = s.ring(pool).to_vec();
            if area2(&ring) < 0.0 {
                ring.reverse();
            }
            let m = ring.len();
            let out = |k: usize| {
                let (a, b) = (ring[k % m], ring[(k + 1) % m]);
                (b.y as f64 - a.y as f64).atan2(b.x as f64 - a.x as f64) - PI / 2.0
            };
            for k in 0..m {
                let (from, turn) = (out(k), (out(k + 1) - out(k)).rem_euclid(TAU));
                if turn > PI {
                    return None;
                }
                let corner = ring[(k + 1) % m];
                way.push((from, corner));
                let mut t = step / 2.0;
                while t < turn - 1e-6 {
                    way.push((from + t, corner));
                    t += step;
                }
            }
        }
    }
    let m = way.len();
    Some((0..m).filter_map(|k| {
        let ((t, c), (u, d)) = (way[k], way[(k + 1) % m]);
        let ((x0, y0), (x1, y1)) = ((t.cos(), t.sin()), (u.cos(), u.sin()));
        let (p0, p1) = (r + c.x as f64 * x0 + c.y as f64 * y0, r + d.x as f64 * x1 + d.y as f64 * y1);
        let of = x0 * y1 - y0 * x1;
        (of.abs() > 1e-9).then(|| p(((p0 * y1 - p1 * y0) / of).round() as i32, ((p1 * x0 - p0 * x1) / of).round() as i32))
    }).collect())
}

impl Checks<'_> {
    pub fn spokes(&mut self, j: &Joined) {
        let b = self.b;
        let n = b.items.len() as u32;
        // the pieces of each pour on each layer
        let mut pieces: std::collections::BTreeMap<(u32, u8), Vec<u32>> = Default::default();
        for (k, f) in b.fills.iter().enumerate() {
            let z = &b.zones[f.zone as usize];
            if z.net != 0 && !z.teardrop {
                pieces.entry((f.zone, f.layer)).or_default().push(k as u32);
            }
        }
        let mut of_net: rustc_hash::FxHashMap<u32, Vec<u32>> = Default::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Pad && i.net != 0 && i.cu != 0 {
                of_net.entry(i.net).or_default().push(k as u32);
            }
        }
        for ((zone, l), pieces) in pieces {
            let z = &b.zones[zone as usize];
            let mut all = Bx::NONE;
            for &f in &pieces {
                all.join(&b.fills[f as usize].bx);
            }
            for &k in of_net.get(&z.net).map_or(&[][..], |v| v) {
                let i = &b.items[k as usize];
                if (i.cu & !i.bare) >> l & 1 == 0 || !i.bx.meets(&all) {
                    continue;
                }
                let p = &b.pads[i.of as usize];
                let (ti, tz) = (Thing::Item(k, i), Thing::Zone(zone, z));
                let mut how = p.zone_connect.unwrap_or(z.connect);
                if let Some((_, c)) = self.r.said(b, K::ZoneConnect, &ti, Some(&tz), Some(l)) {
                    how = match c.words.first().map(|w| w.as_str()) {
                        Some("none") => 0,
                        Some("thermal_reliefs") => 1,
                        Some("solid") => 2,
                        _ => how,
                    };
                }
                if how == 3 {
                    how = if p.ty == PadType::Through { 1 } else { 2 };
                }
                if how != 1 {
                    continue;
                }
                let gap = self.r.said(b, K::ThermalGap, &ti, Some(&tz), Some(l)).and_then(|c| c.1.min).unwrap_or(p.thermal_gap.unwrap_or(z.thermal_gap) as f64);
                let least = self.r.said(b, K::Spokes, &ti, Some(&tz), Some(l)).and_then(|c| c.1.min).unwrap_or(self.r.mins.spokes) as i64;
                if least <= 0 {
                    continue;
                }
                // a spoke is where the pour's border comes in over a line half the gap round the pad, and goes out again
                let shape = b.shape_on(i, l);
                let line = gap / 2.0;
                let round = line_round(&b.pool, shape, line).filter(|_| p.shape != CUSTOM);
                let (mut total, mut alone) = (0, 0);
                for &f in &pieces {
                    let fill = &b.fills[f as usize];
                    if !fill.bx.grown(line.ceil() as i32).meets(&i.bx) {
                        continue;
                    }
                    let ring = &self.rings[f as usize];
                    let got = match &round {
                        Some(q) => ring.met_by(&fill.ring, q),
                        None => ring.crossed(&fill.ring, &b.pool, shape, line),
                    } / 2;
                    if got > 0 {
                        total += got as i64;
                        if j.with(n + f).iter().all(|&o| o == k) {
                            alone += got as i64;
                        }
                    }
                }
                if total == 0 {
                    continue;
                }
                // a track that touches the pad counts as a spoke, on whatever layer it runs, where the one end lies within the line
                // round the pad and the other in the pour, and so does a via whose middle is in both
                let on = |e: P| match &round {
                    Some(q) => in_ring(e, q),
                    None => gaps(&b.pool, &[Prim::disc(e, 0)], shape, line).is_some(),
                };
                let poured = |e: P| pieces.iter().any(|&f| self.rings[f as usize].gap(&b.fills[f as usize].ring, &b.pool, &Prim::disc(e, 0), 0.0).is_some());
                for &o in j.with(k) {
                    if o >= n {
                        continue;
                    }
                    let q = &b.items[o as usize];
                    let (s, e) = match q.kind {
                        Kind::Track | Kind::Arc => (b.tracks[q.of as usize].a, b.tracks[q.of as usize].b),
                        Kind::Via => (q.pos, q.pos),
                        _ => continue,
                    };
                    // (the end that comes first in the file is asked first)
                    total += if on(s) { poured(e) } else { on(e) && poured(s) } as i64;
                }
                let words = if total < least {
                    format!("zone min spoke count {least}; actual {total}")
                } else if alone > 0 && total > alone && total - alone < least {
                    format!("{alone} spokes connected to isolated island")
                } else {
                    continue;
                };
                let words = format!("Thermal relief connection to zone incomplete (layer {}; {words})", b.layer_name(l as u32));
                self.note("starved_thermal", &words, vec![Who::Zone(zone, l), Who::Item(k)], i.pos, l);
            }
        }
    }
}
