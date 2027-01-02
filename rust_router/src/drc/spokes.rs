//! The spokes by which pads hang in the pours of their net: are there enough of them.

use super::board::*;
use super::checks::*;
use super::geom::*;
use super::links::*;
use super::rules::*;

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
                let (mut total, mut alone) = (0, 0);
                for &f in &pieces {
                    let fill = &b.fills[f as usize];
                    if !fill.bx.grown(line.ceil() as i32).meets(&i.bx) {
                        continue;
                    }
                    let got = self.rings[f as usize].crossed(&fill.ring, &b.pool, shape, line) / 2;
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
                // a track from the pad to where the pour is counts as a spoke, on whatever layer it runs, and so does a via where both are
                let on = |e: P, r: i32| touch(&b.pool, &[Prim::disc(e, r)], shape);
                let poured = |e: P| pieces.iter().any(|&f| self.rings[f as usize].gap(&b.fills[f as usize].ring, &b.pool, &Prim::disc(e, 0), 0.0).is_some());
                for &o in j.with(k) {
                    if o >= n {
                        continue;
                    }
                    let q = &b.items[o as usize];
                    let (s, e, r) = match q.kind {
                        Kind::Track | Kind::Arc => (b.tracks[q.of as usize].a, b.tracks[q.of as usize].b, (b.tracks[q.of as usize].w / 2).min(150_000)),
                        Kind::Via => (q.pos, q.pos, 0),
                        _ => continue,
                    };
                    // (the end that comes first in the file is asked first; an end counts as on the pad by its round cap, 0.15 mm at most)
                    total += if on(s, r) { poured(e) } else { on(e, r) && poured(s) } as i64;
                }
                let words = if total < least {
                    format!("zone min spoke count {least}; actual {total}")
                } else if alone > 0 && total > alone && total - alone < least {
                    format!("{alone} spokes connected to isolated island")
                } else {
                    continue;
                };
                let words = format!("Thermal relief connection to zone incomplete (layer {}; {words})", b.copper[l as usize]);
                self.note("starved_thermal", &words, vec![Who::Zone(zone, l), Who::Item(k)], i.pos, l);
            }
        }
    }
}
