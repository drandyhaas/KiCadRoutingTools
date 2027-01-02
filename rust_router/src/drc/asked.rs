//! What is only checked where a rule of the board asks for it: the corners of tracks, the length of each piece, how many vias a net has.

use super::board::*;
use super::checks::*;
use super::links::*;
use super::rules::*;

impl Checks<'_> {
    pub fn asked(&mut self, j: &Joined) {
        let b = self.b;
        let n = b.items.len() as u32;
        if self.r.has(K::TrackAngle) {
            for (k, i) in b.items.iter().enumerate() {
                if i.kind != Kind::Track {
                    continue;
                }
                let t = b.tracks[i.of as usize];
                for &o in j.with(k as u32) {
                    if o >= n || b.items[o as usize].kind != Kind::Track {
                        continue;
                    }
                    let q = &b.items[o as usize];
                    let u = b.tracks[q.of as usize];
                    if u.layer != t.layer {
                        continue;
                    }
                    let Some((p, a, c)) = [(t.a, t.b, u.a, u.b), (t.a, t.b, u.b, u.a), (t.b, t.a, u.a, u.b), (t.b, t.a, u.b, u.a)].into_iter().find(|e| e.0 == e.2).map(|e| (e.0, e.1, e.3)) else {
                        continue;
                    };
                    let Some((r, c0)) = self.r.said(b, K::TrackAngle, &Thing::Item(k as u32, i), Some(&Thing::Item(o, q)), Some(t.layer)) else { continue };
                    let (v, w) = ((a.x as f64 - p.x as f64, a.y as f64 - p.y as f64), (c.x as f64 - p.x as f64, c.y as f64 - p.y as f64));
                    let is = (v.0 * w.1 - v.1 * w.0).abs().atan2(v.0 * w.0 + v.1 * w.1).to_degrees();
                    let name = &self.r.rules[r as usize].name;
                    let words = match (c0.min, c0.max) {
                        (Some(m), _) if is < m => format!("Track angle (rule '{name}' min angle {m:.3}°; actual {is:.3}°)"),
                        (_, Some(m)) if is > m => format!("Track angle (rule '{name}' max angle {m:.3}°; actual {is:.3}°)"),
                        _ => continue,
                    };
                    self.say("track_angle", words, vec![Who::Item(k as u32), Who::Item(o)], p, t.layer, From::Rule(r));
                }
            }
        }
        if self.r.has(K::TrackPiece) {
            for (k, i) in b.items.iter().enumerate() {
                if !matches!(i.kind, Kind::Track | Kind::Arc) {
                    continue;
                }
                let t = &b.tracks[i.of as usize];
                let (lo, hi) = self.r.size(b, K::TrackPiece, &Thing::Item(k as u32, i), Some(t.layer));
                let len: f64 = b.shape_on(i, t.layer).iter().map(|s| s.a.to(s.b)).sum();
                self.sized("track_segment_length", "Track segment length", "length", len.round(), lo, hi, vec![Who::Item(k as u32)], i.pos, t.layer);
            }
        }
        if self.r.has(K::ViaCount) {
            let mut vias = vec![0u32; b.nets.len()];
            let mut first = vec![NONE; b.nets.len()];
            for (k, i) in b.items.iter().enumerate() {
                let of = i.net as usize;
                vias[of] += (i.kind == Kind::Via) as u32;
                if matches!(i.kind, Kind::Track | Kind::Arc) && first[of] == NONE {
                    first[of] = k as u32;
                }
            }
            for of in 1..b.nets.len() {
                let Some(i) = b.items.get(first[of] as usize) else { continue };
                let t = Thing::Item(first[of], i);
                let Some((r, c)) = self.r.said(b, K::ViaCount, &t, None, Some(b.tracks[i.of as usize].layer)) else { continue };
                let name = &self.r.rules[r as usize].name;
                let words = match (c.min, c.max) {
                    (_, Some(m)) if vias[of] as f64 > m => format!("Too many vias on a connection (rule '{name}' max count {m:.0}; actual {})", vias[of]),
                    (Some(m), _) if (vias[of] as f64) < m => format!("Too few vias on a connection (rule '{name}' min count {m:.0}; actual {})", vias[of]),
                    _ => continue,
                };
                self.say("too_many_vias", words, vec![Who::Item(first[of])], i.pos, 0, From::Rule(r));
            }
        }
    }
}
