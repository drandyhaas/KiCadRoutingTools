//! What is joined to what: the nets copper takes from what it lies on, the links still open, loose ends, pieces of pours on their own.

use super::board::*;
use super::checks::*;
use super::geom::*;
use rustc_hash::FxHashMap;

pub struct Sets {
    up: Vec<u32>,
}

impl Sets {
    pub fn new(n: usize) -> Sets {
        Sets { up: (0..n as u32).collect() }
    }
    pub fn find(&mut self, mut a: u32) -> u32 {
        while self.up[a as usize] != a {
            self.up[a as usize] = self.up[self.up[a as usize] as usize];
            a = self.up[a as usize];
        }
        a
    }
    pub fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.up[a.max(b) as usize] = a.min(b);
        }
    }
}

/// is it copper KiCad may give another net when it opens the board
pub fn may_change(b: &Board, i: &Item) -> bool {
    match i.kind {
        Kind::Track | Kind::Arc => true,
        Kind::Via => !b.vias[i.of as usize].free,
        Kind::Drawn => i.fp == NONE,
        Kind::Pad => false,
    }
}

/// KiCad, when it opens a board, gives tracks, vias and what is drawn on the board the net of the pads they hang together with,
/// whatever their file says, where those pads are of one net alone; where there is no pad, the net of the first of them that has
/// one. A via by itself takes the net of the pour it lies in. (thing, the net it takes) for each that changes.
pub fn taken(b: &Board, met: &[(u32, u32)], across: &[(u32, u32)]) -> Vec<(u32, u32)> {
    let n = b.items.len() as u32;
    let mut s = Sets::new(b.items.len());
    let mut lone = vec![true; b.items.len()];
    let mut pour: FxHashMap<u32, u32> = FxHashMap::default();
    for &(i, j) in met.iter().chain(across) {
        if j < n {
            s.join(i, j);
            lone[i as usize] = false;
            lone[j as usize] = false;
        } else if i < n && b.items[i as usize].kind == Kind::Via {
            let of = b.zones[b.fills[(j - n) as usize].zone as usize].net;
            let e = pour.entry(i).or_insert(of);
            if of == b.items[i as usize].net {
                *e = of;
            }
        }
    }
    let mut net: FxHashMap<u32, u32> = FxHashMap::default();
    for (k, i) in b.items.iter().enumerate() {
        if i.kind == Kind::Pad && i.net != 0 && i.cu != 0 {
            net.entry(s.find(k as u32)).and_modify(|v| if *v != i.net { *v = NONE }).or_insert(i.net);
        }
    }
    for (k, i) in b.items.iter().enumerate() {
        if lone[k] && i.kind == Kind::Via {
            if let Some(&of) = pour.get(&(k as u32)) {
                net.insert(k as u32, of);
            }
        } else if i.net != 0 && i.cu != 0 {
            net.entry(s.find(k as u32)).or_insert(i.net);
        }
    }
    let mut out = Vec::new();
    for (k, i) in b.items.iter().enumerate() {
        if may_change(b, i) {
            if let Some(&v) = net.get(&s.find(k as u32)) {
                if v != NONE && v != 0 && v != i.net {
                    out.push((k as u32, v));
                }
            }
        }
    }
    out
}

pub struct Joined {
    pub sets: Sets,
    from: Vec<u32>,
    to: Vec<u32>,
}

impl Joined {
    pub fn of(b: &Board, met: &[(u32, u32)]) -> Joined {
        let n = b.items.len() + b.fills.len();
        let mut sets = Sets::new(n);
        let mut from = vec![0u32; n + 1];
        for &(i, j) in met {
            sets.join(i, j);
            from[i as usize + 1] += 1;
            from[j as usize + 1] += 1;
        }
        for k in 0..n {
            from[k + 1] += from[k];
        }
        let (mut at, mut to) = (from.clone(), vec![0u32; from[n] as usize]);
        for &(i, j) in met {
            to[at[i as usize] as usize] = j;
            at[i as usize] += 1;
            to[at[j as usize] as usize] = i;
            at[j as usize] += 1;
        }
        Joined { sets, from, to }
    }
    pub fn with(&self, i: u32) -> &[u32] {
        &self.to[self.from[i as usize] as usize..self.from[i as usize + 1] as usize]
    }
}

impl Checks<'_> {
    pub fn note(&mut self, kind: &'static str, words: &str, who: Vec<Who>, at: P, layer: u8) {
        self.out.push(Found { kind, words: words.into(), who, at, layer, severity: None });
    }

    /// Tracks with an end nothing holds, vias that join no two layers
    pub fn loose(&mut self, j: &Joined) {
        let b = self.b;
        let n = b.items.len() as u32;
        for (k, i) in b.items.iter().enumerate() {
            match i.kind {
                Kind::Track | Kind::Arc => {
                    let t = &b.tracks[i.of as usize];
                    let caps = [Prim::disc(t.a, t.w / 2), Prim::disc(t.b, t.w / 2)];
                    let mut held = [false; 2];
                    for &o in j.with(k as u32) {
                        if o >= n {
                            let f = &b.fills[(o - n) as usize];
                            for (c, h) in caps.iter().zip(&mut held) {
                                *h |= f.layer == t.layer && self.rings[(o - n) as usize].gap(&f.ring, &b.pool, c, 0.0).is_some();
                            }
                            continue;
                        }
                        let q = &b.items[o as usize];
                        let shape = b.shape_on(q, t.layer);
                        let hit = [touch(&b.pool, &caps[..1], shape), touch(&b.pool, &caps[1..], shape)];
                        if hit == [true, true] && matches!(q.kind, Kind::Track | Kind::Arc) {
                            // (a track holds one end alone, the one its own ends are nearer to)
                            let u = &b.tracks[q.of as usize];
                            let off = |e: P| e.to2(u.a).min(e.to2(u.b));
                            held[if off(t.a) < off(t.b) { 0 } else { 1 }] = true;
                        } else {
                            held[0] |= hit[0];
                            held[1] |= hit[1];
                        }
                    }
                    if let Some(e) = held.iter().position(|h| !h) {
                        self.note("track_dangling", "Track has unconnected end", vec![Who::Item(k as u32)], [t.a, t.b][e], t.layer);
                    }
                }
                Kind::Via if i.net != 0 => {
                    let mut on: Layers = 0;
                    for &o in j.with(k as u32) {
                        on |= if o >= n {
                            1 << b.fills[(o - n) as usize].layer
                        } else {
                            // (what goes through the board counts for its first layer)
                            let q = &b.items[o as usize];
                            (q.cu & !q.bare) & (q.cu & !q.bare).wrapping_neg()
                        };
                    }
                    if on.count_ones() < 2 {
                        self.note("via_dangling", "Via is not connected or connected on only one layer", vec![Who::Item(k as u32)], i.pos, 0);
                    }
                }
                _ => {}
            }
        }
    }

    /// The links each net still lacks, the shortest that make it one, and the pieces of pours nothing is joined to
    pub fn open(&mut self, j: &mut Joined) -> Vec<Found> {
        let b = self.b;
        let n = b.items.len() as u32;
        // per net the things that count, by set
        let mut of: FxHashMap<u32, Vec<u32>> = FxHashMap::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.net != 0 && i.cu != 0 && (i.kind != Kind::Drawn || i.fp == NONE) {
                of.entry(i.net).or_default().push(k as u32);
            }
        }
        let mut padded: rustc_hash::FxHashSet<u32> = Default::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Pad && i.cu != 0 && i.net != 0 {
                padded.insert(j.sets.find(k as u32));
            }
        }
        for (k, f) in b.fills.iter().enumerate() {
            let z = &b.zones[f.zone as usize];
            let me = n + k as u32;
            if !padded.contains(&j.sets.find(me)) {
                // a piece of a pour that hangs on no pad
                self.note("isolated_copper", "Isolated copper fill", vec![Who::Zone(f.zone, f.layer)], f.ring[0], f.layer);
                if z.net == 0 || j.with(me).is_empty() {
                    continue;
                }
            }
            of.entry(z.net).or_default().push(me);
        }
        let mut nets: Vec<u32> = of.keys().copied().collect();
        nets.sort();
        let mut out = Vec::new();
        for net in nets {
            let all = &of[&net];
            let mut number: FxHashMap<u32, u32> = FxHashMap::default();
            let sets: Vec<u32> = all
                .iter()
                .map(|&k| {
                    let r = j.sets.find(k);
                    let m = number.len() as u32;
                    *number.entry(r).or_insert(m)
                })
                .collect();
            if number.len() < 2 {
                continue;
            }
            // the points by which a thing is reached
            let mut pts: Vec<(P, u32, Who)> = Vec::new();
            for (&k, &s) in all.iter().zip(&sets) {
                if k >= n {
                    let f = &b.fills[(k - n) as usize];
                    pts.extend(f.ring.iter().map(|&q| (q, s, Who::Zone(f.zone, f.layer))));
                } else {
                    let i = &b.items[k as usize];
                    let w = Who::Item(k);
                    match i.kind {
                        Kind::Track | Kind::Arc => {
                            let t = &b.tracks[i.of as usize];
                            pts.push((t.a, s, w));
                            pts.push((t.b, s, w));
                        }
                        Kind::Drawn => {
                            for q in b.shape_on(i, 0) {
                                pts.push((q.a, s, w));
                                pts.push((q.b, s, w));
                            }
                        }
                        _ => pts.push((i.pos, s, w)),
                    }
                }
            }
            for (a, c, d) in tree(&pts, number.len()) {
                let _ = d;
                let (x, y) = (pts[a as usize], pts[c as usize]);
                out.push(Found { kind: "unconnected_items", words: "Missing connection between items".into(), who: vec![x.2, y.2], at: x.0, layer: 0, severity: None });
            }
        }
        out
    }
}

/// The shortest links that make the SETS of points one: (point, point, their distance squared)
fn tree(pts: &[(P, u32, Who)], sets: usize) -> Vec<(u32, u32, f64)> {
    let mut bx = Bx::NONE;
    for q in pts {
        bx.add(q.0);
    }
    let cell = ((((bx.x1 as f64 - bx.x0 as f64 + 1.0) * (bx.y1 as f64 - bx.y0 as f64 + 1.0)) / pts.len() as f64).sqrt() as i64).max(1000);
    let at = |q: P| ((q.x as i64 - bx.x0 as i64) / cell, (q.y as i64 - bx.y0 as i64) / cell);
    let mut grid: FxHashMap<(i64, i64), Vec<u32>> = FxHashMap::default();
    for (k, q) in pts.iter().enumerate() {
        grid.entry(at(q.0)).or_default().push(k as u32);
    }
    let size = at(p(bx.x1, bx.y1));
    let most = size.0.max(size.1) + 1;
    let mut s = Sets::new(sets);
    let (mut out, mut left) = (Vec::new(), sets);
    while left > 1 {
        // for each set the nearest point of another
        let mut best: FxHashMap<u32, (f64, u32, u32)> = FxHashMap::default();
        let mut count: FxHashMap<u32, usize> = FxHashMap::default();
        for q in pts {
            *count.entry(s.find(q.1)).or_default() += 1;
        }
        // (the largest set need not look: the others find it)
        let big = count.iter().max_by_key(|(k, v)| (**v, std::cmp::Reverse(**k))).map(|(k, _)| *k).unwrap();
        for (k, q) in pts.iter().enumerate() {
            let me = s.find(q.1);
            if me == big {
                continue;
            }
            let c = at(q.0);
            let mut r = 0;
            loop {
                let far = ((r - 1).max(0) * cell) as f64;
                let b = best.get(&me).map_or(f64::MAX, |b| b.0);
                if r > most || far * far > b {
                    break;
                }
                let mut look = |x: i64, y: i64| {
                    if let Some(v) = grid.get(&(x, y)) {
                        for &o in v {
                            if s.find(pts[o as usize].1) != me {
                                let d = q.0.to2(pts[o as usize].0);
                                let e = best.entry(me).or_insert((f64::MAX, 0, 0));
                                if d < e.0 {
                                    *e = (d, k as u32, o);
                                }
                            }
                        }
                    }
                };
                if r == 0 {
                    look(c.0, c.1);
                } else {
                    for t in -r..=r {
                        look(c.0 + t, c.1 - r);
                        look(c.0 + t, c.1 + r);
                    }
                    for t in -r + 1..r {
                        look(c.0 - r, c.1 + t);
                        look(c.0 + r, c.1 + t);
                    }
                }
                r += 1;
            }
        }
        let mut found: Vec<(f64, u32, u32)> = best.into_values().collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
        let before = left;
        for (d, x, y) in found {
            if s.find(pts[x as usize].1) != s.find(pts[y as usize].1) {
                s.join(pts[x as usize].1, pts[y as usize].1);
                out.push((x, y, d));
                left -= 1;
            }
        }
        if left == before {
            break;
        }
    }
    out
}
