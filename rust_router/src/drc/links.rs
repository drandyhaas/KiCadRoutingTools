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
        self.out.push(Found { kind, words: words.into(), who, at, layer, severity: None, ours: None });
    }

    /// Tracks that end in a via beside its middle, on a layer where no track ends in the middle itself
    pub fn beside_middle(&mut self) {
        let b = self.b;
        let mut said = vec![false; b.items.len()];
        for (k, v) in b.items.iter().enumerate() {
            if v.kind != Kind::Via {
                continue;
            }
            let r = b.vias[v.of as usize].size as f64 / 2.0;
            let mut ends: Vec<(u32, u8, f64)> = Vec::new();
            for i in self.in_box(&v.bx) {
                let t = &b.items[i as usize];
                if matches!(t.kind, Kind::Track | Kind::Arc) && v.hole.is_some_and(|h| h.cu >> b.tracks[t.of as usize].layer & 1 == 1) {
                    let t = &b.tracks[t.of as usize];
                    let d = v.pos.to2(t.a).min(v.pos.to2(t.b));
                    if d <= r * r {
                        ends.push((i, t.layer, d));
                    }
                }
            }
            for &(i, l, _) in &ends {
                // (a track is named once)
                if !ends.iter().any(|e| e.1 == l && e.2 == 0.0) && !std::mem::replace(&mut said[i as usize], true) {
                    self.note("track_not_centered_on_via", "Track endpoint not centered on via", vec![Who::Item(i), Who::Item(k as u32)], v.pos, l);
                }
            }
        }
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
                                *h |= f.layer == t.layer && self.rings[(o - n) as usize].meets(&f.ring, &b.pool, c);
                            }
                            continue;
                        }
                        let q = &b.items[o as usize];
                        let shape = b.shape_on(q, t.layer);
                        let hit = [touch(&b.pool, &caps[..1], shape), touch(&b.pool, &caps[1..], shape)];
                        if hit == [true, true] && matches!(q.kind, Kind::Track | Kind::Arc | Kind::Drawn) {
                            // (a track holds one end alone, the one its own ends are nearer to, and drawn copper the one nearer to where it stands)
                            let (c, d) = if q.kind == Kind::Drawn { (q.pos, q.pos) } else { (b.tracks[q.of as usize].a, b.tracks[q.of as usize].b) };
                            let off = |e: P| e.to2(c).min(e.to2(d));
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
                // (one without a net is asked only where something touches it)
                Kind::Via if i.net != 0 || !j.with(k as u32).is_empty() => {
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
                if !z.teardrop {
                    self.note("isolated_copper", "Isolated copper fill", vec![Who::Zone(f.zone, f.layer)], f.ring[0], f.layer);
                }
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
                out.push(Found { kind: "unconnected_items", words: "Missing connection between items".into(), who: vec![x.2, y.2], at: x.0, layer: 0, severity: None, ours: None });
            }
        }
        out
    }
}

/// The points of a net halved again and again by place, each half with its box and the set all of it is of (NONE: of several)
struct Halves {
    order: Vec<u32>,
    boxes: Vec<Bx>,
    sets: Vec<u32>,
    leaves: usize,
}

const LEAF: usize = 8;

impl Halves {
    fn of(pts: &[(P, u32, Who)]) -> Halves {
        let mut order: Vec<u32> = (0..pts.len() as u32).collect();
        let leaves = pts.len().div_ceil(LEAF).next_power_of_two();
        let mut boxes = vec![Bx::NONE; 2 * leaves];
        // (a node's two halves are 2k and 2k + 1, the lowest nodes LEAVES ones)
        let mut todo = vec![(1usize, 0usize, pts.len())];
        while let Some((k, a, e)) = todo.pop() {
            for &q in &order[a..e] {
                boxes[k].add(pts[q as usize].0);
            }
            if k >= leaves {
                continue;
            }
            let b = boxes[k];
            let m = Halves::middle(k, leaves, pts.len());
            let m = m.clamp(a, e);
            if m > a && m < e {
                if b.x1 as i64 - b.x0 as i64 > b.y1 as i64 - b.y0 as i64 {
                    order[a..e].select_nth_unstable_by_key(m - a, |&q| (pts[q as usize].0.x, q));
                } else {
                    order[a..e].select_nth_unstable_by_key(m - a, |&q| (pts[q as usize].0.y, q));
                }
            }
            todo.push((2 * k, a, m));
            todo.push((2 * k + 1, m, e));
        }
        Halves { order, boxes, sets: vec![NONE; 2 * leaves], leaves }
    }

    /// where the leaves below node K begin and end
    fn span(k: usize, leaves: usize, n: usize) -> (usize, usize) {
        let (mut a, mut e) = (k, k + 1);
        while a < leaves {
            a *= 2;
            e *= 2;
        }
        (((a - leaves) * n).div_ceil(leaves), ((e - leaves) * n).div_ceil(leaves))
    }

    fn middle(k: usize, leaves: usize, n: usize) -> usize {
        Halves::span(2 * k, leaves, n).1
    }

    fn label(&mut self, of: &[u32]) {
        let n = self.order.len();
        for k in (1..2 * self.leaves).rev() {
            self.sets[k] = if k >= self.leaves {
                let (a, e) = Halves::span(k, self.leaves, n);
                let first = self.order.get(a).map_or(NONE, |&q| of[q as usize]);
                if self.order[a..e].iter().all(|&q| of[q as usize] == first) { first } else { NONE }
            } else if self.boxes[2 * k + 1].is_none() || self.sets[2 * k] == self.sets[2 * k + 1] {
                self.sets[2 * k]
            } else {
                NONE
            };
        }
    }

    /// the point nearest to Q that is of another set than ME, nearer than BEST
    fn nearest(&self, pts: &[(P, u32, Who)], of: &[u32], q: P, me: u32, best: &mut (f64, u32)) {
        let at = Bx { x0: q.x, y0: q.y, x1: q.x, y1: q.y };
        let mut todo = vec![(at.off2(&self.boxes[1]), 1usize)];
        while let Some((d, k)) = todo.pop() {
            if d >= best.0 || self.sets[k] == me || self.boxes[k].is_none() {
                continue;
            }
            if k >= self.leaves {
                let (a, e) = Halves::span(k, self.leaves, self.order.len());
                for &o in &self.order[a..e] {
                    if of[o as usize] != me {
                        let d = q.to2(pts[o as usize].0);
                        if d < best.0 || d == best.0 && o < best.1 {
                            *best = (d, o);
                        }
                    }
                }
                continue;
            }
            let (l, r) = (at.off2(&self.boxes[2 * k]), at.off2(&self.boxes[2 * k + 1]));
            if l < r {
                todo.push((r, 2 * k + 1));
                todo.push((l, 2 * k));
            } else {
                todo.push((l, 2 * k));
                todo.push((r, 2 * k + 1));
            }
        }
    }
}

/// The shortest links that make the SETS of points one: (point, point, their distance squared)
fn tree(pts: &[(P, u32, Who)], sets: usize) -> Vec<(u32, u32, f64)> {
    let mut halves = Halves::of(pts);
    let mut s = Sets::new(sets);
    let (mut out, mut left) = (Vec::new(), sets);
    let mut of: Vec<u32> = pts.iter().map(|q| q.1).collect();
    while left > 1 {
        halves.label(&of);
        // for each set the nearest point of another
        let mut best: FxHashMap<u32, (f64, u32, u32)> = FxHashMap::default();
        for &k in &halves.order {
            let me = of[k as usize];
            let e = best.entry(me).or_insert((f64::MAX, 0, 0));
            let mut b = (e.0, e.2);
            halves.nearest(pts, &of, pts[k as usize].0, me, &mut b);
            if b.0 < e.0 {
                *e = (b.0, k, b.1);
            }
        }
        let mut found: Vec<(f64, u32, u32)> = best.into_values().collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
        let before = left;
        for (d, x, y) in found {
            if d < f64::MAX && s.find(pts[x as usize].1) != s.find(pts[y as usize].1) {
                s.join(pts[x as usize].1, pts[y as usize].1);
                out.push((x, y, d));
                left -= 1;
            }
        }
        if left == before {
            break;
        }
        for (k, q) in pts.iter().enumerate() {
            of[k] = s.find(q.1);
        }
    }
    out
}
