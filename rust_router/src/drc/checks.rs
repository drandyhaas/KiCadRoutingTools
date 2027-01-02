//! The checks between two things: clearances, shorts, crossings, holes, the edge, sizes, forbidden places, openings of the mask.
//!
//! What counts as one finding, and how often a pair is named, is as KiCad has it: a pair on three layers is three findings.

use super::board::*;
use super::geom::*;
use super::index::*;
use super::rules::*;

/// A distance counts as short of its rule by more than this (nm)
pub const PLAY: f64 = 500.0;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash, PartialOrd, Ord)]
pub enum Who {
    Item(u32),
    /// a pour, and the layer meant
    Zone(u32, u8),
    Line(u32),
}

#[derive(Clone, Debug)]
pub struct Found {
    pub kind: &'static str,
    pub words: String,
    pub who: Vec<Who>,
    pub at: P,
    pub layer: u8,
    pub severity: Option<String>,
}

pub struct Checks<'a> {
    pub b: &'a Board,
    pub r: &'a Rules,
    pub grid: Grid,
    /// each piece of a pour with its sides by place
    pub rings: Vec<Ring>,
    pub fills_on: Vec<Vec<u32>>,
    pub out: Vec<Found>,
    /// things that touch and are of one net: items by their number, pieces of pours behind them
    pub met: Vec<(u32, u32)>,
    /// things that touch and are not
    pub across: Vec<(u32, u32)>,
    /// how far off each item looks for others
    reach: Vec<i32>,
    seen: Vec<u32>,
    round: u32,
    hole_reach: f64,
    drill_reach: f64,
}

pub fn mm(v: f64) -> String {
    format!("{:.4} mm", v * 1e-6)
}

/// the two values of a finding as KiCad prints them: with more places where four would not tell them apart
pub fn told(limit: f64, is: f64) -> (String, String) {
    let (a, b) = (mm(limit), mm(is));
    if a == b && limit != is {
        let p = |v: f64| {
            let s = format!("{:.6}", v * 1e-6);
            format!("{} mm", s.trim_end_matches('0').trim_end_matches('.'))
        };
        return (p(limit), p(is));
    }
    (a, b)
}

/// do two shapes touch: as KiCad joins copper, where round ends only meet they do not
pub fn touch(pool: &[P], s: &[Prim], t: &[Prim]) -> bool {
    s.iter().any(|a| {
        t.iter().any(|b| {
            if !a.bx.meets(&b.bx) {
                return false;
            }
            let (d, r) = (cores_off2(pool, a, b), a.r as f64 + b.r as f64);
            d == 0.0 || d < r * r
        })
    })
}

impl<'a> Checks<'a> {
    pub fn new(b: &'a Board, r: &'a Rules) -> Checks<'a> {
        let mut bx = Bx::NONE;
        for i in &b.items {
            bx.join(&i.bx);
        }
        let mut grid = Grid::over(&bx, b.items.len(), 400_000);
        grid.fill(|g, put| {
            for (k, i) in b.items.iter().enumerate() {
                let (o, n) = i.shape;
                for s in &b.prims[o as usize..(o + n) as usize] {
                    match s.core {
                        Core::Line => g.cells_of_line(s.a, s.b, s.r, |c| put(c, k as u32)),
                        _ => g.cells_of_box(&s.bx, |c| put(c, k as u32)),
                    }
                }
                if let Some(h) = &i.hole {
                    g.cells_of_box(&h.prim().bx, |c| put(c, k as u32));
                }
            }
        });
        let rings = b.fills.iter().map(|f| Ring::of(&f.ring, f.bx)).collect();
        let mut fills_on = vec![Vec::new(); b.copper.len().max(1)];
        for (k, f) in b.fills.iter().enumerate() {
            fills_on[f.layer as usize].push(k as u32);
        }
        let (hole_reach, drill_reach) = (r.most(K::HoleClearance, r.mins.hole_clearance), r.most(K::HoleToHole, r.mins.hole_to_hole));
        let n = b.items.len();
        let mut c = Checks { b, r, grid, rings, fills_on, out: Vec::new(), met: Vec::new(), across: Vec::new(), reach: Vec::new(), seen: vec![u32::MAX; n], round: 0, hole_reach,
                             drill_reach };
        c.reach = b.items.iter().map(|i| r.reach_of(i.net).max(hole_reach).max(if i.hole.is_some() { drill_reach } else { 0.0 }).ceil() as i32).collect();
        c
    }

    /// F on every item whose box comes within FAR of item I's, each once
    fn near(&mut self, i: u32, far: i32, mut f: impl FnMut(&mut Self, u32)) {
        self.round += 1;
        let (round, b) = (self.round, self.b);
        let it = &b.items[i as usize];
        let wide = it.bx.grown(far);
        let mut got: Vec<u32> = Vec::with_capacity(32);
        {
            let (grid, seen) = (&self.grid, &mut self.seen);
            let mut see = |c: usize| {
                for &j in grid.at(c) {
                    if seen[j as usize] != round {
                        seen[j as usize] = round;
                        if b.items[j as usize].bx.meets(&wide) {
                            got.push(j);
                        }
                    }
                }
            };
            let (o, n) = it.shape;
            if it.kind == Kind::Track {
                let s = &b.prims[o as usize];
                let _ = n;
                match s.core {
                    Core::Line => grid.cells_of_line(s.a, s.b, s.r + far, &mut see),
                    _ => grid.cells_of_box(&wide, &mut see),
                }
            } else {
                grid.cells_of_box(&wide, &mut see);
            }
        }
        for j in got {
            if j != i {
                f(self, j);
            }
        }
    }

    pub fn pairs(&mut self) {
        for i in 0..self.b.items.len() as u32 {
            let far = self.reach[i as usize];
            self.near(i, far, |me, j| {
                if (me.reach[j as usize], j) < (far, i) {
                    me.pair(i, j);
                }
            });
        }
    }

    /// every item that comes into a box, each once
    pub fn in_box(&mut self, bx: &Bx) -> Vec<u32> {
        self.round += 1;
        let (round, b, grid, seen) = (self.round, self.b, &self.grid, &mut self.seen);
        let mut got = Vec::new();
        grid.cells_of_box(bx, |c| {
            for &j in grid.at(c) {
                if seen[j as usize] != round {
                    seen[j as usize] = round;
                    if b.items[j as usize].bx.meets(bx) {
                        got.push(j);
                    }
                }
            }
        });
        got
    }

    pub fn say(&mut self, kind: &'static str, words: String, who: Vec<Who>, at: P, layer: u8, from: From) {
        let severity = if let From::Rule(k) = from { self.r.rules[k as usize].severity.clone() } else { None };
        self.out.push(Found { kind, words, who, at, layer, severity });
    }

    pub fn origin(&self, l: &Limit) -> String {
        match l.from {
            From::Nothing => String::new(),
            From::Board => "board setup constraints".into(),
            From::Class(c) => format!("netclass '{}'", self.r.classes[c as usize].name),
            From::Pair(c) => format!("netclass '{}' (diff pair)", self.r.classes[c as usize].name),
            From::Rule(k) => format!("rule '{}'", self.r.rules[k as usize].name),
            From::Own => "local override".into(),
            From::Zone => "zone".into(),
        }
    }

    fn of_part(&self, i: &Item) -> Option<&'a Fp> {
        (i.fp != NONE).then(|| &self.b.fps[i.fp as usize])
    }

    /// Two things of copper (or of a hole) near one another
    fn pair(&mut self, i: u32, j: u32) {
        let b = self.b;
        // (a track or via first, then a pad)
        let (i, j) = if b.items[i as usize].kind <= b.items[j as usize].kind { (i, j) } else { (j, i) };
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        if self.drill_reach > 0.0 && x.hole.is_some() && y.hole.is_some() {
            self.holes(i, j);
        }
        let on = x.cu & y.cu;
        if x.net == y.net && x.net != 0 {
            let on = on & !x.bare & !y.bare;
            if on != 0 && self.joined(x, y, on) {
                self.met.push((i, j));
            }
            return;
        }
        let pads = x.kind == Kind::Pad && y.kind == Kind::Pad;
        if x.net == y.net && !(pads || x.kind == Kind::Pad && y.kind == Kind::Drawn) {
            if on != 0 && self.joined(x, y, on) {
                self.across.push((i, j));
            }
            return;
        }
        if x.fp != NONE && x.fp == y.fp {
            if pads {
                let (p, q) = (&b.pads[x.of as usize], &b.pads[y.of as usize]);
                // (two pads of one number: `numbers`)
                if p.number == q.number && !p.number.is_empty() {
                    return;
                }
                let f = &b.fps[x.fp as usize];
                if f.ties.iter().any(|g| g.contains(&p.number) && g.contains(&q.number)) {
                    return;
                }
            }
        }
        let tied = self.of_part(x).is_some_and(|f| !f.ties.is_empty()) || self.of_part(y).is_some_and(|f| !f.ties.is_empty());
        let told = if on != 0 { self.copper(i, j, on, tied) } else { 0 };
        // (two pads too near one another are not asked about their holes as well)
        self.holes_of(i, j, if pads { told } else { 0 });
    }

    fn joined(&self, x: &Item, y: &Item, on: Layers) -> bool {
        if x.stack == NONE && y.stack == NONE {
            return touch(&self.b.pool, self.b.shape_on(x, 0), self.b.shape_on(y, 0));
        }
        layers(on).any(|l| touch(&self.b.pool, self.b.shape_on(x, l), self.b.shape_on(y, l)))
    }

    /// The copper of two things: the layers something was found on
    fn copper(&mut self, i: u32, j: u32, on: Layers, tied: bool) -> Layers {
        let mut found = 0;
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        let (tx, ty) = (Thing::Item(i, x), Thing::Item(j, y));
        let by_layer = x.stack != NONE || y.stack != NONE;
        let ruled = self.r.has(K::Clearance);
        let most = self.reach[i as usize].max(self.reach[j as usize]) as f64;
        let mut known: Option<(Option<f64>, Limit)> = None;
        for l in layers(on) {
            let (g, lim) = match known {
                Some(k) if !by_layer && !ruled => k,
                _ => {
                    let g = match known {
                        Some((g, _)) if !by_layer => g,
                        _ => gaps(&b.pool, b.shape_on(x, l), b.shape_on(y, l), most),
                    };
                    (g, self.r.clearance(b, &tx, &ty, l))
                }
            };
            known = Some((g, lim));
            let Some(g) = g else { continue };
            let g = g.round();
            if g >= lim.min - PLAY && g > 0.0 {
                continue;
            }
            if g == 0.0 && lim.min <= 0.0 && !self.really(x, y, l) {
                continue;
            }
            if g == 0.0 && !(y.kind == Kind::Drawn && y.fp != NONE) {
                self.across.push((i, j));
            }
            if tied && self.tie_allows(x, y, l, lim.min) {
                continue;
            }
            found |= 1 << l;
            let track = |k: Kind| matches!(k, Kind::Track | Kind::Arc);
            let who = vec![Who::Item(i), Who::Item(j)];
            let at = self.place(x, y, l);
            if track(x.kind) && track(y.kind) && crossing(b.shape_on(x, l), b.shape_on(y, l)) {
                self.say("tracks_crossing", "Tracks crossing".into(), who, at, l, lim.from);
            } else if g == 0.0 && (x.net != 0 || y.net != 0) && !self.netless(x) && !self.netless(y) {
                let n = |k: &Item| if k.net == 0 && k.kind == Kind::Drawn && k.fp != NONE { "<no net>" } else { &b.nets[k.net as usize] };
                let words = format!("Items shorting two nets (nets {} and {})", n(x), n(y));
                self.say("shorting_items", words, who, at, l, lim.from);
            } else {
                let (a, c) = told(lim.min, g);
                let words = format!("Clearance violation ({} clearance {a}; actual {c})", self.origin(&lim));
                self.say("clearance", words, who, at, l, lim.from);
            }
        }
        found
    }

    /// is NET that of one of a part's tied pads
    fn tied_net(&self, fp: u32, net: u32) -> bool {
        let b = self.b;
        let f = &b.fps[fp as usize];
        !f.ties.is_empty() && b.items.iter().any(|q| q.kind == Kind::Pad && q.fp == fp && q.net == net && f.ties.iter().any(|g| g.contains(&b.pads[q.of as usize].number)))
    }

    /// copper that cannot have a net: the ring of a bare hole, what is drawn in a part whose pads are tied
    fn netless(&self, i: &Item) -> bool {
        i.net == 0 && match i.kind {
            Kind::Pad => self.b.pads[i.of as usize].ty == PadType::Npth,
            Kind::Drawn => self.of_part(i).is_some_and(|f| !f.ties.is_empty()),
            _ => false,
        }
    }

    fn really(&self, x: &Item, y: &Item, l: u8) -> bool {
        touch(&self.b.pool, self.b.shape_on(x, l), self.b.shape_on(y, l))
    }

    /// Copper of a part whose pads are meant to be joined: its drawn copper may lie on them, and a tied net's track may come to
    /// the other pad, or to what is drawn between them, where it lies on its own pad
    fn tie_allows(&self, x: &Item, y: &Item, l: u8, least: f64) -> bool {
        let b = self.b;
        let groups = |t: &Item| self.of_part(t).map_or(&[][..], |f| &f.ties[..]);
        let in_groups = |t: &Item| t.kind == Kind::Pad && groups(t).iter().any(|g| g.contains(&b.pads[t.of as usize].number));
        // (what is drawn between tied pads is of every net of theirs)
        if self.tied(x, y) {
            return true;
        }
        for (t, o) in [(x, y), (y, x)] {
            if groups(t).is_empty() || !(in_groups(t) || t.kind == Kind::Drawn) {
                continue;
            }
            if t.kind == Kind::Drawn {
                continue;
            }
            if o.net == 0 || o.fp == t.fp {
                continue;
            }
            // where the two come together is on a tied pad of the other one's own net (of several places as near, any)
            let spots: Vec<Prim> = nearest_all(&b.pool, b.shape_on(o, l), b.shape_on(t, l)).into_iter().map(|q| Prim::disc(q, 0)).collect();
            let mine = if t.kind == Kind::Pad { Some(&b.pads[t.of as usize].number) } else { None };
            let tied = b.items.iter().filter(|q| q.kind == Kind::Pad && q.fp == t.fp && q.net == o.net && q.cu >> l & 1 == 1).any(|q| {
                let n = &b.pads[q.of as usize].number;
                groups(t).iter().any(|g| g.contains(n) && mine.is_none_or(|m| g.contains(m))) && gaps(&b.pool, b.shape_on(q, l), &spots, PLAY).is_some()
            });
            if tied {
                return true;
            }
        }
        let _ = least;
        false
    }

    /// where two things come nearest: a point on the second
    fn place(&self, x: &Item, y: &Item, l: u8) -> P {
        nearest(&self.b.pool, self.b.shape_on(x, l), self.b.shape_on(y, l))
    }

    /// The holes of each against the copper of the other
    fn holes_of(&mut self, i: u32, j: u32, told: Layers) {
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        if x.hole.is_none() && y.hole.is_none() || self.hole_reach <= 0.0 && x.own_clr.is_none() && y.own_clr.is_none() {
            return;
        }
        if self.tied(x, y) {
            return;
        }
        let (tx, ty) = (Thing::Item(i, x), Thing::Item(j, y));
        let most = self.hole_reach.max(x.own_clr.unwrap_or(0) as f64).max(y.own_clr.unwrap_or(0) as f64);
        let to_hole = |c: &Item, on: Layers, h: &Item, l: u8| -> Option<f64> {
            let hole = h.hole.as_ref()?;
            // (a pad asks of another pad's hole only on the layers that one says it is on)
            let through = if c.kind == Kind::Pad && h.kind == Kind::Pad { hole.cu & h.on } else { hole.cu };
            if on >> l & 1 == 0 || through >> l & 1 == 0 {
                return None;
            }
            gaps(&b.pool, Self::plain(b, c, l, hole), &[hole.prim()], most).map(|g| g.round())
        };
        let on = (x.cu | y.cu) & (x.cu | x.hole.map_or(0, |h| h.cu)) & (y.cu | y.hole.map_or(0, |h| h.cu)) & !told;
        for l in layers(on) {
            let one = to_hole(x, x.cu, y, l);
            let two = to_hole(y, y.cu, x, l);
            let worst = match (one, two) {
                (Some(a), Some(c)) => Some(a.min(c)),
                (a, c) => a.or(c),
            };
            let Some(g) = worst else { continue };
            let lim = self.r.hole_clearance(b, &tx, &ty, l);
            if lim.min <= 0.0 || g >= lim.min - PLAY {
                continue;
            }
            self.hole_words(lim, g, i, j, l);
        }
        // KiCad comes to a pad beside a via twice: the second time the pad's shape against the via's hole, with copper or without
        if x.kind == Kind::Via && y.kind == Kind::Pad && y.on & b.all_cu() != 0 {
            let hole = x.hole.as_ref().unwrap();
            for l in layers(hole.cu & if y.cu == 0 { b.all_cu() } else { y.cu }) {
                let Some(g) = gaps(&b.pool, Self::plain(b, y, l, hole), &[hole.prim()], most).map(|g| g.round()) else { continue };
                let lim = self.r.hole_clearance(b, &ty, &tx, l);
                if lim.min > 0.0 && g < lim.min - PLAY {
                    self.hole_words(lim, g, i, j, l);
                }
            }
        }
    }

    /// A pad's shape as a round hole sees it: without the arcs and rings drawn in it (so KiCad)
    fn plain(b: &'a Board, i: &Item, l: u8, hole: &Hole) -> &'a [Prim] {
        let all = b.shape_on(i, l);
        if i.kind == Kind::Pad && i.stack == NONE && hole.round() {
            return &all[..(b.pads[i.of as usize].plain as usize).min(all.len())];
        }
        all
    }

    fn hole_words(&mut self, lim: Limit, g: f64, i: u32, j: u32, l: u8) {
        let (a, c) = told(lim.min, g);
        let words = format!("Hole clearance violation ({} hole clearance {a}; actual {c})", self.origin(&lim));
        let at = self.b.items[if self.b.items[j as usize].hole.is_some() { j } else { i } as usize].pos;
        self.say("hole_clearance", words, vec![Who::Item(i), Who::Item(j)], at, l, lim.from);
    }

    /// Two drilled holes
    fn holes(&mut self, i: u32, j: u32) {
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        let (h, q) = (x.hole.as_ref().unwrap(), y.hole.as_ref().unwrap());
        if !h.round() || !q.round() || h.cu & q.cu == 0 {
            return;
        }
        let d = h.a.to(q.a);
        let times = if x.kind != y.kind { 2 } else { 1 };
        let who = vec![Who::Item(i), Who::Item(j)];
        if d == 0.0 {
            for _ in 0..times {
                self.say("holes_co_located", "Drilled holes co-located".into(), who.clone(), h.a, 0, From::Board);
            }
            return;
        }
        let g = (d - h.r as f64 - q.r as f64).max(0.0).round();
        if g >= self.drill_reach - PLAY {
            return;
        }
        let lim = self.r.hole_to_hole(b, &Thing::Item(i, x), &Thing::Item(j, y));
        if lim.min > 0.0 && g < lim.min - PLAY {
            let (a, c) = told(lim.min, g);
            let words = format!("Drilled hole too close to other hole ({} min {a}; actual {c})", self.origin(&lim));
            for _ in 0..times {
                self.say("hole_to_hole", words.clone(), who.clone(), h.a, 0, lim.from);
            }
        }
    }

    /// Pads of one part and one number that stand on two nets: one to KiCad whether they touch or not
    pub fn numbers(&mut self) {
        let b = self.b;
        let mut of: rustc_hash::FxHashMap<(u32, &str), Vec<u32>> = Default::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Pad && i.net != 0 && i.cu != 0 && !b.pads[i.of as usize].number.is_empty() && !b.nets[i.net as usize].starts_with("unconnected-(") {
                of.entry((i.fp, &b.pads[i.of as usize].number)).or_default().push(k as u32);
            }
        }
        let mut two: Vec<(u32, u32)> = Vec::new();
        for v in of.values() {
            for (k, &i) in v.iter().enumerate() {
                two.extend(v[k + 1..].iter().filter(|&&j| b.items[i as usize].net != b.items[j as usize].net).map(|&j| (i, j)));
            }
        }
        two.sort();
        for (i, j) in two {
            let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
            for l in layers(x.cu & y.cu) {
                if gaps(&b.pool, b.shape_on(x, l), b.shape_on(y, l), 1e6).is_some() {
                    let words = format!("Items shorting two nets (nets {} and {})", b.nets[x.net as usize], b.nets[y.net as usize]);
                    self.say("shorting_items", words, vec![Who::Item(i), Who::Item(j)], y.pos, l, From::Board);
                }
            }
        }
    }

    /// Everything against the board's edge: a track against every line of it, all else against the nearest
    pub fn edges(&mut self) {
        let b = self.b;
        let far = self.r.most(K::EdgeClearance, self.r.mins.edge);
        // (all but tracks: the line nearest to each, its distance and the layer)
        let mut nearest_of: std::collections::BTreeMap<(Who, u8), (f64, Limit, u32, P)> = Default::default();
        for (k, e) in b.lines.iter().enumerate() {
            if e.on & (1 << EDGE | 1 << MARGIN) == 0 || e.what == "text" {
                continue;
            }
            // (the outline is its lines' middle, whatever they are drawn with; the margin is what is drawn)
            let thin = if e.on >> EDGE & 1 == 1 { e.half } else { 0 };
            let shape: Vec<Prim> = b.line_shape(e).iter().map(|s| Prim { r: s.r - thin, bx: s.bx.grown(-thin), ..*s }).collect();
            let wide = e.bx.grown(far.ceil() as i32);
            let mut got: Vec<u32> = Vec::new();
            self.round += 1;
            let round = self.round;
            for s in &shape {
                let (grid, seen) = (&self.grid, &mut self.seen);
                let mut see = |c: usize| {
                    for &j in grid.at(c) {
                        if seen[j as usize] != round && b.items[j as usize].bx.meets(&wide) {
                            seen[j as usize] = round;
                            got.push(j);
                        }
                    }
                };
                match s.core {
                    Core::Line => grid.cells_of_line(s.a, s.b, s.r + far.ceil() as i32, &mut see),
                    _ => grid.cells_of_box(&s.bx.grown(far.ceil() as i32), &mut see),
                }
            }
            for j in got {
                let i = &b.items[j as usize];
                if i.cu == 0 || i.kind == Kind::Pad && b.pads[i.of as usize].property == "pad_prop_castellated" {
                    continue;
                }
                let mut least: Option<f64> = None;
                let one = [i.cu.trailing_zeros() as u8];
                let on: Vec<u8> = if i.stack == NONE { one.to_vec() } else { layers(i.cu).collect() };
                for l in on {
                    let inside = (e.what == "circle" && !matches!(i.kind, Kind::Track | Kind::Arc)).then(|| within(&b.pool, b.shape_on(i, l), &shape)).flatten();
                    if let Some(g) = inside.map_or_else(|| gaps(&b.pool, b.shape_on(i, l), &shape, far), |g| (g <= far).then_some(g)) {
                        least = Some(least.map_or(g, |x: f64| x.min(g)));
                    }
                }
                let Some(g) = least.map(|g| g.round()) else { continue };
                let lim = self.r.edge(b, &Thing::Line(e), &Thing::Item(j, i));
                if lim.min > 0.0 && g < lim.min - PLAY {
                    let at = nearest(&b.pool, b.shape_on(i, one[0]), &shape);
                    if matches!(i.kind, Kind::Track | Kind::Arc) {
                        self.too_near_the_edge(&lim, g, Who::Line(k as u32), Who::Item(j), at, one[0]);
                    } else if nearest_of.get(&(Who::Item(j), one[0])).is_none_or(|n| g - lim.min < n.0 - n.1.min) {
                        nearest_of.insert((Who::Item(j), one[0]), (g, lim, k as u32, at));
                    }
                }
            }
            for l in 0..self.fills_on.len() as u8 {
                let mut near: Vec<(u32, f64)> = Vec::new();
                for &f in &self.fills_on[l as usize] {
                    let fill = &b.fills[f as usize];
                    if !fill.bx.meets(&wide) {
                        continue;
                    }
                    let g = shape.iter().filter_map(|s| self.rings[f as usize].gap(&fill.ring, &b.pool, s, far)).fold(f64::MAX, f64::min);
                    if g < f64::MAX {
                        match near.iter_mut().find(|n| n.0 == fill.zone) {
                            Some(n) => n.1 = n.1.min(g),
                            None => near.push((fill.zone, g)),
                        }
                    }
                }
                for (z, g) in near {
                    let lim = self.r.edge(b, &Thing::Line(e), &Thing::Zone(z, &b.zones[z as usize]));
                    let g = g.round();
                    if lim.min > 0.0 && g < lim.min - PLAY && nearest_of.get(&(Who::Zone(z, l), l)).is_none_or(|n| g - lim.min < n.0 - n.1.min) {
                        nearest_of.insert((Who::Zone(z, l), l), (g, lim, k as u32, e.pos));
                    }
                }
            }
        }
        for ((who, l), (g, lim, k, at)) in nearest_of {
            self.too_near_the_edge(&lim, g, Who::Line(k), who, at, l);
        }
    }

    fn too_near_the_edge(&mut self, lim: &Limit, g: f64, line: Who, what: Who, at: P, l: u8) {
        let (a, c) = told(lim.min, g);
        let words = format!("Board edge clearance violation ({} edge clearance {a}; actual {c})", self.origin(lim));
        self.say("copper_edge_clearance", words, vec![line, what], at, l, lim.from);
    }

    /// The sizes of tracks, vias and holes
    pub fn sizes(&mut self) {
        let b = self.b;
        for (k, i) in b.items.iter().enumerate() {
            let t = Thing::Item(k as u32, i);
            let who = vec![Who::Item(k as u32)];
            match i.kind {
                Kind::Track | Kind::Arc => {
                    let tr = &b.tracks[i.of as usize];
                    let (lo, hi) = self.r.size(b, K::TrackWidth, &t, Some(tr.layer));
                    self.sized("track_width", "Track width", "width", tr.w as f64, lo, hi, who, i.pos, tr.layer);
                }
                Kind::Via => {
                    let v = &b.vias[i.of as usize];
                    let (lo, hi) = self.r.size(b, K::ViaSize, &t, Some(0));
                    let least = v.sizes.iter().map(|s| s.1).chain([v.size]).min().unwrap_or(v.size);
                    self.sized("via_diameter", "Via diameter", "diameter", least as f64, lo, hi, who.clone(), i.pos, 0);
                    let (lo, hi) = self.r.size(b, K::HoleSize, &t, None);
                    let kind = if v.ty == ViaType::Micro { "microvia_drill_out_of_range" } else { "drill_out_of_range" };
                    self.sized(kind, "Hole size out of range", "hole", v.drill as f64, lo, hi, who.clone(), i.pos, 0);
                    let (lo, hi) = self.r.size(b, K::Ring, &t, Some(0));
                    let ring = (least as f64 - v.drill as f64) / 2.0;
                    self.sized("annular_width", "Annular width", "annular width", ring, lo, hi, who, i.pos, 0);
                }
                Kind::Pad => {
                    let p = &b.pads[i.of as usize];
                    let Some(h) = &i.hole else { continue };
                    let (lo, hi) = self.r.size(b, K::HoleSize, &t, None);
                    self.sized("drill_out_of_range", "Hole size out of range", "hole", p.drill.0.min(p.drill.1) as f64, lo, hi, who.clone(), i.pos, 0);
                    if p.ty == PadType::Through && i.cu != 0 {
                        let (lo, hi) = self.r.size(b, K::Ring, &t, Some(0));
                        if lo.min > 0.0 || hi.min.is_finite() {
                            let ring = self.ring_of(i, h);
                            self.sized("annular_width", "Annular width", "annular width", ring, lo, hi, who, i.pos, 0);
                        }
                    }
                }
                Kind::Drawn => {}
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn sized(&mut self, kind: &'static str, what: &str, word: &str, is: f64, lo: Limit, hi: Limit, who: Vec<Who>, at: P, layer: u8) {
        if lo.min > 0.0 && is < lo.min {
            let (a, c) = told(lo.min, is);
            let words = format!("{what} ({} min {word} {a}; actual {c})", self.origin(&lo));
            self.say(kind, words, who, at, layer, lo.from);
        } else if is > hi.min {
            let (a, c) = told(hi.min, is);
            let words = format!("{what} ({} max {word} {a}; actual {c})", self.origin(&hi));
            self.say(kind, words, who, at, layer, hi.from);
        }
    }

    /// The least copper between a pad's hole and its border
    fn ring_of(&self, i: &Item, h: &Hole) -> f64 {
        let b = self.b;
        let shape = b.shape_on(i, i.cu.trailing_zeros() as u8);
        let mut best: f64 = f64::NEG_INFINITY;
        for s in shape {
            // how deep the hole's core stands in this piece of the pad
            let depth = |q: P| -> f64 {
                match s.core {
                    Core::Point => s.r as f64 - q.to(s.a),
                    Core::Line => s.r as f64 - off_line2(q, s.a, s.b).sqrt(),
                    Core::Poly => {
                        let ring = s.ring(&b.pool);
                        let d = (0..ring.len()).map(|k| off_line2(q, ring[k], ring[(k + 1) % ring.len()])).fold(f64::MAX, f64::min).sqrt();
                        s.r as f64 + if in_ring(q, ring) { d } else { -d }
                    }
                }
            };
            best = best.max(depth(h.a).min(depth(h.b)) - h.r as f64);
        }
        best.round()
    }

    /// Places where a thing may not be: the board's rule areas and its own rules
    pub fn forbidden(&mut self) {
        let b = self.b;
        for z in b.zones.iter() {
            let Some(q) = &z.keepout else { continue };
            if !(q.tracks || q.vias || q.pads) {
                continue;
            }
            for r in &z.rings {
                let mut bx = Bx::NONE;
                for &c in r {
                    bx.add(c);
                }
                let got = self.in_box(&bx);
                let ring = Ring::of(r, bx);
                for j in got {
                    let i = &b.items[j as usize];
                    let asked = match i.kind {
                        Kind::Track | Kind::Arc => q.tracks,
                        Kind::Via => q.vias,
                        Kind::Pad => q.pads && i.fp != z.fp,
                        Kind::Drawn => false,
                    };
                    let on = i.cu & z.on;
                    if !asked || on == 0 || !i.bx.meets(&bx) {
                        continue;
                    }
                    let l = on.trailing_zeros() as u8;
                    // (touching is allowed)
                    let inside = b.shape_on(i, l).iter().any(|s| {
                        if ring.holds(r, s.a) {
                            return true;
                        }
                        let less = Prim { r: (s.r - 1).max(0), ..*s };
                        if s.r == 0 { ring.gap(r, &b.pool, s, 0.0).is_some() && overlaps(&b.pool, s, r) } else { ring.gap(r, &b.pool, &less, 0.0).is_some() }
                    });
                    if inside {
                        let words = format!("Items not allowed{}", if z.name.is_empty() { " (keepout area)".into() } else { format!(" (keepout area '{}')", z.name) });
                        self.say("items_not_allowed", words, vec![Who::Item(j)], i.pos, l, From::Board);
                    }
                }
            }
        }
        if self.r.has(K::Disallow) {
            for (k, i) in b.items.iter().enumerate() {
                let words: &[&str] = match i.kind {
                    Kind::Track | Kind::Arc => &["track"],
                    Kind::Via => match b.vias[i.of as usize].ty {
                        ViaType::Through => &["via", "through_via"],
                        ViaType::Micro => &["via", "micro_via"],
                        ViaType::Blind => &["via", "blind_via"],
                        ViaType::Buried => &["via", "buried_via"],
                    },
                    Kind::Pad => &["pad"],
                    Kind::Drawn => &["graphic"],
                };
                let t = Thing::Item(k as u32, i);
                let hit = if i.kind == Kind::Via { self.r.forbidden(b, &t, words, Some(0)) } else { layers(i.cu).find_map(|l| self.r.forbidden(b, &t, words, Some(l))) };
                if let Some(r) = hit {
                    let words = format!("Items not allowed (rule '{}')", self.r.rules[r as usize].name);
                    self.say("items_not_allowed", words, vec![Who::Item(k as u32)], i.pos, 0, From::Rule(r));
                }
            }
        }
    }

    /// The pours against what is not of their net
    pub fn pours(&mut self) {
        let b = self.b;
        for i in 0..b.items.len() as u32 {
            let it = &b.items[i as usize];
            // (a pour asks of a hole only on the layers its pad says it is on)
            let holed = it.hole.map_or(0, |h| h.cu & it.on);
            for l in layers(it.cu | holed) {
                for k in 0..self.fills_on[l as usize].len() {
                    let f = self.fills_on[l as usize][k];
                    let fill = &b.fills[f as usize];
                    let z = &b.zones[fill.zone as usize];
                    if !fill.bx.grown(self.reach[i as usize]).meets(&it.bx) {
                        continue;
                    }
                    let ring = &self.rings[f as usize];
                    let shape = b.shape_on(it, l);
                    if z.net == it.net && it.net != 0 {
                        if (it.cu & !it.bare) >> l & 1 == 1 && shape.iter().any(|s| ring.gap(&fill.ring, &b.pool, s, 0.0).is_some()) {
                            self.met.push((i, b.items.len() as u32 + f));
                        }
                        continue;
                    }
                    if it.kind == Kind::Drawn && it.fp != NONE && z.net != 0 && self.tied_net(it.fp, z.net) {
                        continue;
                    }
                    let (ti, tz) = (Thing::Item(i, it), Thing::Zone(fill.zone, z));
                    let most = self.reach[i as usize].max(z.clr) as f64;
                    let who = vec![Who::Item(i), Who::Zone(fill.zone, l)];
                    if it.cu >> l & 1 == 1 {
                        let g = shape.iter().filter_map(|s| ring.gap(&fill.ring, &b.pool, s, most)).fold(f64::MAX, f64::min);
                        if g < f64::MAX {
                            let g = g.round();
                            let lim = self.r.clearance(b, &ti, &tz, l);
                            if g == 0.0 {
                                self.across.push((i, b.items.len() as u32 + f));
                            }
                            if g < lim.min - PLAY || g == 0.0 {
                                let (a, c) = told(lim.min, g);
                                let words = format!("Clearance violation ({} clearance {a}; actual {c})", self.origin(&lim));
                                self.say("clearance", words, who.clone(), it.pos, l, lim.from);
                            }
                        }
                    }
                    if let Some(h) = it.hole.filter(|_| self.hole_reach > 0.0 && holed >> l & 1 == 1) {
                        if let Some(g) = self.rings[f as usize].gap(&fill.ring, &b.pool, &h.prim(), self.hole_reach) {
                            let g = g.round();
                            let lim = self.r.hole_clearance(b, &ti, &tz, l);
                            if lim.min > 0.0 && g < lim.min - PLAY {
                                let (a, c) = told(lim.min, g);
                                let words = format!("Hole clearance violation ({} hole clearance {a}; actual {c})", self.origin(&lim));
                                self.say("hole_clearance", words, who, it.pos, l, lim.from);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Pours against pours: those of one net that run into one another, those of two that come too near
    pub fn pours_met(&mut self) {
        let b = self.b;
        let n = b.items.len() as u32;
        let far = self.r.widest.ceil() as i32;
        let mut near: Vec<(u32, u32, u8, f64, bool)> = Vec::new();
        let mut unordered: Vec<(u32, u32, u8)> = Vec::new();
        for l in 0..self.fills_on.len() {
            let on = &self.fills_on[l];
            for (k, &f) in on.iter().enumerate() {
                let x = &b.fills[f as usize];
                let net = b.zones[x.zone as usize].net;
                let wide = x.bx.grown(far);
                for &g in &on[k + 1..] {
                    let y = &b.fills[g as usize];
                    if x.zone == y.zone || !wide.meets(&y.bx) {
                        continue;
                    }
                    let same = b.zones[y.zone as usize].net == net;
                    if same && net == 0 || same && !x.bx.meets(&y.bx) {
                        continue;
                    }
                    let (s, t, large) = if x.ring.len() < y.ring.len() { (x, y, g) } else { (y, x, f) };
                    let ring = &self.rings[large as usize];
                    let m = s.ring.len();
                    let most = if same { 0.0 } else { far as f64 };
                    let mut least = f64::MAX;
                    for k in 0..m {
                        let side = Prim::line(s.ring[k], s.ring[(k + 1) % m], 0);
                        if side.bx.off2(&t.bx) > most * most {
                            continue;
                        }
                        if let Some(g) = ring.gap(&t.ring, &b.pool, &side, most.min(least)) {
                            least = g;
                            if g == 0.0 {
                                break;
                            }
                        }
                    }
                    if same && least == 0.0 {
                        self.met.push((n + f, n + g));
                        let (p, q) = (&b.zones[x.zone as usize], &b.zones[y.zone as usize]);
                        if p.priority == q.priority && !p.teardrop && !q.teardrop {
                            unordered.push((x.zone.min(y.zone), x.zone.max(y.zone), l as u8));
                        }
                    } else if !same && least < f64::MAX {
                        let (p, q) = (x.zone.min(y.zone), x.zone.max(y.zone));
                        match near.iter_mut().find(|w| w.0 == p && w.1 == q && w.2 == l as u8) {
                            Some(w) => w.3 = w.3.min(least),
                            None => near.push((p, q, l as u8, least, true)),
                        }
                    }
                }
            }
        }
        for (p, q, l, g, _) in near {
            let lim = self.r.clearance(b, &Thing::Zone(p, &b.zones[p as usize]), &Thing::Zone(q, &b.zones[q as usize]), l);
            let g = g.round();
            if g < lim.min - PLAY || g == 0.0 {
                let (a, c) = told(lim.min, g);
                let words = format!("Clearance violation ({} clearance {a}; actual {c})", self.origin(&lim));
                self.say("clearance", words, vec![Who::Zone(p, l), Who::Zone(q, l)], b.zones[p as usize].rings.first().map_or(P::default(), |r| r[0]), l, lim.from);
            }
        }
        // two pours of one net that run into one another with no order between them
        unordered.sort();
        unordered.dedup();
        for (p, q, l) in unordered {
            self.say("zones_intersect", "Copper zones intersect (intersecting zones must have distinct priorities)".into(), vec![Who::Zone(p, l), Who::Zone(q, l)],
                     b.zones[p as usize].rings.first().map_or(P::default(), |r| r[0]), l, From::Board);
        }
    }

    /// Copper of two nets that one opening of the mask lays bare
    pub fn bridges(&mut self) {
        let b = self.b;
        let s = &b.setup;
        let cover = self.r.mins.mask_to_copper;
        for side in 0..2 {
            let (cu, bit) = if side == 0 { (0u8, F_MASK) } else { (b.back(), B_MASK) };
            // the margin of a thing's opening on this side; None: the mask covers it, or its part allows bridges
            let opening = |i: &Item| -> Option<i32> {
                let margin = match i.kind {
                    Kind::Pad => (i.on >> bit & 1 == 1 && i.on >> cu & 1 == 1).then(|| b.pads[i.of as usize].mask_margin.unwrap_or(s.mask_margin)),
                    Kind::Via => {
                        let v = &b.vias[i.of as usize];
                        let (own, all) = if side == 0 { (v.tented.0, s.tented.0) } else { (v.tented.1, s.tented.1) };
                        (i.cu >> cu & 1 == 1 && !own.unwrap_or(all)).then_some(s.mask_margin)
                    }
                    Kind::Track | Kind::Arc => (i.on >> bit & 1 == 1).then_some(s.mask_margin),
                    Kind::Drawn => (i.on >> bit & 1 == 1).then(|| b.drawn[i.of as usize].mask.unwrap_or(s.mask_margin)),
                };
                margin.filter(|_| i.fp == NONE || !b.fps[i.fp as usize].may_bridge)
            };
            let open: Vec<Option<i32>> = b.items.iter().map(opening).collect();
            // the margin of a pad and of drawn copper counts beside an opening even where the mask covers them
            let margin = |i: &Item| match i.kind {
                Kind::Pad => b.pads[i.of as usize].mask_margin.unwrap_or(s.mask_margin),
                Kind::Drawn => b.drawn[i.of as usize].mask.unwrap_or(s.mask_margin),
                _ => 0,
            };
            // how far round an opening other copper is looked for
            let widest = b.items.iter().zip(&open).filter_map(|(i, m)| m.or_else(|| (i.kind == Kind::Pad && i.cu != 0).then(|| margin(i)))).max().unwrap_or(0).max(s.mask_margin).max(0);
            let looks = ((2 * widest + s.mask_web) as f64).max(cover).max(self.r.mins.silk);
            // (a bare hole is an opening, and no copper)
            let bare = |i: &Item| i.kind == Kind::Pad && i.cu == 0;
            for i in 0..b.items.len() as u32 {
                let Some(m) = open[i as usize] else { continue };
                let x = &b.items[i as usize];
                let shape = b.shape_on(x, cu);
                let mut hits: Vec<(u32, P)> = Vec::new();
                self.near(i, looks.ceil() as i32, |me, j| {
                    let y = &b.items[j as usize];
                    let other = open[j as usize];
                    // (two openings: once)
                    if other.is_some() && (j < i || bare(x) && bare(y)) || other.is_none() && (y.cu >> cu & 1 == 0 || bare(x)) || x.net == y.net && x.net != 0 {
                        return;
                    }
                    let pads = x.kind == Kind::Pad && y.kind == Kind::Pad;
                    if x.fp != NONE && x.fp == y.fp {
                        if s.parts_may_bridge {
                            return;
                        }
                        let f = &b.fps[x.fp as usize];
                        if pads {
                            let (p, q) = (&b.pads[x.of as usize].number, &b.pads[y.of as usize].number);
                            if f.ties.iter().any(|g| g.contains(p) && g.contains(q)) || p == q && !p.is_empty() {
                                return;
                            }
                        }
                    }
                    if x.net == 0 && y.net == 0 && !pads || me.tied(x, y) {
                        return;
                    }
                    let least = (m + other.unwrap_or(margin(y))) as f64 + if other.is_some() { s.mask_web as f64 } else { cover };
                    if bares(&b.pool, shape, b.shape_on(y, cu), least, looks) {
                        hits.push((j, y.pos));
                    }
                });
                for (j, at) in hits {
                    self.bridge(side, Who::Item(i), Who::Item(j), at, cu);
                }
                if m + cover as i32 > 0 && !bare(x) {
                    let mut told_of: Vec<u32> = Vec::new();
                    for k in 0..self.fills_on[cu as usize].len() {
                        let f = self.fills_on[cu as usize][k];
                        let fill = &b.fills[f as usize];
                        let z = &b.zones[fill.zone as usize];
                        if z.net == x.net && x.net != 0 || told_of.contains(&fill.zone) || !fill.bx.grown(m + cover as i32).meets(&x.bx) {
                            continue;
                        }
                        let least = m as f64 + cover;
                        if shape.iter().filter_map(|s| self.rings[f as usize].gap(&fill.ring, &b.pool, s, least)).any(|g| g.round() < least) {
                            told_of.push(fill.zone);
                            self.bridge(side, Who::Item(i), Who::Zone(fill.zone, cu), x.pos, cu);
                        }
                    }
                }
            }
            // an opening with no copper of its own -- drawn, or a pad on the mask alone -- lays bare whatever lies in it: two nets are
            // one too many
            let lone = b.lines.iter().enumerate().filter(|(_, e)| e.on >> bit & 1 == 1 && e.what != "text").map(|(k, e)| (Who::Line(k as u32), e.fp, b.line_shape(e), 0, e.bx));
            let pads = b.items.iter().enumerate().filter(|(_, i)| i.kind == Kind::Pad && i.on >> bit & 1 == 1 && i.on >> cu & 1 == 0);
            let pads = pads.map(|(k, i)| (Who::Item(k as u32), i.fp, b.shape_on(i, cu), margin(i), i.bx));
            let all: Vec<_> = lone.chain(pads).filter(|l| l.1 == NONE || !b.fps[l.1 as usize].may_bridge).collect();
            for (who, fp, shape, m, bx) in all {
                let mut first: Option<u32> = None;
                for j in self.in_box(&bx.grown(m.max(0))) {
                    let y = &b.items[j as usize];
                    if y.cu >> cu & 1 == 0 || s.parts_may_bridge && fp != NONE && fp == y.fp || gaps(&b.pool, shape, b.shape_on(y, cu), m.max(0) as f64).is_none() {
                        continue;
                    }
                    match first {
                        None => first = Some(y.net),
                        Some(n) if n != y.net => self.bridge(side, who, Who::Item(j), y.pos, cu),
                        _ => {}
                    }
                }
            }
        }
    }

    /// Is one of the two drawn copper of a part whose tied pads have the other's net, or a tied pad of that part
    fn tied(&self, x: &Item, y: &Item) -> bool {
        [(x, y), (y, x)].into_iter().any(|(t, o)| {
            t.kind == Kind::Drawn && t.fp != NONE && {
                let f = &self.b.fps[t.fp as usize];
                let in_it = o.kind == Kind::Pad && o.fp == t.fp && f.ties.iter().any(|g| g.contains(&self.b.pads[o.of as usize].number));
                !f.ties.is_empty() && (in_it || o.net != 0 && self.tied_net(t.fp, o.net))
            }
        })
    }

    fn bridge(&mut self, side: usize, x: Who, y: Who, at: P, l: u8) {
        let words = format!("{} solder mask aperture bridges items with different nets", ["Front", "Rear"][side]);
        self.say("solder_mask_bridge", words, vec![x, y], at, l, From::Board);
    }
}

/// How far a closed line that lies wholly inside a pad stays from the pad's border; None where it does not, or the pad's corners
/// are round (KiCad measures a round cut-out in a pad so)
fn within(pool: &[P], pad: &[Prim], line: &[Prim]) -> Option<f64> {
    let [s] = pad else { return None };
    let mut least = f64::MAX;
    for q in line {
        let d = match s.core {
            Core::Poly if s.r == 0 => {
                let ring = s.ring(pool);
                if !in_ring(q.a, ring) {
                    return None;
                }
                (0..ring.len()).map(|k| lines_off2(q.a, q.b, ring[k], ring[(k + 1) % ring.len()])).fold(f64::MAX, f64::min).sqrt()
            }
            Core::Poly => return None,
            _ => s.r as f64 - off_line2(q.a, s.a, s.b).max(off_line2(q.b, s.a, s.b)).sqrt(),
        };
        if d <= 0.0 {
            return None;
        }
        least = least.min(d);
    }
    Some(least)
}

/// does the polygon of S come into the ring, not only to its border
fn overlaps(pool: &[P], s: &Prim, ring: &[P]) -> bool {
    let q = s.ring(pool);
    if q.iter().any(|&c| in_ring(c, ring)) || ring.iter().any(|&c| in_ring(c, q)) {
        return true;
    }
    let n = q.len();
    (0..n).any(|i| {
        let (a, b) = (q[i], q[(i + 1) % n]);
        (0..ring.len()).any(|k| {
            let (c, d) = (ring[k], ring[(k + 1) % ring.len()]);
            cross(a, b, c).signum() * cross(a, b, d).signum() < 0 && cross(c, d, a).signum() * cross(c, d, b).signum() < 0
        })
    })
}

/// Does an opening round S lay bare copper of T: nearer than LEAST, and than LOOKS. An opening smaller than what it opens
/// (LEAST below 0) lays nothing bare; KiCad compares squares there, and so names a track beside a pad with corners all the same.
fn bares(pool: &[P], s: &[Prim], t: &[Prim], least: f64, looks: f64) -> bool {
    s.iter().any(|a| {
        t.iter().any(|c| {
            if a.bx.off2(&c.bx) >= looks * looks && !a.bx.meets(&c.bx) {
                return false;
            }
            let d = cores_off2(pool, a, c).sqrt();
            let (ra, rc) = (a.r as f64, c.r as f64);
            if d == 0.0 || d < ra + rc && least >= 0.0 {
                return true;
            }
            if (d - ra - rc).max(0.0).round() >= looks {
                return false;
            }
            if least >= 0.0 {
                return (d - ra - rc).max(0.0).round() < least;
            }
            match (a.core, c.core) {
                (Core::Poly, Core::Poly) => false,
                (Core::Poly, _) => d < (least + rc).abs(),
                (_, Core::Poly) => d < (least + ra).abs(),
                _ => d < (least + ra + rc).abs(),
            }
        })
    })
}

fn crossing(s: &[Prim], t: &[Prim]) -> bool {
    s.iter().any(|a| t.iter().any(|b| a.bx.meets(&b.bx) && lines_meet(a.a, a.b, b.a, b.b)))
}

/// the points of T nearest to S, every corner and foot of one that is as near as the nearest
fn nearest_all(pool: &[P], s: &[Prim], t: &[Prim]) -> Vec<P> {
    let sides = |q: &Prim| -> Vec<(P, P)> {
        match q.core {
            Core::Poly => {
                let r = q.ring(pool);
                (0..r.len()).map(|k| (r[k], r[(k + 1) % r.len()])).collect()
            }
            _ => vec![(q.a, q.b)],
        }
    };
    let (mut best, mut out) = (f64::MAX, vec![t[0].a]);
    for a in s {
        for c in t {
            for &(p0, p1) in &sides(a) {
                for &(q0, q1) in &sides(c) {
                    for (q, f) in [(p0, foot(p0, q0, q1)), (p1, foot(p1, q0, q1)), (foot(q0, p0, p1), q0), (foot(q1, p0, p1), q1)] {
                        let d = q.to(f);
                        if d < best - 2.0 {
                            out.clear();
                        }
                        if d < best + 2.0 {
                            best = best.min(d);
                            out.push(f);
                        }
                    }
                }
            }
        }
    }
    out
}

/// the point of T nearest to S
fn nearest(pool: &[P], s: &[Prim], t: &[Prim]) -> P {
    nearest_all(pool, s, t)[0]
}

/// the numbers of the layers in the mask
pub fn layers(m: Layers) -> impl Iterator<Item = u8> {
    let mut m = m;
    std::iter::from_fn(move || {
        if m == 0 {
            return None;
        }
        let l = m.trailing_zeros() as u8;
        m &= m - 1;
        Some(l)
    })
}
