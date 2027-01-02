//! The checks between two things: clearances, shorts, crossings, holes, the edge, sizes, forbidden places, openings of the mask.
//!
//! What counts as one finding, and how often a pair is named, is as KiCad has it: a pair on three layers is three findings.

use super::board::*;
use super::geom::*;
use super::index::*;
use super::rules::*;

/// A distance counts as short of its rule by more than this (nm)
pub const PLAY: f64 = 500.0;
/// how the rules KiCad makes of a tuning profile are called: a rule of the board's own file is said to be one
const OF_PROFILE: &str = "tuning profile '";

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash, PartialOrd, Ord)]
pub enum Who {
    Item(u32),
    /// a pour, and the layer meant
    Zone(u32, u8),
    Line(u32),
    Part(u32),
    Board,
}

#[derive(Clone, Debug)]
pub struct Found {
    pub kind: &'static str,
    pub words: String,
    pub who: Vec<Who>,
    pub at: P,
    pub layer: u8,
    pub severity: Option<String>,
    /// why KiCad does not say so: this check alone does
    pub ours: Option<&'static str>,
    /// what is asked for and what there is (nm), where the finding is of a distance or a size
    pub asked: Option<(f64, f64)>,
    /// of a hole and another thing's copper: which of the two things has the hole
    pub hole: Option<u8>,
    pub from: From,
}

/// where the hole of a pad that is on no layer of copper is ours alone
const BY_CHANCE: &str = "KiCad names the hole or not by what else is on the board";
/// where two holes are
const BY_LASER: &str = "KiCad says nothing of two micro vias: both drilled by laser";
const TWO_MICRO: &str = "KiCad says nothing of two micro vias: not both drilled by laser";
/// where a short is
const NO_CLEARANCE: &str = "KiCad names no short where the clearance asked for is 0";
/// where a gap between two pours is
const NOT_SEEN: &str = "KiCad compares the borders of two pieces of pours alone, and only where their boxes meet";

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
    /// the pads of each part
    parts: Vec<Vec<u32>>,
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

/// How far (nm) the chords KiCad draws a curve of the outline with may stand off it, and a pour, whose own round corners are chords as well
const CURVE: f64 = 5_000.0 + PLAY;
const CURVE_AND_POUR: f64 = 10_000.0 + PLAY;

/// do two shapes lie over one another by more than BY, or the one's straight side on the other
fn over(pool: &[P], s: &[Prim], t: &[Prim], by: f64) -> bool {
    s.iter().any(|a| t.iter().any(|b| a.bx.meets(&b.bx) && {
        let (d, r) = (cores_off2(pool, a, b), (a.r as f64 + b.r as f64 - by).max(0.0));
        d == 0.0 || d < r * r
    }))
}

/// so many sides of a pour's border are looked at together first
const RUN: usize = 16;
/// a piece of the outline as small as this (nm) is none
const NULL: i32 = 1_000;
/// and so far apart two ends of its lines may be and still meet
const ENDS_MEET: f64 = 10_000.0;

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
        let (hole_reach, drill_reach) = (r.most(K::HoleClearance, r.mins.hole_clearance), r.most(K::HoleToHole, r.mins.hole_to_hole).max(r.floors.apart).max(r.floors.apart_ruled));
        let n = b.items.len();
        let mut c = Checks { b, r, grid, rings, fills_on, out: Vec::new(), met: Vec::new(), across: Vec::new(), reach: Vec::new(), seen: vec![u32::MAX; n], round: 0, parts: Vec::new(), hole_reach,
                             drill_reach };
        c.parts = vec![Vec::new(); b.fps.len()];
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Pad {
                c.parts[i.fp as usize].push(k as u32);
            }
        }
        c.reach = b.items.iter().map(|i| r.reach_of(i.net).max(r.hole_reach_of(i.net)).max(i.own_clr.unwrap_or(0) as f64).max(if i.hole.is_some() { drill_reach } else { 0.0 }).ceil() as i32).collect();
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
            if it.kind == Kind::Track {
                let s = &b.prims[it.shape.0 as usize];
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
        // (of a rule's own severity a short takes none but that it is to be ignored)
        let severity = if let From::Rule(k) | From::BoardBy(k) | From::FloorOver(k) = from { self.r.rules[k as usize].severity.clone() } else { None }
            .filter(|s| s == "ignore" || kind != "shorting_items");
        self.out.push(Found { kind, words, who, at, layer, severity, ours: None, asked: None, hole: None, from });
    }

    /// The finding just said is of so much ASKED for and so much FOUND
    fn of(&mut self, asked: f64, found: f64) {
        if let Some(f) = self.out.last_mut() {
            f.asked = Some((asked, found));
        }
    }

    fn hole_origin(&self, l: &Limit) -> String {
        format!("{}{}", self.origin(l), if let From::Board | From::Least = l.from { " hole " } else { " " })
    }

    pub fn origin(&self, l: &Limit) -> String {
        match l.from {
            From::Nothing => String::new(),
            From::Floor | From::FloorOver(_) => "own floor".into(),
            From::Board | From::BoardBy(_) => "board setup constraints".into(),
            From::Least => "board minimum".into(),
            From::Class(_) if !self.r.class_said => String::new(),
            From::Class(c) => format!("netclass '{}'", self.r.classes[c as usize].clearance_of),
            From::Pair(c) => format!("netclass '{}' (diff pair)", self.r.classes[c as usize].pair_gap_of),
            From::Rule(k) if self.r.rules[k as usize].name.starts_with(OF_PROFILE) => self.r.rules[k as usize].name.clone(),
            From::Rule(k) => format!("rule '{}'", self.r.rules[k as usize].name),
            From::Own => "pad".into(),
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
        if let Some(apart) = self.r.floors.one_net.filter(|_| x.net == y.net && on != 0) {
            self.of_one_net(i, j, on.trailing_zeros() as u8, apart);
        }
        if x.net == y.net && x.net != 0 {
            // (where a ring is left out its hole joins)
            if on != 0 && self.joined(x, y, on) {
                self.met.push((i, j));
            }
            return;
        }
        let pads = x.kind == Kind::Pad && y.kind == Kind::Pad;
        // (two things with no net: what a part has drawn can have none, and is foreign to all but another part's)
        let none = |i: &Item| i.kind == Kind::Drawn && i.fp != NONE;
        if x.net == y.net && !(pads || x.kind == Kind::Pad && y.kind == Kind::Drawn || none(x) != none(y)) {
            if on != 0 && self.joined(x, y, on) {
                self.across.push((i, j));
            }
            return;
        }
        if pads && x.fp != NONE && x.fp == y.fp {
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
        let tied = self.of_part(x).is_some_and(|f| !f.ties.is_empty()) || self.of_part(y).is_some_and(|f| !f.ties.is_empty());
        let told = if on != 0 { self.copper(i, j, on, tied) } else { 0 };
        // (two pads too near one another are not asked about their holes as well)
        self.holes_of(i, j, if pads { told } else { 0 });
    }

    /// Two things of one net, of which KiCad says nothing: tracks that cross where neither ends, vias nearer together than APART
    fn of_one_net(&mut self, i: u32, j: u32, l: u8, apart: f64) {
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        let before = self.out.len();
        let who = vec![Who::Item(i), Who::Item(j)];
        let track = |k: Kind| matches!(k, Kind::Track | Kind::Arc | Kind::Drawn);
        if track(x.kind) && track(y.kind) {
            if b.shape_on(x, l).iter().any(|s| b.shape_on(y, l).iter().any(|t| s.bx.meets(&t.bx) && cross_between(s, t))) {
                self.say("tracks_crossing", "Tracks crossing".into(), who, x.pos, l, From::Floor);
            }
        } else if x.kind == Kind::Via && y.kind == Kind::Via {
            if let Some(g) = gaps(&b.pool, b.shape_on(x, l), b.shape_on(y, l), apart).filter(|&g| g < apart) {
                self.say("clearance", String::new(), who, y.pos, l, From::Floor);
                self.of(apart, g);
            }
        }
        self.ours_if(true, "of one net", before);
    }

    fn joined(&self, x: &Item, y: &Item, on: Layers) -> bool {
        // KiCad does not see that an arc lies on a via or a round pad that holds all of it
        if x.kind == Kind::Arc && matches!(y.kind, Kind::Via | Kind::Pad) {
            if let [q] = self.b.shape_on(y, on.trailing_zeros() as u8) {
                let all_in = |s: &Prim| [s.a, s.b].into_iter().all(|e| off_line2(e, q.a, q.b).sqrt() + s.r as f64 <= q.r as f64);
                if q.core != Core::Poly && self.b.shape_on(x, 0).iter().all(all_in) {
                    return false;
                }
            }
        }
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
        let mut known: Option<(Option<f64>, Option<Limit>)> = None;
        for l in layers(on) {
            let g = match known {
                Some((g, _)) if !by_layer => g,
                _ => gaps(&b.pool, b.shape_on(x, l), b.shape_on(y, l), most),
            };
            // (the rules are asked only of what is near)
            let lim = match (g, known) {
                (None, _) => None,
                (_, Some((_, Some(l)))) if !ruled => Some(l),
                _ => Some(self.r.clearance(b, &tx, &ty, l)),
            };
            known = Some((g, lim));
            let (Some(g), Some(lim)) = (g, lim) else { continue };
            let g = g.round();
            if g >= lim.min - PLAY && g > 0.0 {
                continue;
            }
            if g == 0.0 && lim.min <= 0.0 && !self.really(x, y, l) {
                continue;
            }
            if g == 0.0 && !(y.kind == Kind::Drawn && y.fp != NONE) && self.really(x, y, l) {
                self.across.push((i, j));
            }
            if tied && self.tie_allows(x, y, l) {
                continue;
            }
            found |= 1 << l;
            let track = |k: Kind| matches!(k, Kind::Track | Kind::Arc);
            let before = self.out.len();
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
            self.of(lim.min, g);
            self.ours_if(lim.min <= 0.0, NO_CLEARANCE, before);
        }
        found
    }

    /// What was said since there were BEFORE findings is said by this check alone, and WHY
    fn ours_if(&mut self, is: bool, why: &'static str, before: usize) {
        if is {
            self.out[before..].iter_mut().for_each(|f| f.ours = Some(why));
        }
    }

    /// is NET that of one of a part's tied pads
    fn tied_net(&self, fp: u32, net: u32) -> bool {
        let b = self.b;
        let f = &b.fps[fp as usize];
        !f.ties.is_empty() && self.parts[fp as usize].iter().map(|&q| &b.items[q as usize]).any(|q| q.net == net && f.ties.iter().any(|g| g.contains(&b.pads[q.of as usize].number)))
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

    /// Copper of a part whose pads are meant to be joined: what is drawn between them is of every net of theirs, and a tied net's
    /// copper may come to the other pad where it lies on its own
    fn tie_allows(&self, x: &Item, y: &Item, l: u8) -> bool {
        let b = self.b;
        if self.tied(x, y) {
            return true;
        }
        for (t, o) in [(x, y), (y, x)] {
            let Some(f) = self.of_part(t).filter(|f| !f.ties.is_empty() && t.kind == Kind::Pad) else { continue };
            let mine = &b.pads[t.of as usize].number;
            if o.net == 0 || o.fp == t.fp || !f.ties.iter().any(|g| g.contains(mine)) {
                continue;
            }
            // (KiCad asks it of a track or a via only where that stands before the pad by its uuid, but for a round pad and a plain rectangle)
            let p = &b.pads[t.of as usize];
            let square = p.shape == CIRCLE || p.shape == RECT && p.rot.rem_euclid(90.0) == 0.0;
            if o.kind != Kind::Pad && !square && b.uuid(o.id) > b.uuid(t.id) {
                continue;
            }
            let spots: Vec<Prim> = meeting(&b.pool, b.shape_on(o, l), b.shape_on(t, l)).into_iter().map(|q| Prim::disc(q, 0)).collect();
            // (its own pad lies there whichever layer that is on)
            let on_own = self.parts[t.fp as usize].iter().map(|&q| &b.items[q as usize]).filter(|q| q.net == o.net && q.cu != 0).any(|q| {
                let (n, l) = (&b.pads[q.of as usize].number, if q.cu >> l & 1 == 1 { l } else { q.cu.trailing_zeros() as u8 });
                f.ties.iter().any(|g| g.contains(n) && g.contains(mine)) && gaps(&b.pool, b.shape_on(q, l), &spots, PLAY).is_some()
            });
            if on_own {
                return true;
            }
        }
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
        if x.hole.is_none() && y.hole.is_none() {
            return;
        }
        // (a hole in what is drawn between tied pads is right where it lies on the pad of its own net)
        if x.net != y.net && self.tied(x, y) {
            let (h, d) = if x.kind == Kind::Drawn { (y, x) } else { (x, y) };
            let spot = [Prim::disc(h.pos, 0)];
            if self.parts[d.fp as usize].iter().map(|&q| &b.items[q as usize]).any(|q| q.net == h.net && gaps(&b.pool, b.shape_on(q, 0), &spot, 0.0).is_some()) {
                return;
            }
        }
        let (tx, ty) = (Thing::Item(i, x), Thing::Item(j, y));
        let most = [x, y].map(|q| self.r.hole_reach_of(q.net).max(q.own_clr.unwrap_or(0) as f64)).into_iter().fold(0.0, f64::max);
        let to_hole = |c: &Item, on: Layers, h: &Item, l: u8| -> Option<f64> {
            let hole = h.hole.as_ref()?;
            if on >> l & 1 == 0 || hole.cu >> l & 1 == 0 {
                return None;
            }
            // (KiCad measures from a round hole to the middle of a drawn circle's line)
            if let Some((r, filled)) = (c.kind == Kind::Drawn && hole.round()).then(|| b.drawn[c.of as usize].circle).flatten() {
                let d = hole.a.to(c.pos) - r as f64;
                let g = ((if filled { d } else { d.abs() }) - hole.r as f64).max(0.0).round();
                return (g <= most).then_some(g);
            }
            gaps(&b.pool, Self::plain(b, c, l, hole), &[hole.prim()], most).map(|g| g.round())
        };
        let on = (x.cu | y.cu) & (x.cu | x.hole.map_or(0, |h| h.cu)) & (y.cu | y.hole.map_or(0, |h| h.cu)) & !told;
        for l in layers(on) {
            // (one finding, the nearer, where each has a hole)
            let found = [(x, y, &tx, &ty), (y, x, &ty, &tx)].into_iter().filter_map(|(c, h, tc, th)| {
                // (KiCad asks a pad about another pad's hole on the layers that one says it is on, and now and then on others)
                let asked = !(c.kind == Kind::Pad && h.kind == Kind::Pad) || h.on >> l & 1 == 1;
                if !asked && !self.r.floors.every_hole {
                    return None;
                }
                let g = to_hole(c, c.cu, h, l)?;
                let lim = self.off_bare(self.r.hole_clearance(b, tc, th, l), c, h);
                (g < lim.min - PLAY || lim.min <= 0.0 && self.in_hole(c, h, l)).then_some((g, lim, std::ptr::eq(h, y), asked))
            });
            let Some((g, lim, second, asked)) = found.min_by(|a, b| a.0.total_cmp(&b.0)) else { continue };
            let before = self.out.len();
            self.hole_words(lim, g, i, j, l, second as u8);
            self.ours_if(!asked, BY_CHANCE, before);
        }
        // KiCad comes to a pad beside a via twice: the second time the pad's shape against the via's hole, with copper or without
        if x.kind == Kind::Via && y.kind == Kind::Pad && y.on & b.all_cu() != 0 {
            let hole = x.hole.as_ref().unwrap();
            for l in layers(hole.cu & if y.cu == 0 { b.all_cu() } else { y.cu }) {
                let Some(g) = gaps(&b.pool, Self::plain(b, y, l, hole), &[hole.prim()], most).map(|g| g.round()) else { continue };
                let lim = self.r.hole_clearance(b, &ty, &tx, l);
                if g < lim.min - PLAY || lim.min <= 0.0 && touch(&b.pool, Self::plain(b, y, l, hole), &[hole.prim()]) {
                    self.hole_words(lim, g, i, j, l, 0);
                }
            }
        }
    }

    /// LIM for copper C beside the hole of H, or what the asker has it keep from a hole with no copper round it (a part's own drawing and pads
    /// without a net, which no route lays, stand as KiCad has them)
    fn off_bare(&self, lim: Limit, c: &Item, h: &Item) -> Limit {
        if h.kind != Kind::Pad || c.net == 0 && h.net == 0 {
            return lim;
        }
        let (f, p) = (&self.r.floors, &self.b.pads[h.of as usize]);
        let (wide, hole) = (p.size.0.max(p.size.1), p.drill.0.max(p.drill.1));
        let unless_ruled = |v: f64| if let From::Rule(_) = lim.from { 0.0 } else { v };
        let pad = c.kind == Kind::Pad;
        lim.at_least(if p.ty == PadType::Npth || h.cu == 0 || wide < hole {
            unless_ruled(f.bare).max(if pad { 0.0 } else if c.kind == Kind::Via { f.bare_via } else { f.bare_track })
        } else if wide == hole && h.net == 0 && !pad {
            unless_ruled(f.peg)
        } else {
            0.0
        })
    }

    /// does a track or via lie in a hole: where no distance is asked for that alone is said (and of a via and a pad with copper only
    /// that the pad lies in the via's)
    fn in_hole(&self, c: &Item, h: &Item, l: u8) -> bool {
        (matches!(c.kind, Kind::Track | Kind::Arc) || c.kind == Kind::Via && !(h.kind == Kind::Pad && h.cu >> l & 1 == 1)) && h.hole.is_some_and(|h| touch(&self.b.pool, self.b.shape_on(c, l), &[h.prim()]))
    }

    /// A pad's shape as a round hole sees it: without the arcs and rings drawn in it (so KiCad)
    fn plain(b: &'a Board, i: &Item, l: u8, hole: &Hole) -> &'a [Prim] {
        let all = b.shape_on(i, l);
        if i.kind == Kind::Pad && i.stack == NONE && hole.round() {
            return &all[..(b.pads[i.of as usize].plain as usize).min(all.len())];
        }
        all
    }

    fn hole_words(&mut self, lim: Limit, g: f64, i: u32, j: u32, l: u8, hole: u8) {
        let (a, c) = if lim.min > 0.0 { told(lim.min, g) } else { ("0 mm".into(), "< 0".into()) };
        let words = format!("Hole clearance violation ({}clearance {a}; actual {c})", self.hole_origin(&lim));
        let at = self.b.items[if self.b.items[j as usize].hole.is_some() { j } else { i } as usize].pos;
        self.say("hole_clearance", words, vec![Who::Item(i), Who::Item(j)], at, l, lim.from);
        self.of(lim.min, g);
        if let Some(f) = self.out.last_mut() {
            f.hole = Some(hole);
        }
    }

    /// Two drilled holes
    fn holes(&mut self, i: u32, j: u32) {
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        let (h, q) = (x.hole.as_ref().unwrap(), y.hole.as_ref().unwrap());
        if !h.round() || !q.round() || h.cu & q.cu == 0 {
            return;
        }
        // (of two micro vias KiCad says nothing, whatever they are drilled with)
        let micro = |i: &Item| i.kind == Kind::Via && b.vias[i.of as usize].ty == ViaType::Micro;
        let both = micro(x) && micro(y);
        if both && !self.r.floors.every_hole {
            return;
        }
        let before = self.out.len();
        self.two_holes(i, j);
        self.ours_if(both, if self.by_laser(x) && self.by_laser(y) { BY_LASER } else { TWO_MICRO }, before);
    }

    /// is a via drilled by laser: one typed micro that joins two layers next to one another
    fn by_laser(&self, i: &Item) -> bool {
        i.kind == Kind::Via && self.b.vias[i.of as usize].ty == ViaType::Micro && i.cu.count_ones() == 2 && self.b.copper.len() > 2
    }

    fn two_holes(&mut self, i: u32, j: u32) {
        let b = self.b;
        let (x, y) = (&b.items[i as usize], &b.items[j as usize]);
        let (h, q) = (x.hole.as_ref().unwrap(), y.hole.as_ref().unwrap());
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
        let f = &self.r.floors;
        let lim = if self.by_laser(x) || self.by_laser(y) { lim } else { lim.at_least(if let From::Rule(_) = lim.from { f.apart_ruled } else { f.apart }) };
        if lim.min > 0.0 && g < lim.min - PLAY {
            let (a, c) = told(lim.min, g);
            let words = format!("Drilled hole too close to other hole ({} min {a}; actual {c})", self.origin(&lim));
            for _ in 0..times {
                self.say("hole_to_hole", words.clone(), who.clone(), h.a, 0, lim.from);
                self.of(lim.min, g);
            }
        }
    }

    /// Pads of one part and one number that stand on two nets: one to KiCad whether they touch or not
    pub fn numbers(&mut self) {
        let b = self.b;
        let mut of: rustc_hash::FxHashMap<(u32, &str), Vec<u32>> = Default::default();
        for (k, i) in b.items.iter().enumerate() {
            if i.kind == Kind::Pad && i.net != 0 && i.cu != 0 && !b.pads[i.of as usize].number.is_empty() {
                of.entry((i.fp, &b.pads[i.of as usize].number)).or_default().push(k as u32);
            }
        }
        // (two that are both said to be unconnected may have a name each)
        let free = |k: u32| b.nets[b.items[k as usize].net as usize].starts_with("unconnected-(");
        let mut two: Vec<(u32, u32)> = Vec::new();
        for v in of.values() {
            for (k, &i) in v.iter().enumerate() {
                two.extend(v[k + 1..].iter().filter(|&&j| b.items[i as usize].net != b.items[j as usize].net && !(free(i) && free(j))).map(|&j| (i, j)));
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

    /// Everything against the board's edge: a track against every line of it, all else against the nearest. A slot in a pad with no
    /// plating is an edge too
    pub fn edges(&mut self) {
        let b = self.b;
        let far = self.r.most(K::EdgeClearance, self.r.mins.edge);
        struct Side {
            who: Who,
            shape: Vec<Prim>,
            bx: Bx,
            at: P,
            circle: bool,
            /// whether it is drawn with sides, each of which is a line of the outline by itself
            sides: bool,
            /// what its distance may fall short by: KiCad draws a curve as chords that stand up to this far off it
            play: f64,
        }
        let lines = b.lines.iter().enumerate().filter(|(_, e)| e.on & (1 << EDGE | 1 << MARGIN) != 0 && e.what != "text").map(|(k, e)| {
            // (the outline is its lines' middle, whatever they are drawn with; the margin is what is drawn)
            let thin = if e.on >> EDGE & 1 == 1 { e.half } else { 0 };
            let shape = b.line_shape(e).iter().map(|s| Prim { r: s.r - thin, bx: s.bx.grown(-thin), ..*s }).collect();
            Side { who: Who::Line(k as u32), shape, bx: e.bx, at: e.pos, circle: e.what == "circle", sides: matches!(e.what, "rect" | "poly"), play: if e.what == "curve" { CURVE } else { PLAY } }
        });
        let slots = b.items.iter().enumerate().filter(|(_, i)| i.kind == Kind::Pad && b.pads[i.of as usize].ty == PadType::Npth).filter_map(|(k, i)| {
            let h = i.hole.filter(|h| !h.round())?.prim();
            Some(Side { who: Who::Item(k as u32), shape: vec![h], bx: h.bx, at: i.pos, circle: false, sides: false, play: PLAY })
        });
        let sides: Vec<Side> = lines.chain(slots).collect();
        // (all but tracks: the line nearest to each, its distance and the layer)
        let mut nearest_of: std::collections::BTreeMap<(Who, u8), (f64, Limit, Who, P)> = Default::default();
        for e in &sides {
            let line = match e.who {
                Who::Line(k) => Thing::Line(&b.lines[k as usize]),
                Who::Item(k) => Thing::Item(k, &b.items[k as usize]),
                _ => continue,
            };
            let wide = e.bx.grown(far.ceil() as i32);
            // (two nanometres are left to the rounding of corners)
            let slack = if e.play > PLAY { e.play } else { 2.0 };
            let pour_play = if e.play > PLAY { CURVE_AND_POUR } else { e.play };
            let mut got: Vec<u32> = Vec::new();
            self.round += 1;
            let round = self.round;
            for s in &e.shape {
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
                if i.cu == 0 || e.who == Who::Item(j) || i.kind == Kind::Pad && (b.pads[i.of as usize].property == "pad_prop_castellated" || b.pads[i.of as usize].ty == PadType::Connector) {
                    continue;
                }
                let (mut least, mut met): (Option<f64>, bool) = (None, false);
                let one = [i.cu.trailing_zeros() as u8];
                let on: Vec<u8> = if i.stack == NONE { one.to_vec() } else { layers(i.cu).collect() };
                for l in on {
                    let inside = (e.circle && !matches!(i.kind, Kind::Track | Kind::Arc)).then(|| within(&b.pool, b.shape_on(i, l), &e.shape)).flatten();
                    if let Some(g) = inside.map_or_else(|| gaps(&b.pool, b.shape_on(i, l), &e.shape, far), |g| (g <= far).then_some(g)) {
                        least = Some(least.map_or(g, |x: f64| x.min(g)));
                        met = met || g == 0.0 && over(&b.pool, b.shape_on(i, l), &e.shape, slack);
                    }
                }
                let Some(g) = least.map(|g| g.round()) else { continue };
                let lim = self.r.edge(b, &line, &Thing::Item(j, i));
                // (where the distance asked for is 0, copper that lies over the edge is named; below 0 nothing is)
                if lim.min > 0.0 && g < lim.min - e.play || lim.min == 0.0 && met {
                    let at = nearest(&b.pool, b.shape_on(i, one[0]), &e.shape);
                    if matches!(i.kind, Kind::Track | Kind::Arc) {
                        // (of a rectangle or a polygon each side by itself, but for those that it is nearest to in one point)
                        let mut told: Vec<P> = Vec::new();
                        for s in e.shape.chunks(if e.sides { 1 } else { e.shape.len() }) {
                            let track = b.shape_on(i, one[0]);
                            let (g, at) = if e.sides { (gaps(&b.pool, track, s, far).map_or(f64::MAX, |g| g.round()), nearest_pairs(&b.pool, track, s)[0].0) } else { (g, at) };
                            if (lim.min > 0.0 && g < lim.min - e.play || lim.min == 0.0 && g == 0.0) && !told.contains(&at) {
                                told.push(at);
                                self.too_near_the_edge(&lim, g, e.who, Who::Item(j), at, one[0]);
                            }
                        }
                    } else if nearest_of.get(&(Who::Item(j), one[0])).is_none_or(|n| g - lim.min < n.0 - n.1.min) {
                        nearest_of.insert((Who::Item(j), one[0]), (g, lim, e.who, at));
                    }
                }
            }
            for l in 0..self.fills_on.len() as u8 {
                let mut near: Vec<(u32, f64, bool)> = Vec::new();
                for &f in &self.fills_on[l as usize] {
                    let fill = &b.fills[f as usize];
                    if !fill.bx.meets(&wide) {
                        continue;
                    }
                    let ring = &self.rings[f as usize];
                    let g = e.shape.iter().filter_map(|s| ring.gap(&fill.ring, &b.pool, s, far)).fold(f64::MAX, f64::min);
                    if g < f64::MAX {
                        let deep = |q: P| ring.holds(&fill.ring, q) && ring.off_border(&fill.ring, &b.pool, &Prim::disc(q, 0), slack).is_none();
                        let met = g == 0.0 && e.shape.iter().any(|s| if e.play > PLAY { deep(s.a) } else { ring.meets(&fill.ring, &b.pool, s) });
                        match near.iter_mut().find(|n| n.0 == fill.zone) {
                            Some(n) => (n.1, n.2) = (n.1.min(g), n.2 || met),
                            None => near.push((fill.zone, g, met)),
                        }
                    }
                }
                for (z, g, met) in near {
                    let lim = self.r.edge(b, &line, &Thing::Zone(z, &b.zones[z as usize]));
                    let g = g.round();
                    if (lim.min > 0.0 && g < lim.min - pour_play || lim.min == 0.0 && met) && nearest_of.get(&(Who::Zone(z, l), l)).is_none_or(|n| g - lim.min < n.0 - n.1.min) {
                        nearest_of.insert((Who::Zone(z, l), l), (g, lim, e.who, e.at));
                    }
                }
            }
        }
        for ((who, l), (g, lim, line, at)) in nearest_of {
            self.too_near_the_edge(&lim, g, line, who, at, l);
        }
    }

    /// Pads that are wrong by themselves
    pub fn pads(&mut self) {
        let b = self.b;
        for (k, i) in b.items.iter().enumerate().filter(|(_, i)| i.kind == Kind::Pad) {
            let p = &b.pads[i.of as usize];
            let mut say = |kind, what: &str| self.say(kind, what.into(), vec![Who::Item(k as u32)], i.pos, 0, From::Board);
            let mut odd = |what: &str| say("padstack", &format!("Padstack is questionable ({what})"));
            if [p.size.0, p.size.1].into_iter().any(|w| w > 0 && p.paste.0 as f64 + p.paste.1 * w as f64 <= -w as f64) {
                odd("negative solder paste margin is larger than pad; no solder paste mask will be generated");
            }
            if p.below_nothing {
                odd("negative local clearance values have no effect");
            }
            let on = |front: u32, back: u32| (i.on >> front & 1 == 1, i.on >> back & 1 == 1);
            match p.ty {
                PadType::Through if p.drilled && p.drill.0 == 0 => say("through_hole_pad_without_hole", "Through hole pad has no hole"),
                PadType::Through if p.drill.0 <= 4 => say("padstack_invalid", "Padstack is not valid (PTH pad hole size must be larger than 0.000004 mm)"),
                PadType::Through if matches!(p.shape, CIRCLE | OVAL) && p.drill.0 >= p.size.0 && p.drill.1 >= p.size.1 => odd("PTH pad hole leaves no copper"),
                PadType::Smd if i.on & b.all_cu() != 0 => {
                    let (cu, mask, paste) = (on(0, b.back() as u32), on(F_MASK, B_MASK), on(F_PASTE, B_PASTE));
                    if cu == (true, true) {
                        odd("SMD pad has copper on both sides of the board");
                    } else if cu == (false, false) {
                        odd("SMD pad has no outer layers");
                    } else {
                        let other = |q: (bool, bool)| q.0 && !cu.0 || q.1 && !cu.1;
                        if other(mask) {
                            odd("SMD pad has copper and mask layers on different sides of the board");
                        }
                        if other(paste) {
                            odd("SMD pad has copper and paste layers on different sides of the board");
                        }
                    }
                }
                PadType::Connector if on(F_PASTE, B_PASTE) != (false, false) => odd("connector pads normally have no solder paste; use a SMD pad instead"),
                _ => {}
            }
        }
    }

    /// What is wrong with the outline itself: there is none, a piece of no size, a chain of lines that does not come back to its start
    /// (KiCad also names lines of it that cross: none of some hundred boards had any)
    pub fn outline(&mut self) {
        let b = self.b;
        let say = |me: &mut Self, what: String, who: Vec<Who>, at: P| me.say("invalid_outline", format!("Board has malformed outline ({what}"), who, at, 0, From::Board);
        // (what ends where: its two ends and half its line)
        let mut open: Vec<(u32, P, P, i32)> = Vec::new();
        let mut any = false;
        for (k, e) in b.lines.iter().enumerate().filter(|(_, e)| e.on >> EDGE & 1 == 1 && e.what != "text") {
            any = true;
            let shape = b.line_shape(e);
            let (Some(s), Some(t)) = (shape.first(), shape.last()) else { continue };
            let size = (e.bx.x1 - e.bx.x0 - 2 * e.half).max(e.bx.y1 - e.bx.y0 - 2 * e.half);
            let (word, of, much) = match e.what {
                "circle" => ("circle", "radius", size / 2),
                "rect" => ("rectangle", "size", size),
                "line" => ("segment", "length", s.a.to(s.b).round() as i32),
                "arc" => ("arc", "size", size),
                _ => ("", "", NULL + 1),
            };
            if much <= if word == "rectangle" { 0 } else { NULL } {
                say(self, format!("{word} has null or very small {of}: {much} nm)"), vec![Who::Line(k as u32)], e.pos);
            } else if matches!(e.what, "line" | "arc" | "curve") {
                open.push((k as u32, s.a, t.b, e.half));
            }
        }
        if !any {
            say(self, "no edges found on Edge.Cuts layer)".into(), vec![Who::Board], P::default());
        }
        let near = |a: P, b: P| a.to(b) <= ENDS_MEET;
        while !open.is_empty() {
            let (first, mut start, mut end, r) = open.remove(0);
            let (mut left, mut right) = ((first, r), (first, r));
            while !near(start, end) {
                // (on from its end, then from its start)
                let next = |at: P| open.iter().position(|o| near(o.1, at) || near(o.2, at));
                let (at_end, k) = match (next(end), next(start)) {
                    (Some(k), _) => (true, k),
                    (None, Some(k)) => (false, k),
                    _ => break,
                };
                let (o, a, z, r) = open.remove(k);
                let at = if at_end { end } else { start };
                let far = if near(a, at) { z } else { a };
                if at_end { (end, right) = (far, (o, r)) } else { (start, left) = (far, (o, r)) }
            }
            if !near(start, end) {
                let gap = if left.0 == right.0 { 0.0 } else { start.to(end) - (left.1 + right.1) as f64 };
                say(self, format!("not a closed shape){}", if gap > 0.0 { format!(" (gap {:.4} mm)", gap * 1e-6) } else { String::new() }), vec![Who::Line(left.0), Who::Line(right.0)], start);
            }
        }
    }

    fn too_near_the_edge(&mut self, lim: &Limit, g: f64, line: Who, what: Who, at: P, l: u8) {
        let (a, c) = told(lim.min, g);
        let kind = if let From::Rule(_) = lim.from { "clearance" } else { "edge clearance" };
        let words = if lim.min > 0.0 { format!("Board edge clearance violation ({} {kind} {a}; actual {c})", self.origin(lim)) } else { "Board edge clearance violation".into() };
        self.say("copper_edge_clearance", words, vec![line, what], at, l, lim.from);
        self.of(lim.min, g);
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
                    self.sized("track_width", "Track width", "width", tr.w as f64, lo.at_least(self.r.floors.track), hi, who, i.pos, tr.layer);
                }
                Kind::Via => {
                    let (v, f) = (&b.vias[i.of as usize], &self.r.floors);
                    let by_laser = self.by_laser(i);
                    let [size, hole] = [f.via, if v.ty == ViaType::Through { f.through } else { f.hole }].map(|v| if by_laser { 0.0 } else { v });
                    let (lo, hi) = self.r.size(b, K::ViaSize, &t, (self.r.mins.via_on_front > 0.0).then_some(0));
                    let least = v.sizes.iter().map(|s| s.1).chain([v.size]).min().unwrap_or(v.size);
                    self.sized("via_diameter", "Via diameter", "diameter", least as f64, lo.at_least(size), hi, who.clone(), i.pos, 0);
                    let (lo, hi) = self.r.size(b, K::HoleSize, &t, None);
                    let kind = if v.ty == ViaType::Micro { "microvia_drill_out_of_range" } else { "drill_out_of_range" };
                    self.sized(kind, "Hole size out of range", "hole", v.drill as f64, lo.at_least(hole), hi, who.clone(), i.pos, 0);
                    let (lo, hi) = self.r.size(b, K::Ring, &t, Some(0));
                    let ring = (least as f64 - v.drill as f64) / 2.0;
                    self.sized("annular_width", "Annular width", "annular width", ring, lo.at_least(f.ring), hi, who, i.pos, 0);
                }
                Kind::Pad => {
                    let p = &b.pads[i.of as usize];
                    let Some(h) = &i.hole else { continue };
                    let (lo, hi) = self.r.size(b, K::HoleSize, &t, None);
                    self.sized("drill_out_of_range", "Hole size out of range", "hole", p.drill.0.min(p.drill.1) as f64, lo, hi, who.clone(), i.pos, 0);
                    if p.ty == PadType::Through && i.cu != 0 {
                        let (lo, hi) = self.r.size(b, K::Ring, &t, Some(0));
                        if lo.min > 0.0 || hi.min.is_finite() {
                            let ring = self.ring_of(k as u32, i, h, lo.min + 1000.0);
                            self.sized("annular_width", "Annular width", "annular width", ring, lo, hi, who, i.pos, 0);
                        }
                    }
                }
                Kind::Drawn => {}
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn sized(&mut self, kind: &'static str, what: &str, word: &str, is: f64, lo: Limit, hi: Limit, who: Vec<Who>, at: P, layer: u8) {
        if lo.min > 0.0 && is < lo.min {
            let (a, c) = told(lo.min, is);
            // (of a tuning profile's width KiCad says so only where there is too much of it)
            let by = Some(self.origin(&lo)).filter(|o| !o.starts_with(OF_PROFILE)).unwrap_or_else(|| "board setup constraints".into());
            let words = format!("{what} ({by} min {word} {a}; actual {c})");
            self.say(kind, words, who, at, layer, lo.from);
            self.of(lo.min, is);
        } else if is > hi.min {
            let (a, c) = told(hi.min, is);
            let words = format!("{what} ({} max {word} {a}; actual {c})", self.origin(&hi));
            self.say(kind, words, who, at, layer, hi.from);
            self.of(hi.min, is);
        }
    }

    /// The least copper between a pad's hole and its border. Pads of one number in a part that touch are one piece of
    /// copper, less their other holes.
    fn ring_of(&self, k: u32, i: &Item, h: &Hole, far: f64) -> f64 {
        let b = self.b;
        let l = i.cu.trailing_zeros() as u8;
        let number = &b.pads[i.of as usize].number;
        // (pads without a number are all of one)
        let kin: Vec<&Item> = {
            self.parts[i.fp as usize].iter().filter(|&&q| q != k).map(|&q| &b.items[q as usize]).filter(|q| b.pads[q.of as usize].number == *number && q.cu >> l & 1 == 1 && touch(&b.pool, b.whole_on(i, l), b.whole_on(q, l))).collect()
        };
        if kin.is_empty() {
            let shape = b.whole_on(i, l);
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
            // (of a hole larger than its pad KiCad says by how much)
            return best.round().abs();
        }
        let copper: Vec<Prim> = std::iter::once(i).chain(kin.iter().copied()).flat_map(|q| b.whole_on(q, l)).copied().collect();
        let holes: Vec<Prim> = kin.iter().filter_map(|q| q.hole.as_ref()).map(|h| h.prim()).collect();
        let is = |x: f64, y: f64| {
            let q = [Prim::disc(p(x.round() as i32, y.round() as i32), 0)];
            gaps(&b.pool, &copper, &q, 0.0).is_some() && !holes.iter().any(|h| cores_off2(&b.pool, h, &q[0]) < h.r as f64 * h.r as f64)
        };
        // outwards from the hole's border all round until there is no copper
        let along = (h.b.y as f64 - h.a.y as f64).atan2(h.b.x as f64 - h.a.x as f64);
        let mut least = far;
        let round = (0..144).map(|k| {
            let t = along + std::f64::consts::TAU * k as f64 / 144.0;
            let from = if (t - along).cos() > 0.0 { h.b } else { h.a };
            (from.x as f64, from.y as f64, t)
        });
        // (and from the straight sides of a slot)
        let straight = (0..if h.round() { 0 } else { 64 }).map(|k| {
            let u = (k / 2) as f64 / 32.0;
            let t = along + std::f64::consts::FRAC_PI_2 * if k % 2 == 0 { 1.0 } else { -1.0 };
            (h.a.x as f64 + u * (h.b.x as f64 - h.a.x as f64), h.a.y as f64 + u * (h.b.y as f64 - h.a.y as f64), t)
        });
        for (x, y, t) in round.chain(straight) {
            let at = |d: f64| is(x + (h.r as f64 + d) * t.cos(), y + (h.r as f64 + d) * t.sin());
            let (mut ok, mut d) = (0.0, 0.0);
            while d < least && at(d) {
                ok = d;
                d += 20_000.0;
            }
            if d >= least && at(least) {
                continue;
            }
            let mut out = d.min(least);
            while out - ok > 2.0 {
                let m = (out + ok) / 2.0;
                if at(m) { ok = m } else { out = m }
            }
            // (the points asked lie on whole nanometres)
            least = out + 1.0;
        }
        least.round()
    }

    /// Places where a thing may not be: the board's rule areas and its own rules
    pub fn forbidden(&mut self) {
        let b = self.b;
        // (but for a track a thing is named once, however many such areas it is in)
        let mut told: rustc_hash::FxHashSet<Who> = Default::default();
        for z in b.zones.iter() {
            let Some(q) = &z.keepout else { continue };
            let Some((r, holes)) = z.rings.split_first() else { continue };
            let mut bx = Bx::NONE;
            for &c in r {
                bx.add(c);
            }
            let area = match (z.name.is_empty(), z.fp) {
                (false, _) => format!("Items not allowed (keepout area '{}')", z.name),
                (_, NONE) => "Items not allowed (keepout area)".into(),
                (_, f) => format!("Items not allowed (keepout area of {})", b.fps[f as usize].reference),
            };
            if q.pour {
                // (a pour may come into it by the play, and is named once)
                let place = Area::of(&z.rings, PLAY);
                for (f, fill) in b.fills.iter().enumerate() {
                    let who = Who::Zone(fill.zone, 0);
                    if z.on >> fill.layer & 1 == 0 || !fill.bx.meets(&bx) || told.contains(&who) || b.zones[fill.zone as usize].teardrop {
                        continue;
                    }
                    if place.entered(&self.rings[f], &fill.ring) {
                        told.insert(who);
                        self.say("items_not_allowed", area.clone(), vec![Who::Zone(fill.zone, fill.layer)], fill.ring[0], fill.layer, From::Board);
                    }
                }
            }
            if q.parts {
                // (a part is where its courtyard is, on its own side; one without is nowhere)
                let place = Area::of(&z.rings, YARD);
                for (k, f) in b.fps.iter().enumerate() {
                    let on = if f.back { b.back() } else { 0 };
                    if z.on >> on & 1 == 0 || z.fp == k as u32 || told.contains(&Who::Part(k as u32)) {
                        continue;
                    }
                    for yard in super::rules::closed(&f.yard[f.back as usize]) {
                        let mut at = Bx::NONE;
                        yard.iter().for_each(|&c| at.add(c));
                        if at.meets(&bx) && place.entered(&Ring::of(&yard, at), &yard) {
                            told.insert(Who::Part(k as u32));
                            self.say("items_not_allowed", area.clone(), vec![Who::Part(k as u32)], f.pos, on, From::Board);
                            break;
                        }
                    }
                }
            }
            if !(q.tracks || q.vias || q.pads) {
                continue;
            }
            let got = self.in_box(&bx);
            let ring = Ring::of(r, bx);
            for j in got {
                let i = &b.items[j as usize];
                let asked = match i.kind {
                    Kind::Track | Kind::Arc => q.tracks,
                    Kind::Via => q.vias,
                    Kind::Pad => q.pads,
                    Kind::Drawn => false,
                };
                // (a bare hole goes by the layers its pad says it is on)
                let bare = i.cu == 0 && i.hole.is_some();
                let on = if bare { i.on & b.all_cu() } else { i.cu } & z.on;
                let track = matches!(i.kind, Kind::Track | Kind::Arc);
                if !asked || on == 0 || !i.bx.meets(&bx) || !track && told.contains(&Who::Item(j)) {
                    continue;
                }
                let l = on.trailing_zeros() as u8;
                let hole = [i.hole.map_or(Prim::disc(i.pos, 0), |h| h.prim())];
                let shape = if bare { &hole[..] } else { b.shape_on(i, l) };
                // (a track may touch it, anything else come into it by the play)
                let by = if track { 0.0 } else { PLAY };
                let inside = shape.iter().any(|s| if s.r as f64 > by { ring.meets(r, &b.pool, &Prim { r: s.r - by as i32, ..*s }) } else { comes_in(&b.pool, s, r, by) });
                if inside && !holes.iter().any(|h| lies_in(b, shape, h)) {
                    let words = if track { "Items not allowed".into() } else { area.clone() };
                    told.insert(Who::Item(j));
                    self.say("items_not_allowed", words, vec![Who::Item(j)], i.pos, l, From::Board);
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
                let hit = self.r.forbidden(b, &t, words);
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
        let wide = self.reach.iter().copied().max().unwrap_or(0) as f64;
        // (of the pieces a pour has on a layer the nearest to each thing's copper, and to its hole)
        let mut found: std::collections::BTreeMap<(u32, u8, u32), (f64, f64)> = Default::default();
        for f in 0..b.fills.len() as u32 {
            let fill = &b.fills[f as usize];
            let (z, l) = (&b.zones[fill.zone as usize], fill.layer);
            let own = self.r.reach_of(z.net).max(self.r.hole_reach_of(z.net)).max(z.clr as f64);
            let mut near = self.in_box(&fill.bx.grown(wide.max(own).ceil() as i32));
            near.sort_unstable();
            for i in near {
                let it = &b.items[i as usize];
                // (a pour asks of a hole only on the layers its pad says it is on)
                let holed = it.hole.map_or(0, |h| h.cu & it.on);
                let most = own.max(self.reach[i as usize] as f64);
                if (it.cu | holed) >> l & 1 == 0 || !fill.bx.grown(most.ceil() as i32).meets(&it.bx) {
                    continue;
                }
                let ring = &self.rings[f as usize];
                let shape = b.shape_on(it, l);
                if z.net == it.net && it.net != 0 {
                    // (a pour joins a pad as though its ring were there, where that is left out and the file does not say on which layers a pour
                    // joins it; a via only where its ring is)
                    if (it.cu & !it.bare) >> l & 1 == 1 && shape.iter().any(|s| ring.meets(&fill.ring, &b.pool, s))
                        || it.kind == Kind::Pad && it.bare >> l & 1 == 1 && b.pads[it.of as usize].poured.is_none() && b.whole_on(it, l).iter().any(|s| ring.meets(&fill.ring, &b.pool, s)) {
                        self.met.push((i, b.items.len() as u32 + f));
                    }
                    continue;
                }
                if it.kind == Kind::Drawn && it.fp != NONE && z.net != 0 && self.tied_net(it.fp, z.net) {
                    continue;
                }
                let copper = if it.cu >> l & 1 == 1 { shape.iter().filter_map(|s| ring.gap(&fill.ring, &b.pool, s, most)).fold(f64::MAX, f64::min) } else { f64::MAX };
                let hole = it.hole.filter(|_| self.hole_reach > 0.0 && holed >> l & 1 == 1).and_then(|h| ring.gap(&fill.ring, &b.pool, &h.prim(), most)).unwrap_or(f64::MAX);
                if copper.round() == 0.0 {
                    self.across.push((i, b.items.len() as u32 + f));
                }
                if copper.min(hole) < f64::MAX {
                    let w = found.entry((fill.zone, l, i)).or_insert((f64::MAX, f64::MAX));
                    *w = (w.0.min(copper), w.1.min(hole));
                }
            }
        }
        for ((zone, l, i), (copper, hole)) in found {
            let (ti, tz, at) = (Thing::Item(i, &b.items[i as usize]), Thing::Zone(zone, &b.zones[zone as usize]), b.items[i as usize].pos);
            let who = vec![Who::Item(i), Who::Zone(zone, l)];
            if copper < f64::MAX {
                let (g, lim) = (copper.round(), self.r.clearance(b, &ti, &tz, l));
                if g < lim.min - PLAY || g == 0.0 {
                    let (a, c) = told(lim.min, g);
                    let before = self.out.len();
                    self.say("clearance", format!("Clearance violation ({} clearance {a}; actual {c})", self.origin(&lim)), who.clone(), at, l, lim.from);
                    self.ours_if(lim.min <= 0.0, NO_CLEARANCE, before);
                }
            }
            if hole < f64::MAX {
                let (g, lim) = (hole.round(), self.r.hole_clearance(b, &ti, &tz, l));
                if lim.min > 0.0 && g < lim.min - PLAY {
                    let (a, c) = told(lim.min, g);
                    self.say("hole_clearance", format!("Hole clearance violation ({}clearance {a}; actual {c})", self.hole_origin(&lim)), who, at, l, lim.from);
                }
            }
        }
    }

    /// Pours against pours: those of one net that run into one another, those of two that come too near
    pub fn pours_met(&mut self) {
        let b = self.b;
        let n = b.items.len() as u32;
        // (two pours and a layer: the least gap of two pieces of theirs, and the least of two borders of such whose boxes meet, which are
        // all KiCad looks at)
        let mut near: Vec<(u32, u32, u8, f64, f64)> = Vec::new();
        for l in 0..self.fills_on.len() {
            let on = &self.fills_on[l];
            for (k, &f) in on.iter().enumerate() {
                let x = &b.fills[f as usize];
                let (net, clr) = (b.zones[x.zone as usize].net, b.zones[x.zone as usize].clr);
                let of = self.r.reach_of(net).max(clr as f64);
                for &g in &on[k + 1..] {
                    let y = &b.fills[g as usize];
                    let z = &b.zones[y.zone as usize];
                    let same = z.net == net;
                    // (two of one net whose borders are cut by one line meet but for the rounding)
                    let most = if same { 1.0 } else { of.max(self.r.reach_of(z.net)).max(z.clr as f64) };
                    if x.zone == y.zone && !b.nameless || same && net == 0 || !x.bx.grown(most.ceil() as i32).meets(&y.bx) {
                        continue;
                    }
                    let (s, t, small, large) = if x.ring.len() < y.ring.len() { (x, y, f, g) } else { (y, x, g, f) };
                    let ring = &self.rings[large as usize];
                    let within = ring.holds(&t.ring, s.ring[0]) || self.rings[small as usize].holds(&s.ring, t.ring[0]);
                    let mut least = f64::MAX;
                    // (a run of sides at a time: most of a border is far from the other's)
                    let m = s.ring.len();
                    for a in (0..m).step_by(RUN) {
                        if least == 0.0 {
                            break;
                        }
                        let mut bx = Bx::NONE;
                        (a..=(a + RUN).min(m)).for_each(|k| bx.add(s.ring[k % m]));
                        if !ring.any_near(&bx.grown(most.min(least).ceil() as i32)) {
                            continue;
                        }
                        for k in a..(a + RUN).min(m) {
                            let side = Prim::line(s.ring[k], s.ring[(k + 1) % m], 0);
                            if let Some(g) = ring.off_border(&t.ring, &b.pool, &side, most.min(least)) {
                                least = least.min(g);
                            }
                        }
                    }
                    if same && (within || least < 0.75) {
                        self.met.push((n + f, n + g));
                    } else if !same && (within || least < f64::MAX) {
                        let (p, q) = (x.zone.min(y.zone), x.zone.max(y.zone));
                        // (a teardrop it takes for a track)
                        let drop = b.zones[x.zone as usize].teardrop || z.teardrop;
                        let seen = if drop || x.bx.meets(&y.bx) { least } else { f64::MAX };
                        let least = if within { 0.0 } else { least };
                        match near.iter_mut().find(|w| w.0 == p && w.1 == q && w.2 == l as u8) {
                            Some(w) => (w.3, w.4) = (w.3.min(least), w.4.min(seen)),
                            None => near.push((p, q, l as u8, least, seen)),
                        }
                    }
                }
            }
        }
        for (p, q, l, least, seen) in near {
            let lim = self.r.clearance(b, &Thing::Zone(p, &b.zones[p as usize]), &Thing::Zone(q, &b.zones[q as usize]), l);
            let named = lim.min > 0.0 && seen.round() < lim.min - PLAY;
            let g = if named { seen } else { least }.round();
            if g < lim.min - PLAY || g == 0.0 {
                let (a, c) = told(lim.min, g);
                let words = format!("Clearance violation ({} clearance {a}; actual {c})", self.origin(&lim));
                let before = self.out.len();
                self.say("clearance", words, vec![Who::Zone(p, l), Who::Zone(q, l)], b.zones[p as usize].rings.first().map_or(P::default(), |r| r[0]), l, lim.from);
                self.ours_if(!named, if lim.min <= 0.0 { NO_CLEARANCE } else { NOT_SEEN }, before);
            }
        }
        // two pours of one net whose outlines run into one another with no order between them, filled or not
        let box_of = |z: &Zone| {
            let mut bx = Bx::NONE;
            z.rings.iter().take(1).flatten().for_each(|&q| bx.add(q));
            bx
        };
        let mut pours: Vec<(u32, i64, u32, Bx)> = b.zones.iter().enumerate().filter(|(_, z)| z.keepout.is_none() && !z.teardrop).map(|(k, z)| (z.net, z.priority, k as u32, box_of(z))).collect();
        pours.sort_by_key(|z| (z.0, z.1, z.2));
        for (k, &(net, priority, p, bx)) in pours.iter().enumerate() {
            for &(_, _, q, other) in pours[k + 1..].iter().take_while(|z| (z.0, z.1) == (net, priority)) {
                let (x, y) = (&b.zones[p as usize], &b.zones[q as usize]);
                let on = x.on & y.on & b.all_cu();
                if on == 0 || !bx.meets(&other) || !areas_touch(&x.rings, &y.rings) {
                    continue;
                }
                for l in layers(on) {
                    self.say("zones_intersect", "Copper zones intersect (intersecting zones must have distinct priorities)".into(), vec![Who::Zone(p, l), Who::Zone(q, l)],
                             x.rings.first().map_or(P::default(), |r| r[0]), l, From::Board);
                }
            }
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
                    // (also of a pad whose copper is on the other side alone, but for a bare hole)
                    Kind::Pad => (i.on >> bit & 1 == 1 && (i.on >> cu & 1 == 1 || i.cu != 0)).then(|| b.pads[i.of as usize].mask_margin.unwrap_or(s.mask_margin)),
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
                    if x.net == 0 && y.net == 0 && x.kind == Kind::Drawn && y.kind == Kind::Drawn || me.tied(x, y) || me.tied_to(x, y) || me.tied_to(y, x) {
                        return;
                    }
                    // (round a bare hole no web is asked for)
                    let least = (m + other.unwrap_or(margin(y))) as f64 + if bare(x) || bare(y) { 0.0 } else if other.is_some() { s.mask_web as f64 } else { cover };
                    if bares(&b.pool, shape, b.shape_on(y, cu), least, looks) {
                        hits.push((j, y.pos));
                    }
                });
                for (j, at) in hits {
                    self.bridge(side, Who::Item(i), Who::Item(j), at, cu);
                }
                // (a pad that is not on this side may have the pour lie in its opening)
                let away = x.cu >> cu & 1 == 0;
                if (m + cover as i32 > 0 || away) && !bare(x) {
                    let mut told_of: Vec<u32> = Vec::new();
                    for k in 0..self.fills_on[cu as usize].len() {
                        let f = self.fills_on[cu as usize][k];
                        let fill = &b.fills[f as usize];
                        let z = &b.zones[fill.zone as usize];
                        if z.net == x.net && x.net != 0 || told_of.contains(&fill.zone) || !fill.bx.grown(m + cover as i32).meets(&x.bx) {
                            continue;
                        }
                        let least = m as f64 + cover;
                        if shape.iter().filter_map(|s| self.rings[f as usize].gap(&fill.ring, &b.pool, s, least)).any(|g| g.round() < least || away && g == 0.0) {
                            told_of.push(fill.zone);
                            self.bridge(side, Who::Item(i), Who::Zone(fill.zone, cu), x.pos, cu);
                        }
                    }
                }
            }
            // an opening with no copper of its own lays bare whatever lies in it or near it, as another opening does: two nets are one
            // too many. One that is drawn has the board's margin, a pad on the mask alone none
            let lone = b.lines.iter().enumerate().filter(|(_, e)| e.on >> bit & 1 == 1 && e.on >> cu & 1 == 0 && e.what != "text").map(|(k, e)| (Who::Line(k as u32), e.fp, b.line_shape(e), s.mask_margin, e.bx));
            let pads = b.items.iter().enumerate().filter(|(_, i)| i.kind == Kind::Pad && i.on >> bit & 1 == 1 && i.on & b.all_cu() == 0);
            let pads = pads.map(|(k, i)| (Who::Item(k as u32), i.fp, b.shape_on(i, cu), 0, i.bx));
            let all: Vec<_> = lone.chain(pads).filter(|l| l.1 == NONE || !b.fps[l.1 as usize].may_bridge).collect();
            for (who, fp, shape, m, bx) in all {
                // (the net of the first thing in it, and which that is where it is no pour)
                let mut first: Option<(u32, u32)> = None;
                // (two pads of one number in the opening's own part are one)
                let one = |x: &Item, y: &Item| fp != NONE && x.fp == fp && y.fp == fp && x.kind == Kind::Pad && y.kind == Kind::Pad && {
                    let n = &b.pads[x.of as usize].number;
                    !n.is_empty() && *n == b.pads[y.of as usize].number
                };
                for j in self.in_box(&bx.grown(looks.ceil() as i32)) {
                    let y = &b.items[j as usize];
                    // (what is drawn between tied pads is of their nets; copper with no net counts for none)
                    if y.cu >> cu & 1 == 0 || y.net == 0 || s.parts_may_bridge && fp != NONE && fp == y.fp || y.kind == Kind::Drawn && self.netless(y) {
                        continue;
                    }
                    let least = m as f64 + open[j as usize].map_or(margin(y) as f64 + cover, |o| (o + s.mask_web) as f64);
                    if !bares(&b.pool, shape, b.shape_on(y, cu), least, looks) {
                        continue;
                    }
                    match first {
                        None => first = Some((y.net, j)),
                        Some((net, k)) if net != y.net && !one(&b.items[k as usize], y) => self.bridge(side, who, Who::Item(j), y.pos, cu),
                        _ => {}
                    }
                }
                let mut told: Vec<u32> = Vec::new();
                for &f in &self.fills_on[cu as usize].clone() {
                    let fill = &b.fills[f as usize];
                    let net = b.zones[fill.zone as usize].net;
                    if net == 0 || first.is_some_and(|q| q.0 == net) || told.contains(&fill.zone) || !fill.bx.grown(m).meets(&bx)
                        || !shape.iter().any(|s| self.rings[f as usize].gap(&fill.ring, &b.pool, s, m as f64).is_some_and(|g| m == 0 || g.round() < m as f64)) {
                        continue;
                    }
                    told.push(fill.zone);
                    if first.is_some() {
                        self.bridge(side, who, Who::Zone(fill.zone, cu), fill.ring[0], cu);
                    } else {
                        first = Some((net, NONE));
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

    /// Is X a pad that its part ties to one of Y's net
    fn tied_to(&self, x: &Item, y: &Item) -> bool {
        let b = self.b;
        x.kind == Kind::Pad && x.fp != NONE && y.net != 0 && {
            let n = &b.pads[x.of as usize].number;
            let of = |q: &&u32| (&b.items[**q as usize], &b.pads[b.items[**q as usize].of as usize].number);
            b.fps[x.fp as usize].ties.iter().filter(|g| g.contains(n)).any(|g| self.parts[x.fp as usize].iter().any(|q| {
                let (i, m) = of(&q);
                i.net == y.net && g.contains(m)
            }))
        }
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

/// Does an opening round S lay bare copper of T: nearer than LEAST, and than LOOKS. An opening smaller than what it opens
/// (LEAST below 0) still lays bare what lies on that.
fn bares(pool: &[P], s: &[Prim], t: &[Prim], least: f64, looks: f64) -> bool {
    s.iter().any(|a| {
        t.iter().any(|c| {
            if a.bx.off2(&c.bx) >= looks * looks && !a.bx.meets(&c.bx) {
                return false;
            }
            let d = cores_off2(pool, a, c).sqrt();
            let (ra, rc) = (a.r as f64, c.r as f64);
            let g = (d - ra - rc).max(0.0).round();
            d == 0.0 || d < ra + rc || g < looks && g < least
        })
    })
}

/// do two lines cross somewhere between their ends
fn cross_between(s: &Prim, t: &Prim) -> bool {
    let d = |a: P, b: P| ((b.x as f64 - a.x as f64), (b.y as f64 - a.y as f64));
    let (u, v, w) = (d(s.a, s.b), d(t.a, t.b), d(s.a, t.a));
    let by = u.0 * v.1 - u.1 * v.0;
    let between = |k: f64| k > 0.001 && k < 0.999;
    by != 0.0 && between((w.0 * v.1 - w.1 * v.0) / by) && between((w.0 * u.1 - w.1 * u.0) / by)
}

fn crossing(s: &[Prim], t: &[Prim]) -> bool {
    s.iter().any(|a| t.iter().any(|b| a.bx.meets(&b.bx) && lines_meet(a.a, a.b, b.a, b.b)))
}

/// the points of S and T nearest to each other, every corner and foot of one that is as near as the nearest
fn nearest_pairs(pool: &[P], s: &[Prim], t: &[Prim]) -> Vec<(P, P)> {
    let sides = |q: &Prim| -> Vec<(P, P)> {
        match q.core {
            Core::Poly => {
                let r = q.ring(pool);
                (0..r.len()).map(|k| (r[k], r[(k + 1) % r.len()])).collect()
            }
            _ => vec![(q.a, q.b)],
        }
    };
    let (mut best, mut out) = (f64::MAX, vec![(s[0].a, t[0].a)]);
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
                            out.push((q, f));
                        }
                    }
                }
            }
        }
    }
    out
}

/// those of T
fn nearest_all(pool: &[P], s: &[Prim], t: &[Prim]) -> Vec<P> {
    nearest_pairs(pool, s, t).into_iter().map(|q| q.1).collect()
}

/// Where KiCad has copper O meet a tied pad T: between two round things half way from middle to middle, else on the middle of a
/// track beside a round pad, else on a border (`any` of several places as near)
fn meeting(pool: &[P], o: &[Prim], t: &[Prim]) -> Vec<P> {
    let mut best: Option<(f64, &Prim, &Prim)> = None;
    for a in o {
        for c in t {
            let d = (cores_off2(pool, a, c).sqrt() - a.r as f64 - c.r as f64).max(0.0);
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, a, c));
            }
        }
    }
    let Some((_, a, c)) = best else { return Vec::new() };
    match (a.core, c.core) {
        (Core::Point, Core::Point) => vec![p(((a.a.x as i64 + c.a.x as i64) / 2) as i32, ((a.a.y as i64 + c.a.y as i64) / 2) as i32)],
        (Core::Line, Core::Poly) if c.r == 0 => nearest_all(pool, std::slice::from_ref(a), std::slice::from_ref(c)),
        (Core::Point, Core::Poly) => nearest_all(pool, std::slice::from_ref(a), std::slice::from_ref(c)),
        _ => nearest_all(pool, std::slice::from_ref(c), std::slice::from_ref(a)),
    }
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
