//! What a board asks for: Board Setup, its net classes and its own rules, answered for one thing or for two on a layer.
//!
//! The order is KiCad's: a clearance a pad or its part asks for itself stands before all else; else the least of Board Setup, then the
//! classes and a pour's own clearance, then the board's rules in the order of their file, each value the last of those that fit.

use super::board::*;
use super::expr::{self, Cond, Term};
use super::geom::*;
use super::checks::PLAY;
use super::index::{Area, Grid, Ring};
use super::sexpr::*;
use rustc_hash::FxHashMap;
use std::cell::RefCell;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum K {
    Clearance,
    HoleClearance,
    EdgeClearance,
    HoleSize,
    HoleToHole,
    TrackWidth,
    TrackAngle,
    TrackPiece,
    Neck,
    Ring,
    ViaSize,
    ZoneConnect,
    ThermalGap,
    SpokeWidth,
    Spokes,
    Disallow,
    Length,
    Skew,
    ViaCount,
    PairGap,
    Uncoupled,
    Physical,
    PhysicalHole,
    Silk,
    Other,
}

fn kind_of(w: &str) -> K {
    match w {
        "clearance" => K::Clearance,
        "hole_clearance" => K::HoleClearance,
        "edge_clearance" => K::EdgeClearance,
        "hole_size" | "hole" => K::HoleSize,
        "hole_to_hole" => K::HoleToHole,
        "track_width" => K::TrackWidth,
        "track_angle" => K::TrackAngle,
        "track_segment_length" => K::TrackPiece,
        "connection_width" => K::Neck,
        "annular_width" => K::Ring,
        "via_diameter" => K::ViaSize,
        "zone_connection" => K::ZoneConnect,
        "thermal_relief_gap" => K::ThermalGap,
        "thermal_spoke_width" => K::SpokeWidth,
        "min_resolved_spokes" => K::Spokes,
        "disallow" => K::Disallow,
        "length" => K::Length,
        "skew" => K::Skew,
        "via_count" => K::ViaCount,
        "diff_pair_gap" => K::PairGap,
        "diff_pair_uncoupled" => K::Uncoupled,
        "physical_clearance" => K::Physical,
        "physical_hole_clearance" => K::PhysicalHole,
        "silk_clearance" => K::Silk,
        _ => K::Other,
    }
}

#[derive(Clone, Debug)]
pub struct Con {
    pub kind: K,
    /// lengths in nm, all else as written
    pub min: Option<f64>,
    pub opt: Option<f64>,
    pub max: Option<f64>,
    pub words: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct Rule {
    pub name: String,
    /// the layers its clause names (`None`: it has none)
    pub on: Option<Layers>,
    /// its condition as written, and as read
    pub src: String,
    pub cond: Option<Cond>,
    pub cons: Vec<Con>,
    pub severity: Option<String>,
}

#[derive(Clone, Debug, Default)]
pub struct Class {
    pub name: String,
    pub clearance: Option<f64>,
    pub micro_via: Option<f64>,
    pub pair_gap: Option<f64>,
    /// the classes it is made of, and those of them that its clearance and the gap of its pairs are of
    pub of: Vec<String>,
    pub clearance_of: String,
    pub pair_gap_of: String,
}

#[derive(Clone, Debug, Default)]
pub struct Mins {
    pub clearance: f64,
    pub track: f64,
    pub via: f64,
    pub hole: f64,
    pub ring: f64,
    pub hole_to_hole: f64,
    pub hole_clearance: f64,
    pub edge: f64,
    pub micro_via: f64,
    pub micro_hole: f64,
    /// over 0: a rule of a via's size that is of certain layers is one of the front (KiCad from 10.0.7 on), else of every via whatever layers it names
    pub via_on_front: f64,
    pub spokes: f64,
    pub silk: f64,
    pub mask_to_copper: f64,
}

/// Where a limit comes from
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum From {
    Nothing,
    /// what the asker holds a thing to by himself (`Floors`), where a rule asks for less
    Floor,
    FloorOver(u16),
    Board,
    /// what a class or a thing of its own asks is less than the board's least
    Least,
    Class(u16),
    Rule(u16),
    /// the board's least, under a rule that names no size and how grave it is to fall short of it
    BoardBy(u16),
    /// the class's rule for the two nets of a pair
    Pair(u16),
    Own,
    Zone,
}

#[derive(Clone, Copy, Debug)]
pub struct Limit {
    pub min: f64,
    pub from: From,
}

impl Limit {
    pub fn at_least(self, floor: f64) -> Limit {
        if floor > self.min { Limit { min: floor, from: if let From::Rule(k) = self.from { From::FloorOver(k) } else { From::Floor } } } else { self }
    }
}

/// What the asker holds things to whatever the board's rules say, nm (0: to nothing): the least sizes, of a via's hole one for each that goes through
/// the whole board and one for the others, none for one drilled by laser; and what copper keeps from a hole with no copper round it
#[derive(Default)]
pub struct Floors {
    pub track: f64,
    pub via: f64,
    pub through: f64,
    pub hole: f64,
    pub ring: f64,
    /// from any such hole, where no rule of the board's says how much; tracks and vias from it whatever a rule says; from a peg, whose copper is just its hole
    pub bare: f64,
    pub bare_track: f64,
    pub bare_via: f64,
    pub peg: f64,
    /// between two drilled holes, and where a rule of the board's says how much; none where one of them is drilled by laser
    pub apart: f64,
    pub apart_ruled: f64,
    /// a pad is asked about another pad's bare hole on layers, too, that one does not say it is on
    pub every_hole: bool,
    /// how far apart two vias of one net are to stand, and tracks of one net do not cross: below 0 nothing is said of two things of one net
    pub one_net: Option<f64>,
}

/// What a rule is asked about
#[derive(Clone, Copy)]
pub enum Thing<'a> {
    Item(u32, &'a Item),
    Zone(u32, &'a Zone),
    Line(&'a Line),
    /// something of which only the net is known
    Of(u32),
    /// anything at all
    Any,
}

impl Thing<'_> {
    pub fn net(&self) -> u32 {
        match self {
            Thing::Item(_, i) => i.net,
            Thing::Zone(_, z) => z.net,
            Thing::Of(n) => *n,
            Thing::Line(_) | Thing::Any => 0,
        }
    }
    fn fp(&self) -> u32 {
        match self {
            Thing::Item(_, i) => i.fp,
            Thing::Zone(_, z) => z.fp,
            Thing::Line(l) => l.fp,
            _ => NONE,
        }
    }
    fn key(&self) -> u64 {
        match self {
            Thing::Item(k, _) => *k as u64,
            Thing::Zone(k, _) => 1 << 32 | *k as u64,
            Thing::Line(l) => 2 << 32 | l.id as u64,
            _ => u64::MAX,
        }
    }
}

enum Val {
    Text(String),
    Number(f64),
    Net(u32),
    /// the thing has no such property
    Nothing,
    /// this reader does not know it
    Open,
}

#[derive(Default)]
pub struct Rules {
    pub mins: Mins,
    pub floors: Floors,
    pub classes: Vec<Class>,
    pub class_of: Vec<u16>,
    pub rules: Vec<Rule>,
    /// by kind: the rules that say something of it
    by_kind: FxHashMap<K, Vec<u16>>,
    pub severities: FxHashMap<String, String>,
    /// the other net of a net's pair, 0 where it has none
    pub partner: Vec<u32>,
    pair_base: Vec<String>,
    positive: Vec<bool>,
    /// some class has its pairs nearer together than its nets may be to others
    pairs_differ: bool,
    /// KiCad names the class a clearance is of: it does where a rule has a say in clearances, a class's own of its pairs or one of the board's
    pub class_said: bool,
    /// by net, for copper and for holes: how far off others may have to keep. Of a rule's two things A alone is asked to look so far
    reach: Vec<f64>,
    hole_reach: Vec<f64>,
    /// what was found of things and the areas or courtyards a condition names: (thing, the name's place, how it was asked)
    areas: RefCell<FxHashMap<(u64, usize, u16), bool>>,
    /// the courtyards' rings by place, where a condition asks for them: (part, side, its box, the ring)
    yards: Vec<(u32, u8, Bx, Vec<P>)>,
    yards_at: Grid,
    pub unread: Vec<(String, String)>,
}

/// so far (nm) a thing has to come into a courtyard to count as in it
pub const YARD: f64 = 5_000.0;

/// The name of a net's partner in a pair and what the two have in common: the last letter but for digits and lines underneath decides
fn partner_name(n: &str) -> Option<(String, String)> {
    let cut = n.trim_end_matches(|c: char| c.is_ascii_digit() || c == '_');
    let last = cut.chars().last()?;
    let other = match last {
        '+' => '-',
        '-' => '+',
        'P' => 'N',
        'N' => 'P',
        _ => return None,
    };
    let base = &cut[..cut.len() - 1];
    Some((format!("{base}{other}{}", &n[cut.len()..]), base.to_string()))
}

impl Rules {
    pub fn read_rules(&mut self, b: &Board, text: &str) {
        let text: String = text.lines().filter(|l| !l.trim_start().starts_with('#')).collect::<Vec<_>>().join("\n");
        let mut c = Cur::new(text.as_bytes());
        while let Some(t) = c.next() {
            if !matches!(t, Tok::List(_)) {
                continue;
            }
            if !matches!(t, Tok::List(b"rule")) {
                c.up_to(0);
                continue;
            }
            let mut r = Rule { name: c.value().map(plain).unwrap_or_default(), on: None, src: String::new(), cond: None, cons: Vec::new(), severity: None };
            c.each(|c, t| {
                let Tok::List(h) = t else { return };
                match h {
                    b"severity" => r.severity = c.value().map(plain),
                    b"layer" => {
                        let n = c.value().unwrap_or(b"");
                        let back = 1u64 << b.back();
                        r.on = Some(match n {
                            b"outer" => 1 | back,
                            b"inner" => b.all_cu() & !(1 | back),
                            b"*" => u64::MAX,
                            _ => b.layer_mask(n),
                        });
                    }
                    b"condition" => {
                        r.src = c.value().map(plain).unwrap_or_default();
                        r.cond = Some(expr::read(&r.src).unwrap_or(Cond::Open));
                    }
                    b"constraint" => {
                        let w = c.value().map(plain).unwrap_or_default();
                        let kind = kind_of(&w);
                        let length = !matches!(kind, K::TrackAngle | K::Spokes | K::ViaCount | K::ZoneConnect | K::Disallow);
                        let mut con = Con { kind, min: None, opt: None, max: None, words: Vec::new() };
                        c.each(|c, t| match t {
                            Tok::List(h) => {
                                let v = c.value().and_then(|w| expr::measure(&plain(w))).map(|v| if length { (v * 1e6).round() } else { v });
                                match h {
                                    b"min" => con.min = v,
                                    b"opt" => con.opt = v,
                                    b"max" => con.max = v,
                                    _ => {}
                                }
                            }
                            Tok::Atom(w) | Tok::Text(w) => con.words.push(plain(w)),
                        });
                        r.cons.push(con);
                    }
                    _ => {}
                }
            });
            c.up_to(0);
            self.rules.push(r);
        }
    }

    /// once the classes, the nets' places in them and the rules are in
    pub fn settle(&mut self, b: &Board) {
        for (k, r) in self.rules.iter().enumerate() {
            for c in &r.cons {
                let v = self.by_kind.entry(c.kind).or_default();
                if v.last() != Some(&(k as u16)) {
                    v.push(k as u16);
                }
            }
        }
        let by_name: FxHashMap<&str, u32> = b.nets.iter().enumerate().skip(1).map(|(k, n)| (n.as_str(), k as u32)).collect();
        for n in &b.nets {
            let (other, base) = partner_name(n).unwrap_or_default();
            let o = if other.is_empty() { 0 } else { by_name.get(other.as_str()).copied().unwrap_or(0) };
            self.partner.push(o);
            self.positive.push(n.trim_end_matches(|c: char| c.is_ascii_digit() || c == '_').ends_with(['+', 'P']));
            self.pair_base.push(base);
        }
        self.class_of.resize(b.nets.len(), 0);
        if self.rules.iter().any(|r| r.cond.as_ref().is_some_and(|c| c.asks("courtyard"))) {
            let mut all = Bx::NONE;
            for (k, f) in b.fps.iter().enumerate() {
                for (side, yard) in f.yard.iter().enumerate() {
                    for r in closed(yard) {
                        let mut bx = Bx::NONE;
                        r.iter().for_each(|&q| bx.add(q));
                        all.join(&bx);
                        self.yards.push((k as u32, side as u8, bx, r));
                    }
                }
            }
            let mut at = Grid::over(&all, self.yards.len(), 400_000);
            at.fill(|g, put| self.yards.iter().enumerate().for_each(|(k, y)| g.cells_of_box(&y.2, |c| put(c, k as u32))));
            self.yards_at = at;
        }
        self.pairs_differ = self.classes.iter().any(|c| matches!((c.pair_gap, c.clearance), (Some(g), Some(k)) if g > 0.0 && g < k));
        self.class_said = self.pairs_differ || self.has(K::Clearance);
        self.reach = self.far(b, K::Clearance, |r, n| r.mins.clearance.max(r.class_clr(n).0));
        self.hole_reach = self.far(b, K::HoleClearance, |r, _| [r.mins.hole_clearance, r.floors.bare, r.floors.bare_track, r.floors.bare_via, r.floors.peg].into_iter().fold(0.0, f64::max));
        // (a word that no property and no question has is unknown of any thing: the first of the board's will do)
        let one = b.items.first().map(|i| Thing::Item(0, i));
        let known = |t: &Term| match (t, &one) {
            (Term::Ask(who, what, with), Some(x)) if what != "getfield" => self.ask(b, K::Other, *who, what, with, x, Some(x), Some(0)).is_some(),
            (t, Some(x)) => !matches!(self.value(b, t, x, Some(x), Some(0)), Val::Open),
            _ => true,
        };
        let unread = self.rules.iter().filter(|r| r.cond.as_ref().is_some_and(|c| !c.reads(&known)));
        self.unread = unread.map(|r| (r.name.clone(), r.src.clone())).collect();
    }

    /// By net: the most the rules of a kind may ask of a thing of it, LEAST where none fits
    fn far(&self, b: &Board, k: K, least: impl Fn(&Rules, u32) -> f64) -> Vec<f64> {
        let asks = |r: u16| self.rules[r as usize].cons.iter().filter(|c| c.kind == k).filter_map(|c| c.min).fold(0.0, f64::max);
        let mut v: Vec<(f64, u16)> = self.by_kind.get(&k).into_iter().flatten().map(|&r| (asks(r), r)).collect();
        v.sort_by(|a, b| b.0.total_cmp(&a.0));
        let may = |n: u32, r: u16| self.rules[r as usize].cond.as_ref().is_none_or(|c| self.holds(b, k, c, &Thing::Of(n), Some(&Thing::Any), None) != Some(false));
        (0..b.nets.len() as u32).map(|n| {
            let w = least(self, n);
            v.iter().take_while(|q| q.0 > w).find(|q| may(n, q.1)).map_or(w, |q| q.0)
        }).collect()
    }

    /// who asks for what a finding falls short of: (what it is, its name, how grave a rule itself says it is)
    pub fn asker(&self, from: From) -> (&'static str, &str, Option<&str>) {
        let (what, name) = match from {
            From::Nothing => ("", ""),
            From::Floor => ("floor", ""),
            From::FloorOver(k) => return ("floor", &self.rules[k as usize].name, self.rules[k as usize].severity.as_deref()),
            From::Board | From::Least => ("board", ""),
            From::Rule(k) | From::BoardBy(k) => return ("rule", &self.rules[k as usize].name, self.rules[k as usize].severity.as_deref()),
            From::Class(c) => ("class", self.classes[c as usize].clearance_of.as_str()),
            From::Pair(c) => ("pair", self.classes[c as usize].pair_gap_of.as_str()),
            From::Own => ("pad", ""),
            From::Zone => ("zone", ""),
        };
        (what, name, None)
    }

    /// the class that says how far apart the two lines of a pair that NET is one of run
    pub fn gap_of(&self, net: u32) -> &str {
        &self.classes[self.class_of[net as usize] as usize].pair_gap_of
    }

    /// is it the P of its pair
    pub fn positive(&self, net: u32) -> bool {
        self.positive[net as usize]
    }

    pub fn has(&self, k: K) -> bool {
        self.by_kind.contains_key(&k)
    }

    /// how far from a thing of NET another may have to keep, by NET's side of it
    #[inline]
    pub fn reach_of(&self, net: u32) -> f64 {
        self.reach[net as usize]
    }

    #[inline]
    pub fn hole_reach_of(&self, net: u32) -> f64 {
        self.hole_reach[net as usize]
    }

    #[inline]
    fn class_clr(&self, net: u32) -> (f64, u16) {
        let c = self.class_of[net as usize];
        (self.classes[c as usize].clearance.unwrap_or(0.0), c)
    }

    /// what the project says of a kind, else what KiCad takes by itself
    pub fn severity(&self, key: &str) -> &str {
        // (an older project has another name for the distance of two holes)
        let older = if key == "hole_to_hole" { self.severities.get("hole_near_hole") } else { None };
        self.severities.get(key).or(older).map_or(match key {
            "hole_to_hole" | "holes_co_located" | "isolated_copper" | "track_dangling" | "via_dangling" | "padstack" => "warning",
            "track_not_centered_on_via" => "ignore",
            _ => "error",
        }, |s| s.as_str())
    }

    /// do the rules of kind K fit, the last one's index first: (rule, its words for K)
    fn fitting<'r>(&'r self, b: &Board, k: K, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> impl Iterator<Item = (u16, &'r Con)> + 'r {
        let mut out = Vec::new();
        if let Some(v) = self.by_kind.get(&k) {
            for &r in v {
                let rule = &self.rules[r as usize];
                // (of these kinds KiCad does not ask which layers a rule is of; of a via's size not before 10.0.7)
                let any = matches!(k, K::HoleToHole | K::HoleSize | K::EdgeClearance) || k == K::ViaSize && layer.is_none();
                if let (Some(on), false) = (rule.on, any) {
                    // (whether a thing may be there is asked at no layer: the rule's are held against all it lies on)
                    let there = match (layer, x) {
                        (Some(l), _) => on >> l & 1 == 1,
                        (None, Thing::Item(_, i)) => k == K::Disallow && on & i.cu != 0,
                        _ => false,
                    };
                    if !there {
                        continue;
                    }
                }
                let fits = match &rule.cond {
                    None => true,
                    Some(c) => {
                        let l = layer.or(None);
                        self.holds(b, k, c, x, y, l) == Some(true) || y.is_some_and(|y| self.holds(b, k, c, y, Some(x), l) == Some(true))
                    }
                };
                if fits {
                    out.extend(rule.cons.iter().filter(|c| c.kind == k).map(|c| (r, c)));
                }
            }
        }
        out.into_iter()
    }

    /// The clearance two things have to keep on a layer
    pub fn clearance(&self, b: &Board, x: &Thing, y: &Thing, layer: u8) -> Limit {
        let own = |t: &Thing| if let Thing::Item(_, i) = t { i.own_clr } else { None };
        if let Some(v) = own(x).into_iter().chain(own(y)).max() {
            let v = v as f64;
            if v < self.mins.clearance {
                return Limit { min: self.mins.clearance, from: From::Least };
            }
            return Limit { min: v, from: From::Own };
        }
        let ((cx, kx), (cy, ky)) = (self.class_clr(x.net()), self.class_clr(y.net()));
        // (of two that ask as much KiCad names the one later by its name, and the Default class last of all)
        let name = |k: u16| (self.classes[k as usize].clearance_of != "Default", self.classes[k as usize].clearance_of.as_str());
        let mut l = if cx > cy || cx == cy && (kx == ky || name(kx) >= name(ky)) { Limit { min: cx, from: From::Class(kx) } } else { Limit { min: cy, from: From::Class(ky) } };
        if self.pairs_differ {
            let (n, m) = (x.net(), y.net());
            if n != 0 && self.partner[n as usize] == m && m != 0 {
                let mut gap: Option<(f64, u16)> = None;
                for c in [kx, ky] {
                    let k = &self.classes[c as usize];
                    if let (Some(g), Some(v)) = (k.pair_gap, k.clearance) {
                        if g < v && gap.is_none_or(|q| g > q.0) {
                            gap = Some((g, c));
                        }
                    }
                }
                if let Some((g, c)) = gap {
                    l = Limit { min: g, from: From::Pair(c) };
                }
            }
        }
        if self.has(K::Clearance) {
            // (a rule that names no distance keeps the one that held before it)
            for (r, c) in self.fitting(b, K::Clearance, x, Some(y), Some(layer)) {
                // (who has floors of his own is told what a rule says to ignore, by what would hold without it)
                let told = self.floors.every_hole && self.rules[r as usize].severity.as_deref() == Some("ignore");
                l = Limit { min: c.min.filter(|_| !told).unwrap_or(l.min), from: From::Rule(r) };
            }
        }
        for t in [x, y] {
            if let Thing::Zone(_, z) = t {
                if z.clr as f64 > l.min && !matches!(l.from, From::Rule(_)) {
                    l = Limit { min: z.clr as f64, from: From::Zone };
                }
            }
        }
        if self.mins.clearance > l.min && !matches!(l.from, From::Rule(_)) {
            l = Limit { min: self.mins.clearance, from: From::Least };
        }
        l
    }

    fn of_one(&self, b: &Board, k: K, least: f64, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Limit {
        let mut l = Limit { min: least, from: if least > 0.0 { From::Board } else { From::Nothing } };
        if self.has(k) {
            for (r, c) in self.fitting(b, k, x, y, layer) {
                l = Limit { min: c.min.unwrap_or(l.min), from: From::Rule(r) };
            }
        }
        l
    }

    /// Copper X against the hole of Y. Of two pads only the one with the hole is asked for a clearance of its own (so KiCad)
    pub fn hole_clearance(&self, b: &Board, x: &Thing, y: &Thing, layer: u8) -> Limit {
        let of = |t: &Thing| if let Thing::Item(_, i) = t { (i.kind == Kind::Pad, i.own_clr) } else { (false, None) };
        let (x_own, y_own) = (of(x), of(y));
        if let Some(v) = if x_own.0 && y_own.0 { y_own.1 } else { x_own.1.max(y_own.1) } {
            if (v as f64) < self.mins.hole_clearance {
                return Limit { min: self.mins.hole_clearance, from: From::Least };
            }
            return Limit { min: v as f64, from: From::Own };
        }
        self.of_one(b, K::HoleClearance, self.mins.hole_clearance, x, Some(y), Some(layer))
    }

    pub fn hole_to_hole(&self, b: &Board, x: &Thing, y: &Thing) -> Limit {
        self.of_one(b, K::HoleToHole, self.mins.hole_to_hole, x, Some(y), None)
    }

    pub fn edge(&self, b: &Board, x: &Thing, y: &Thing) -> Limit {
        self.of_one(b, K::EdgeClearance, self.mins.edge, x, Some(y), None)
    }

    /// The widest distance of a kind any rule asks for
    pub fn most(&self, k: K, least: f64) -> f64 {
        let mut w = least;
        for &r in self.by_kind.get(&k).into_iter().flatten() {
            for c in &self.rules[r as usize].cons {
                if c.kind == k {
                    w = w.max(c.min.unwrap_or(0.0));
                }
            }
        }
        w
    }

    /// (least, most) of one thing's size, each with where it comes from
    pub fn size(&self, b: &Board, k: K, x: &Thing, layer: Option<u8>) -> (Limit, Limit) {
        let micro = matches!(x, Thing::Item(_, i) if i.kind == Kind::Via && b.vias[i.of as usize].ty == ViaType::Micro);
        let m = &self.mins;
        let least = match k {
            K::TrackWidth => m.track,
            K::ViaSize if micro => m.micro_via,
            K::ViaSize => m.via,
            K::HoleSize if micro => m.micro_hole,
            K::HoleSize => m.hole,
            K::Ring => m.ring,
            _ => 0.0,
        };
        let mut lo = Limit { min: least, from: if least > 0.0 { From::Board } else { From::Nothing } };
        let mut hi = Limit { min: f64::INFINITY, from: From::Nothing };
        if micro && k == K::ViaSize {
            let c = self.class_of[x.net() as usize];
            if let Some(v) = self.classes[c as usize].micro_via {
                lo = Limit { min: v, from: From::Class(c) };
            }
        }
        if self.has(k) {
            for (r, c) in self.fitting(b, k, x, None, layer) {
                // (a rule that names no size keeps the one that held before it, and of a ring its name alone is put to it)
                lo = match c.min {
                    Some(v) => Limit { min: v, from: From::Rule(r) },
                    None if matches!(lo.from, From::Rule(_)) || k == K::Ring => Limit { min: lo.min, from: From::Rule(r) },
                    None => Limit { min: lo.min, from: From::BoardBy(r) },
                };
                // (...and so with the most)
                if c.max.is_some() || hi.min.is_finite() {
                    hi = Limit { min: c.max.unwrap_or(hi.min), from: From::Rule(r) };
                }
            }
        }
        (lo, hi)
    }

    /// The last rule that forbids the thing, by any of the WORDS
    pub fn forbidden(&self, b: &Board, x: &Thing, words: &[&str]) -> Option<u16> {
        if !self.has(K::Disallow) {
            return None;
        }
        self.fitting(b, K::Disallow, x, None, None).filter(|(_, c)| c.words.iter().any(|w| words.contains(&w.as_str()))).last().map(|(r, _)| r)
    }

    /// the values of a kind that stand for one thing (`min`, `opt`, `max`, words), the last rule first asked
    pub fn said(&self, b: &Board, k: K, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Option<(u16, Con)> {
        let mut got: Option<(u16, Con)> = None;
        if self.has(k) {
            for (r, c) in self.fitting(b, k, x, y, layer) {
                match &mut got {
                    None => got = Some((r, c.clone())),
                    Some((at, g)) => {
                        *at = r;
                        g.min = c.min.or(g.min);
                        g.opt = c.opt.or(g.opt);
                        g.max = c.max.or(g.max);
                        g.words = c.words.clone();
                    }
                }
            }
        }
        got
    }

    // ---- the conditions

    fn holds(&self, b: &Board, k: K, c: &Cond, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Option<bool> {
        match c {
            Cond::Open => None,
            Cond::Not(q) => self.holds(b, k, q, x, y, layer).map(|v| !v),
            Cond::And(l, r) => match self.holds(b, k, l, x, y, layer) {
                Some(false) => Some(false),
                v => match (v, self.holds(b, k, r, x, y, layer)) {
                    (_, Some(false)) => Some(false),
                    (Some(true), Some(true)) => Some(true),
                    _ => None,
                },
            },
            Cond::Or(l, r) => match self.holds(b, k, l, x, y, layer) {
                Some(true) => Some(true),
                v => match (v, self.holds(b, k, r, x, y, layer)) {
                    (_, Some(true)) => Some(true),
                    (Some(false), Some(false)) => Some(false),
                    _ => None,
                },
            },
            Cond::Is(Term::Ask(who, what, with)) => self.ask(b, k, *who, what, with, x, y, layer),
            Cond::Is(t) => match self.value(b, t, x, y, layer) {
                // (a text alone says no)
                Val::Number(v) => Some(v != 0.0),
                Val::Open => None,
                _ => Some(false),
            },
            Cond::Cmp(op, l, r) => self.compare(b, *op, l, r, x, y, layer),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn compare(&self, b: &Board, op: u8, l: &Term, r: &Term, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Option<bool> {
        if let (Term::Of(who, p), Term::Text(t)) = (l, r) {
            if p == "netclass" && op <= expr::NE {
                // one of the classes the net's own is made of, or its whole name
                let Some(q) = (if *who == 0 { Some(x) } else { y }) else { return Some(false) };
                if let Thing::Any = q {
                    return None;
                }
                let c = &self.classes[self.class_of[q.net() as usize] as usize];
                let eq = expr::same(&c.name, t, true) || c.of.iter().any(|n| expr::same(n, t, true));
                return Some(eq == (op == expr::EQ));
            }
        }
        let (a, c) = (self.value(b, l, x, y, layer), self.value(b, r, x, y, layer));
        Some(match (a, c) {
            (Val::Open, _) | (_, Val::Open) => return None,
            // (neither equal nor not equal: the thing has no such property)
            (Val::Nothing, _) | (_, Val::Nothing) => false,
            (Val::Net(a), Val::Net(c)) => (a == c) == (op == expr::EQ),
            (Val::Number(a), Val::Number(c)) => match op {
                expr::EQ => a == c,
                expr::NE => a != c,
                expr::LT => a < c,
                expr::LE => a <= c,
                expr::GT => a > c,
                _ => a >= c,
            },
            (Val::Text(a), Val::Text(c)) => {
                let layer_asked = matches!(l, Term::Of(_, p) if p == "layer") || matches!(l, Term::Layer);
                let eq = if layer_asked {
                    if c.contains(['*', '?']) { expr::fits(c.as_bytes(), a.as_bytes()) } else { a == c }
                } else {
                    expr::same(&a, &c, matches!(r, Term::Text(_)))
                };
                match op {
                    expr::EQ => eq,
                    expr::NE => !eq,
                    _ => false,
                }
            }
            _ => op == expr::NE,
        })
    }

    fn value(&self, b: &Board, t: &Term, x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Val {
        let text = |s: &str| Val::Text(s.to_string());
        let (who, what) = match t {
            Term::Text(s) => return text(s),
            Term::Number(v) => return Val::Number(*v),
            Term::Layer if matches!(x, Thing::Of(_)) => return Val::Open,
            Term::Layer => return layer.map_or(Val::Nothing, |l| text(&b.copper[l as usize])),
            Term::Of(who, what) => (*who, what.as_str()),
            Term::Ask(who, what, with) => {
                if what == "getfield" {
                    let _ = (who, with);
                    return text("");
                }
                return self.ask(b, K::Other, *who, what, with, x, y, layer).map_or(Val::Open, |v| Val::Number(v as u8 as f64));
            }
        };
        let Some(q) = (if who == 0 { Some(x) } else { y }) else { return Val::Nothing };
        if matches!(q, Thing::Any) || matches!(q, Thing::Of(_)) && !what.starts_with("net") {
            return Val::Open;
        }
        let mm = |v: i32| Val::Number(v as f64 / 1e6);
        let item = if let Thing::Item(_, i) = q { Some(*i) } else { None };
        let pad = item.filter(|i| i.kind == Kind::Pad).map(|i| &b.pads[i.of as usize]);
        let via = item.filter(|i| i.kind == Kind::Via).map(|i| &b.vias[i.of as usize]);
        let track = item.filter(|i| matches!(i.kind, Kind::Track | Kind::Arc)).map(|i| &b.tracks[i.of as usize]);
        match what {
            "net" => Val::Net(q.net()),
            "netname" | "net_name" => text(&b.nets[q.net() as usize]),
            "netclass" | "net_class" => text(&self.classes[self.class_of[q.net() as usize] as usize].name),
            "type" => text(match q {
                // (KiCad's rules take a teardrop for a track)
                Thing::Zone(_, z) => if z.teardrop { "Track" } else { "Zone" },
                Thing::Line(_) | Thing::Of(_) | Thing::Any => "Graphic",
                Thing::Item(_, i) => match i.kind {
                    Kind::Track | Kind::Arc => "Track",
                    Kind::Via => "Via",
                    Kind::Pad => "Pad",
                    Kind::Drawn => "Graphic",
                },
            }),
            "layer" => match q {
                Thing::Item(_, i) if i.kind == Kind::Via => Val::Nothing,
                // (a pad's is the side its part is on, whatever layers it is on itself)
                Thing::Item(_, i) if i.kind == Kind::Pad => text(if b.fps[i.fp as usize].back { "B.Cu" } else { "F.Cu" }),
                Thing::Line(l) => text(if l.on >> EDGE & 1 == 1 { "Edge.Cuts" } else { "Margin" }),
                Thing::Item(_, i) if i.cu != 0 && layer.is_none() => text(&b.copper[i.cu.trailing_zeros() as usize]),
                _ => layer.map_or(Val::Nothing, |l| text(&b.copper[l as usize])),
            },
            "pad_type" => pad.map_or(Val::Nothing, |p| {
                text(match p.ty {
                    PadType::Smd => "SMD",
                    PadType::Through => "Through-hole",
                    PadType::Npth => "NPTH, mechanical",
                    PadType::Connector => "Edge connector",
                })
            }),
            "via_type" => via.map_or(Val::Nothing, |v| {
                text(match v.ty {
                    ViaType::Through => "Through",
                    ViaType::Blind => "Blind",
                    ViaType::Buried => "Buried",
                    ViaType::Micro => "Micro",
                })
            }),
            "pad_number" => pad.map_or(Val::Nothing, |p| text(&p.number)),
            "pin_name" | "pin_function" => pad.map_or(Val::Nothing, |p| text(&p.function)),
            "pad_shape" => pad.map_or(Val::Nothing, |p| text(["Circle", "Rectangle", "Oval", "Trapezoid", "Rounded rectangle", "Custom"][p.shape as usize])),
            "fabrication_property" => pad.map_or(Val::Nothing, |p| {
                text(match p.property.as_str() {
                    "pad_prop_bga" => "BGA pad",
                    "pad_prop_fiducial_glob" => "Fiducial, global to board",
                    "pad_prop_fiducial_loc" => "Fiducial, local to footprint",
                    "pad_prop_testpoint" => "Test point pad",
                    "pad_prop_heatsink" => "Heatsink pad",
                    "pad_prop_castellated" => "Castellated pad",
                    "pad_prop_mechanical" => "Mechanical pad",
                    "pad_prop_pressfit" => "Press-fit pad",
                    _ => "None",
                })
            }),
            "hole_size_x" | "hole_size_y" => pad.filter(|p| p.drill.0 > 0).map_or(Val::Nothing, |p| mm(if what.ends_with('x') { p.drill.0 } else { p.drill.1 })),
            "size_x" | "size_y" => pad.map_or(Val::Nothing, |p| mm(if what.ends_with('x') { p.size.0 } else { p.size.1 })),
            "width" => track.map_or(Val::Nothing, |t| mm(t.w)),
            "diameter" => via.map_or(Val::Nothing, |v| mm(v.size)),
            "hole" | "drill" => via.map_or(Val::Nothing, |v| mm(v.drill)),
            "position_x" => item.map_or(Val::Nothing, |i| mm(i.pos.x)),
            "position_y" => item.map_or(Val::Nothing, |i| mm(i.pos.y)),
            "reference" | "value" | "library_link" => match (pad.is_some(), q.fp()) {
                (true, f) if f != NONE => {
                    let f = &b.fps[f as usize];
                    text(match what {
                        "reference" => &f.reference,
                        "value" => &f.value,
                        _ => &f.lib,
                    })
                }
                _ => Val::Nothing,
            },
            _ => Val::Open,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn ask(&self, b: &Board, k: K, who: u8, what: &str, with: &[String], x: &Thing, y: Option<&Thing>, layer: Option<u8>) -> Option<bool> {
        if what == "iscoupleddiffpair" {
            let p = self.partner[x.net() as usize];
            if let (true, Some(Thing::Any)) = (p != 0, y) {
                return None;
            }
            return Some(x.net() != 0 && p != 0 && (matches!(k, K::PairGap | K::Length | K::Skew) || y.is_some_and(|y| y.net() == p)));
        }
        let q = match who {
            0 => x,
            1 => match y {
                Some(y) => y,
                None => return Some(false),
            },
            _ => return None,
        };
        if matches!(q, Thing::Any) || matches!(q, Thing::Of(_)) && !matches!(what, "hasnetclass" | "hasexactnetclass" | "indiffpair") {
            return None;
        }
        let one = with.first().map(|s| s.as_bytes());
        let item = if let Thing::Item(_, i) = q { Some(*i) } else { None };
        let fits = |p: &[u8], t: &str| expr::fits(p, t.as_bytes());
        let class = &self.classes[self.class_of[q.net() as usize] as usize];
        Some(match what {
            "ismicrovia" => item.is_some_and(|i| i.kind == Kind::Via && b.vias[i.of as usize].ty == ViaType::Micro),
            "isblindburiedvia" => item.is_some_and(|i| i.kind == Kind::Via && matches!(b.vias[i.of as usize].ty, ViaType::Blind | ViaType::Buried)),
            "isplated" => item.is_some_and(|i| i.kind == Kind::Via || i.kind == Kind::Pad && b.pads[i.of as usize].ty == PadType::Through),
            "hasnetclass" => one.is_some_and(|p| !matches!(q, Thing::Line(_)) && class.of.iter().any(|n| fits(p, n))),
            "hasexactnetclass" => with.first().is_some_and(|p| !matches!(q, Thing::Line(_)) && *p == class.name),
            "indiffpair" => {
                let n = q.net() as usize;
                let base = &self.pair_base[n];
                n != 0 && self.partner[n] != 0 && one.is_some_and(|p| fits(p, base) || base.strip_suffix('_').is_some_and(|s| fits(p, s)))
            }
            "existsonlayer" => {
                let on = match q {
                    Thing::Item(_, i) => i.on,
                    Thing::Zone(_, z) => z.on,
                    Thing::Line(l) => l.on,
                    _ => 0,
                };
                with.len() == 1 && b.layer_bit.iter().any(|(n, &k)| on >> k & 1 == 1 && one.is_some_and(|p| expr::fits(p, n)))
            }
            "memberoffootprint" => q.fp() != NONE && with.len() == 1 && self.part_named(b, q.fp(), &with[0]),
            "memberofgroup" => {
                let id = match q {
                    Thing::Item(_, i) => i.id,
                    Thing::Zone(_, z) => z.id,
                    Thing::Line(l) => l.id,
                    _ => return None,
                };
                one.is_some_and(|p| self.in_group(b, id, q.fp(), p))
            }
            "memberofsheet" | "memberofsheetorchildren" => q.fp() != NONE && with.len() == 1 && on_sheet(&with[0], &b.fps[q.fp() as usize].sheet, what.len() > 13),
            "intersectsarea" | "insidearea" => return self.in_area(b, q, with.first()?, layer, false),
            "enclosedbyarea" => return self.in_area(b, q, with.first()?, layer, true),
            "intersectscourtyard" | "insidecourtyard" => return self.in_yard(b, q, with.first()?, 3),
            "intersectsfrontcourtyard" | "insidefrontcourtyard" => return self.in_yard(b, q, with.first()?, 1),
            "intersectsbackcourtyard" | "insidebackcourtyard" => return self.in_yard(b, q, with.first()?, 2),
            _ => return None,
        })
    }

    fn part_named(&self, b: &Board, fp: u32, pattern: &str) -> bool {
        let f = &b.fps[fp as usize];
        expr::fits(pattern.as_bytes(), f.reference.as_bytes()) || pattern.contains(':') && expr::fits(pattern.as_bytes(), f.lib.as_bytes())
    }

    fn in_group(&self, b: &Board, id: Id, fp: u32, pattern: &[u8]) -> bool {
        let mut ids: Vec<&str> = vec![b.uuid(id)];
        if fp != NONE {
            ids.push(b.uuid(b.fps[fp as usize].id));
        }
        let mut done = vec![false; b.groups.len()];
        loop {
            let mut more = false;
            for (k, g) in b.groups.iter().enumerate() {
                if !done[k] && g.members.iter().any(|&m| ids.contains(&b.uuid(m))) {
                    if expr::fits(pattern, g.name.as_bytes()) {
                        return true;
                    }
                    done[k] = true;
                    ids.push(b.uuid(g.id));
                    more = true;
                }
            }
            if !more {
                return false;
            }
        }
    }

    fn in_area(&self, b: &Board, q: &Thing, name: &str, layer: Option<u8>, whole: bool) -> Option<bool> {
        let key = (q.key(), name.as_ptr() as usize, (whole as u16) << 8 | layer.unwrap_or(255) as u16);
        if let Some(&v) = self.areas.borrow().get(&key) {
            return Some(v);
        }
        let mut is = false;
        for z in b.zones.iter().filter(|z| expr::fits(name.as_bytes(), z.name.as_bytes()) || b.uuid(z.id) == name) {
            let Some((r, holes)) = z.rings.split_first() else { continue };
            match q {
                Thing::Item(_, i) => {
                    let on = z.on & b.all_cu() & if i.cu != 0 { i.cu } else { b.all_cu() };
                    let on = match layer {
                        Some(l) if !whole => on & 1 << l,
                        _ => on,
                    };
                    if on == 0 {
                        continue;
                    }
                    let shape = b.shape_on(i, on.trailing_zeros() as u8);
                    let met = shape.iter().any(|s| comes_in(&b.pool, s, r, PLAY)) && !holes.iter().any(|h| lies_in(b, shape, h));
                    is |= met && (!whole || lies_in(b, shape, r));
                }
                // (a pour by what is filled of it on the layer)
                Thing::Zone(k, _) => {
                    let Some(l) = layer.filter(|l| z.on >> l & 1 == 1) else { continue };
                    let mut its = b.fills.iter().filter(|f| f.zone == *k && f.layer == l).peekable();
                    let area = Area::of(&z.rings, PLAY);
                    is |= its.peek().is_some() && if whole {
                        its.all(|f| f.ring.iter().all(|&c| in_ring(c, r)))
                    } else {
                        its.any(|f| area.entered(&Ring::of(&f.ring, f.bx), &f.ring))
                    };
                }
                _ => return None,
            }
        }
        self.areas.borrow_mut().insert(key, is);
        Some(is)
    }

    fn in_yard(&self, b: &Board, q: &Thing, name: &str, sides: u8) -> Option<bool> {
        let key = (q.key(), name.as_ptr() as usize, 2 << 8 | sides as u16);
        if let Some(&v) = self.areas.borrow().get(&key) {
            return Some(v);
        }
        let bx = match q {
            Thing::Item(_, i) => i.bx,
            // (a pour by its outline, filled or not)
            Thing::Zone(_, z) => {
                let mut bx = Bx::NONE;
                z.rings.iter().take(1).flatten().for_each(|&c| bx.add(c));
                bx
            }
            _ => return None,
        };
        let meets = |r: &Vec<P>| match q {
            Thing::Item(_, i) => {
                let l = if i.cu != 0 { i.cu.trailing_zeros() as u8 } else { 0 };
                b.shape_on(i, l).iter().any(|s| comes_in(&b.pool, s, r, YARD))
            }
            Thing::Zone(_, z) => {
                let held = z.rings[1..].iter().any(|h| r.iter().all(|&c| in_ring(c, h)));
                !held && Area::of(std::slice::from_ref(r), YARD).entered(&Ring::of(&z.rings[0], bx), &z.rings[0])
            }
            _ => false,
        };
        let mut is = false;
        if !bx.is_none() {
            self.yards_at.cells_of_box(&bx, |c| {
                for &y in self.yards_at.at(c) {
                    let (part, side, at, r) = &self.yards[y as usize];
                    // (the front of a part that is on the back of the board is there)
                    let side = side ^ b.fps[*part as usize].back as u8;
                    is = is || sides >> side & 1 == 1 && at.meets(&bx) && self.part_named(b, *part, name) && meets(r);
                }
            });
        }
        self.areas.borrow_mut().insert(key, is);
        Some(is)
    }
}

/// every corner of the shape, its radius kept off, in the ring
pub fn lies_in(b: &Board, shape: &[Prim], ring: &[P]) -> bool {
    shape.iter().all(|s| {
        let pts: Vec<P> = match s.core {
            Core::Point => vec![s.a],
            Core::Line => vec![s.a, s.b],
            Core::Poly => s.ring(&b.pool).to_vec(),
        };
        pts.iter().all(|&q| {
            in_ring(q, ring) && (0..ring.len()).all(|k| off_line2(q, ring[k], ring[(k + 1) % ring.len()]) >= (s.r as f64) * (s.r as f64))
        })
    })
}

/// The closed rings the chains of a courtyard make
pub fn closed(chains: &[Vec<P>]) -> Vec<Vec<P>> {
    let near = |a: P, b: P| (a.x - b.x).abs() <= 10_000 && (a.y - b.y).abs() <= 10_000;
    let mut left: Vec<Vec<P>> = chains.iter().filter(|c| c.len() > 1).cloned().collect();
    let mut out = Vec::new();
    while let Some(mut c) = left.pop() {
        loop {
            let (s, e) = (c[0], c[c.len() - 1]);
            if near(s, e) && c.len() > 2 {
                c.pop();
                out.push(c);
                break;
            }
            let Some(k) = left.iter().position(|d| near(d[0], e) || near(d[d.len() - 1], e)) else { break };
            let mut d = left.swap_remove(k);
            if !near(d[0], e) {
                d.reverse();
            }
            c.extend_from_slice(&d[1..]);
        }
    }
    out
}

fn on_sheet(pattern: &str, sheet: &str, children: bool) -> bool {
    if pattern.is_empty() {
        return false;
    }
    let end = |s: &str| if s.ends_with('/') { s.to_string() } else { format!("{s}/") };
    let (sheet, pattern) = (end(sheet), end(pattern));
    if !children {
        return expr::fits(pattern.as_bytes(), sheet.as_bytes());
    }
    if pattern == "/" {
        return true;
    }
    if sheet == "/" {
        return false;
    }
    let deep = pattern.matches('/').count();
    let cut: String = if sheet.matches('/').count() > deep { sheet.split('/').take(deep).collect::<Vec<_>>().join("/") + "/" } else { sheet };
    expr::fits(pattern.as_bytes(), cut.as_bytes())
}
