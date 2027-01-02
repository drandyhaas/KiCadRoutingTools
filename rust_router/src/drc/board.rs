//! A board as its file says it: what the checks need of it, and no more.

use super::index::Ring;
use super::geom::*;
use super::sexpr::*;
use rustc_hash::FxHashMap;

/// Layers as bits: the copper ones from the front down (bit 0 the front), the others from `F_MASK` on
pub type Layers = u64;
pub const MAX_CU: usize = 32;
pub const F_MASK: u32 = 32;
pub const B_MASK: u32 = 33;
pub const F_PASTE: u32 = 34;
pub const B_PASTE: u32 = 35;
pub const EDGE: u32 = 38;
pub const MARGIN: u32 = 39;
pub const F_CRTYD: u32 = 40;
pub const B_CRTYD: u32 = 41;
const OTHER: [&str; 32] = [
    "F.Mask", "B.Mask", "F.Paste", "B.Paste", "F.SilkS", "B.SilkS", "Edge.Cuts", "Margin", "F.CrtYd", "B.CrtYd", "F.Fab", "B.Fab", "F.Adhes",
    "B.Adhes", "Dwgs.User", "Cmts.User", "Eco1.User", "Eco2.User", "User.1", "User.2", "User.3", "User.4", "User.5", "User.6", "User.7", "User.8",
    "User.9", "User.10", "User.11", "User.12", "User.13", "User.14",
];

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash, PartialOrd, Ord)]
pub enum Kind {
    Track,
    Arc,
    Via,
    Pad,
    /// copper drawn on the board or in a part
    Drawn,
}

/// The place of an item's uuid in the file (0: it has none)
pub type Id = u32;
pub const NONE: u32 = u32::MAX;

/// A hole: a round one, or a slot from `a` to `b`
#[derive(Clone, Copy, Debug)]
pub struct Hole {
    pub a: P,
    pub b: P,
    pub r: i32,
    /// the copper layers it goes through
    pub cu: Layers,
}

impl Hole {
    pub fn prim(&self) -> Prim {
        Prim::line(self.a, self.b, self.r)
    }
    pub fn round(&self) -> bool {
        self.a == self.b
    }
}

/// A thing of copper (a pad without copper too: its hole counts)
#[derive(Clone, Debug)]
pub struct Item {
    pub kind: Kind,
    pub net: u32,
    /// the part it is of
    pub fp: u32,
    pub id: Id,
    /// the copper layers its copper lies on
    pub cu: Layers,
    /// every layer it is on
    pub on: Layers,
    pub pos: P,
    /// its shape on every layer no other is given for
    pub shape: (u32, u32),
    /// its place in `stacks`, where its layers have shapes of their own
    pub stack: u32,
    pub hole: Option<Hole>,
    /// its place in `pads` / `vias` / `tracks` / `drawn`
    pub of: u32,
    /// around all of it, its hole too
    pub bx: Bx,
    /// the clearance it asks for itself (its part's, where it says none)
    pub own_clr: Option<i32>,
    /// the layers of `cu` it has no ring on, but its hole alone
    pub bare: Layers,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PadType {
    Smd,
    Through,
    Npth,
    Connector,
}

#[derive(Clone, Debug)]
pub struct Pad {
    pub number: String,
    pub ty: PadType,
    pub shape: u8,
    pub size: (i32, i32),
    pub rot: f64,
    pub drill: (i32, i32),
    /// how much larger than itself its own word makes its opening for paste: nm, and a share of its sides
    pub paste: (i32, f64),
    /// it asks for a clearance below 0
    pub below_nothing: bool,
    /// the file says something of its hole
    pub drilled: bool,
    pub mask_margin: Option<i32>,
    pub zone_connect: Option<u8>,
    pub thermal_gap: Option<i32>,
    pub thermal_width: Option<i32>,
    pub thermal_angle: Option<f64>,
    pub property: String,
    pub cut_unused: bool,
    pub keep_ends: bool,
    /// the layers on which a pour joins it, where its unused rings are left out (`None`: the file does not say)
    pub poured: Option<Layers>,
    /// so many of its shapes are no piece of a drawn arc or circle
    pub plain: u32,
    pub function: String,
    pub open_sides: (Option<bool>, Option<bool>),
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ViaType {
    Through,
    Blind,
    Buried,
    Micro,
}

#[derive(Clone, Debug)]
pub struct Via {
    pub ty: ViaType,
    pub size: i32,
    pub drill: i32,
    pub sizes: Vec<(Layers, i32)>,
    pub ends: (u8, u8),
    pub cut_unused: bool,
    pub keep_ends: bool,
    pub poured: Option<Layers>,
    pub free: bool,
    /// covered by the mask in front, at the back; None: as the board's setup says
    pub tented: (Option<bool>, Option<bool>),
}

#[derive(Clone, Copy, Debug)]
pub struct Track {
    pub a: P,
    pub m: P,
    pub b: P,
    pub w: i32,
    pub layer: u8,
    pub mask: bool,
}

#[derive(Clone, Debug)]
pub struct DrawnX {
    pub what: &'static str,
    pub mask: Option<i32>,
    /// of a circle: the radius its line is drawn at, and whether it is filled
    pub circle: Option<(i32, bool)>,
}

#[derive(Clone, Debug, Default)]
pub struct Fp {
    pub id: Id,
    pub reference: String,
    pub value: String,
    pub lib: String,
    pub pos: P,
    pub rot: f64,
    pub back: bool,
    pub clr: Option<i32>,
    pub mask_margin: Option<i32>,
    pub zone_connect: Option<u8>,
    pub thermal_gap: Option<i32>,
    pub thermal_width: Option<i32>,
    pub may_bridge: bool,
    pub ties: Vec<Vec<String>>,
    pub sheet: String,
    pub fields: Vec<(String, String)>,
    pub yard: [Vec<Vec<P>>; 2],
}

#[derive(Clone, Debug)]
pub struct Zone {
    pub id: Id,
    pub fp: u32,
    pub net: u32,
    pub name: String,
    pub on: Layers,
    pub priority: i64,
    pub clr: i32,
    pub min_width: i32,
    /// how pads join it: 0 not, 1 by spokes, 2 whole, 3 whole but for through-hole pads
    pub connect: u8,
    pub thermal_gap: i32,
    pub thermal_width: i32,
    pub teardrop: bool,
    pub hatched: bool,
    pub filled: bool,
    pub rings: Vec<Vec<P>>,
    pub keepout: Option<Keepout>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Keepout {
    pub tracks: bool,
    pub vias: bool,
    pub pads: bool,
    pub pour: bool,
    pub parts: bool,
}

/// One piece of a pour on one layer, a single ring (a hole in it reached by a cut)
#[derive(Clone, Debug)]
pub struct Fill {
    pub zone: u32,
    pub layer: u8,
    pub ring: Vec<P>,
    pub bx: Bx,
}

/// Something drawn on a layer without copper: the outline, the margin, an opening of the mask
#[derive(Clone, Debug)]
pub struct Line {
    pub id: Id,
    pub fp: u32,
    pub on: Layers,
    pub what: &'static str,
    pub pos: P,
    pub shape: (u32, u32),
    /// the half width it is drawn with; its shape has none
    pub half: i32,
    pub bx: Bx,
}

#[derive(Clone, Debug, Default)]
pub struct Setup {
    pub mask_margin: i32,
    pub mask_web: i32,
    pub parts_may_bridge: bool,
    /// are vias covered in front, at the back
    pub tented: (bool, bool),
    pub thickness: i32,
}

#[derive(Clone, Debug)]
pub struct Group {
    pub name: String,
    pub id: Id,
    pub members: Vec<Id>,
}

#[derive(Default)]
pub struct Board {
    pub text: Vec<u8>,
    pub version: i64,
    pub copper: Vec<String>,
    /// what the board calls its layers, by their bits: the user's name of each, where it has one
    pub called: FxHashMap<u32, String>,
    pub layer_bit: FxHashMap<Vec<u8>, u32>,
    pub nets: Vec<String>,
    pub net_ix: FxHashMap<Vec<u8>, u32>,
    by_number: FxHashMap<i64, u32>,
    pub pool: Vec<P>,
    pub prims: Vec<Prim>,
    pub stacks: Vec<Vec<(Layers, (u32, u32))>>,
    pub items: Vec<Item>,
    pub tracks: Vec<Track>,
    pub vias: Vec<Via>,
    pub pads: Vec<Pad>,
    pub drawn: Vec<DrawnX>,
    pub fps: Vec<Fp>,
    pub zones: Vec<Zone>,
    pub fills: Vec<Fill>,
    /// the fills are others than the file's, and which of a net's pours on a layer each is of was guessed
    pub nameless: bool,
    /// the items whose unused rings are left out, and the shapes each had before
    cut: Vec<(u32, u32)>,
    pub lines: Vec<Line>,
    pub groups: Vec<Group>,
    pub setup: Setup,
    /// copper the reader has no shape for (texts)
    pub unread: Vec<(Id, Layers, P)>,
}

/// how far a chain of lines may be off the arc it stands for (nm)
const ROUND: f64 = 150.0;

#[derive(Default)]
struct PadShape {
    shape: u8,
    size: (i32, i32),
    delta: (i32, i32),
    offset: P,
    rratio: Option<f64>,
    chamfer: f64,
    corners: u8,
    anchor_round: bool,
    parts: Vec<(Vec<P>, i32, bool)>,
    round_parts: Vec<(Vec<P>, i32, bool)>,
}

pub const CIRCLE: u8 = 0;
pub const RECT: u8 = 1;
pub const OVAL: u8 = 2;
pub const TRAPEZOID: u8 = 3;
pub const ROUNDRECT: u8 = 4;
pub const CUSTOM: u8 = 5;

fn shape_of(w: &[u8]) -> u8 {
    match w {
        b"circle" => CIRCLE,
        b"oval" => OVAL,
        b"trapezoid" => TRAPEZOID,
        b"roundrect" => ROUNDRECT,
        b"custom" => CUSTOM,
        _ => RECT,
    }
}

/// A drawn figure as its elements give it, in its own frame
#[derive(Default)]
struct Figure {
    start: P,
    mid: P,
    end: P,
    centre: P,
    pts: Vec<P>,
    width: i32,
    fill: bool,
    filled_said: bool,
    on: Layers,
    net: u32,
    id: Id,
    mask: Option<i32>,
    radius: i32,
}

fn point(c: &mut Cur) -> P {
    let x = c.nm().unwrap_or(0);
    let y = c.nm().unwrap_or(0);
    p(x, y)
}

/// the points of a `(pts ..)`, its arcs as chains
fn points(c: &mut Cur, out: &mut Vec<P>) {
    c.each(|c, t| match t {
        Tok::List(b"xy") => {
            let q = point(c);
            if out.last() != Some(&q) {
                out.push(q);
            }
        }
        Tok::List(b"arc") => {
            let mut f = [P::default(); 3];
            c.each(|c, t| match t {
                Tok::List(b"start") => f[0] = point(c),
                Tok::List(b"mid") => f[1] = point(c),
                Tok::List(b"end") => f[2] = point(c),
                _ => {}
            });
            for q in arc_points(f[0], f[1], f[2], 1000.0) {
                if out.last() != Some(&q) {
                    out.push(q);
                }
            }
        }
        _ => {}
    });
}

impl Board {
    /// The board of a file's TEXT; LAID: tracks and vias, as a file writes them, in place of its own. A via of the file that is among them is
    /// kept as the file has it, with what it says of its rings
    pub fn read(mut text: Vec<u8>, laid: Option<&[u8]>) -> Result<Board, String> {
        if let Some(l) = laid {
            text = [&text, &b"\n(laid\n"[..], l, b"\n)"].concat();
        }
        let mut b = Board { ..Default::default() };
        b.nets.push(String::new());
        b.net_ix.insert(Vec::new(), 0);
        b.setup.tented = (true, true);
        b.setup.thickness = 1_600_000;
        let src = std::mem::take(&mut b.text);
        drop(src);
        {
            let mut c = Cur::new(&text);
            match c.next() {
                Some(Tok::List(b"kicad_pcb")) => {}
                _ => return Err("not a board file".into()),
            }
            let mut dims: Vec<Layers> = Vec::new();
            c.each(|c, t| {
                let Tok::List(h) = t else { return };
                // (a board that lists no layers has those that its things name)
                if b.copper.is_empty() && (h.starts_with(b"gr_") || matches!(h, b"footprint" | b"module" | b"segment" | b"arc" | b"via" | b"zone")) {
                    let named = (1..MAX_CU).map(|k| format!("In{k}.Cu")).filter(|n| find(&text, n.as_bytes()));
                    let names = ["F.Cu".to_string()].into_iter().chain(named).chain(["B.Cu".to_string()]).map(String::into_bytes).collect();
                    b.take_layers(names, Vec::new());
                }
                match h {
                    b"version" => b.version = c.num().unwrap_or(0.0) as i64,
                    b"general" => c.each(|c, t| {
                        if let Tok::List(b"thickness") = t {
                            b.setup.thickness = c.nm().unwrap_or(1_600_000);
                        }
                    }),
                    b"layers" => b.read_layers(c),
                    b"setup" => b.read_setup(c),
                    b"net" => b.read_net(c),
                    b"footprint" | b"module" => b.read_part(c),
                    b"segment" | b"arc" if laid.is_none() => b.read_track(c, h == b"arc"),
                    b"via" => b.read_via(c),
                    b"zone" => b.read_zone(c, NONE),
                    b"group" => b.read_group(c),
                    _ if h.starts_with(b"gr_") => b.read_drawn(c, h, NONE),
                    _ => {}
                }
                let _ = &mut dims;
            });
            if let (Some(_), Some(Tok::List(b"laid"))) = (laid, c.next()) {
                let place = |b: &Board, i: &Item| (i.pos.x, i.pos.y, i.net, b.vias[i.of as usize].size);
                let own = b.items.len();
                let mut kept: FxHashMap<(i32, i32, u32, i32), bool> = b.items.iter().filter(|i| i.kind == Kind::Via).map(|i| (place(&b, i), false)).collect();
                c.each(|c, t| match t {
                    Tok::List(b"segment") => b.read_track(c, false),
                    Tok::List(b"via") => {
                        let n = b.items.len();
                        b.read_via(c);
                        if let Some(was) = b.items.get(n).map(|i| place(&b, i)).and_then(|at| kept.get_mut(&at)) {
                            *was = true;
                            b.items.truncate(n);
                        }
                    }
                    _ => {}
                });
                let gone: Vec<bool> = b.items.iter().enumerate().map(|(k, i)| k < own && i.kind == Kind::Via && !kept[&place(&b, i)]).collect();
                let mut gone = gone.into_iter();
                b.items.retain(|_| !gone.next().unwrap());
            }
        }
        b.text = text;
        b.settle();
        Ok(b)
    }

    fn read_layers(&mut self, c: &mut Cur) {
        let mut names: Vec<Vec<u8>> = Vec::new();
        let mut called: Vec<(Vec<u8>, String)> = Vec::new();
        c.each(|c, t| {
            if let Tok::List(_) = t {
                if let Some(n) = c.value() {
                    names.push(n.to_vec());
                    // (its kind, then the user's name)
                    if let Some(own) = c.value().and_then(|_| c.value()) {
                        called.push((n.to_vec(), String::from_utf8_lossy(own).into_owned()));
                    }
                }
            }
        });
        self.take_layers(names, called);
    }

    /// The board's layers are those of NAMES, and of them CALLED [(the name, the user's own)]
    fn take_layers(&mut self, names: Vec<Vec<u8>>, called: Vec<(Vec<u8>, String)>) {
        let inner = |n: &[u8]| -> Option<u32> { std::str::from_utf8(n).ok()?.strip_prefix("In")?.strip_suffix(".Cu")?.parse().ok() };
        let mut cu: Vec<(u32, Vec<u8>)> = names
            .iter()
            .filter(|n| n.ends_with(b".Cu"))
            .map(|n| (if n == b"F.Cu" { 0 } else if n == b"B.Cu" { u32::MAX } else { inner(n).unwrap_or(u32::MAX - 1) }, n.clone()))
            .collect();
        cu.sort();
        for (k, (_, n)) in cu.iter().enumerate().take(MAX_CU) {
            self.copper.push(String::from_utf8_lossy(n).into_owned());
            self.layer_bit.insert(n.clone(), k as u32);
        }
        for (k, n) in OTHER.iter().enumerate() {
            self.layer_bit.insert(n.as_bytes().to_vec(), F_MASK + k as u32);
        }
        self.called = called.into_iter().filter_map(|(n, own)| Some((*self.layer_bit.get(&n)?, own))).collect();
    }

    /// a layer's name in words
    pub fn layer_name(&self, bit: u32) -> &str {
        let own = || if bit < F_MASK { self.copper[bit as usize].as_str() } else { OTHER[(bit - F_MASK) as usize] };
        self.called.get(&bit).map_or_else(own, |n| n.as_str())
    }

    pub fn all_cu(&self) -> Layers {
        if self.copper.len() >= 64 {
            u64::MAX
        } else {
            (1u64 << self.copper.len()) - 1
        }
    }

    pub fn back(&self) -> u8 {
        (self.copper.len().max(1) - 1) as u8
    }

    pub fn layer_mask(&self, name: &[u8]) -> Layers {
        match name {
            b"*.Cu" => self.all_cu(),
            b"F&B.Cu" => 1 | 1 << self.back(),
            b"*.Mask" | b"F&B.Mask" => 1 << F_MASK | 1 << B_MASK,
            b"*.Paste" | b"F&B.Paste" => 1 << F_PASTE | 1 << B_PASTE,
            b"*.SilkS" | b"F&B.SilkS" => 1 << 36 | 1 << 37,
            b"*.CrtYd" | b"F&B.CrtYd" => 1 << F_CRTYD | 1 << B_CRTYD,
            b"*.Fab" | b"F&B.Fab" => 1 << 42 | 1 << 43,
            b"*.Adhes" | b"F&B.Adhes" => 1 << 44 | 1 << 45,
            b"Inner" | b"*In.Cu" => self.all_cu() & !(1 | 1 << self.back()),
            _ => self.layer_bit.get(name).map_or(0, |&k| 1 << k),
        }
    }

    fn layer_list(&self, c: &mut Cur) -> Layers {
        let mut m = 0;
        while let Some(n) = c.value() {
            m |= self.layer_mask(n);
        }
        m
    }

    fn read_setup(&mut self, c: &mut Cur) {
        // (KiCad's own answers where the file says nothing)
        let s = &mut self.setup;
        c.each(|c, t| {
            let Tok::List(h) = t else { return };
            match h {
                b"pad_to_mask_clearance" => s.mask_margin = c.nm().unwrap_or(0),
                b"solder_mask_min_width" => s.mask_web = c.nm().unwrap_or(0),
                b"allow_soldermask_bridges_in_footprints" => s.parts_may_bridge = c.yes(),
                b"tenting" => {
                    let (mut f, mut b, mut lists) = (false, false, false);
                    c.each(|c, t| match t {
                        Tok::Atom(b"front") => f = true,
                        Tok::Atom(b"back") => b = true,
                        Tok::List(b"front") => {
                            lists = true;
                            f = c.yes();
                        }
                        Tok::List(b"back") => {
                            lists = true;
                            b = c.yes();
                        }
                        _ => {}
                    });
                    let _ = lists;
                    s.tented = (f, b);
                }
                _ => {}
            }
        });
    }

    fn net_named(&mut self, raw: &[u8]) -> u32 {
        if let Some(&k) = self.net_ix.get(raw) {
            return k;
        }
        let k = self.nets.len() as u32;
        self.nets.push(plain(raw));
        self.net_ix.insert(raw.to_vec(), k);
        k
    }

    fn read_net(&mut self, c: &mut Cur) {
        // (3 "name"): the table of an older file; a newer one has none
        let n = c.num();
        let name = c.value();
        if let (Some(n), Some(name)) = (n, name) {
            let k = self.net_named(name);
            self.by_number.insert(n as i64, k);
        }
    }

    /// the net an item says: a name, a number, or both (then the number, where the board has a table of them). In a file without a table KiCad
    /// counts the names as they come
    fn net_of(&mut self, c: &mut Cur) -> u32 {
        if c.is_text() {
            let raw = c.value().unwrap_or(b"");
            return self.net_named(raw);
        }
        let met = if self.by_number.is_empty() { self.nets.len() as i64 } else { 0 };
        let n = c.num().and_then(|n| self.by_number.get(&(n as i64)).copied().or((1..met).contains(&(n as i64)).then_some(n as u32)));
        if let (None, true) = (n, c.is_text()) {
            let raw = c.value().unwrap_or(b"");
            return self.net_named(raw);
        }
        n.unwrap_or(0)
    }

    fn id_at(&self, c: &mut Cur) -> Id {
        match c.value() {
            Some(w) if w.len() >= 8 => (w.as_ptr() as usize - c.s.as_ptr() as usize) as Id,
            _ => 0,
        }
    }

    pub fn uuid(&self, id: Id) -> &str {
        if id == 0 {
            return "";
        }
        let a = id as usize;
        let mut e = a;
        while e < self.text.len() && (self.text[e].is_ascii_hexdigit() || self.text[e] == b'-') {
            e += 1;
        }
        std::str::from_utf8(&self.text[a..e]).unwrap_or("")
    }

    fn put(&mut self, v: Vec<Prim>) -> (u32, u32) {
        let at = (self.prims.len() as u32, v.len() as u32);
        self.prims.extend(v);
        at
    }

    fn read_track(&mut self, c: &mut Cur, arc: bool) {
        let (mut t_, mut net, mut id) = (Track { a: P::default(), m: P::default(), b: P::default(), w: 0, layer: 0, mask: false }, 0, 0);
        let mut on = 0;
        c.each(|c, t| {
            let Tok::List(h) = t else { return };
            match h {
                b"start" => t_.a = point(c),
                b"mid" => t_.m = point(c),
                b"end" => t_.b = point(c),
                b"width" => t_.w = c.nm().unwrap_or(0),
                b"layer" | b"layers" => on = self.layer_list(c),
                b"net" => net = self.net_of(c),
                b"uuid" | b"tstamp" => id = self.id_at(c),
                _ => {}
            }
        });
        let cu = on & self.all_cu();
        if cu == 0 {
            return;
        }
        t_.layer = cu.trailing_zeros() as u8;
        t_.mask = on & (1 << F_MASK | 1 << B_MASK) != 0;
        let r = t_.w / 2;
        let shape = if arc && t_.a != t_.b {
            let chain = arc_points(t_.a, t_.m, t_.b, ROUND);
            chain.windows(2).map(|w| Prim::line(w[0], w[1], r)).collect()
        } else {
            vec![Prim::line(t_.a, t_.b, r)]
        };
        let shape = self.put(shape);
        self.tracks.push(t_);
        let of = self.tracks.len() as u32 - 1;
        self.add(Item { kind: if arc { Kind::Arc } else { Kind::Track }, net, fp: NONE, id, cu, on, pos: t_.a, shape, stack: NONE, hole: None, of, bx: Bx::NONE,
                        own_clr: None, bare: 0 });
    }

    fn add(&mut self, mut it: Item) -> u32 {
        let mut bx = Bx::NONE;
        for q in &self.prims[it.shape.0 as usize..(it.shape.0 + it.shape.1) as usize] {
            bx.join(&q.bx);
        }
        if it.stack != NONE {
            for &(_, (o, n)) in &self.stacks[it.stack as usize] {
                for q in &self.prims[o as usize..(o + n) as usize] {
                    bx.join(&q.bx);
                }
            }
        }
        if let Some(h) = &it.hole {
            bx.join(&h.prim().bx);
        }
        it.bx = bx;
        self.items.push(it);
        self.items.len() as u32 - 1
    }

    fn read_via(&mut self, c: &mut Cur) {
        let mut v = Via { ty: ViaType::Through, size: 0, drill: 0, sizes: Vec::new(), ends: (0, self.back()), cut_unused: false, keep_ends: false, poured: None, free: false,
                          tented: (None, None) };
        let (mut at, mut net, mut id, mut on) = (P::default(), 0, 0, 0);
        c.each(|c, t| match t {
            Tok::Atom(b"blind") => v.ty = ViaType::Blind,
            Tok::Atom(b"buried") => v.ty = ViaType::Buried,
            Tok::Atom(b"micro") => v.ty = ViaType::Micro,
            Tok::List(h) => match h {
                b"at" => at = point(c),
                b"size" => v.size = c.nm().unwrap_or(0),
                b"drill" => v.drill = c.nm().unwrap_or(0),
                b"layers" => on = self.layer_list(c) & self.all_cu(),
                b"net" => net = self.net_of(c),
                b"uuid" | b"tstamp" => id = self.id_at(c),
                b"remove_unused_layers" => v.cut_unused = c.yes(),
                b"zone_layer_connections" => v.poured = Some(self.layer_list(c)),
                b"keep_end_layers" => v.keep_ends = c.yes(),
                b"free" => v.free = c.yes(),
                b"tenting" => v.tented = sides(c),
                b"padstack" => c.each(|c, t| {
                    if let Tok::List(b"layer") = t {
                        let m = c.value().map_or(0, |n| self.layer_mask(n));
                        c.each(|c, t| {
                            if let Tok::List(b"size") = t {
                                v.sizes.push((m, c.nm().unwrap_or(0)));
                            }
                        });
                    }
                }),
                _ => {}
            },
            _ => {}
        });
        if on == 0 || v.ty == ViaType::Through {
            on = self.all_cu();
        }
        v.ends = (on.trailing_zeros() as u8, 63 - on.leading_zeros() as u8);
        let cu = (u64::MAX >> (63 - v.ends.1)) & (u64::MAX << v.ends.0);
        let shape = self.put(vec![Prim::disc(at, v.size / 2)]);
        let mut stack = NONE;
        if !v.sizes.is_empty() {
            let back = 1u64 << self.back();
            let inner = self.all_cu() & !(1 | back);
            let l: Vec<(Layers, i32)> = v.sizes.iter().map(|&(m, s)| (if m == 0 { inner } else { m }, s)).collect();
            let rows = l.iter().map(|&(m, s)| (m, self.put(vec![Prim::disc(at, s / 2)]))).collect();
            self.stacks.push(rows);
            stack = self.stacks.len() as u32 - 1;
        }
        let hole = Some(Hole { a: at, b: at, r: v.drill / 2, cu });
        self.vias.push(v);
        let of = self.vias.len() as u32 - 1;
        self.add(Item { kind: Kind::Via, net, fp: NONE, id, cu, on: cu, pos: at, shape, stack, hole, of, bx: Bx::NONE, own_clr: None, bare: 0 });
    }

    fn read_group(&mut self, c: &mut Cur) {
        let mut g = Group { name: String::new(), id: 0, members: Vec::new() };
        c.each(|c, t| match t {
            Tok::Text(n) => g.name = plain(n),
            Tok::List(b"uuid") | Tok::List(b"id") => g.id = self.id_at(c),
            Tok::List(b"members") => {
                while let Some(w) = c.value() {
                    g.members.push((w.as_ptr() as usize - c.s.as_ptr() as usize) as Id);
                }
            }
            _ => {}
        });
        self.groups.push(g);
    }

    fn figure(&mut self, c: &mut Cur) -> Figure {
        let mut f = Figure::default();
        c.each(|c, t| {
            let Tok::List(h) = t else {
                return;
            };
            match h {
                b"start" => f.start = point(c),
                b"mid" => f.mid = point(c),
                b"end" => f.end = point(c),
                b"center" => f.centre = point(c),
                b"at" => f.start = point(c),
                b"pts" => points(c, &mut f.pts),
                b"width" => f.width = c.nm().unwrap_or(0),
                b"radius" => f.radius = c.nm().unwrap_or(0),
                b"stroke" => c.each(|c, t| {
                    if let Tok::List(b"width") = t {
                        f.width = c.nm().unwrap_or(0);
                    }
                }),
                b"fill" => {
                    f.filled_said = true;
                    f.fill = matches!(c.value(), None | Some(b"yes") | Some(b"solid"));
                }
                b"layer" | b"layers" => f.on |= self.layer_list(c),
                b"net" => f.net = self.net_of(c),
                b"uuid" | b"tstamp" => f.id = self.id_at(c),
                b"solder_mask_margin" => f.mask = c.nm(),
                _ => {}
            }
        });
        f
    }

    /// The figure's lines as chains of points, each with its half width and whether it is filled; PLACE puts a point of it on the board
    fn chains<F: Fn(P) -> P>(&self, what: &[u8], f: &Figure, place: F) -> Vec<(Vec<P>, i32, bool)> {
        let hw = f.width.max(0) / 2;
        let one = |v: Vec<P>, fill: bool| vec![(v, hw, fill)];
        match what {
            b"line" => one(vec![place(f.start), place(f.end)], false),
            b"arc" => one(arc_points(place(f.start), place(f.mid), place(f.end), ROUND), false),
            b"circle" => {
                let r = f.centre.to(f.end);
                if f.fill {
                    // a disc: one point with the circle's radius round it
                    return vec![(vec![place(f.centre)], r.round() as i32 + hw, false)];
                }
                one(circle_points(place(f.centre), r, ROUND), false)
            }
            b"rect" => {
                let (a, b) = (f.start, f.end);
                let (x0, x1, y0, y1) = (a.x.min(b.x), a.x.max(b.x), a.y.min(b.y), a.y.max(b.y));
                let mut v: Vec<P> = Vec::new();
                let r = f.radius.min((x1 - x0) / 2).min((y1 - y0) / 2);
                if r > 0 {
                    let k = (r as f64 * (1.0 - std::f64::consts::FRAC_1_SQRT_2)).round() as i32;
                    for (s, m, e) in [
                        (p(x0, y0 + r), p(x0 + k, y0 + k), p(x0 + r, y0)),
                        (p(x1 - r, y0), p(x1 - k, y0 + k), p(x1, y0 + r)),
                        (p(x1, y1 - r), p(x1 - k, y1 - k), p(x1 - r, y1)),
                        (p(x0 + r, y1), p(x0 + k, y1 - k), p(x0, y1 - r)),
                    ] {
                        v.extend(arc_points(s, m, e, ROUND));
                    }
                } else {
                    v.extend([p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)]);
                }
                let mut v: Vec<P> = v.into_iter().map(place).collect();
                if !f.fill {
                    v.push(v[0]);
                }
                one(v, f.fill)
            }
            b"poly" => {
                let mut v: Vec<P> = f.pts.iter().map(|&q| place(q)).collect();
                while v.len() > 1 && v[0] == v[v.len() - 1] {
                    v.pop();
                }
                if v.len() < 3 {
                    return one(v, false);
                }
                // (a polygon is filled where it says nothing)
                let fill = f.fill || !f.filled_said;
                if !fill {
                    v.push(v[0]);
                }
                one(v, fill)
            }
            b"curve" => {
                if f.pts.len() < 4 {
                    return Vec::new();
                }
                one(curve_points([place(f.pts[0]), place(f.pts[1]), place(f.pts[2]), place(f.pts[3])], ROUND), false)
            }
            _ => Vec::new(),
        }
    }

    fn prims_of(&mut self, chains: Vec<(Vec<P>, i32, bool)>) -> Vec<Prim> {
        let mut out = Vec::new();
        for (v, hw, fill) in chains {
            match (v.len(), fill) {
                (0, _) => {}
                (1, _) => out.push(Prim::disc(v[0], hw)),
                (_, true) => out.push(Prim::poly(&mut self.pool, &v, hw)),
                _ => out.extend(v.windows(2).map(|w| Prim::line(w[0], w[1], hw))),
            }
        }
        out
    }

    fn read_drawn(&mut self, c: &mut Cur, head: &[u8], fp: u32) {
        let what: &'static str = match &head[3..] {
            b"line" => "line",
            b"arc" => "arc",
            b"circle" => "circle",
            b"rect" => "rect",
            b"poly" => "poly",
            b"curve" => "curve",
            b"text" | b"text_box" => "text",
            _ => return,
        };
        let f = self.figure(c);
        let (pos, rot) = if fp == NONE { (P::default(), 0.0) } else { (self.fps[fp as usize].pos, self.fps[fp as usize].rot) };
        let place = |q: P| if rot == 0.0 { q.plus(pos) } else { turned(q, rot).plus(pos) };
        let cu = f.on & self.all_cu();
        if what == "text" {
            if cu != 0 {
                self.unread.push((f.id, cu, place(f.start)));
            }
            return;
        }
        let at = match what {
            "circle" => place(f.centre),
            "poly" | "curve" => f.pts.first().map_or(P::default(), |&q| place(q)),
            "arc" => place(arc_centre(f.start, f.mid, f.end).map_or(f.start, |o| p(o.0.round() as i32, o.1.round() as i32))),
            _ => place(f.start),
        };
        if f.on & (1 << F_CRTYD | 1 << B_CRTYD) != 0 && fp != NONE {
            for (v, _, _) in self.chains(what.as_bytes(), &Figure { fill: false, filled_said: true, width: 0, ..Figure { start: f.start, mid: f.mid, end: f.end,
                                         centre: f.centre, pts: f.pts.clone(), radius: f.radius, ..Default::default() } }, place) {
                let side = (f.on & 1 << F_CRTYD == 0) as usize;
                self.fps[fp as usize].yard[side].push(v);
            }
        }
        if cu == 0 && f.on & (1 << EDGE | 1 << MARGIN | 1 << F_MASK | 1 << B_MASK) == 0 {
            return;
        }
        let chains = self.chains(what.as_bytes(), &f, place);
        if cu != 0 {
            let v = self.prims_of(chains.clone());
            if !v.is_empty() {
                let shape = self.put(v);
                self.drawn.push(DrawnX { what, mask: f.mask, circle: (what == "circle").then_some((f.centre.to(f.end).round() as i32, f.fill)) });
                let of = self.drawn.len() as u32 - 1;
                let own_clr = (fp != NONE).then(|| self.fps[fp as usize].clr).flatten();
                self.add(Item { kind: Kind::Drawn, net: f.net, fp, id: f.id, cu, on: f.on, pos: at, shape, stack: NONE, hole: None, of, bx: Bx::NONE, own_clr, bare: 0 });
            }
        }
        if f.on & (1 << EDGE | 1 << MARGIN | 1 << F_MASK | 1 << B_MASK) != 0 {
            let v = self.prims_of(chains);
            if !v.is_empty() {
                let mut bx = Bx::NONE;
                for q in &v {
                    bx.join(&q.bx);
                }
                let shape = self.put(v);
                self.lines.push(Line { id: f.id, fp, on: f.on, what, pos: at, shape, half: f.width / 2, bx });
            }
        }
    }

    fn read_part(&mut self, c: &mut Cur) {
        let k = self.fps.len() as u32;
        self.fps.push(Fp::default());
        let (lib, back) = (c.value().map(plain).unwrap_or_default(), 1u64 << self.back());
        self.fps[k as usize].lib = lib;
        // what a pad takes from its part (its clearance, its spokes) may stand behind the pads: they are settled at the end
        c.each(|c, t| {
            let Tok::List(h) = t else { return };
            let f = k as usize;
            match h {
                b"layer" => self.fps[f].back = c.value().is_some_and(|n| self.layer_mask(n) == back && back != 1),
                b"uuid" | b"tstamp" => self.fps[f].id = self.id_at(c),
                b"at" => {
                    self.fps[f].pos = point(c);
                    self.fps[f].rot = c.num().unwrap_or(0.0);
                }
                b"property" => {
                    let (n, v) = (c.value().map(plain).unwrap_or_default(), c.value().map(plain).unwrap_or_default());
                    match n.as_str() {
                        "Reference" | "ki_reference" => self.fps[f].reference = v.clone(),
                        "Value" => self.fps[f].value = v.clone(),
                        "Sheetname" => self.fps[f].sheet = v.clone(),
                        _ => {}
                    }
                    self.fps[f].fields.push((n, v));
                    self.text_on_copper(c, k);
                }
                b"fp_text" => {
                    let kind = c.value().unwrap_or(b"");
                    let v = c.value().map(plain).unwrap_or_default();
                    match kind {
                        b"reference" => self.fps[f].reference = v,
                        b"value" => self.fps[f].value = v,
                        _ => {}
                    }
                    self.text_on_copper(c, k);
                }
                b"sheetname" => self.fps[f].sheet = c.value().map(plain).unwrap_or_default(),
                b"clearance" => self.fps[f].clr = c.nm(),
                b"solder_mask_margin" => self.fps[f].mask_margin = c.nm(),
                b"zone_connect" => self.fps[f].zone_connect = c.num().map(|x| x as u8),
                b"thermal_gap" => self.fps[f].thermal_gap = c.nm(),
                b"thermal_width" | b"thermal_bridge_width" => self.fps[f].thermal_width = c.nm(),
                b"attr" => {
                    while let Some(w) = c.value() {
                        if w == b"allow_soldermask_bridges" {
                            self.fps[f].may_bridge = true;
                        }
                    }
                }
                b"net_tie_pad_groups" => {
                    while let Some(w) = c.value() {
                        let g: Vec<String> = plain(w).split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect();
                        self.fps[f].ties.push(g);
                    }
                }
                b"pad" => self.read_pad(c, k),
                b"zone" => self.read_zone(c, k),
                _ if h.starts_with(b"fp_") => self.read_drawn(c, h, k),
                _ => {}
            }
        });
    }

    /// a text of a part, noted where it stands on copper and is seen
    fn text_on_copper(&mut self, c: &mut Cur, fp: u32) {
        let (mut at, mut on, mut id, mut hide) = (P::default(), 0, 0, false);
        c.each(|c, t| match t {
            Tok::Atom(b"hide") => hide = true,
            Tok::List(b"hide") => hide = c.yes(),
            Tok::List(b"at") => at = point(c),
            Tok::List(b"layer") => on = self.layer_list(c),
            Tok::List(b"uuid") | Tok::List(b"tstamp") => id = self.id_at(c),
            _ => {}
        });
        let cu = on & self.all_cu();
        if cu != 0 && !hide {
            let f = &self.fps[fp as usize];
            let q = turned(at, f.rot).plus(f.pos);
            self.unread.push((id, cu, q));
        }
    }

    fn read_pad(&mut self, c: &mut Cur, fp: u32) {
        let number = c.value().map(plain).unwrap_or_default();
        let ty = match c.value() {
            Some(b"thru_hole") => PadType::Through,
            Some(b"np_thru_hole") => PadType::Npth,
            Some(b"connect") => PadType::Connector,
            _ => PadType::Smd,
        };
        let mut base = PadShape { shape: shape_of(c.value().unwrap_or(b"rect")), chamfer: 0.2, ..Default::default() };
        let mut x = Pad { number, ty, shape: base.shape, size: (0, 0), rot: 0.0, drill: (0, 0), mask_margin: None, zone_connect: None, thermal_gap: None,
                          thermal_width: None, thermal_angle: None, property: String::new(), cut_unused: false, keep_ends: false, poured: None, plain: 0, function: String::new(),
                          open_sides: (None, None), paste: (0, 0.0), below_nothing: false, drilled: false };
        let (mut at, mut on, mut net, mut id, mut clr, mut slot) = (P::default(), 0u64, 0, 0, None, false);
        let mut layers_of: Vec<(Layers, PadShape)> = Vec::new();
        c.each(|c, t| {
            let Tok::List(h) = t else { return };
            match h {
                b"at" => {
                    at = point(c);
                    x.rot = c.num().unwrap_or(0.0);
                }
                b"layers" => on = self.layer_list(c),
                b"net" => net = self.net_of(c),
                b"uuid" | b"tstamp" => id = self.id_at(c),
                b"drill" => {
                    let mut got: Vec<i32> = Vec::new();
                    c.each(|c, t| match t {
                        Tok::Atom(b"oval") => slot = true,
                        Tok::Atom(w) => got.extend(to_nm(w)),
                        Tok::List(b"offset") => base.offset = point(c),
                        _ => {}
                    });
                    let w = got.first().copied().unwrap_or(0);
                    x.drill = (w, if slot { got.get(1).copied().unwrap_or(w) } else { w });
                    x.drilled = true;
                }
                b"solder_mask_margin" => x.mask_margin = c.nm(),
                b"solder_paste_margin" => x.paste.0 = c.nm().unwrap_or(0),
                b"solder_paste_margin_ratio" => x.paste.1 = c.num().unwrap_or(0.0),
                b"clearance" => {
                    clr = c.nm();
                    x.below_nothing = clr.is_some_and(|v| v < 0);
                }
                b"zone_connect" => x.zone_connect = c.num().map(|v| v as u8),
                b"thermal_gap" => x.thermal_gap = c.nm(),
                b"thermal_width" | b"thermal_bridge_width" => x.thermal_width = c.nm(),
                b"thermal_bridge_angle" => x.thermal_angle = c.num(),
                b"property" => x.property = c.value().map(plain).unwrap_or_default(),
                b"pinfunction" => x.function = c.value().map(plain).unwrap_or_default(),
                b"remove_unused_layers" | b"remove_unused_layer" => x.cut_unused = c.yes(),
                b"keep_end_layers" => x.keep_ends = c.yes(),
                b"zone_layer_connections" => x.poured = Some(self.layer_list(c)),
                b"tenting" => x.open_sides = sides(c),
                b"padstack" => c.each(|c, t| {
                    if let Tok::List(b"layer") = t {
                        let m = c.value().map_or(0, |n| self.layer_mask(n));
                        let mut s = PadShape { shape: base.shape, chamfer: 0.2, ..Default::default() };
                        c.each(|c, t| {
                            if let Tok::List(h) = t {
                                self.pad_shape_word(c, h, &mut s);
                            }
                        });
                        layers_of.push((m, s));
                    }
                }),
                _ => self.pad_shape_word(c, h, &mut base),
            }
        });
        let f = &self.fps[fp as usize];
        let at = if f.rot == 0.0 { at.plus(f.pos) } else { turned(at, f.rot).plus(f.pos) };
        x.size = base.size;
        let (v, plain) = self.pad_prims(&base, at, x.rot);
        x.plain = plain;
        let shape = self.put(v);
        let mut stack = NONE;
        if !layers_of.is_empty() {
            let mut rows = Vec::new();
            for (m, s) in &layers_of {
                let (v, _) = self.pad_prims(s, at, x.rot);
                let at = self.put(v);
                rows.push((*m, at));
            }
            self.stacks.push(rows);
            stack = self.stacks.len() as u32 - 1;
        }
        let hole = (x.drill.0 > 0 && matches!(x.ty, PadType::Through | PadType::Npth)).then(|| {
            let (w, h) = x.drill;
            let (r, half) = (w.min(h) / 2, (w.max(h) - w.min(h)) as f64 / 2.0);
            let (dx, dy) = if w > h { turn(half, 0.0, x.rot) } else { turn(0.0, half, x.rot) };
            let d = p(dx.round() as i32, dy.round() as i32);
            Hole { a: p(at.x - d.x, at.y - d.y), b: p(at.x + d.x, at.y + d.y), r, cu: self.all_cu() }
        });
        // (a plated pad has its copper on every layer, whichever it says it is on)
        let cu = on & self.all_cu();
        let cu = if cu != 0 && x.ty == PadType::Through && hole.is_some() { self.all_cu() } else { cu };
        self.pads.push(x);
        let of = self.pads.len() as u32 - 1;
        self.add(Item { kind: Kind::Pad, net, fp, id, cu, on, pos: at, shape, stack, hole, of, bx: Bx::NONE, own_clr: clr, bare: 0 });
    }

    fn pad_shape_word(&mut self, c: &mut Cur, h: &[u8], s: &mut PadShape) {
        match h {
            b"shape" => s.shape = shape_of(c.value().unwrap_or(b"rect")),
            b"size" => s.size = (c.nm().unwrap_or(0), c.nm().unwrap_or(0)),
            b"offset" => s.offset = point(c),
            b"rect_delta" => s.delta = (c.nm().unwrap_or(0), c.nm().unwrap_or(0)),
            b"roundrect_rratio" => s.rratio = c.num(),
            b"chamfer_ratio" => s.chamfer = c.num().unwrap_or(0.2),
            b"chamfer" => {
                while let Some(w) = c.value() {
                    s.corners |= match w {
                        b"top_left" => 1,
                        b"top_right" => 2,
                        b"bottom_right" => 4,
                        b"bottom_left" => 8,
                        _ => 0,
                    };
                }
            }
            b"options" => c.each(|c, t| {
                if let Tok::List(b"anchor") = t {
                    s.anchor_round = c.value() == Some(b"circle");
                }
            }),
            b"primitives" => c.each(|c, t| {
                if let Tok::List(h) = t {
                    if h.starts_with(b"gr_") {
                        let f = self.figure(c);
                        let v = self.chains(&h[3..], &f, |q| q);
                        if h == b"gr_arc" || h == b"gr_circle" && !f.fill {
                            s.round_parts.extend(v);
                        } else {
                            s.parts.extend(v);
                        }
                    }
                }
            }),
            _ => {}
        }
    }

    fn pad_prims(&mut self, s: &PadShape, at: P, rot: f64) -> (Vec<Prim>, u32) {
        let (w, h) = s.size;
        let (hx, hy) = (w as f64 / 2.0, h as f64 / 2.0);
        let put = |x: f64, y: f64| {
            let (x, y) = turn(x, y, rot);
            p(at.x + x.round() as i32, at.y + y.round() as i32)
        };
        // (the pad's copper may stand beside its hole)
        let (ox, oy) = (s.offset.x as f64, s.offset.y as f64);
        let put = |x: f64, y: f64| put(x + ox, y + oy);
        let mut out = Vec::new();
        let shape = if s.corners != 0 && matches!(s.shape, RECT | ROUNDRECT) { 9 } else { s.shape };
        match shape {
            CIRCLE => out.push(Prim::disc(put(0.0, 0.0), w / 2)),
            CUSTOM if s.anchor_round => out.push(Prim::disc(put(0.0, 0.0), w / 2)),
            OVAL => {
                let half = (hx - hy).abs();
                let (a, b) = if w > h { (put(-half, 0.0), put(half, 0.0)) } else { (put(0.0, -half), put(0.0, half)) };
                out.push(Prim::line(a, b, w.min(h) / 2));
            }
            TRAPEZOID => {
                let (tx, ty) = (s.delta.0 as f64 / 2.0, s.delta.1 as f64 / 2.0);
                let v = [put(-hx + ty, -hy - tx), put(hx - ty, -hy + tx), put(hx + ty, hy - tx), put(-hx - ty, hy + tx)];
                out.push(Prim::poly(&mut self.pool, &v, 0));
            }
            ROUNDRECT => {
                let r = (w.min(h) as f64 * s.rratio.unwrap_or(0.25).clamp(0.0, 0.5)).round();
                let (ix, iy) = (hx - r, hy - r);
                if ix <= 0.5 && iy <= 0.5 {
                    out.push(Prim::disc(put(0.0, 0.0), r as i32));
                } else if ix <= 0.5 || iy <= 0.5 {
                    let (ix, iy) = (if ix <= 0.5 { 0.0 } else { ix }, if iy <= 0.5 { 0.0 } else { iy });
                    out.push(Prim::line(put(-ix, -iy), put(ix, iy), r as i32));
                } else {
                    let v = [put(-ix, -iy), put(ix, -iy), put(ix, iy), put(-ix, iy)];
                    out.push(Prim::poly(&mut self.pool, &v, r as i32));
                }
            }
            9 => {
                // some corners cut, the others rounded
                let short = w.min(h) as f64;
                let (cut, r) = (s.chamfer.max(0.0) * short, short * s.rratio.unwrap_or(if s.shape == RECT { 0.0 } else { 0.25 }).clamp(0.0, 0.5));
                let mut v: Vec<(f64, f64)> = Vec::new();
                for (k, (sx, sy)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].into_iter().enumerate() {
                    let (cx, cy) = (sx * hx, sy * hy);
                    // along the side that comes in, and along the one that goes out
                    let (ix, iy, gx, gy) = match k {
                        0 => (0.0, 1.0, 1.0, 0.0),
                        1 => (-1.0, 0.0, 0.0, 1.0),
                        2 => (0.0, -1.0, -1.0, 0.0),
                        _ => (1.0, 0.0, 0.0, -1.0),
                    };
                    if s.corners & 1 << k != 0 {
                        v.push((cx + ix * cut, cy + iy * cut));
                        v.push((cx + gx * cut, cy + gy * cut));
                    } else if r > 0.5 {
                        let (ax, ay) = (cx - sx * r, cy - sy * r);
                        let t0 = (cy + iy * r - ay).atan2(cx + ix * r - ax);
                        let n = ((std::f64::consts::FRAC_PI_2 / (2.0 * (1.0 - (ROUND / r).min(1.0)).acos())).ceil() as usize).clamp(2, 64);
                        for j in 0..=n {
                            let a = t0 + std::f64::consts::FRAC_PI_2 * j as f64 / n as f64;
                            v.push((ax + r * a.cos(), ay + r * a.sin()));
                        }
                    } else {
                        v.push((cx, cy));
                    }
                }
                let mut q: Vec<P> = Vec::new();
                for (x, y) in v {
                    let z = put(x, y);
                    if q.last() != Some(&z) {
                        q.push(z);
                    }
                }
                while q.len() > 1 && q[0] == q[q.len() - 1] {
                    q.pop();
                }
                out.push(Prim::poly(&mut self.pool, &q, 0));
            }
            _ => {
                let v = [put(-hx, -hy), put(hx, -hy), put(hx, hy), put(-hx, hy)];
                out.push(Prim::poly(&mut self.pool, &v, 0));
            }
        }
        let mut plain = out.len() as u32;
        if s.shape == CUSTOM {
            let placed = |l: &[(Vec<P>, i32, bool)]| -> Vec<(Vec<P>, i32, bool)> {
                l.iter().map(|(v, hw, fill)| (v.iter().map(|q| put(q.x as f64, q.y as f64)).collect(), *hw, *fill)).collect()
            };
            let (flat, round) = (placed(&s.parts), placed(&s.round_parts));
            out.extend(self.prims_of(flat));
            plain = out.len() as u32;
            out.extend(self.prims_of(round));
        }
        (out, plain)
    }

    fn read_zone(&mut self, c: &mut Cur, fp: u32) {
        let mut z = Zone { id: 0, fp, net: 0, name: String::new(), on: 0, priority: 0, clr: 0, min_width: 250_000, connect: 1, thermal_gap: 500_000, thermal_width: 500_000,
                           teardrop: false, hatched: false, filled: true, rings: Vec::new(), keepout: None };
        let k = self.zones.len() as u32;
        let all = self.all_cu();
        c.each(|c, t| {
            let Tok::List(h) = t else { return };
            match h {
                b"net" => z.net = self.net_of(c),
                b"net_name" => {
                    if let Some(raw) = c.value() {
                        if z.net == 0 && !raw.is_empty() {
                            z.net = self.net_named(raw);
                        }
                    }
                }
                b"layer" | b"layers" => z.on = self.layer_list(c),
                b"uuid" | b"tstamp" => z.id = self.id_at(c),
                b"name" => z.name = c.value().map(plain).unwrap_or_default(),
                b"priority" => z.priority = c.num().unwrap_or(0.0) as i64,
                b"attr" => c.each(|_, t| {
                    if let Tok::List(b"teardrop") = t {
                        z.teardrop = true;
                    }
                }),
                b"connect_pads" => c.each(|c, t| match t {
                    Tok::Atom(b"no") => z.connect = 0,
                    Tok::Atom(b"yes") => z.connect = 2,
                    Tok::Atom(b"thru_hole_only") => z.connect = 3,
                    Tok::List(b"clearance") => z.clr = c.nm().unwrap_or(0),
                    _ => {}
                }),
                b"min_thickness" => z.min_width = c.nm().unwrap_or(0),
                b"fill" => {
                    z.filled = false;
                    c.each(|c, t| match t {
                        Tok::Atom(b"yes") => z.filled = true,
                        Tok::List(b"mode") => z.hatched = c.value() == Some(b"hatch"),
                        Tok::List(b"thermal_gap") => z.thermal_gap = c.nm().unwrap_or(0),
                        Tok::List(b"thermal_bridge_width") => z.thermal_width = c.nm().unwrap_or(0),
                        _ => {}
                    });
                }
                b"keepout" => {
                    let mut q = Keepout::default();
                    c.each(|c, t| {
                        let Tok::List(h) = t else { return };
                        let no = c.value() == Some(b"not_allowed");
                        match h {
                            b"tracks" => q.tracks = no,
                            b"vias" => q.vias = no,
                            b"pads" => q.pads = no,
                            b"copperpour" => q.pour = no,
                            b"footprints" => q.parts = no,
                            _ => {}
                        }
                    });
                    z.keepout = Some(q);
                }
                b"polygon" => c.each(|c, t| {
                    if let Tok::List(b"pts") = t {
                        let mut v = Vec::new();
                        points(c, &mut v);
                        while v.len() > 1 && v[0] == v[v.len() - 1] {
                            v.pop();
                        }
                        if v.len() > 2 {
                            z.rings.push(v);
                        }
                    }
                }),
                b"filled_polygon" => {
                    let (mut ring, mut on) = (Vec::new(), 0);
                    c.each(|c, t| match t {
                        Tok::List(b"layer") => on = self.layer_list(c) & all,
                        Tok::List(b"pts") => points(c, &mut ring),
                        _ => {}
                    });
                    if on == 0 {
                        on = z.on & all;
                    }
                    while ring.len() > 1 && ring[0] == ring[ring.len() - 1] {
                        ring.pop();
                    }
                    if ring.len() > 2 && on != 0 {
                        let mut bx = Bx::NONE;
                        for &q in &ring {
                            bx.add(q);
                        }
                        self.fills.push(Fill { zone: k, layer: on.trailing_zeros() as u8, ring, bx });
                    }
                }
                _ => {}
            }
        });
        self.zones.push(z);
    }

    /// what only the whole file tells: what pads take from their parts
    fn settle(&mut self) {
        for it in &mut self.items {
            // (an own clearance of 0 is none, and hides its part's)
            it.own_clr = it.own_clr.or(if it.kind == Kind::Pad { self.fps[it.fp as usize].clr } else { None }).filter(|&v| v > 0);
            if it.kind == Kind::Pad {
                let f = &self.fps[it.fp as usize];
                let x = &mut self.pads[it.of as usize];
                x.mask_margin = x.mask_margin.or(f.mask_margin);
                x.zone_connect = x.zone_connect.or(f.zone_connect);
                x.thermal_gap = x.thermal_gap.or(f.thermal_gap);
                x.thermal_width = x.thermal_width.or(f.thermal_width);
                // a hole with no ring is no copper
                if x.ty == PadType::Npth && x.drill.0 >= x.size.0 && x.drill.1 >= x.size.1 && x.shape != CUSTOM {
                    it.cu = 0;
                }
            }
        }
        self.leave_out_rings();
    }

    /// The pieces RINGS [(a pour's uuid, or its net's name, the layer's, its corners)] in place of the fills; but for those of no pour of
    /// the board: KiCad makes its teardrops as it fills
    pub fn refill(&mut self, rings: Vec<(&str, &str, Vec<P>)>) {
        let named: FxHashMap<&str, u32> = self.zones.iter().enumerate().filter(|(_, z)| z.keepout.is_none()).map(|(k, z)| (self.uuid(z.id), k as u32)).collect();
        let (mut new, mut guessed) = (Vec::with_capacity(rings.len()), false);
        for (of, layer, ring) in rings {
            // (a zone may open the mask too)
            let Some(l) = self.copper.iter().position(|c| c == layer) else { continue };
            let zone = match named.get(of) {
                Some(&k) => k,
                None => {
                    let mine = |z: &Zone| z.keepout.is_none() && z.on >> l & 1 == 1 && self.nets[z.net as usize] == of;
                    let within = |z: &Zone| z.rings.first().is_some_and(|r| ring.iter().take(8).any(|&q| in_ring(q, r)));
                    let Some(k) = self.zones.iter().position(|z| mine(z) && within(z)).or_else(|| self.zones.iter().position(mine)) else { continue };
                    guessed = true;
                    k as u32
                }
            };
            let mut bx = Bx::NONE;
            ring.iter().for_each(|&q| bx.add(q));
            new.push(Fill { zone, layer: l as u8, ring, bx });
        }
        (self.fills, self.nameless) = (new, guessed);
        self.join_cut_pads();
    }

    /// What the file says of the layers on which pours join a pad without its unused rings is of the fills it came with: it is joined where
    /// a pour of its net reaches the ring it would have there, as KiCad writes it
    fn join_cut_pads(&mut self) {
        for (k, stack) in std::mem::take(&mut self.cut) {
            (self.items[k as usize].stack, self.items[k as usize].bare) = (stack, 0);
        }
        let mut of: FxHashMap<u32, Vec<(u32, Ring)>> = FxHashMap::default();
        let cut: Vec<usize> = (0..self.items.len()).filter(|&k| self.items[k].kind == Kind::Pad && self.pads[self.items[k].of as usize].cut_unused).collect();
        for &k in &cut {
            of.entry(self.items[k].net).or_default();
        }
        for (k, f) in self.fills.iter().enumerate() {
            if let Some(its) = of.get_mut(&self.zones[f.zone as usize].net) {
                its.push((k as u32, Ring::of(&f.ring, f.bx)));
            }
        }
        for k in cut {
            let i = &self.items[k];
            let whole = &self.prims[i.shape.0 as usize..(i.shape.0 + i.shape.1) as usize];
            let mut on: Layers = 0;
            for (f, ring) in if i.net == 0 { &[][..] } else { &of[&i.net] } {
                let f = &self.fills[*f as usize];
                if i.cu >> f.layer & 1 == 1 && f.bx.meets(&i.bx) && whole.iter().any(|s| ring.meets(&f.ring, &self.pool, s)) {
                    on |= 1 << f.layer;
                }
            }
            self.pads[i.of as usize].poured = Some(on);
        }
        self.leave_out_rings();
    }

    /// Pads and vias whose unused rings are left out: on a layer nothing joins them there is the hole alone
    fn leave_out_rings(&mut self) {
        let mut of: FxHashMap<u32, Vec<u32>> = FxHashMap::default();
        for (k, i) in self.items.iter().enumerate() {
            if i.net != 0 && i.cu != 0 && i.kind != Kind::Drawn {
                of.entry(i.net).or_default().push(k as u32);
            }
        }
        for k in 0..self.items.len() {
            let i = &self.items[k];
            let (ends, poured) = match i.kind {
                Kind::Via if self.vias[i.of as usize].cut_unused => (self.vias[i.of as usize].keep_ends, self.vias[i.of as usize].poured),
                Kind::Pad if self.pads[i.of as usize].cut_unused && i.hole.is_some() => (self.pads[i.of as usize].keep_ends, self.pads[i.of as usize].poured),
                _ => continue,
            };
            let mut ring = poured.unwrap_or(0) & i.cu;
            if ends {
                ring |= i.cu & (i.cu & i.cu.wrapping_neg() | 1 << (63 - i.cu.leading_zeros()));
            }
            // (what is joined to it, by its hole or on a layer where the ring stays, keeps the ring wherever it has copper itself, but
            // for another such pad and a pad of the same part)
            let (stays, hole) = (ring, [i.hole.unwrap().prim()]);
            for &o in of.get(&i.net).map_or(&[][..], |v| v) {
                let q = &self.items[o as usize];
                let none = match q.kind {
                    Kind::Pad => self.pads[q.of as usize].cut_unused || i.kind == Kind::Pad && q.fp == i.fp,
                    Kind::Via => self.vias[q.of as usize].cut_unused,
                    _ => false,
                };
                if o as usize != k && !none && q.cu & i.cu & !ring != 0 && q.bx.meets(&i.bx)
                    && super::checks::layers(q.cu & i.cu).any(|l| super::checks::touch(&self.pool, if stays >> l & 1 == 1 { self.shape_on(i, l) } else { &hole[..] }, self.shape_on(q, l))) {
                    ring |= q.cu & i.cu;
                }
            }
            if ring == i.cu {
                continue;
            }
            let (cu, hole) = (i.cu, i.hole.unwrap().prim());
            let mut rows: Vec<(Layers, (u32, u32))> = Vec::new();
            for l in 0..self.copper.len() as u8 {
                if cu >> l & 1 == 1 && ring >> l & 1 == 0 {
                    continue;
                }
                if cu >> l & 1 == 1 && i.stack != NONE {
                    if let Some(r) = self.stacks[i.stack as usize].iter().find(|(m, _)| m >> l & 1 == 1) {
                        rows.push((1 << l, r.1));
                    }
                }
            }
            let at = self.put(vec![hole]);
            rows.push((cu & !ring, at));
            self.stacks.push(rows);
            let n = self.stacks.len() as u32 - 1;
            self.cut.push((k as u32, self.items[k].stack));
            self.items[k].stack = n;
            self.items[k].bare = cu & !ring;
        }
    }

    /// a pad's shape with its ring, also where that is left out
    pub fn whole_on(&self, it: &Item, layer: u8) -> &[Prim] {
        if it.bare >> layer & 1 == 1 { &self.prims[it.shape.0 as usize..(it.shape.0 + it.shape.1) as usize] } else { self.shape_on(it, layer) }
    }

    pub fn shape_on(&self, it: &Item, layer: u8) -> &[Prim] {
        let (o, n) = if it.stack == NONE {
            it.shape
        } else {
            self.stacks[it.stack as usize].iter().find(|(m, _)| m >> layer & 1 == 1).map_or(it.shape, |s| s.1)
        };
        &self.prims[o as usize..(o + n) as usize]
    }

    pub fn line_shape(&self, l: &Line) -> &[Prim] {
        &self.prims[l.shape.0 as usize..(l.shape.0 + l.shape.1) as usize]
    }
}

/// the two sides of a `(tenting ..)` in either of its spellings
fn sides(c: &mut Cur) -> (Option<bool>, Option<bool>) {
    let mut s = (None, None);
    c.each(|c, t| match t {
        Tok::Atom(b"front") => s.0 = Some(true),
        Tok::Atom(b"back") => s.1 = Some(true),
        Tok::Atom(b"none") => s = (Some(false), Some(false)),
        Tok::List(b"front") => s.0 = c.value().map(|w| w == b"yes"),
        Tok::List(b"back") => s.1 = c.value().map(|w| w == b"yes"),
        _ => {}
    });
    s
}

/// does a TEXT hold such a NAME
fn find(text: &[u8], name: &[u8]) -> bool {
    text.windows(name.len()).any(|w| w == name)
}
