//! Our own design rule checks: what `kicad-cli pcb drc` says of a board, from its file alone.

mod asked;
mod board;
mod checks;
mod expr;
mod geom;
mod index;
mod links;
mod pairs;
mod rules;
mod sexpr;
mod spokes;

use board::*;
use checks::*;
use links::*;
use geom::{p, P};
use numpy::PyReadonlyArray2;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use rules::*;
use std::time::Instant;

/// A board read from its file, and what is asked of it
#[pyclass(unsendable)]
pub struct BoardCheck {
    b: Board,
    read_s: f64,
}

fn number(d: &Bound<'_, PyDict>, k: &str) -> PyResult<Option<f64>> {
    match d.get_item(k)? {
        Some(v) if !v.is_none() => Ok(v.extract::<f64>().ok().map(|v| (v * 1e6).round())),
        _ => Ok(None),
    }
}

#[pymethods]
impl BoardCheck {
    /// TEXT: the bytes of a .kicad_pcb
    #[new]
    #[pyo3(signature = (text, laid=None))]
    fn new(py: Python<'_>, text: &[u8], laid: Option<&[u8]>) -> PyResult<Self> {
        let t = Instant::now();
        let b = py.detach(|| Board::read(text.to_vec(), laid)).map_err(pyo3::exceptions::PyValueError::new_err)?;
        Ok(BoardCheck { b, read_s: t.elapsed().as_secs_f64() })
    }

    /// the nets' names, the first one that of no net
    fn nets(&self) -> Vec<String> {
        self.b.nets.clone()
    }

    fn counts(&self) -> Vec<(String, usize)> {
        let b = &self.b;
        vec![
            ("items".into(), b.items.len()),
            ("tracks".into(), b.tracks.len()),
            ("vias".into(), b.vias.len()),
            ("pads".into(), b.pads.len()),
            ("zones".into(), b.zones.len()),
            ("pours".into(), b.zones.iter().filter(|z| z.keepout.is_none()).count()),
            ("fills".into(), b.fills.len()),
            ("fill_points".into(), b.fills.iter().map(|f| f.ring.len()).sum()),
            ("unread_copper".into(), b.unread.len()),
        ]
    }

    /// The track, via, pad or drawing of this UUID as a row's items have it, or None
    fn item<'py>(&self, py: Python<'py>, uuid: &str) -> PyResult<Option<Bound<'py, PyDict>>> {
        let k = self.b.items.iter().position(|i| self.b.uuid(i.id) == uuid);
        k.map(|k| item(py, &self.b, &Who::Item(k as u32))).transpose()
    }

    /// The links the board still lacks, the shortest that make each net one: [(the net's name, (x, y, its layer or None, pad / via / track / zone),
    /// the other end)], mm
    fn links(&mut self, py: Python<'_>) -> Vec<(String, End, End)> {
        let b = &mut self.b;
        let (open, taken) = py.detach(move || {
            // (no rule asks for anything: what touches is all that counts)
            let mut r = Rules::default();
            r.classes.push(Class::default());
            r.class_of = vec![0; b.nets.len()];
            r.settle(b);
            settled(b, &r, false, |c| {
                let mut j = Joined::of(c.b, &std::mem::take(&mut c.met));
                c.open(&mut j)
            })
        });
        let b = &self.b;
        let end = |w: Who, at: P| -> End {
            let (layer, kind) = match w {
                Who::Zone(_, l) => (Some(l), "zone"),
                Who::Item(k) => {
                    let i = &b.items[k as usize];
                    (if i.hole.is_some() { None } else { Some(i.cu.trailing_zeros() as u8) }, match i.kind { Kind::Via => "via", Kind::Pad => "pad", _ => "track" })
                }
                _ => (None, "track"),
            };
            (at.x as f64 / 1e6, at.y as f64 / 1e6, layer.map(|l| b.copper[l as usize].clone()), kind)
        };
        let net = |w: Who| match w {
            Who::Zone(z, _) => b.zones[z as usize].net,
            Who::Item(k) => b.items[k as usize].net,
            _ => 0,
        };
        let out = open.iter().map(|&[x, y]| (b.nets[net(x.0) as usize].clone(), end(x.0, x.1), end(y.0, y.1))).collect();
        for (k, was, _) in taken {
            self.b.items[k as usize].net = was;
        }
        out
    }

    /// The pieces of the pours in place of what the file has: [(a pour's uuid, or its net's name, a layer, the corners (mm))]
    fn fill(&mut self, pieces: Vec<(String, String, PyReadonlyArray2<'_, f64>)>) {
        let nm = |v: f64| (v * 1e6).round() as i32;
        let rings = pieces.iter().map(|(of, layer, r)| (of.as_str(), layer.as_str(), r.as_array().rows().into_iter().map(|q| p(nm(q[0]), nm(q[1]))).collect())).collect();
        self.b.refill(rings);
    }

    /// What is wrong with the board under these rules. MINS: Board Setup's least values (mm); CLASSES: the net classes as
    /// [{name, of, clearance, ..}], CLASS_OF: each net's place among them, by `nets()`; DRU: the text of the board's own rules;
    /// SEVERITIES: {kind: severity}, what it does not name an error. FLOORS: what the asker holds things to whatever those say (`Floors`, mm). AS_WRITTEN: each thing has the net the file gives it; without it copper
    /// that lies on another net's takes that one's, as KiCad has it once it has read a board.
    /// Beside KiCad's keys a row has `at` and `layer`, where it is of a distance or a size `asked` and `found` (mm), and `by`, (what asks for it,
    /// its name, how grave it says itself it is), of a hole and copper `hole`, which of the two items has it; each of its items `kind` and `net`, the name as the file has it
    #[pyo3(signature = (mins, classes, class_of, dru, severities, as_written=false, floors=None))]
    #[allow(clippy::too_many_arguments)]
    fn check<'py>(&mut self, py: Python<'py>, mins: &Bound<'py, PyDict>, classes: &Bound<'py, PyList>, class_of: Vec<u16>, dru: &str, severities: std::collections::HashMap<String, String>, as_written: bool, floors: Option<std::collections::HashMap<String, f64>>)
                  -> PyResult<Bound<'py, PyDict>> {
        let mut r = Rules::default();
        let m = |k: &str| -> PyResult<f64> { Ok(number(mins, k)?.unwrap_or(0.0)) };
        r.mins = Mins {
            clearance: m("min_clearance")?,
            track: m("min_track_width")?,
            via: m("min_via_diameter")?,
            hole: m("min_through_hole_diameter")?,
            ring: m("min_via_annular_width")?,
            hole_to_hole: m("min_hole_to_hole")?,
            hole_clearance: m("min_hole_clearance")?,
            edge: m("min_copper_edge_clearance")?,
            micro_via: m("min_microvia_diameter")?,
            micro_hole: m("min_microvia_drill")?,
            via_on_front: m("via_on_front")?,
            spokes: m("min_resolved_spokes")? * 1e-6,
            silk: m("min_silk_clearance")?,
            mask_to_copper: m("solder_mask_to_copper_clearance")?,
        };
        for c in classes.iter() {
            let d = c.cast::<PyDict>()?;
            let name: String = d.get_item("name")?.map_or(Ok(String::new()), |v| v.extract())?;
            let of: Vec<String> = d.get_item("of")?.map_or(Ok(vec![name.clone()]), |v| v.extract())?;
            let source = |k: &str| d.get_item(k)?.map_or(Ok(name.clone()), |v| v.extract());
            r.classes.push(Class {
                clearance_of: source("clearance_of")?,
                pair_gap_of: source("pair_gap_of")?,
                name,
                of,
                clearance: number(d, "clearance")?,
                micro_via: number(d, "microvia_diameter")?,
                pair_gap: number(d, "diff_pair_gap")?,
            });
        }
        if r.classes.is_empty() {
            let name = || "Default".to_string();
            r.classes.push(Class { name: name(), of: vec![name()], clearance_of: name(), pair_gap_of: name(), ..Default::default() });
        }
        let own = |k: &str| floors.as_ref().and_then(|f| f.get(k)).map_or(0.0, |v| (v * 1e6).round());
        r.floors = Floors {
            track: own("track"),
            via: own("via"),
            through: own("through"),
            hole: own("hole"),
            ring: own("ring"),
            bare: own("bare"),
            bare_track: own("bare_track"),
            bare_via: own("bare_via"),
            peg: own("peg"),
            apart: own("apart"),
            apart_ruled: own("apart_ruled"),
            every_hole: own("every_hole") > 0.0,
            one_net: floors.as_ref().and_then(|f| f.get("one_net")).map(|v| v * 1e6),
        };
        r.class_of = class_of;
        r.severities = severities.into_iter().collect();
        r.read_rules(&self.b, dru);
        r.settle(&self.b);
        let t0 = Instant::now();
        let mut times: Vec<(&'static str, f64)> = vec![("read", self.read_s)];
        let b = &mut self.b;
        let (found, open, taken, r) = py.detach(move || {
            let ((found, open), taken) = settled(b, &r, as_written, |c| {
                c.edges();
                c.outline();
                c.pads();
                c.numbers();
                c.sizes();
                c.pair_gaps();
                c.forbidden();
                c.bridges();
                let met = std::mem::take(&mut c.met);
                // (an end that lies on another net's copper is no loose end)
                let any: Vec<(u32, u32)> = met.iter().chain(&c.across).copied().collect();
                c.loose(&Joined::of(c.b, &any));
                if r.severity("track_not_centered_on_via") != "ignore" {
                    c.beside_middle();
                }
                let mut j = Joined::of(c.b, &met);
                c.spokes(&j);
                c.asked(&j);
                let open = c.open(&mut j);
                let open: Vec<Found> = open.into_iter().map(|[x, y]| Found { kind: "unconnected_items", words: "Missing connection between items".into(), who: vec![x.0, y.0], at: x.1, layer: 0, severity: None, ours: None, asked: None, hole: None, from: From::Nothing }).collect();
                (std::mem::take(&mut c.out), open)
            });
            (found, open, taken, r)
        });
        times.push(("check", t0.elapsed().as_secs_f64()));
        let b = &self.b;
        let d = PyDict::new(py);
        let list = |v: &[Found], ours: bool| -> PyResult<Bound<'py, PyList>> {
            let out = PyList::empty(py);
            for f in v.iter().filter(|f| f.ours.is_some() == ours) {
                let severity = f.severity.clone().unwrap_or_else(|| r.severity(f.kind).to_string());
                // (who has floors of his own may hold to them what a rule says to ignore)
                if severity == "ignore" && !r.floors.every_hole {
                    continue;
                }
                let e = PyDict::new(py);
                e.set_item("type", f.kind)?;
                e.set_item("severity", severity)?;
                match f.ours {
                    None => e.set_item("description", &f.words)?,
                    Some(why) => {
                        e.set_item("description", format!("{}; {why}", f.words))?;
                        e.set_item("ours", true)?;
                    }
                }
                let items = PyList::empty(py);
                for w in &f.who {
                    items.append(item(py, b, w)?)?;
                }
                e.set_item("items", items)?;
                e.set_item("at", (f.at.x as f64 / 1e6, f.at.y as f64 / 1e6))?;
                e.set_item("layer", b.copper.get(f.layer as usize))?;
                if let Some((asked, found)) = f.asked {
                    e.set_item("asked", asked / 1e6)?;
                    e.set_item("found", found / 1e6)?;
                }
                if let Some(k) = f.hole {
                    e.set_item("hole", k)?;
                }
                e.set_item("by", r.asker(f.from))?;
                out.append(e)?;
            }
            Ok(out)
        };
        d.set_item("violations", list(&found, false)?)?;
        d.set_item("unconnected_items", list(&open, false)?)?;
        // (what KiCad does not say, and is so all the same)
        d.set_item("ours", list(&found, true)?)?;
        d.set_item("taken", taken.iter().map(|&(k, was, is)| (b.uuid(b.items[k as usize].id).to_string(), b.nets[was as usize].clone(), b.nets[is as usize].clone())).collect::<Vec<_>>())?;
        d.set_item("unread_rules", r.unread.clone())?;
        d.set_item("seconds", times)?;
        // (the board is again as it was read: the next check takes the same nets anew)
        for (k, was, _) in taken {
            self.b.items[k as usize].net = was;
        }
        Ok(d)
    }
}

/// one end of a link: x, y, its layer, what it is
type End = (f64, f64, Option<String>, &'static str);

/// THEN with what touches what on the board, once copper that takes another net from what it lies on has it: (what it gives, [(thing, its
/// net in the file, the one it took)])
fn settled<T>(b: &mut Board, r: &Rules, as_written: bool, then: impl FnOnce(&mut Checks) -> T) -> (T, Vec<(u32, u32, u32)>) {
    let mut changed: Vec<(u32, u32, u32)> = Vec::new();
    loop {
        let mut c = Checks::new(b, r);
        c.pairs();
        c.pours();
        c.pours_met();
        // (two things whose nets are fixed are joined by nothing, however they lie)
        let items = b.items.len() as u32;
        c.across.retain(|&(i, j)| may_change(b, &b.items[i as usize]) || j < items && may_change(b, &b.items[j as usize]));
        let new = if changed.is_empty() && !as_written { taken(b, &c.met, &c.across) } else { Vec::new() };
        if new.is_empty() {
            return (then(&mut c), changed);
        }
        drop(c);
        for (k, net) in new {
            changed.push((k, b.items[k as usize].net, net));
            b.items[k as usize].net = net;
        }
    }
}

/// One thing of the board as KiCad's report has it
fn item<'py>(py: Python<'py>, b: &Board, w: &Who) -> PyResult<Bound<'py, PyDict>> {
    let (id, words, at) = named(b, w);
    let (i, pos) = (PyDict::new(py), PyDict::new(py));
    // (what has none of its own in the file is known by where it lies: a track's two ends, the box round what is drawn, mm, a pad's number)
    if let (true, Who::Item(k)) = (id.len() != 36, *w) {
        let it = &b.items[k as usize];
        let mm = |v: [i32; 4]| v.map(|v| v as f64 / 1e6).to_vec();
        i.set_item("layer", b.copper.get(it.cu.trailing_zeros() as usize))?;
        match it.kind {
            Kind::Track | Kind::Arc => {
                let t = &b.tracks[it.of as usize];
                i.set_item("ends", mm([t.a.x, t.a.y, t.b.x, t.b.y]))?;
            }
            Kind::Drawn => i.set_item("ends", mm([it.bx.x0, it.bx.y0, it.bx.x1, it.bx.y1]))?,
            Kind::Pad => i.set_item("number", &b.pads[it.of as usize].number)?,
            Kind::Via => {}
        }
    }
    i.set_item("uuid", id)?;
    i.set_item("description", words)?;
    pos.set_item("x", at.x as f64 / 1e6)?;
    pos.set_item("y", at.y as f64 / 1e6)?;
    i.set_item("pos", pos)?;
    let (kind, net) = match *w {
        Who::Item(k) => {
            let i = &b.items[k as usize];
            (["track", "arc", "via", "pad", "drawn"][[Kind::Track, Kind::Arc, Kind::Via, Kind::Pad, Kind::Drawn].iter().position(|&q| q == i.kind).unwrap()], i.net)
        }
        Who::Zone(k, _) => ("zone", b.zones[k as usize].net),
        Who::Line(k) => (if b.lines[k as usize].on >> EDGE & 1 == 1 { "line" } else { "margin" }, 0),
        Who::Part(_) => ("part", 0),
        Who::Board => ("board", 0),
    };
    i.set_item("kind", kind)?;
    i.set_item("net", b.nets.get(net as usize))?;
    Ok(i)
}

fn span(b: &Board, cu: Layers) -> String {
    let (f, l) = (cu.trailing_zeros() as usize, 63 - cu.leading_zeros() as usize);
    format!("{} - {}", b.layer_name(f as u32), b.layer_name(l as u32))
}

/// a net's name as KiCad's report writes it beside a thing: the signs the file has words for (in the words of a short it leaves the name as the file has it)
fn spelled(name: &str) -> String {
    if !name.contains('{') {
        return name.into();
    }
    let signs = [("slash", "/"), ("backslash", "\\"), ("lt", "<"), ("gt", ">"), ("colon", ":"), ("dblquote", "\""), ("quote", "'"), ("space", " "), ("tab", "\t"), ("return", "\n"), ("brace", "{"),
                 ("bar", "|"), ("comma", ","), ("dollar", "$")];
    let (mut out, mut rest) = (String::with_capacity(name.len()), name);
    while let Some(k) = rest.find('{') {
        out.push_str(&rest[..k]);
        rest = &rest[k..];
        match signs.iter().find(|(w, _)| rest[1..].strip_prefix(w).is_some_and(|r| r.starts_with('}'))) {
            Some((w, sign)) => {
                out.push_str(sign);
                rest = &rest[w.len() + 2..];
            }
            None => {
                out.push('{');
                rest = &rest[1..];
            }
        }
    }
    out + rest
}

/// a thing as KiCad's report names it: its uuid, its words, where it stands
fn named(b: &Board, w: &Who) -> (String, String, geom::P) {
    let net = |n: u32| if n == 0 { "<no net>".to_string() } else { spelled(&b.nets[n as usize]) };
    match *w {
        Who::Item(k) => {
            let i = &b.items[k as usize];
            let id = b.uuid(i.id).to_string();
            let on = || match i.cu {
                0 if i.on >> F_MASK & 1 == 1 => b.layer_name(F_MASK),
                0 if i.on >> B_MASK & 1 == 1 => b.layer_name(B_MASK),
                0 => b.layer_name(0),
                m => b.layer_name(m.trailing_zeros()),
            };
            let words = match i.kind {
                Kind::Track | Kind::Arc => {
                    let t = &b.tracks[i.of as usize];
                    let len: f64 = b.shape_on(i, 0).iter().map(|s| s.a.to(s.b)).sum();
                    format!("Track {}[{}] on {}, length {:.4} mm", if i.kind == Kind::Arc { "(arc) " } else { "" }, net(i.net), b.layer_name(t.layer as u32), len * 1e-6)
                }
                Kind::Via => {
                    let v = &b.vias[i.of as usize];
                    let what = match v.ty {
                        ViaType::Through => "Via",
                        ViaType::Blind => "Blind via",
                        ViaType::Buried => "Buried via",
                        ViaType::Micro => "Micro via",
                    };
                    format!("{what} [{}] on {}", net(i.net), span(b, i.cu))
                }
                Kind::Pad => {
                    let p = &b.pads[i.of as usize];
                    let of = &b.fps[i.fp as usize].reference;
                    let (what, name) = (if p.ty == PadType::Npth { "NPTH pad" } else if i.hole.is_some() { "PTH pad" } else { "Pad" },
                                        if p.number.is_empty() { String::new() } else { format!(" {}", p.number) });
                    if p.ty == PadType::Npth {
                        format!("{what}{name} of {of}")
                    } else if i.hole.is_some() {
                        format!("{what}{name} [{}] of {of}", net(i.net))
                    } else {
                        format!("{what}{name} [{}] of {of} on {}", net(i.net), on())
                    }
                }
                Kind::Drawn => {
                    let what = match b.drawn[i.of as usize].what {
                        "line" => "Segment",
                        "arc" => "Arc",
                        "circle" => "Circle",
                        "rect" => "Rectangle",
                        "poly" => "Polygon",
                        _ => "Bezier Curve",
                    };
                    let of = if i.fp == NONE { String::new() } else { format!(" of {}", b.fps[i.fp as usize].reference) };
                    format!("{what} [{}]{of} on {}", net(i.net), on())
                }
            };
            (id, words, i.pos)
        }
        Who::Zone(k, l) => {
            let z = &b.zones[k as usize];
            let name = if z.name.is_empty() { String::new() } else { format!(" '{}'", z.name) };
            let pos = z.rings.first().map_or(geom::P::default(), |r| r[0]);
            let words = if z.teardrop { format!("Teardrop [{}] on {}", net(z.net), b.layer_name(l as u32)) } else { format!("Zone{name} [{}] on {}, priority {}", net(z.net), b.layer_name(l as u32), z.priority) };
            (b.uuid(z.id).to_string(), words, pos)
        }
        Who::Board => (String::new(), "PCB".into(), geom::P::default()),
        Who::Part(k) => {
            let f = &b.fps[k as usize];
            (b.uuid(f.id).to_string(), format!("Footprint {}", f.reference), f.pos)
        }
        Who::Line(k) => {
            let l = &b.lines[k as usize];
            let what = match l.what {
                "line" => "Segment",
                "arc" => "Arc",
                "circle" => "Circle",
                "rect" => "Rectangle",
                "poly" => "Polygon",
                _ => "Bezier Curve",
            };
            let on = b.layer_name([EDGE, MARGIN, F_MASK].into_iter().find(|k| l.on >> k & 1 == 1).unwrap_or(B_MASK));
            let of = if l.fp == NONE { String::new() } else { format!(" of {}", b.fps[l.fp as usize].reference) };
            (b.uuid(l.id).to_string(), format!("{what}{of} on {on}"), l.pos)
        }
    }
}
