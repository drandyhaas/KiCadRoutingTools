"""Our own fill of a board's pours: what KiCad's fill of them gives, in a fraction of a second and without KiCad.

`fill_board` takes a board file and gives the islands of every pour and the board written with them; `fields` the same with the
pieces of some nets' pours that go, for they hang on no pad; `fill` takes a board already read. All hand it to the compiled
`grid_router.fill_pours`, which fills every pour in the order of their priority, each beside the fill of the higher ones, and takes
out the pieces that hang on no pad. Whoever wants a board filled asks `kicad_exact_fill`: there stands what is done where a board
holds something that is not read here (`unread`).

What a pour keeps clear of, and by how much, how its pads are joined and which pieces stay was measured on KiCad 10.0.6,
question by question, on boards made for it. Over 1251 boards routed by the chain one pour in 477 comes out with other
pieces than KiCad's, the links that are missing are the same on every board, and none has a clearance fault that KiCad's fill has not.

Where the two differ:
- a neck a little thinner than the least width KiCad joins or not by an order of its own, and ours by the same; but a pour near a higher one
  KiCad opens twice, the first time without the higher ones, and there ours has the order of the second time for both, and draws a neck whole
  where KiCad's has a waist;
- a piece or a strip within a micrometre or so of the least width may stay in the one and go in the other, and so may a piece that
  touches a via or a track by that much;
- two pours of one net that overlap grow together here also where a pour of another net comes between them in priority.
"""
import copy
import json
import math
import os
import re
import shutil
import sys
import tempfile
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
from shapely import Polygon

import plane_fill_model as model
from check_drc import board_design_rules, board_edge_geometry, graphic_own_pad_nets
from connectivity import pad_unflashed_layers
from design_rules import parse_dru
from fix_kicad_drc_settings import find_project
from geometry_utils import via_on_layer
from kicad_exact_fill import _without_fills
from kicad_parser import (EDGE_CHORD_EPS, _QUOTED_RE, _TEXT_HIDDEN_RE, _TEXT_LAYER_RE, _collect_edge_cuts_segments, _iter_zone_spans, extract_unmodelled_footprint_copper, find_matching_paren, pad_drill_capsule, pad_is_plated_through,
                          parse_kicad_pcb, read_board_text, release_text_caches, text_to_read, uuid_or_tstamp)
from list_nets import net_clearance_map_by_id
from mask_artwork import _graphics

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from grid_router import fill_pours  # noqa: E402

NM = 1e6
#: How a pour joins its pads, as the compiled side reads it.
JOIN = {None: -1, 'none': 0, 'thermal': 1, 'solid': 2, 'thru_hole_only': 3}
#: KiCad's own values where the project leaves them out, mm: the Default class's clearance and the error of an arc.
CLEARANCE, MAX_ERROR = 0.2, 0.005


def fill_board(board_file, out_file=None, project_from=None, text=True):
    """Fill the pours of a board file: (islands, text).

    islands: {(its net's name, its layer): [island, ..]} of every pour that is filled, an island an (N, 2) array of mm, one ring with its
    holes cut open to its outline, as KiCad stores it. text: the board's own text with these fills in place of those it had,
    written to OUT_FILE where one is given (its project and rules are the caller's to copy, `copy_board`); None without TEXT.
    PROJECT_FROM: the board whose project and rules hold, where that is not this one."""
    pcb = _read(board_file)
    fills = fill_pours(**board_arrays(pcb, project_from))
    islands = {}
    for i, z in enumerate(pcb.zones):
        if its := fills.islands(i):
            islands.setdefault((z.net_name, z.layer), []).extend(r / NM for r in its)
    if not (text or out_file):
        return islands, None
    text = read_board_text(board_file, quiet=True)
    bare, layers = _bare_vias(text), pcb.board_info.copper_layers
    joined = {p.uuid: [l for k, l in enumerate(layers) if on >> k & 1] for p, on in zip(_pads(pcb) + [v for v in pcb.vias if v.uuid in bare], fills.joined())}
    text = _with_layers(_with_fills(text, fills, pcb.zones), joined)
    if out_file:
        with open(out_file, 'w', encoding='utf-8') as fh:
            fh.write(text)
    return islands, text


_WORD = r'(?:"(?:[^"\\]|\\.)*"|[^\s()"]+)'
#: a text, its own layer behind what it says and where it stands
_TEXTS = [re.compile(head + rf'\s+(?:locked\s+)?{_WORD}\s*(?:\((?:at|unlocked|locked)\b[^()]*\)\s*)*\(layer\s+"?([^"\s)]+)') for head in (r'\(gr_text', r'\(fp_text\s+\w+', rf'\(property\s+{_WORD}')]
_KEPT_OFF = re.compile(r'(?:\S*\.Cu|F&B\.Cu|Edge\.Cuts|Margin)$')
_OTHERS = {'gr_text_box': 'text', 'fp_text_box': 'text', 'table': 'text', 'dimension': 'a dimension', 'target': 'a target', 'barcode': 'a barcode', 'gr_curve': 'a curve', 'fp_curve': 'a curve'}
_RULES = {'thermal_relief_gap': 'spokes', 'thermal_spoke_width': 'spokes', 'zone_connection': 'how a pad is joined', 'physical_clearance': 'a physical clearance', 'physical_hole_clearance': 'a physical clearance to holes'}


def unread(text, rules=''):
    """What a board holds that this fill does not read, in words, each kind once: where there is some of it KiCad lays a pour in another
    way. TEXT: the board file's; RULES: that of its .kicad_dru."""
    its = set()
    for shown in _TEXTS:
        for m in shown.finditer(text):
            if _KEPT_OFF.match(m[1]) and not _TEXT_HIDDEN_RE.search(_QUOTED_RE.sub('""', text[m.start():find_matching_paren(text, m.start())])):
                its.add(f'text on {m[1]}')
    for tag, what in _OTHERS.items():
        for m in re.finditer(rf'\({tag}[\s(]', text) if f'({tag}' in text else ():
            on = _TEXT_LAYER_RE.search(text, m.start(), find_matching_paren(text, m.start()))
            if on and _KEPT_OFF.match(on[1]) and not (what == 'a curve' and on[1] == 'Edge.Cuts'):
                its.add(f'{what} on {on[1]}')
    its.update('the copper of a part without pads' for row in extract_unmodelled_footprint_copper(text) if row['kind'] == 'logo')
    for start, _, _ in _iter_zone_spans(text) if '(mode hatch' in text or '(smoothing ' in text else ():
        head = text[start:find_matching_paren(text, start)].split('(polygon', 1)[0]
        if '(keepout' not in head:
            its.update(['a hatched pour'] if re.search(r'\(mode hatch', head) else [], ['a pour with its corners rounded or cut'] if re.search(r'\(smoothing (?:fillet|chamfer)\)', head) else [])
    its.update(f'a rule for {_RULES[k]}' for r in (parse_dru(rules)[0] if rules else ()) for k in r.constraints if k in _RULES)
    return sorted(its)


def fields(board_file, nets=(), stay=False):
    """The fill of a board's pours, and of those on NETS the fields too that go, for they hang on no pad: ({a pour's uuid: (its net, [(layer,
    whether the field goes, its outline)])} in the order of the file, whether it is the same with STAY and without). Outlines as in
    `fill_board`; a pour without a uuid, or with that of one before it, goes by its place. STAY: as if none of those fields went: a pour
    that lies under one stands beside it then."""
    pcb = _read(board_file)
    arrays, its, same, on = board_arrays(pcb), {}, True, set()
    arrays['zones'][:, 8] += [4 * (stay and z.net_name in nets) for z in pcb.zones]
    fills, rank = fill_pours(**arrays), arrays['zones'][:, 2]
    boxes = [(*np.min(z.polygon, 0), *np.max(z.polygon, 0)) if len(z.polygon) else (math.inf,) * 4 for z in pcb.zones]
    for i, z in enumerate(pcb.zones):
        before = pcb.zones[i - 1]
        if not i or z.layer in on or (z.uuid, z.net_id, z.polygon) != (before.uuid, before.net_id, before.polygon):
            own, on = z.uuid if z.uuid and z.uuid not in its else str(i), set()
            its[own] = z.net_name, []
        on.add(z.layer)
        gone = [r / NM for r in fills.gone(i)] if z.net_name in nets else []
        if z.layer in pcb.board_info.copper_layers:
            its[own][1].extend([(z.layer, False, r / NM) for r in fills.islands(i)] + [(z.layer, True, r) for r in gone])
        for (x0, y0), (x1, y1) in ((r.min(0), r.max(0)) for r in gone):
            same &= not any(rank[j] < rank[i] and o.layer == z.layer and o.net_id != z.net_id and b[0] < x1 and x0 < b[2] and b[1] < y1 and y0 < b[3]
                            for j, (o, b) in enumerate(zip(pcb.zones, boxes)))
    return its, same


def _read(board_file):
    """The board file as it is filled anew: without the fills it has. (Read with them, a via that lies in one takes the net of that pour,
    as KiCad gives it as it loads a board.)"""
    text = text_to_read(board_file)
    if '(filled_polygon' not in text:
        return parse_kicad_pcb(board_file)
    with tempfile.TemporaryDirectory(prefix='bare_') as folder:
        bare = os.path.join(folder, os.path.basename(board_file))
        with open(bare, 'w', encoding='utf-8') as f:
            f.write(_without_fills(text))
        for ext in ('.kicad_pro', '.kicad_dru'):
            if os.path.isfile(os.path.splitext(board_file)[0] + ext):
                shutil.copyfile(os.path.splitext(board_file)[0] + ext, os.path.splitext(bare)[0] + ext)
        pcb = parse_kicad_pcb(bare)
    pcb.source_path = os.path.abspath(board_file)
    return pcb


def fill(pcb_data, board_file=None):
    """The fill of every pour: for each of `pcb_data.zones` its pieces, for each piece its rings as (N, 2) arrays of whole
    nanometres, the outline first and then its holes. `board_file`: the file whose project and rules hold, where that is
    not the one `pcb_data` was read from."""
    fills = fill_pours(**board_arrays(pcb_data, board_file))
    return [fills.pieces(i) for i in range(len(fills))]


def _with_fills(text, fills, zones):
    """The board's TEXT with the FILLS of its ZONES in their blocks. Both stand in the same order, one zone for each layer of a
    block; an old file's have no uuid, and a copied one has that of the first."""
    out, at, i = [], 0, 0

    def has(head, layer):
        its = re.search(r'\(layers?\s+([^()]*)\)', head)
        its = its[1].replace('"', '').split() if its else []
        return layer in its or layer.endswith('.Cu') and '*.Cu' in its or layer in ('F.Cu', 'B.Cu') and 'F&B.Cu' in its
    for start, _, _ in _iter_zone_spans(text):
        stop = find_matching_paren(text, start)
        block = text[start:stop]
        head = block.split('(polygon', 1)[0]
        mine = []
        if '(keepout' not in head:      # (an area with rules, no pour)
            while i < len(zones) and zones[i].uuid == uuid_or_tstamp(head) and (not mine or zones[i].polygon == zones[i - 1].polygon) \
                    and zones[i].layer not in [l for _, l in mine] and has(head, zones[i].layer):
                mine.append((i, zones[i].layer))
                i += 1
        if not mine:
            continue
        tab = text[text.rfind('\n', 0, start) + 1:start]
        body = re.sub(r'\(fill\b(?:\s+(?:yes|no)\b)?', '(fill yes', _without_fills(block)[:-1].rstrip(), count=1)
        out += [text[at:start], body, '\n', *(fills.text(i, layer, tab + '\t') for i, layer in mine), tab, ')']
        at = stop
    return ''.join(out) + text[at:]


def _with_layers(text, joined):
    """The board's TEXT with the layers on which a pour joins each pad or via without its unused rings, JOINED {its uuid: [layer]}, in KiCad's
    word for them: what it checks and shows goes by that, and no longer by the fill."""
    out, at = [], 0
    for m in re.finditer(r'\(remove_unused_layers yes\)(\s*\(keep_end_layers \w+\))?', text):
        u = re.compile(r'\(uuid\s+"([^"]+)"').search(text, m.end())
        if not u or u.group(1) not in joined:
            continue
        rest = re.sub(r'\s*\(zone_layer_connections[^()]*\)', '', text[m.end():u.start()], count=1)
        gap = re.match(r'\s*', text[m.end():]).group(0)
        out += [text[at:m.end()], gap, '(zone_layer_connections', *(f' "{l}"' for l in joined[u.group(1)]), ')', rest]
        at = u.start()
    return ''.join(out) + text[at:]


def _bare_vias(text):
    """{uuid: whether it keeps its rings on the outer layers} of the vias whose unused rings are left out."""
    if '(remove_unused_layers' not in text:
        return {}
    its = (text[m.start():find_matching_paren(text, m.start())] for m in re.finditer(r'\(via\b', text))
    return {uuid_or_tstamp(b): '(keep_end_layers yes)' in b for b in its if '(remove_unused_layers yes)' in b}


def _pads(pcb_data):
    """The pads in the order the compiled side has them."""
    return [p for of_net in pcb_data.pads_by_net.values() for p in of_net]


def _project(path):
    """(the board's own rules, its Default class's clearance, the largest of all classes) from the project beside `path`"""
    try:
        with open(find_project(path), encoding='utf-8') as fh:
            pro = json.load(fh)
    except (OSError, ValueError, TypeError):
        pro = {}
    rules = ((pro.get('board') or {}).get('design_settings') or {}).get('rules') or {}
    classes = (pro.get('net_settings') or {}).get('classes') or ()
    gap = next((c for c in classes if c.get('name') == 'Default'), {}).get('clearance')
    # (a class may ask for none at all)
    return rules, CLEARANCE if gap is None else float(gap), max((float(c.get('clearance') or 0) for c in classes), default=0.0)


def _widest(pcb_data, rules, of_classes, design):
    """The largest clearance that anything on the board asks for, mm, and 1 at least: a pour is opened a second time where a higher one of
    another net comes about that near. A class without nets counts as well, and so does a rule that binds nothing here."""
    its = [rules.get(k) for k in ('min_clearance', 'min_hole_clearance', 'min_copper_edge_clearance', 'min_hole_to_hole')]
    its += [(r.constraints.get(k) or {}).get('min') for r in design for k in ('clearance', 'hole_clearance', 'edge_clearance', 'hole_to_hole', 'physical_clearance', 'physical_hole_clearance')]
    its += [x.clearance for x in (*pcb_data.zones, *pcb_data.footprints.values())] + [p.local_clearance for p in _pads(pcb_data)]
    return max(1.0, of_classes, *(float(v or 0) for v in its))


def _bare_hole(pad):
    """Whether an unplated pad has no copper: a round one on a round hole or an oval one on an oval hole, no larger than it
    and not beside it. (An oval pad on a round hole has, of whatever size.)"""
    if pad.hole_x is not None or pad.shape not in ('circle', 'oval') or (pad.shape == 'oval') != bool(pad.drill_w):
        return False
    size, hole = sorted((pad.size_x, pad.size_y)), sorted((pad.drill_w or pad.drill, pad.drill_h or pad.drill))
    return size[0] <= hole[0] + 1e-6 and size[1] <= hole[1] + 1e-6


def _disc(ring):
    """(middle, radius) of a circle that reaches us as corners standing on it, evenly; None for any other ring"""
    if len(ring) < 16:
        return None
    a = np.array(ring, float)
    c = a.mean(0)
    r = np.hypot(*(a - c).T)
    sides = np.hypot(*(np.roll(a, -1, 0) - a).T)
    return (tuple(c), float(r.mean())) if np.ptp(r) < 2e-5 and np.ptp(sides) < 4e-5 else None


def _asked(pcb_data, laid, pads, hole_rule, edge_rule):
    """What the clearance rules beside the board set, in place of the clearances: rows of pour, kind, which, nm. By net: 0 a track, 1 a via,
    2 a via's hole, 3 a pour. By its number: 4 a pad, 5 its hole; and where a rule goes by a courtyard or an area (`_placed`), 6 a track
    (LAID: the track of each row), 7 a via, 8 its hole, 9 a pour."""
    rows, held, at = [], {}, None
    for i, z in enumerate(pcb_data.zones):
        nc = model.zone_net_clearances(pcb_data, z)
        if not isinstance(nc, model._Asked):
            continue
        if at is None:
            rules = _as_filled(nc.rules)
            # the pads that come as near as any rule asks
            at = np.array([(p.global_x, p.global_y, math.hypot(p.size_x, p.size_y) / 2 + (p.drill or 0)) for p in pads]).reshape(-1, 3)
            far = max([float((r.constraints.get(k) or {}).get('min') or 0) for r in rules.rules for k in ('clearance', 'hole_clearance')] + [edge_rule])
            placed = _placed(pcb_data, rules, laid, far)
        # (a teardrop is a track to KiCad's rules)
        nc = _Read(nc, rules, replace(nc.at, type='track') if z.teardrop else nc.at)
        if placed:
            nc, more = placed(i, z, nc)
            rows += [(i, *row) for row in more]
        else:
            for k, kind in enumerate(('track', 'via', 'hole')):
                rows += [(i, k, n, mm * NM) for n, mm in model._ruled(nc)[kind].items()]
            others = {o.net_id for o in pcb_data.zones if o.layer == z.layer and o.net_id != z.net_id}
            rows += [(i, 3, n, mm * NM) for n in others if (mm := nc.of(n, 'zone')) is not None]
        ring = np.array(z.polygon, float)
        lo, hi = ring.min(0) - far, ring.max(0) + far
        near = (at[:, 0] + at[:, 2] >= lo[0]) & (at[:, 0] - at[:, 2] <= hi[0]) & (at[:, 1] + at[:, 2] >= lo[1]) & (at[:, 1] - at[:, 2] <= hi[1])
        said = held.setdefault((nc.at, z.layer), {})
        for k in np.flatnonzero(near).tolist():
            p = pads[k]
            if p.net_id == z.net_id and p.net_id:
                continue
            if k not in said:
                hole = nc.hole_of_pad(p, hole_rule) if p.drill and not p.local_clearance else hole_rule
                said[k] = nc.of_pad(p), None if hole == hole_rule else max(hole, edge_rule) if _unplated_slot(p) else hole
            rows += [(i, 4 + j, k, mm * NM) for j, mm in enumerate(said[k]) if mm is not None]
    return rows


class _Read(model._Asked):
    """The clearance rules as KiCad's filler takes them: one without a value leaves the classes' clearance, and not the pour's own."""
    def thing(self, pad):
        return self.rules.via_item(pad.via) if hasattr(pad, 'via') else self.rules.item_for_pad(pad)

    def of_pad(self, pad):
        return None if pad.local_clearance else self._asked(self.thing(pad))

    def hole_of_pad(self, pad, board):
        mm = self._asked(self.thing(pad), 'hole_clearance')
        return board if mm is None else mm

    def _asked(self, item, what='clearance'):
        c = self.rules.resolve(what, self.at, item, next(iter(self.at.layers), None))
        return float(c.min) if c.min is not None and (c.min_rule is not None or what == 'clearance' and c.source.startswith('rule "')) else None


def _as_filled(rules):
    """... and one whose severity is "ignore" holds like any other."""
    if not any(r.severity == 'ignore' for r in rules.rules):
        return rules
    rules = copy.copy(rules)
    with open(rules.dru_path, encoding='utf-8') as fh:
        rules.rules = parse_dru(re.sub(r'\(\s*severity\s+"?ignore"?\s*\)', '(severity warning)', fh.read()))[0]
    rules._cache = {}
    return rules


def _placed(pcb_data, rules, laid, far):
    """Where a clearance rule goes by a part's courtyard or a rule area, each thing is asked by itself: f(a pour's number, the pour, its
    clearances) -> (the same, which read the pads so too; the rows of the tracks, vias and pours near it). A pour whose outline comes
    over a courtyard is in it, for all it meets and wherever that lies; in an area it never is. None where no rule goes by a place."""
    kinds = 'clearance', 'hole_clearance'
    yards, areas = rules.courtyard_index(pcb_data, rules.source, kinds=kinds), rules.area_index(pcb_data)
    if yards is None and areas is None:
        return None

    def pour(z):
        ring = Polygon(z.polygon, [q for q in z.holes or () if len(q) > 2]).buffer(0)
        over = frozenset((ref, lib, side) for ref, lib, side, g, _ in yards.parts if g.intersects(ring) and g.intersection(ring).area > 0) if yards else None
        return replace(rules.item_for_net(z.net_id, type='track' if z.teardrop else 'zone', layer=z.layer), courtyards=over, area_layers=frozenset(), area_enclosed=frozenset())

    class Read(_Read):
        def thing(self, pad):
            return rules.via_item(pad.via, yards) if hasattr(pad, 'via') else rules.pad_item(pad, yards)

    pours = [pour(z) for z in pcb_data.zones]
    tracks = [rules.track_item(s, yards) for s in laid]
    vias = [rules.via_item(v, yards) for v in pcb_data.vias]
    box = np.array([(min(s.start_x, s.end_x), min(s.start_y, s.end_y), max(s.start_x, s.end_x), max(s.start_y, s.end_y), s.width) for s in laid], float).reshape(-1, 5)
    disc = np.array([(v.x, v.y, v.x, v.y, v.size) for v in pcb_data.vias], float).reshape(-1, 5)

    def near(b, ring):
        lo, hi = ring.min(0) - far, ring.max(0) + far
        return np.flatnonzero((b[:, 2] + b[:, 4] >= lo[0]) & (b[:, 0] - b[:, 4] <= hi[0]) & (b[:, 3] + b[:, 4] >= lo[1]) & (b[:, 1] - b[:, 4] <= hi[1])).tolist()

    def asked(i, z, nc):
        nc, ring = Read(nc, rules, pours[i]), np.array(z.polygon, float)
        its = [(6, k, tracks[k], 'clearance') for k in near(box, ring) if laid[k].layer == z.layer]
        its += [(kind, k, vias[k], what) for k in near(disc, ring) for kind, what in ((7, 'clearance'), (8, 'hole_clearance'))]
        its += [(9, k, o, 'clearance') for k, o in enumerate(pours) if pcb_data.zones[k].layer == z.layer]
        return nc, [(kind, k, mm * NM) for kind, k, item, what in its if item.net_id != z.net_id and (mm := nc._asked(item, what)) is not None]
    return asked


def _round(ring):
    """A drawn pad's outline, as much larger as its arcs reach past the chords that stand for them: an eighth of a chord's length by its
    turn, where it bends as little as an arc's chords do."""
    a = np.array(ring, float)
    d = np.roll(a, -1, 0) - a
    length, way = np.hypot(*d.T), np.arctan2(d[:, 1], d[:, 0])
    turn = (way - np.roll(way, 1) + math.pi) % (2 * math.pi) - math.pi
    turn *= np.sign((a[:, 0] * np.roll(a[:, 1], -1) - np.roll(a[:, 0], -1) * a[:, 1]).sum())
    both = np.minimum(turn, np.roll(turn, -1))
    more = float(np.max(length * np.where((both > 0) & (both < 0.45), both, 0) / 8, initial=0.0))
    return ring if more < 1e-4 else list(Polygon(ring).buffer(0).buffer(min(more, 0.005), join_style='mitre').exterior.coords)[:-1]


def _bent(segments):
    """{id(a chord of an arc or a circle): x1, y1, x2, y2, how much wider on each side}. A chord lies inside its arc: with its corners
    half the sagitta outside it, and as much wider, it covers all of the arc's copper and nowhere more than the sagitta beyond."""
    arcs, last, run = {}, None, 0
    for s in segments:
        if s.graphic and s.graphic_kind == 'arc':
            run -= last is None or (last.uuid, last.end_x, last.end_y) != (s.uuid, s.start_x, s.start_y)
            arcs.setdefault(run, []).append(s)
            last = s
        elif s.arc:
            arcs.setdefault(s.arc, []).append(s)
    round_ = [(arc, None) for arc in arcs.values() if len(arc) > 1] + [([s], s.graphic_circle) for s in segments if s.graphic_circle]
    out = {}
    for arc, circle in round_:
        if circle:
            x, y, r = circle
        else:
            # (the circle through its two ends and a corner between)
            (ax, ay), (bx, by), (cx, cy) = (arc[0].start_x, arc[0].start_y), (arc[len(arc) // 2].start_x, arc[len(arc) // 2].start_y), (arc[-1].end_x, arc[-1].end_y)
            d = 2 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
            if abs(d) < 1e-9:
                continue
            b, c = (bx - ax) ** 2 + (by - ay) ** 2, (cx - ax) ** 2 + (cy - ay) ** 2
            x, y = ax + ((cy - ay) * b - (by - ay) * c) / d, ay + ((bx - ax) * c - (cx - ax) * b) / d
            r = math.hypot(ax - x, ay - y)
        for s in arc:
            half = (r - math.hypot((s.start_x + s.end_x) / 2 - x, (s.start_y + s.end_y) / 2 - y)) / 2
            f = 1 + half / r
            out[id(s)] = x + (s.start_x - x) * f, y + (s.start_y - y) * f, x + (s.end_x - x) * f, y + (s.end_y - y) * f, half
    return out


def _in_the_file(board_file, footprints):
    """What the fill needs of the file itself: what is drawn on the board's edge, in straight pieces with their own ends (KiCad keeps off
    each by itself, and the outline made of them moves an end to where the next one begins), the shapes on the Margin layer, and the vias
    without their unused rings."""
    if not os.path.isfile(board_file):
        return [], [], {}
    text = text_to_read(board_file)
    on_margin = re.compile(r'\(layer\s+"?(Margin)"?[\s)]')
    its = (_collect_edge_cuts_segments(text, curve_eps=EDGE_CHORD_EPS),
           [g for *_, draw in _graphics(text, footprints, on_margin) if draw for g in draw(error=0.001) if not g.is_empty] if on_margin.search(text) else [],
           _bare_vias(text))
    release_text_caches()
    return its


def _unplated_slot(pad):
    """(KiCad keeps a slot without plating as far off as the board's edge)"""
    return pad.pad_type == 'np_thru_hole' and bool(pad.drill_w) and abs(pad.drill_w - pad.drill_h) > 1e-9


def board_arrays(pcb_data, board_file=None):
    """The board as `grid_router.fill_pours` reads it, its keyword arguments. Lengths in nm, layers as bits by their place in
    the stack (a track's and a pour's as that place itself), one row each:
    tracks    x1, y1, x2, y2, half the width, layer, net (a drawing's lines too, net 0)
    vias      x, y, radius, hole's radius, net, layers
    pads      net, its own clearance, its hole x1, y1, x2, y2, radius, the hole's clearance, layers, those it has a ring on
              whether it is used there or not, how it is joined (JOIN), its relief, spoke width and angle (NaN: as the pour says), its turn,
              whether it is round, its two sides, the middle of its copper, whether it is plated through (2: a via without its unused
              rings, behind the pads), its angle as it is written
    forms     a pad's copper: pad, layers, kind, and for 0 a capsule x1, y1, x2, y2, radius; for 1 a rectangle its middle, half
              sides, direction, corner radius; for 2 the number of its ring
    plates    a filled drawing: its ring, layers
    bans      where no pour may be: the ring of its outline, how many rings with its holes' behind it, layers; whether it is kept off as far
              as the board's edge (a line on the Margin layer)
    free      a drawing that is copper of a net as well: 0 a track or 1 a plate, its number, the net
    zones     layer, net, rank (the higher is filled first), clearance, least width, how it joins pads (JOIN; 4 a teardrop), relief, spoke width, islands (0 go, 1 stay, 2
              go below the area; 4 more: the other pours stand beside those that go all the same), that area in mm2, the board edge's clearance
    asked     see `_asked`"""
    on_edge, on_margin, bare = _in_the_file(getattr(pcb_data, 'source_path', '') or '', pcb_data.footprints)
    if board_file:
        # (the same board, read beside that file's project and rules)
        pcb_data = copy.copy(pcb_data)
        pcb_data.source_path = os.path.abspath(board_file)
        for held in ('_zone_edge_rules', '_zone_rule_clearances', '_board_design_rules'):
            vars(pcb_data).pop(held, None)
    path = getattr(pcb_data, 'source_path', '') or ''
    rules, default, of_classes = _project(path)
    # a file of rules that KiCad finds a fault in it does not load at all: then none of them holds for a fill
    design = board_design_rules(pcb_data)
    ruled = not getattr(design, 'model_refused', None)
    info = pcb_data.board_info
    layers = info.copper_layers
    num = {l: i for i, l in enumerate(layers)}
    every = (1 << len(layers)) - 1

    def mask(names):
        m = 0
        for l in names or ():
            if l == '*.Cu':
                return every
            m |= 1 << num[l] if l in num else 1 | 1 << len(layers) - 1 if l in ('F&B.Cu', 'F&B') else 0
        return m

    def or_else(v, other):
        return other if v is None else v

    rings = []

    def ring(points):
        rings.append(np.round(np.array(points, float) * NM))
        return len(rings) - 1

    classes = net_clearance_map_by_id(path, {n.net_id: n.name for n in pcb_data.nets.values()}) if path else {}
    net_gap = [classes.get(i, default) * NM for i in range(max(pcb_data.nets, default=0) + 1)]
    hole_rule = model.kicad_fill_hole_clearance(pcb_data)
    edge_rule = model.board_edge_rule(pcb_data) if ruled else float(or_else(rules.get('min_copper_edge_clearance'), model.KICAD_FACTORY_EDGE_CLEARANCE))

    # tracks and drawings; one of a part that ties pads is copper of every net whose pad of that part it touches
    tracks, laid, plates, free, drawn, tied, bent = [], [], [], [], set(), {}, _bent(pcb_data.segments)
    own = graphic_own_pad_nets(pcb_data)
    for s in pcb_data.segments:
        if s.graphic and s.owner_ref in pcb_data.footprints and pcb_data.footprints[s.owner_ref].net_tie_groups:
            tied.setdefault(s.uuid or id(s), set()).update(own.get(id(s), ()))
    for s in pcb_data.segments:
        if s.layer not in num:
            continue
        *ends, more = bent.get(id(s)) or (s.start_x, s.start_y, s.end_x, s.end_y, 0.0)
        half = s.width / 2 + more
        if s.graphic:
            w = s.width if s.drawn_width is None else s.drawn_width
            half = w / 2 + more
            first = s.graphic_ring and id(s.graphic_ring) not in drawn
            drawn.add(id(s.graphic_ring))
            nets = tied.get(s.uuid or id(s), ())
            if s.graphic_ring and s.graphic_circle:         # (a disc)
                if not first:
                    continue
                x, y, r = s.graphic_circle
                ends, half = (x, y, x, y), r + w / 2
            elif first:
                free += [(1, len(plates), n) for n in {*nets, s.net_id} - {0}]
                plates.append((ring(s.graphic_ring), 1 << num[s.layer]))
            free += [(0, len(tracks), n) for n in nets]
        tracks.append((*(v * NM for v in ends), half * NM, num[s.layer], s.net_id))
        laid.append(s)
    vias = [(v.x * NM, v.y * NM, v.size * NM / 2, (v.drill or 0) * NM / 2, v.net_id, every if v.via_type == 'through' else mask([l for l in layers if via_on_layer(v, l)]))
            for v in pcb_data.vias if v.uuid not in bare]

    pads, forms, held = [], [], []
    for p in _pads(pcb_data):
        k, hole = len(pads), (0.0,) * 5
        on = 0 if p.pad_type == 'np_thru_hole' and _bare_hole(p) else mask(p.layers)
        # the layers on which it has its ring whatever there is: the compiled side adds those where an unused one is used
        there = on & ~mask(pad_unflashed_layers(p, layers))
        if p.drill:
            (ax, ay), (bx, by), r = pad_drill_capsule(p)
            hole = (ax * NM, ay * NM, bx * NM, by * NM, r * NM)
        gap = max(p.local_clearance or 0.0, hole_rule, edge_rule if _unplated_slot(p) else 0.0)
        said = [math.nan if v is None else v for v in (p.thermal_gap, p.thermal_bridge_width, p.thermal_bridge_angle)]
        pads.append((p.net_id, (p.local_clearance or 0) * NM, *hole, gap * NM, on, there, JOIN[p.zone_connection], said[0] * NM, said[1] * NM, said[2], math.radians(p.rect_rotation or 0.0),
                     p.shape == 'circle', p.size_x * NM, p.size_y * NM, p.global_x * NM, p.global_y * NM, pad_is_plated_through(p), (p.rotation or 0.0) % 360))
        held.append(p)
        alike = {}
        for l in layers:
            if on >> num[l] & 1:
                alike.setdefault(id(c) if (c := (p.layer_copper or {}).get(l)) else 0, []).append(l)
        for which, ls in alike.items():
            c = p.layer_copper[ls[0]] if which else None
            sx, sy, shape, turn, ratio = c[:5] if c else (p.size_x, p.size_y, p.shape, p.rect_rotation or 0.0, p.roundrect_rratio)
            m = mask(ls)
            polygons = (c[5] if len(c) > 5 else None) if c else p.polygons
            if polygons:
                for q in polygons:
                    if disc := _disc(q):
                        forms.append((k, m, 0, *(v * NM for v in (*disc[0], *disc[0], disc[1])), 0, 0))
                    elif len(q) >= 3:
                        forms.append((k, m, 2, ring(_round(q)), 0, 0, 0, 0, 0, 0))
                continue
            cos, sin = (0.0 if abs(v) < 1e-12 else v for v in (math.cos(math.radians(turn)), math.sin(math.radians(turn))))
            x, y, hx, hy = p.global_x * NM, p.global_y * NM, sx * NM / 2, sy * NM / 2
            if shape == 'circle' or shape == 'oval' and abs(hx - hy) < 1:
                forms.append((k, m, 0, x, y, x, y, hx, 0, 0))
            elif shape == 'oval':
                r = min(hx, hy)
                dx, dy = (hx - r) * cos - (hy - r) * sin, (hx - r) * sin + (hy - r) * cos
                forms.append((k, m, 0, x - dx, y - dy, x + dx, y + dy, r, 0, 0))
            else:
                forms.append((k, m, 1, x, y, hx, hy, cos, sin, 2 * min(hx, hy) * (ratio or 0.0) if shape == 'roundrect' else 0.0))

    for v in (v for v in pcb_data.vias if v.uuid in bare):
        r, on = (v.drill or 0) * NM / 2, every if v.via_type == 'through' else mask([l for l in layers if via_on_layer(v, l)])
        forms.append((len(pads), on, 0, v.x * NM, v.y * NM, v.x * NM, v.y * NM, v.size * NM / 2, 0, 0))
        pads.append((v.net_id, 0, v.x * NM, v.y * NM, v.x * NM, v.y * NM, r, hole_rule * NM, on, on & (1 | 1 << len(layers) - 1) if bare[v.uuid] else 0, JOIN['solid'],
                     math.nan, math.nan, math.nan, 0, True, v.size * NM, v.size * NM, v.x * NM, v.y * NM, 2, 0))
        held.append(SimpleNamespace(via=v, net_id=v.net_id, global_x=v.x, global_y=v.y, size_x=v.size, size_y=v.size, drill=v.drill, local_clearance=0.0, pad_type='via'))

    bans = []
    for area in info.keepouts or ():
        if area.get('copper_pour_allowed', True) or len(area.get('polygon') or ()) < 3:
            continue
        # (a little larger than drawn: what rounding could lay into it KiCad's check would name)
        whole = Polygon(area['polygon'], [q for q in area.get('holes') or () if len(q) >= 3]).buffer(0).buffer(2 / NM, join_style='mitre')
        for g in getattr(whole, 'geoms', [whole]):
            first = ring(g.exterior.coords[:-1])
            bans.append((first, 1 + len([ring(q.coords[:-1]) for q in g.interiors]), mask(area['layers']) if area.get('layers') else every, 0))
    for shape in on_margin:
        for g in getattr(shape, 'geoms', [shape]):
            first = ring(g.exterior.coords[:-1])
            bans.append((first, 1 + len([ring(q.coords[:-1]) for q in g.interiors]), every, 1))

    # the order of the pours: by priority, and of two alike the one with the larger uuid goes first
    rank = {i: k for k, i in enumerate(sorted(range(len(pcb_data.zones)), key=lambda i: (pcb_data.zones[i].priority or 0, pcb_data.zones[i].uuid.lower(), i)))}
    other = {}          # (a pour on a layer without copper meets none of the copper)
    zones = [(num[z.layer] if z.layer in num else other.setdefault(z.layer, len(layers) + len(other)), z.net_id, rank[i],
              (z.clearance or 0) * NM, or_else(z.min_thickness, .25) * NM, 4 if z.teardrop else JOIN[z.pad_connection or 'thermal'],
              or_else(z.thermal_gap, model.KICAD_THERMAL_GAP) * NM, or_else(z.thermal_bridge_width, model.KICAD_THERMAL_WIDTH) * NM, z.island_removal_mode, z.island_area_min,
              (model.zone_edge_gap(pcb_data, z.net_id, z.layer, 'track' if z.teardrop else 'zone') if ruled else edge_rule) * NM) for i, z in enumerate(pcb_data.zones)]
    outline, outer, cutouts = board_edge_geometry(info, rect_ring=True)

    def table(rows, width):
        return np.array(rows, float).reshape(-1, width)

    def whole(points):
        return np.round(np.array(points, float) * NM)

    return dict(
        tracks=table(tracks, 7), vias=table(vias, 6), pads=table(pads, 22), forms=table(forms, 10), rings=rings, plates=table(plates, 2), bans=table(bans, 4), free=table(free, 3),
        zones=table(zones, 11), zone_rings=[[whole(q) for q in [z.polygon, *z.holes]] for z in pcb_data.zones], asked=table(_asked(pcb_data, laid, held, hole_rule, edge_rule) if ruled else [], 4),
        outlines=[whole(q) for q in outer or ()], cutouts=[whole(q) for q in cutouts],
        edges=table([(*a, *b) for a, b in on_edge or [s for q in outline for s in zip(q, [*q[1:], q[0]])] if a != b], 4) * NM,
        net_gap=net_gap, widest=_widest(pcb_data, rules, of_classes, getattr(design, 'rules', ()) if ruled else ()) * NM, least=float(rules.get('min_clearance') or 0) * NM, hole_gap=hole_rule * NM, max_error=float(rules.get('max_error') or MAX_ERROR) * NM)
