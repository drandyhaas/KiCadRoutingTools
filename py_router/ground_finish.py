"""HOW THE GROUND STANDS ON THE BOARD TO SHIP: its layers tied, as far from the other nets as leaves it whole, and joined to its soldered pins by spokes.

    python3 py_router/ground_finish.py IN.kicad_pcb OUT.kicad_pcb [--net GND ..] [--given BOARD] [--via-size MM --via-drill MM]

A pour that is routed beside stands as near to the tracks as they stand to one another, or it would not reach between them; on the
board to ship nothing is left to route, and where it reaches without that it need not. Beside our pours stood twenty to a
hundred times as much copper edge at the board's least distance as beside its tracks alone, each millimetre a place for a short when
the board is etched; of 468 boards 23 designers pour as near. And a pin soldered into the ground of four layers takes the
heat of the iron away before its far end melts. So the last step on a finished board, after all that lays copper, changes the pours of its
grounds (--net: of these nets), those the board GIVEN has not. No track and no other net's pour changes, and with the size of a via the ground's layers are tied (`finish`).

- DISTANCE: each stands DISTANCES off the other nets, the farthest at which the fill leaves no net open that was joined, gives
  up no piece of the ground (lost): a finger between two lines, an area that hung on one neck, and stands nowhere nearer than it is to: of
  two pads on one place it stands off one alone, by the clearance that one has of its own; nor may a pad that asks for spokes itself lose one it needs. Where one layer alone needs it nearer, that
  one goes as far as it can by itself. A net class, a rule or a pad's own clearance that asks more holds it farther off as ever, and on a layer
  with a track that is as wide as it is for a gap to the ground beside it (pour_last.made_for_a_gap) it goes no farther than that gap.
- SPOKES: a plated hole is joined by spokes SPOKE wide over that one of GAPS at which the fewest holes have to stay solid, the widest of
  those: it is the length of the spokes that keeps the heat in the hole. SMD pads are solid as before. Solid, by its own mark
  (zone_connect), stays a hole that would have fewer than two spokes on a layer; one that a piece of the ground hangs on; the vias under a
  chip's exposed pad and those round a screw's hole (in_one_pad), where nobody solders and the copper is to take the heat; and one on
  record as the way of a supply or of a power stage's output (carries_much).
- WHAT A DESIGNER SAID holds: a pour of the board GIVEN stays as it is, and a hole that says itself how it is joined keeps its word. So does a pour that stands as this step sets them
  (`own_pours`): a board is finished once.

Four spokes of 0.2 mm carry 3 A on an outer layer of 35 um at 10 C more, 0.9 on an inner one of 17.5 um, by the usual formula for a long
track (IPC-2221); a spoke is 0.5 mm long between two large pieces of copper, and carries more.

Five questions are asked on most boards and a dozen at most but for a hole here and there. For each the whole board is filled as KiCad fills it
(Fills, pour_fill), and what is wrong with it then our own check says (board_check), as KiCad's would.
"""
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import sys
import tempfile
from collections import Counter
from types import SimpleNamespace

import numpy as np

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: (mm) how far the ground may stand off, the farthest first: a quarter of a millimetre is what designers use most beside KiCad's own half
DISTANCES = (0.25, 0.2, 0.15)
#: (mm) a spoke's width, and how long it is: across the ring round the pad
SPOKE, GAPS = 0.2, (0.5, 0.4, 0.3)
#: spokes a hole has on each layer at least, where the project asks for no more (KiCad's own number)
LEAST = 2
#: the share of a layer's ground that may go in pieces with either change: crumbs in the corners between tracks
CRUMBS = 0.01
#: a part on record with more current than this keeps its solid joints: what four spokes carry on the two outer layers together
AMPERES = 6.0


def blocks(text):
    """[(begin, end)] of the zones in the board's text"""
    from kicad_exact_fill import _balanced_block
    return [(m.start(), m.start() + len(_balanced_block(text, m.start())[0])) for m in re.finditer(r'\(zone(?=[\s(])', text)]


def uuid_of(head):
    """the uuid in the HEAD of a zone's text, None where it has none"""
    m = re.search(r'\((?:uuid|tstamp) "?([0-9a-fA-F-]{36})"?\)', head)
    return m and m[1]


def name_of(head):
    """the net's name in the HEAD of a zone's text, '' where it has none"""
    m = re.search(r'\(net_name "((?:[^"\\]|\\.)*)"\)', head) or re.search(r'\(net "((?:[^"\\]|\\.)*)"\)', head)
    return m[1] if m else ''


def own_pours(text, nets, given_text=''):
    """[(uuid, layer, clearance, the least width it is filled at)] of the pours of NETS in the board's text, those of the board GIVEN left out, and those that stand as this step sets
    them: a pour is asked once how far it may stand off, or a board finished again would be asked with the ties it has now, and changed, and tied, and asked"""
    had, out = set(re.findall(r'\((?:uuid|tstamp) "?([0-9a-fA-F-]{36})"?\)', given_text)), []
    for a, b in blocks(text):
        z = text[a:b]
        head = z.split('(polygon', 1)[0]
        at, layer, off = re.search(r'\((?:uuid|tstamp) "?([0-9a-fA-F-]{36})"?\)', head), re.search(r'\(layer "([^"]+)"\)', head), re.search(r'\(clearance ([\d.]+)\)', head)
        thin, gap, wide = (re.search(rf'\({what} ([\d.]+)\)', head) for what in ('min_thickness', 'thermal_gap', 'thermal_bridge_width'))
        done = '(connect_pads thru_hole_only' in head and gap and wide and float(gap[1]) in GAPS and float(wide[1]) == SPOKE
        if '(keepout' not in head and name_of(head) in nets and at and layer and off and at[1] not in had and not done:
            out.append((at[1], layer[1], float(off[1]), float(thin[1]) if thin else 0.25))
    return out


def drawn(text, off=None, gap=None, solid=()):
    """the board's text with the pours {uuid: distance} of OFF so far off, the plated holes of these joined by spokes over GAP (None: as they are),
    and the holes SOLID [`hole`] marked as solid"""
    from kicad_exact_fill import _balanced_block
    out, at = [], 0
    for a, b in blocks(text):
        z = text[a:b]
        uid = re.search(r'\((?:uuid|tstamp) "?([0-9a-fA-F-]{36})"?\)', z)
        if uid is None or uid[1] not in (off or {}):
            continue
        z = re.sub(r'\(connect_pads(?:\s+(?:yes|no|thru_hole_only))?(\s*)\(clearance [\d.]+\)',
                   lambda m: f"(connect_pads{' thru_hole_only' if gap else ' yes'}{m[1]}(clearance {off[uid[1]]:g})", z, count=1)
        if gap:
            z = re.sub(r'\(thermal_gap [\d.]+\)', f'(thermal_gap {gap:g})', re.sub(r'\(thermal_bridge_width [\d.]+\)', f'(thermal_bridge_width {SPOKE:g})', z, count=1), count=1)
        out += [text[at:a], z]
        at = b
    text = ''.join(out) + text[at:]
    if solid:
        from kicad_parser import iter_footprint_blocks
        want, out, at = set(solid), [], 0
        for a, b, _block, _raw, ref in iter_footprint_blocks(text):
            if not any(k[0] == ref for k in want):
                continue
            for m in re.finditer(r'\(pad "((?:[^"\\]|\\.)*)"[^()]*\(at ([-\d.]+) ([-\d.]+)', text[a:b]):
                if (ref, m[1], round(float(m[2]), 3), round(float(m[3]), 3)) in want:
                    p = a + m.start()
                    e = p + len(_balanced_block(text, p)[0])
                    if '(zone_connect' not in text[p:e]:
                        out += [text[at:e - 1].rstrip(), '\n\t\t\t(zone_connect 2)\n\t\t)']
                        at = e
        text = ''.join(out) + text[at:]
    return text


def hole(p):
    """which hole the pad P is: (reference, number, where it stands in its part), for several may carry one number, as those of a shell do"""
    return p.component_ref, p.pad_number, round(p.local_x, 3), round(p.local_y, 3)


def staged(text, board, folder, near=False):
    """the file in FOLDER with the board's TEXT, beside the project and the rules of BOARD; of the check's kinds the links and the spokes are on, with NEAR the distances too"""
    from kicad_exact_fill import _effective_sibling
    from kicad_oracle import quiet_checks
    path, project = (os.path.join(folder, 'b' + x) for x in ('.kicad_pcb', '.kicad_pro'))
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    for ext in ('.kicad_pro', '.kicad_dru'):
        its = _effective_sibling(board, ext)
        if its:
            shutil.copyfile(its, os.path.join(folder, 'b' + ext))
    quiet_checks(project)
    with open(project, encoding='utf-8') as f:
        said = json.load(f)
    asks = said['board']['design_settings']
    asks['rule_severities']['starved_thermal'] = 'error'
    if near:
        asks['rule_severities']['clearance'] = 'error'
    rules = asks.setdefault('rules', {})
    rules['min_resolved_spokes'] = max(LEAST, int(rules.get('min_resolved_spokes') or 0))
    with open(project, 'w', encoding='utf-8') as f:
        json.dump(said, f)
    return path


class Fills:
    """The fills of BOARD that the questions are asked about while the pours of its GROUNDS change, in a folder of their own (pour_fill). An answer has `path`, the file that was filled,
    `its` {a pour's uuid: (net, [(layer, whether the field goes, for it hangs on no pad, outline)])}, and `anew`, whether it was filled for this question"""

    def __init__(self, board, grounds=()):
        self.board, self.grounds, self.folder, self.at, self.n = board, set(grounds), tempfile.TemporaryDirectory(prefix='ground_'), {}, 0
        self.unread = []            # (what the board holds that our fill does not read, as soon as it was asked)

    def ask(self, text, near=False, every=False):
        """the fill of the board's TEXT, NEAR: `staged`; EVERY: as if every field of the grounds stayed. None where it cannot be filled"""
        from kicad_exact_fill import TAKEN, _without_fills, not_read, say_not_read
        from kicad_parser import without_user_lines
        from pour_fill import fields
        text, self.n = _without_fills(without_user_lines(text)), self.n + 1
        folder, key = os.path.join(self.folder.name, str(self.n)), hashlib.sha1(text.encode('utf-8')).digest()
        os.mkdir(folder)
        path, anew = staged(text, self.board, folder, near), (key, every) not in self.at
        if anew:
            if not self.at:
                self.unread = not_read(path)
                say_not_read(self.unread, 'for the questions about the ground ' + TAKEN)
            try:
                its, same = fields(path, self.grounds, every)
            except RuntimeError as e:
                print(f'  (the ground cannot be filled: {e})', flush=True)
                return None
            for way in {every, every != same}:
                self.at[key, way] = its
            for old in list(self.at)[:-6]:              # (tens of megabytes each on a large board)
                del self.at[old]
        return SimpleNamespace(path=path, its=self.at[key, every], anew=anew, report=None)

    def left(self, fill):
        """[(a pour's uuid, or its net where it has none, its net, layer, outline)]: what stays of the FILL"""
        return [(u if '-' in u else net, net, layer, p) for u, (net, its) in fill.its.items() for layer, goes, p in its if not goes]

    def fields_of(self, fill):
        """{(net, layer): [outline]}: the FILL with every field of the grounds, as kicad_exact_fill.refill_islands_ex has it"""
        from kicad_exact_fill import _MIN_ISLAND_AREA_MM2, _polygon_area
        out = {}
        for net, its in fill.its.values():
            for layer, _goes, p in its:
                if len(p) > 2 and _polygon_area(p) >= _MIN_ISLAND_AREA_MM2:
                    out.setdefault((net, layer), []).append(p)
        return out

    def said(self, fill):
        """the report of our check on the FILL, in KiCad's form"""
        from board_check import board_check
        if fill.report is None:
            fill.report = board_check(fill.path, fills=[(u, layer, p) for u, _net, layer, p in self.left(fill)])
        return fill.report


class Said:
    """what our check, which says what KiCad's does, finds on the board's TEXT, standing beside BOARD, as it is filled: `open`, how many links it misses (None: it could not be),
    `islands` {layer: [(N, 2) array]}, the fill of NETS, and `starved` {(layer, (x, y))}, the pads it names for fewer spokes than LEAST, or than the project or a rule asks; a spoke that ends
    in a piece of the pour with nothing else on it does not count there; `loose` [{(x, y)}], the pads that each missing link of theirs ends at (a hole none of whose spokes finds the
    pour is no starved one to KiCad, but one that is not joined); `ends` {layer, by the board's word for it: whether it is a pad or a track that a missing link of theirs ends at there, and not the pour alone};
    `near` {layer, by that word: how often their pour stands nearer to other copper than it is to, but for another pour's}, where NEAR asks for it, which is where the pour can do so
    (two_on_one_place).
    FILLS: those of the board so far. The rest is asked for when somebody wants it. `asked` counts how often the board was filled for it"""
    asked = 0

    def __init__(self, text, board, nets, near=False, fills=None):
        self.nets, self.fills, self.near_too, self._ground = nets, fills or Fills(board, nets), near, {}
        self.fill = self.fills.ask(text, near)
        Said.asked += bool(self.fill and self.fill.anew)

    def __getattr__(self, what):
        if what == 'islands':
            self.islands = {}
            for _u, net, layer, p in self.fills.left(self.fill) if self.fill else ():
                if net in self.nets:
                    self.islands.setdefault(layer, []).append(p)
        elif what == 'near' and not self.near_too:
            self.near = Counter()
        elif what in ('open', 'starved', 'loose', 'ends', 'near'):
            self.__dict__ = {**self._read(self.fill and self.fills.said(self.fill)), **self.__dict__}
        else:
            raise AttributeError(what)
        return self.__dict__[what]

    def _read(self, report):
        """{a word of the class's text: what the check's REPORT has for it}; without a report nothing is known"""
        rows, links = (report['violations'], report['unconnected_items']) if report else ((), ())
        starved = {(m[1], (round(i['pos']['x'], 2), round(i['pos']['y'], 2))) for v in rows if v['type'] == 'starved_thermal'
                   for m in [re.search(r'\(layer ([^;]+);', v['description'])] if m for i in v['items']}
        close = [[i['description'] for i in v['items']] for v in rows if v['type'] == 'clearance']
        near = Counter(m[2] for its in close if not all(d.startswith('Zone') for d in its) for d in its for m in [re.match(r"Zone (?:'.*?' )?\[(.+?)\] on ([^,]+)", d)] if m and m[1] in self.nets)
        ours, ends = [v['items'] for v in links if any(f'[{n}]' in i['description'] for i in v['items'] for n in self.nets)], {}
        loose = [{(round(i['pos']['x'], 2), round(i['pos']['y'], 2)) for i in its if re.search(r'\bpad\b', i['description'], re.I)} for its in ours]
        for its in ([i['description'] for i in v] for v in ours):
            # (what lost its hold is the pad: a pour that KiCad names beside it is the nearest there is, on whatever layer)
            at = [(d.startswith('Zone'), m[1]) for d in its for m in [re.search(r' on ([^,]+)(?:,|$)', d)] if m]
            for zone, layer in at:
                if zone == min(at)[0]:
                    ends[layer] = ends.get(layer, False) or not zone
        return {'open': len(links) if report else None, 'starved': starved, 'loose': loose, 'ends': ends, 'near': near}

    def ground(self, layer, less=0.0):
        """its fill on the layer as one shape, LESS mm smaller all round; kept"""
        import shapely
        if (layer, less) not in self._ground:
            # (5 um: KiCad's arcs are that fine, and a fill of a large board has a hundred thousand corners)
            shape = self.ground(layer).buffer(-less) if less else shapely.union_all(
                [shapely.Polygon(p).buffer(0) for p in self.islands.get(layer, ()) if len(p) > 2]).simplify(0.005)
            # (of a fill with hundreds of holes the corners taken out can leave one hole in another: such a shape breaks what is asked of it next)
            self._ground[layer, less] = shape if shape.is_valid else shape.buffer(0)
        return self._ground[layer, less]


def lost(was, now, strip, thin, holes=()):
    """{layer: [the pieces of the ground that WAS {layer: Said} had and the fill NOW has not]}, where they are more than CRUMBS of the layer: beyond the STRIP {layer: mm}
    that a larger distance takes beside everything, what is narrower than THIN {layer: mm}, and the shapes HOLES, the rings round the pads that spokes cross"""
    from shapely.ops import unary_union
    out, rings = {}, unary_union(list(holes)) if holes else None
    for layer, had in was.items():
        w = thin.get(layer, 0.25) / 2.0
        gone = had.ground(layer, strip.get(layer, 0.0) + 0.01).difference(now.ground(layer, -0.01))
        # (thousands of slivers along the edges go first: twice the area over the way round is about the width)
        its = [g for g in getattr(gone, 'geoms', [gone]) if g.area > 0.05 and 2 * g.area / g.length > w / 2.0]
        its = [h if rings is None else h.difference(rings) for h in its]
        its = [p for h in its for g in [h.buffer(-w).buffer(w)] for p in getattr(g, 'geoms', [g]) if not p.is_empty]
        if sum(g.area for g in its) > CRUMBS * had.ground(layer).area:
            out[layer] = sorted(its, key=lambda g: (-g.area, g.bounds))
    return out


def pads_of(pcb, ids):
    """the pads of the nets IDS"""
    return [p for i in sorted(ids, key=lambda i: pcb.nets[i].name) for p in pcb.pads_by_net.get(i, ())]


def cut_off(pcb, ids, layer, said):
    """whether the fill SAID has a piece on the layer, beside its largest, with a pad of the nets IDS in it and neither a via nor a plated hole, by which it would be joined on another"""
    import shapely
    from geometry_utils import via_on_layer
    from kicad_parser import pad_is_plated_through
    pads = pads_of(pcb, ids)
    off = [(p.global_x, p.global_y) for p in pads if pad_is_plated_through(p)] + [(v.x, v.y) for v in pcb.vias if v.net_id in ids and via_on_layer(v, layer)]
    own = [(p.global_x, p.global_y) for p in pads if not p.drill and layer in p.layers]
    its = sorted((shapely.Polygon(q).buffer(0) for q in said.islands.get(layer, ()) if len(q) > 2), key=lambda g: g.area)[:-1]
    return any(shapely.contains_xy(g, own).any() and not (off and shapely.contains_xy(g, off).any()) for g in its) if own else False


def carries_much(pcb, ids, board):
    """[`hole`] of the plated holes of the nets IDS that carry a supply's or a power stage's current, by the board's record: those of
    the parts on a net recorded as a supply's way in (`supply_line`) or a power stage's output (`power_output`), and of a part whose
    recorded current is more than AMPERES. None recorded, none here: the spokes of four layers carry what most connectors do"""
    from circuit_record import on_record
    from kicad_parser import pad_is_plated_through
    from power_paths import load_power_analysis
    nets = {n for kind in ('supply_line', 'power_output') for row in on_record(pcb, kind, board) or () for n in row.get('nets') or ()}
    refs = {p.component_ref for net in pcb.nets.values() if net.name in nets for p in net.pads}
    roles, _currents = load_power_analysis(pcb, board)
    for ref, said in (roles or {}).items():
        ma = said.get('current_ma') or said.get('current_rating_ma') if isinstance(said, dict) else None
        if ma and ma > 1000.0 * AMPERES:
            refs.add(ref)
    return sorted({hole(p) for p in pads_of(pcb, ids) if p.component_ref in refs and pad_is_plated_through(p)})


def two_on_one_place(pcb):
    """whether two pads of the board lie on one place of a copper layer, each with a net or a clearance of its own (nine boards of 650): KiCad's fill stands off one of them alone, and
    whether that is far enough from the other, only its check tells"""
    from check_drc import pad_copper_layers
    at, copper = {}, pcb.board_info.copper_layers
    for f in pcb.footprints.values():
        for p in f.pads:
            at.setdefault((round(p.global_x, 3), round(p.global_y, 3)), []).append(p)
    return any((p.net_id, p.local_clearance) != (q.net_id, q.local_clearance) and pad_copper_layers(p, copper) & pad_copper_layers(q, copper)
               for its in at.values() for i, p in enumerate(its) for q in its[i + 1:])


def asks_for_spokes(pcb, ids, board):
    """whether a pad of the nets IDS is joined by spokes though the pours are solid: by its own word, or by a rule of the board's"""
    from kicad_exact_fill import _effective_sibling
    rules = _effective_sibling(board, '.kicad_dru')
    if rules:
        with open(rules, encoding='utf-8', errors='replace') as f:
            if 'zone_connection' in f.read():
                return True
    return any(getattr(p, 'zone_connection', None) in ('thermal', 'thru_hole_only') for p in pads_of(pcb, ids))


def in_one_pad(pcb, ids):
    """[`hole`] of the plated holes of the nets IDS of which several stand in the copper of one pad of their part: the vias under an exposed pad, that lead its heat into
    the planes, and those round a screw's hole. Nobody solders there, whatever number they carry. A pin has a pad of its own"""
    from check_drc import point_to_pad_distance
    from kicad_parser import pad_is_plated_through
    by, out = {}, set()
    for p in pads_of(pcb, ids):
        by.setdefault((p.component_ref, p.net_id), []).append(p)
    for pads in by.values():
        holes = [p for p in pads if pad_is_plated_through(p)]
        for q in pads if len(holes) > 1 else ():
            its = [p for p in holes if point_to_pad_distance(p.global_x, p.global_y, q) == 0.0] if q.size_x and q.size_y else ()
            out |= {hole(p) for p in its} if len(its) > 1 else set()
    return sorted(out)


def least_gaps(pcb, board):
    """{layer: mm}: how far the ground may stand off there at the most, for a track on it that was made for that gap; no other layer"""
    from pour_last import made_for_a_gap
    gaps, out = {i: mm for name, mm in made_for_a_gap(pcb, board).items() if mm for i, n in pcb.nets.items() if n.name == name}, {}
    for s in pcb.segments:
        if s.net_id in gaps and not s.graphic:
            out[s.layer] = min(gaps[s.net_id], out.get(s.layer, math.inf))
    return out


def settle(text, pcb, nets, board, given_text='', progress_callback=None, fills=None):
    """(the board's text with the pours of NETS as far off and joined as the module's text says, what was done: a dictionary).
    FILLS: those of the board so far"""
    from geometry_utils import pad_copper
    from kicad_parser import pad_is_plated_through
    from list_nets import board_grounds
    say = lambda what: progress_callback(0, 0, what) if progress_callback else None                           # noqa: E731
    its = own_pours(text, nets, given_text)
    did = {'nets': sorted({name_of(text[a:b].split('(polygon', 1)[0]) for a, b in blocks(text) if any(f'"{u}"' in text[a:b] for u, *_z in its)}), 'distance': {}, 'mm2': {},
           'spokes': None, 'holes': 0, 'by_spokes': {}, 'solid': [], 'open': [], 'fills': 0, 'left': ''}
    if not its:
        return text, {**did, 'left': 'no pour of the run on a ground net'}
    ids = {i for i, n in pcb.nets.items() if n.name in did['nets']}
    Said.asked, fills = 0, fills or Fills(board, {*board_grounds(pcb), *did['nets']})
    ask = lambda text_, near=False: Said(text_, board, did['nets'], near, fills)                               # noqa: E731
    say('The ground as it is filled...')
    near = two_on_one_place(pcb)
    spoked = asks_for_spokes(pcb, ids, board)
    was = ask(text, near)
    if was.open is None:
        return text, {**did, 'left': 'it cannot be filled'}
    layers, chosen, thin = list(dict.fromkeys(l for _u, l, _c, _t in its)), {u: c for u, _l, c, _t in its}, {l: t for _u, l, _c, t in its}
    most, asks, stands, way, last = least_gaps(pcb, board), list(layers), {l: was for l in layers}, None, (None, was)
    holds = lambda run: run.open is not None and run.open <= was.open                                        # noqa: E731
    words = {l: {l, *re.findall(r'\(\d+ "%s" \w+ "([^"]+)"' % re.escape(l), text)} for l in layers}          # (a board may have words of its own for its layers)
    # (what a layer gives up depends on its own distance alone: one fill tells it for all of them, and the next is asked for those alone that gave up something)
    for far in DISTANCES:
        had, way = way, {**chosen, **{u: max(c, min(far, most.get(l, far))) for u, l, c, _t in its if l in asks}}
        if way in (chosen, had):
            continue
        say('How far the ground may stand off...')
        run = ask(drawn(text, way), near)
        last = way, run
        gone = lost({l: was for l in asks}, run, {l: max(way[u] - c for u, l_, c, _t in its if l_ == l) for l in asks}, thin) if run.islands else asks
        # (nor may the pour break the distance it is given: of two pads on one place the fill stands off one alone, and too near to the other where that one has a smaller clearance of its own)
        gone = {*gone, *(l for l in asks if any(run.near[w] > was.near[w] for w in words[l]))}
        # (nor leave a pad that asks for spokes by its own word with too few: one of them ended in the strip between it and the next pad, which is no more)
        gone |= {l for l in asks if any(w in words[l] for w, _at in run.starved - was.starved)} if spoked else set()
        stands.update({l: run for l in asks if l not in gone})
        chosen.update({u: way[u] for u, l, _c, _t in its if l in asks and l not in gone})
        asks = [l for l in asks if l in gone]
    pads = {hole(p): p for p in pads_of(pcb, ids) if pad_is_plated_through(p)}
    much = sorted({*carries_much(pcb, ids, board), *in_one_pad(pcb, ids)})
    pads = {k: p for k, p in pads.items() if not getattr(p, 'zone_connection', None)}
    copper = {k: pad_copper(p) for k, p in pads.items() if k not in much}
    where = {(round(p.global_x, 2), round(p.global_y, 2)): k for k, p in pads.items()}

    def asked(gap, few):
        """(the text with the spokes over GAP and the holes FEW solid too, what is said of it, the holes that have to be solid besides)"""
        text_, open_ = drawn(text, chosen, gap, much + few), [k for k in copper if k not in few]
        fill = ask(text_)
        stay = {where[q] for _l, q in fill.starved if q in where} & set(open_)
        for link in [] if holds(fill) else [link for link in fill.loose if link not in was.loose]:
            # (of the two pads at its ends the one that the fill touches nowhere)
            ends = [where[q] for q in link if where.get(q) in open_]
            stay.update([k for k in ends if all(fill.ground(l).distance(copper[k]) > 0.02 for l in layers)] or ends)
        for piece in (g for its_ in lost(stands, fill, {}, thin, [copper[k].buffer(gap + 0.05) for k in open_]).values() for g in its_) if fill.open is not None else ():
            near = max(((copper[k].buffer(gap + 0.15).intersection(piece).area, k) for k in open_), default=(0.0, None))
            if near[0] > 0:
                stay.add(near[1])
        return text_, fill, sorted(stay)

    def let_go():
        """whether a pad has lost its last hold where no piece of note went, were it not for spokes. All layers go to the farthest distance at which it holds then, and those that no missing
        link names back to where they were, if it holds then too. The check names the pad, and the pour nearest to it on whatever layer; the pour alone: then it is the layer with a piece cut
        off that holds a pad"""
        nonlocal chosen, stands
        run = last[1] if last[0] == chosen else ask(drawn(text, chosen))
        if run.open is None or holds(run):
            return False
        named = [l for l in layers if any(run.ends.get(w) for w in words[l]) or words[l] & set(run.ends) and cut_off(pcb, ids, l, run)]
        ways = [w for d in DISTANCES[1:] for w in [{u: max(c, min(chosen[u], d)) for u, _l, c, _t in its}] if w != chosen]
        near, run = next(((w, r) for w in ways for r in [ask(drawn(text, w))] if holds(r)), ({u: c for u, _l, c, _t in its}, was))
        back = {u: near[u] if l in named else chosen[u] for u, l, _c, _t in its}
        again = ask(drawn(text, back)) if named and back != near else None
        chosen, run = (back, again) if again and holds(again) else (near, run)
        stands = dict.fromkeys(layers, run)
        return True
    let_go()
    say('Spokes for the soldered pins of the ground...')
    # (the gap at which the fewest holes have to be solid, the widest of those: none is asked for after one that needs none. A hole joined solid changes the fill round the
    # one beside it, so each is asked again until none has too few spokes and no piece is given up; and the one with the fewest so far is followed first, for none gets fewer on its way)
    ways = {GAPS[0]: ([], asked(GAPS[0], []))}      # {gap: (the holes it needs solid, what `asked` said with those it had)}
    for g in GAPS[1:]:
        if not all(got[2] for _few, got in ways.values()):
            break
        ways[g] = [], asked(g, [])
    while True:
        gap = min(ways, key=lambda g: (len(ways[g][0]) + len(ways[g][1][2]), -g))
        few, (text_, fill, stay) = ways[gap]
        if not stay:
            break
        ways[gap] = few + stay, asked(gap, few + stay)
    if not holds(fill):
        gap, text_, few, fill = None, drawn(text, chosen), [], None
    by_layer = {l: min(chosen[u] for u, l_, _c, _t in its if l_ == l) for l in layers}
    solid, now = [k for k in much + few if k in pads] if gap else [], {l: fill or stands[l] for l in layers}
    did.update(distance=by_layer, mm2={l: [round(x.ground(l).area) for x in (was, now[l])] for l in layers}, spokes={'width': SPOKE, 'gap': gap} if gap else None,
               holes=len(pads) - len(solid) if gap else 0, by_spokes={q: k for q, k in where.items() if k not in solid} if gap else {}, solid=[f'{k[0]}.{k[1]}' for k in solid], open=[was.open, max(x.open for x in now.values())], fills=Said.asked)
    return text_, did


def finish(text, pcb, nets, board, given_text='', size=None, drill=None, progress_callback=None):
    """(the board's TEXT as it ships, what was done: `settle`'s, with the ties). With the SIZE and DRILL of a via the ground of the layers is tied (ground_ties) before anybody asks how far
    it may stand off, since a field, or a piece that hangs on a neck, is held by its tie at a distance that would lose it; and once more where the pours have changed, for a signal's return
    current finds other gaps in a ground that stands farther off. So all is tied as it ships, and a board finished again gets none more.

    A tie of that second look may go into a piece that hung on one hole alone, beside another such piece: to KiCad the hole has a spoke too few then, for one that ends in a piece with nothing
    else on it does not count beside one that ends in the ground. So the board with those ties is asked about too, and such a hole is joined solid (seven of 580 boards)"""
    import ground_ties as GT
    from list_nets import board_grounds
    fills = Fills(board, {*board_grounds(pcb), *nets})

    def tied(text, places=None):
        """(TEXT with the ties it lacks, what is said of them, where a via may stand)"""
        def filled():
            fill = fills.ask(text, every=True)
            return fill and fills.fields_of(fill)
        ground, why = GT.of_board(pcb, board, size, drill, text, places, progress_callback, filled)
        if ground is None:
            return text, {**GT.NONE, 'left': why}, places
        ground.fields()
        vias, said = GT.all_ties(ground)
        pcb.vias.extend(vias)
        return GT.with_vias(text, pcb, vias), said, ground.places
    def whole(did):
        """DID, without a count of what is open at the end where the fills did not read all: whoever asks next has KiCad fill the board then"""
        did.pop('by_spokes')
        return {**did, 'open': [did['open'][0], None]} if fills.unread and did['open'] else did
    if not size:
        text, did = settle(text, pcb, nets, board, given_text, progress_callback, fills)
        return text, whole(did)
    text, ties, places = tied(text)
    new, did = settle(text, pcb, nets, board, given_text, progress_callback, fills)
    if new != text:
        had = ties['ties']
        new, ties, _places = tied(new, places)
        run = Said(new, board, did['nets'], fills=fills) if ties['ties'] and did['open'] else None
        while run and run.open is not None:
            did['fills'], did['open'] = did['fills'] + 1, [did['open'][0], run.open]
            few = sorted(k for k in (did['by_spokes'].pop(q, None) for q in {q for _l, q in run.starved}) if k)
            if not few:
                break
            new, did['holes'] = drawn(new, solid=few), did['holes'] - len(few)
            did['solid'] += [f'{k[0]}.{k[1]}' for k in few]
            run = Said(new, board, did['nets'], fills=fills)
        ties['ties'] = had + ties['ties']
    did.update({k: v for k, v in ties.items() if k != 'left'}, tied=GT.in_words(ties))
    return new, whole(did)


def in_words(did):
    """what was DONE, in one line"""
    tied = '; ' + did['tied'] if did.get('ties') else ''
    if did['left']:
        return 'as it was, ' + did['left'] + tied
    far = {}
    for layer, mm in did['distance'].items():
        far.setdefault(mm, []).append(layer)
    kept = [sum(v[k] for v in did['mm2'].values()) for k in (0, 1)]
    return (', '.join(f"{'/'.join(ls)} {mm:g} mm" for mm, ls in sorted(far.items(), reverse=True)) + f" off the other nets, {100.0 * kept[1] / max(kept[0], 1):.0f} % of its area kept"
            + (f"; {did['holes']} soldered pin(s) by spokes" if did['holes'] else '') + (f", {len(did['solid'])} hole(s) solid" if did['solid'] else '') + tied)


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    from copy_board import copy_siblings
    from kicad_parser import parse_kicad_pcb
    from list_nets import board_grounds
    from progress_stages import line_callback
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--net', nargs='+', metavar='NAME', help='the nets whose pours change (default: every ground of the board)')
    p.add_argument('--given', metavar='BOARD', help='the board the run was given: a pour it has as well stays as it is')
    p.add_argument('--via-size', type=float, help='tie the ground of the layers with vias of this size, in mm, where they gain something (ground_ties.py; default: no tie is laid)')
    p.add_argument('--via-drill', type=float, help='their drill, in mm')
    args = p.parse_args()
    if (args.via_size is None) != (args.via_drill is None):
        p.error('--via-size and --via-drill go together')
    pcb = parse_kicad_pcb(args.input)
    unknown = [n for n in args.net or () if n not in {x.name for x in pcb.nets.values()}]
    if unknown:
        p.error(f"no net {', '.join(unknown)} on the board")
    with open(args.input, encoding='utf-8', newline='') as f:
        text = f.read()
    given = ''
    if args.given:
        with open(args.given, encoding='utf-8') as f:
            given = f.read()
    new, did = finish(text, pcb, set(args.net or board_grounds(pcb)), args.input, given, args.via_size, args.via_drill, line_callback())
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(new)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    did['said'] = in_words(did)
    print(f"Ground: {did['said']}", flush=True)
    print('JSON_SUMMARY: ' + json.dumps(did), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
