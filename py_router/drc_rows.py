"""check_drc.py's rows out of what the compiled check finds (grid_router.BoardCheck, board_check.py): copper beside copper, holes, the board's
edge, the sizes of tracks and vias.

The compiled check says which two things stand too near one another, how much is asked of them by the board's classes and rules, and what there
is. `rows` gives each finding the name and the keys check_drc.py has always had for it: NAMES is the whole table. What KiCad says of a part's
own drawn copper, of a tied pad and of the like is sorted out by check_drc's own functions, as before: such rows are `accepted`.
"""
import collections
import math

import check_drc as cd
from board_check import BoardCheck, beside, on_front, rules_of
from design_rules import laser_drilled_span, parse_dru, part_scoped_clearance_rule
from fab_tiers import aspect_ratio_for_drill, physical_fab_floor
from geometry_utils import via_copper_layers
from kicad_dru import read_board_track_clearances
from kicad_parser import hole_ring_on, pad_drill_capsule
from margin_layer import asked as margin_asked
from routing_defaults import NPTH_TO_TRACK_CLEARANCE

#: (KiCad's kind, the one thing, the other) -> the name of the row. What is drawn in copper, and an arc, is a track here, as everywhere in
#: check_drc; '{copper}-hole' is named by whose copper it is, and two drills of one net by that too
NAMES = {
    **{(kind, *two): name for kind in ('clearance', 'shorting_items', 'tracks_crossing') for two, name in (
        (('track', 'track'), 'segment-segment'), (('track', 'via'), 'via-segment'), (('pad', 'track'), 'pad-segment'),
        (('via', 'via'), 'via-via'), (('pad', 'via'), 'pad-via'), (('pad', 'pad'), 'pad-pad'))},
    **{('hole_clearance', copper): f'{copper}-hole' for copper in ('track', 'via', 'pad')},
    ('hole_to_hole', 'via', 'via'): 'via-drill-hole', ('hole_to_hole', 'pad', 'via'): 'pad-drill-via-drill',
    ('holes_co_located', 'via', 'via'): 'via-drill-hole', ('holes_co_located', 'pad', 'via'): 'pad-drill-via-drill',
    ('copper_edge_clearance', 'track'): 'segment-board-edge', ('copper_edge_clearance', 'via'): 'via-board-edge', ('copper_edge_clearance', 'pad'): 'pad-board-edge',
    ('track_width', 'track'): 'track-width', ('via_diameter', 'via'): 'via-size', ('annular_width', 'via'): 'via-annular',
    ('drill_out_of_range', 'via'): 'via-drill-size', ('microvia_drill_out_of_range', 'via'): 'via-drill-size'}
KIND = {'arc': 'track', 'drawn': 'track'}
Found = collections.namedtuple('Found', 'bad accepted within by_laser unread')
SIZES = ('track_width', 'annular_width', 'via_diameter', 'drill_out_of_range', 'microvia_drill_out_of_range')
#: ...and the order the rows come in: by kind, and by which thing is looked at first
ORDER = ('segment-segment', 'of one net', 'via-segment', 'via-via', 'pad-segment', 'pad-via', 'pad-pad', 'via-drill-hole', 'pad-drill-via-drill', 'hole', 'segment-board-edge', 'via-board-edge', 'pad-board-edge', 'track_width', 'sizes')


def asked(project, names, clearance, net_clearances, least):
    """What BoardCheck.check is to judge by, for a grade at CLEARANCE: the PROJECT (a .kicad_pro as JSON) of a board whose nets are NAMES, each net's class at what the grade holds it
    to (NET_CLEARANCES by name; a class below the board's Default one keeps its own), and LEAST in place of Board Setup's values of that name"""
    its, classes, class_of, _severities = rules_of(project, names)
    given = ((project.get('board') or {}).get('design_settings') or {}).get('rules') or {}
    # (of a size the project does not name the fab's stands alone)
    its.update({k: v if isinstance(v := given.get(k), (int, float)) else 0.0 for k in ('min_clearance', 'min_track_width', 'min_via_diameter', 'min_through_hole_diameter', 'min_via_annular_width', 'min_hole_to_hole')})
    its.update(least)
    default = next((c['clearance'] for c in (project.get('net_settings') or {}).get('classes') or () if c.get('name') == 'Default' and c.get('clearance')), 0.0)
    if clearance > max(default, its['min_clearance']) + 1e-9:
        default = 0.0
    held = {}
    for k, name in enumerate(names):
        own = (net_clearances or {}).get(name, 0.0)
        at = own if own > clearance or 0.0 < own < min(default, clearance) - 1e-9 else clearance
        if (class_of[k], at) not in held:
            held[class_of[k], at] = len(classes)
            c = classes[class_of[k]]
            classes.append(dict(c, clearance=at, diff_pair_gap=c['diff_pair_gap'] if c['clearance'] and c['diff_pair_gap'] and c['diff_pair_gap'] < c['clearance'] else None))
        class_of[k] = held[class_of[k], at]
    return its, classes, class_of


def size_floors(pcb, sizes=(None, None, None)):
    """({a track's least width, a via's least size, drill and ring: what the fab can make, whatever the board's rules say, or SIZES (width, size, drill) where
    they are given}, the aspect ratio a hole through the whole of this thick board is held to, None where that asks for no wider drill). `through` is the
    drill of a via through the whole board, `hole` of any other"""
    layers = len(getattr(pcb.board_info, 'copper_layers', None) or ()) or 2
    flat, through = (physical_fab_floor(layers, thickness=t) for t in (None, getattr(pcb.board_info, 'board_thickness', None)))
    track, via, drill = sizes
    return ({'track': flat['track_width'] if track is None else track, 'via': flat['via_diameter'] if via is None else via, 'hole': flat['via_drill'] if drill is None else drill,
             'through': through['via_drill'] if drill is None else drill, 'ring': max(0.0, (flat['via_diameter'] - flat['via_drill']) / 2)},
            aspect_ratio_for_drill(flat['via_drill'], layers) if through['via_drill'] > flat['via_drill'] + 1e-9 else None)


def floors(pcb, clearance, hole_clearance, holes_apart=0.0):
    """What check_drc holds copper to beside its sizes, whatever the board's rules say (mm): what it keeps from a hole with no copper round it,
    HOLE_CLEARANCE the board's own word for that; and how far drilled holes stand apart (HOLES_APART; where a rule says how far, at least what the fab can drill)"""
    fab = physical_fab_floor(len(getattr(pcb.board_info, 'copper_layers', None) or ()) or 2)
    return {'bare': hole_clearance or 0.0, 'bare_track': cd.npth_track_clearance(0.0, clearance, 0.0), 'bare_via': clearance,
            'peg': hole_clearance if (hole_clearance or 0.0) > clearance + 1e-9 else 0.0, 'one_net': clearance, 'every_hole': 1.0,
            'apart': holes_apart, 'apart_ruled': fab.get('hole_to_hole') or 0.0}


def laid(pcb):
    """The tracks and vias of PCB as a board file writes them"""
    net = {i: '"' + n.name.replace('\\', '\\\\').replace('"', '\\"') + '"' for i, n in pcb.nets.items()}
    return '\n'.join([f'(segment (start {s.start_x:.6f} {s.start_y:.6f}) (end {s.end_x:.6f} {s.end_y:.6f}) (width {s.width:.6f}) (layer "{s.layer}") (net {net.get(s.net_id, chr(34) * 2)}))'
                      for s in pcb.segments if not s.graphic]
                     + [f'(via {"" if v.via_type == "through" else v.via_type} (at {v.x:.6f} {v.y:.6f}) (size {v.size:.6f}) (drill {v.drill:.6f}) (layers {" ".join(chr(34) + l + chr(34) for l in v.layers)}) '
                        f'(net {net.get(v.net_id, chr(34) * 2)}))' for v in pcb.vias]).encode('utf-8')


def rows(pcb_file, pcb, clearance, hole_to_hole_clearance, edge, hole_clearance, clearance_margin=0.05, via_hole_clearance=None, check_sizes=True,
         size_margin=0.0, check_pad_edge=False, net_clearances=None, nets=None, sizes=(None, None, None), respect_edge_severity=True, given=False):
    """The rows that count, those KiCad says and check_drc accepts, [the two nets and the shortfall of each pair within the tolerance], how many pairs of
    holes drilled by laser stand nearer together than others may, and the names of the board's rules that were not read (`Found`).

    EDGE: what copper keeps from the board's edge. NETS: only rows with one of these in them (net ids; None: all). GIVEN: the tracks and vias of PCB are not
    those of the file. SIZES: `size_floors`. The rest as in check_drc.run_drc"""
    hole = hole_clearance if via_hole_clearance is None else via_hole_clearance
    with open(pcb_file, 'rb') as f:
        on = BoardCheck(f.read(), laid(pcb) if given else None)
    # (the steps route by the rules of a file KiCad refuses, and this judges by them too: run_drc says so)
    project, rules, _ = beside(pcb_file, all_the_same=True)
    its, classes, class_of = asked(project, on.nets(), clearance, net_clearances, {'min_hole_clearance': hole or 0.0, 'min_copper_edge_clearance': edge, **on_front(rules)})
    least, aspect = size_floors(pcb, sizes)
    own = {**least, **floors(pcb, clearance, hole_clearance, hole_to_hole_clearance)}
    got = on.check(its, classes, class_of, rules, {}, as_written=True, floors=own)
    its = _Rows(pcb, clearance, clearance_margin, nets, hole_to_hole_clearance, check_pad_edge, size_margin, cd.project_rule_severities(pcb_file), given, own)
    its.of_class = {name: classes[k]['clearance'] for name, k in zip(on.nets(), class_of)}
    its.of_tracks = {r.name for r in read_board_track_clearances(pcb_file)[0]} if rules else ()
    its.hole_least = hole or 0.0
    its.placed = {r.name for r in (parse_dru(rules)[0] if rules else ()) if r.courtyard_condition is not None or r.area_scoped_condition is not None or part_scoped_clearance_rule(r)}
    its.aspect = aspect
    to_edge = not (respect_edge_severity and cd.edge_clearance_severity(pcb_file) == 'ignore')
    its.of([r for r in got['violations'] + got['ours'] if (to_edge or r['type'] != 'copper_edge_clearance') and (check_sizes or r['type'] not in SIZES)])
    if to_edge:
        its.off_the_board(edge)
    for r in its.at_edge.values():
        (its.accepted if 'accepted' in r else its.bad).append(r)
    its.areas()
    return Found(its.bad, its.accepted, its.within, its.by_laser, {r if isinstance(r, str) else r[0] for r in got['unread_rules']})


class _Rows:
    def __init__(self, pcb, clearance, margin, nets, holes_apart, pad_edge, size_margin, severities, given=False, own=None):
        self.pcb, self.clearance, self.margin, self.nets, self.holes_apart, self.pad_edge, self.size_margin, self.severities = pcb, clearance, margin, nets, holes_apart, pad_edge, size_margin, severities
        self.bad, self.accepted, self.within, self.worst, self.unnamed, self.own = [], [], [], {}, None, own or {}
        self.hole_least = 0.0
        self.placed, self.of_tracks, self.of_class, self.aspect, self.by_laser = (), (), {}, None, 0
        self.layers = [l for l in pcb.board_info.copper_layers or () if l.endswith('.Cu')]
        cd._build_graphic_unification(pcb)
        self.things, self.place, self.part, self.pads_at = collections.defaultdict(list), {}, {}, {}
        name = lambda q: q.uuid if len(q.uuid) == 36 else ''                                                                                # noqa: E731
        for k, s in enumerate(pcb.segments):
            self.things['' if given and not s.graphic else name(s)].append(s)
            self.place[id(s)] = k
        for k, v in enumerate(pcb.vias):
            self.things[name(v)].append(v)
            if given and name(v):
                self.things[''].append(v)
            self.place[id(v)] = k
        for net, pads in pcb.pads_by_net.items():
            for p in pads:
                self.things[name(p)].append(p)
                self.place[id(p)] = len(self.place)
        for key, fp in pcb.footprints.items():
            for p in fp.pads:
                self.part[id(p)] = key
                self.pads_at[id(p)] = len(self.pads_at)
        self.filled = {m.uuid: shape for shape in cd.filled_graphic_shapes(pcb) for m in shape.members}
        self.pads = [p for fp in pcb.footprints.values() for p in fp.pads if p.pad_type != 'np_thru_hole' and p.size_x and p.size_y]

    def of(self, found):
        """FOUND, the compiled check's findings, as rows that count, rows accepted, and what is within the tolerance"""
        seen, self.forbidden = set(), {}
        self.rings, self.outer, self.cutouts = cd.board_edge_geometry(self.pcb.board_info)
        if not self.rings and self.pcb.board_info.board_bounds:
            x0, y0, x1, y1 = self.pcb.board_info.board_bounds
            self.rings = self.outer = [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]]
        self.at_edge = {}
        its = []
        for r in found:
            who = [(KIND.get(i['kind'], i['kind']), i) for i in r['items']]
            if all(k in ('track', 'via', 'pad', 'line', 'margin') for k, _ in who):
                # (of one pair on several layers the worst first: it is the row)
                its.append((self.turn(r, who), r.get('found', 0.0) - r.get('asked', 0.0), len(its), r, who))
        for *_, r, who in sorted(its, key=lambda t: t[:3]):
            getattr(self, {'clearance': 'copper', 'shorting_items': 'copper', 'tracks_crossing': 'copper', 'hole_clearance': 'hole', 'hole_to_hole': 'drills', 'holes_co_located': 'drills',
                           'copper_edge_clearance': 'by_edge', 'items_not_allowed': 'not_allowed', **dict.fromkeys(SIZES, 'size')}.get(r['type'], 'nothing'))(r, who, seen)

    def turn(self, r, who):
        """when the finding R comes: its kind's place in ORDER, then those of its things on the board"""
        at = {k: [] for k in ('track', 'via', 'pad', 'line', 'margin')}
        for k, i in who:
            at[k] += [self.place[id(p)] for p in self.pieces(i)[:1]] if k not in ('line', 'margin') else []
        of = sorted(k for k, _ in who)
        name = ('of one net' if r.get('ours') and r['by'][0] == 'floor' else 'hole' if r['type'] == 'hole_clearance' else 'track_width' if r['type'] == 'track_width' else 'sizes' if r['type'] in SIZES else
                NAMES.get((r['type'], who[-1][0])) if r['type'] == 'copper_edge_clearance' else NAMES.get((r['type'], *of)))
        if name not in ORDER:
            return len(ORDER), 0
        if name == 'hole':
            (k, h), (_, c) = who[r['hole']], who[1 - r['hole']]
            return ORDER.index(name), k != 'via', *([self.place[id(p)] for p in self.pieces(h)[:1]] + [self.place[id(p)] for p in self.pieces(c)[:1]])
        first, then = ('track', 'pad') if name == 'pad-segment' else ('via', 'track') if name == 'via-segment' else ('via', 'pad') if name in ('pad-via', 'pad-drill-via-drill') else (of[0], '')
        return ORDER.index(name), *(at[first] and sorted(at[first])), *(sorted(at[then]) if then else ()), *([SIZES.index(r['type'])] if name == 'sizes' else [])

    def pieces(self, i):
        """What the thing I of a finding is on the board: the one via or pad, the track, all the pieces of an arc or of something drawn"""
        if len(i['uuid']) == 36:
            its = self.things.get(i['uuid']) or []
            # (two pads of a file may have one uuid: that which stands there)
            return its if len(its) < 2 or i['kind'] not in ('pad', 'via') else [q for q in its if math.dist(self.stands(q), (i['pos']['x'], i['pos']['y'])) < 2e-6] or its
        if self.unnamed is None:
            self.unnamed = self.by_place(self.things.pop('', ()))
        at = i.get('ends') or (i['pos']['x'], i['pos']['y'])
        off = lambda q: max(abs(a - b) for a, b in zip(q[0], at))                                                                       # noqa: E731
        # (the box round what is drawn both reckon from its lines; all else lies where the file says, to a nanometre. The reader gives a pad that is a
        # bare hole no number)
        for name in (i['layer'] if 'ends' in i else i.get('number'), ''):
            best = min(self.unnamed.get((i['kind'], name), ()), key=off, default=None)
            if best and off(best) < (0.002 if i['kind'] == 'drawn' else 2e-6):
                return best[1]
        return []

    @staticmethod
    def stands(q):
        """where the via or pad Q stands: a pad by its hole, if its copper is beside that"""
        return (q.x, q.y) if hasattr(q, 'x') else (q.global_x, q.global_y) if q.hole_x is None else (q.hole_x, q.hole_y)

    @classmethod
    def by_place(cls, things):
        """{(kind, its layer, or its number, or ''): [(where it lies, its pieces)]} of THINGS without a uuid of their own in the file"""
        by, last, shape = collections.defaultdict(list), None, []
        for s in things:
            if not hasattr(s, 'start_x'):
                by['via' if hasattr(s, 'x') else 'pad', getattr(s, 'pad_number', '')].append((cls.stands(s), [s]))
            elif s.graphic or s.arc:
                # (the pieces of one arc or shape follow one another, each from where the last one ends)
                on = last is not None and s.graphic_kind != 'line' and (last.arc, last.owner_ref, last.layer, last.graphic_kind, last.end_x, last.end_y) == (s.arc, s.owner_ref, s.layer, s.graphic_kind, s.start_x, s.start_y)
                last = s
                if on:
                    shape[-1].append(s)
                else:
                    shape.append([s])
            else:
                by['track', s.layer].append((cls.ends(s), [s]))
        for its in shape:
            if its[0].arc:
                by['arc', its[0].layer].append((cls.ends(its[0])[:2] + cls.ends(its[-1])[2:], its))
            else:
                xs, ys, r = [x for s in its for x in (s.start_x, s.end_x)], [y for s in its for y in (s.start_y, s.end_y)], cd.copper_width(its[0]) / 2
                by['drawn', its[0].layer].append(((min(xs) - r, min(ys) - r, max(xs) + r, max(ys) + r), its))
        return by

    def nothing(self, r, who, seen):
        """a kind that has no row here"""

    def net(self, i):
        n = self.pcb.nets.get(i)
        return n.name if n else f'net_{i}'

    def meant(self, *ids):
        return self.nets is None or any(i in self.nets for i in ids)

    def two(self, who):
        """The pieces of the two things of a finding, [(kind, pieces)] the kinds in the order of NAMES, the earlier on the board first"""
        both = [(k, self.pieces(i)) for k, i in who]
        return sorted(both, key=lambda b: (b[0], self.place[id(b[1][0])] if b[1] else 0))

    def priced(self, row, need, by):
        """ROW with what was asked of it, where that is more than the grade's own clearance or a rule asks it that binds by where a thing stands; and by whom,
        for its severity (`_by`, which run_drc takes off again)"""
        row['_by'] = by
        if need > self.clearance + 1e-9:
            row['required_mm'] = need
        if by and by[0] == 'rule' and by[1] in self.placed:
            row.update(required_mm=need, courtyard_rule=by[1], required_source=f"rule '{by[1]}'")
        return row

    def add(self, row, a, b):
        cd._append_per_item(self.bad, self.worst, row, a, b)

    def copper(self, r, who, seen):
        (ka, aa), (kb, bb) = self.two(who)
        name = NAMES[r['type'], ka, kb]
        need, layer = r.get('asked', 0.0), r['layer']
        if r.get('ours') and r['by'][0] == 'floor':
            name = {'via-via': 'vias_of_one_net', 'segment-segment': 'segments_of_one_net'}[name]
        self.beside = False
        for a in aa:
            for b in bb:
                # (an arc and what is drawn come in several pieces, and a finding of several layers once for each)
                if a is b or (name, id(a), id(b)) in seen or any(getattr(q, 'layer', layer) != layer for q in (a, b)) or not self.meant(a.net_id, b.net_id):
                    continue
                if 'segment' not in name:
                    seen.update(((name, id(a), id(b)), (name, id(b), id(a))))
                getattr(self, name.replace('-', '_'))(a, b, need, layer, r)
        # (nothing of it lies beside the lines that a shape is drawn with: it stands in the middle of a filled one)
        if not self.beside:
            for drawn, its in ((aa, bb), (bb, aa)):
                shape = self.filled.get(drawn[0].uuid) if drawn and its and getattr(drawn[0], 'graphic', False) else None
                if shape is not None and (name, 'in', its[0].uuid, drawn[0].uuid) not in seen and self.meant(drawn[0].net_id, its[0].net_id):
                    seen.add((name, 'in', its[0].uuid, drawn[0].uuid))
                    for a in its:
                        self.inside(name, shape, a, need, layer, r['by'])

    def inside(self, name, shape, a, need, layer, by):
        """a track, a via or a pad in the middle of what a part or the board has drawn and filled"""
        drawn, track, pad = shape.members[0], hasattr(a, 'start_x'), hasattr(a, 'pad_number')
        ends = ((a.start_x, a.start_y), (a.end_x, a.end_y), ((a.start_x + a.end_x) / 2, (a.start_y + a.end_y) / 2)) if track else ((a.global_x, a.global_y) if pad else (a.x, a.y),)
        at = next((q for q in ends if shape.contains(*q)), None)
        if at is None:
            return
        if cd._graphic_pair_is_same_net(drawn, a if track else None, drawn.net_id, a.net_id, **({'pad': True} if pad else {})):
            self.own_copper(drawn, a, a.net_id, layer, 0.0, at)
            return
        if not pad and self.forced(drawn, a, a.net_id, layer, at, need, -1.0):
            return
        over = need + shape.boundary_distance(*at) + (0.0 if pad else (a.width if track else a.size) / 2)
        row = {'type': name, 'net1': self.net(a.net_id), 'net2': self.net(drawn.net_id), 'item2': cd.graphic_item_label(drawn), 'layer': layer, 'overlap_mm': over, 'inside_filled': True}
        if track:
            row.update(item1='', no_net=a.net_id == 0 or drawn.net_id == 0, loc1=self.ends(a), loc2=shape._bbox, closest_pt1=at, closest_pt2=at)
        elif pad:
            row.update(no_net=a.net_id == 0 or drawn.net_id == 0, pad_loc=at, pad_ref=self.pad_name(a), seg_loc=shape._bbox, closest_pt=at)
        else:
            row.update(via_loc=at, seg_loc=shape._bbox)
        self.bad.append(self.priced(row, need, by))

    def own_copper(self, drawn, other, net, layer, gap, at):
        owner = cd._footprint_own_copper_owner(drawn, other if hasattr(other, 'start_x') else None, drawn.net_id, net)
        if owner:
            self.accepted.append(cd._footprint_own_copper_row(self.pcb, owner, net, layer, gap, at))

    def segment_segment(self, a, b, need, layer, r):
        if self.place[id(a)] > self.place[id(b)]:
            a, b = b, a
        m, n = a.net_id, b.net_id
        bad, over, p, q = cd.check_segment_overlap(a, b, need, self.margin)
        self.beside = self.beside or over > 0
        one = cd._graphic_pair_is_same_net(a, b, m, n)
        if not bad and over > 0 and not one:
            self.within.append((m, n, over))
        if bad and one:
            drawn, other = (a, b) if a.graphic else (b, a)
            self.own_copper(drawn, other, other.net_id, layer, need - over, p)
        elif bad and cd._FORCED_WINDOWS and self.forced(*((a, b, n) if a.graphic else (b, a, m)), layer, p, need, need - over):
            pass
        elif bad:
            row = {'type': 'segment-segment', 'net1': self.net(m), 'net2': self.net(n), 'item1': cd.graphic_item_label(a), 'item2': cd.graphic_item_label(b),
                   'no_net': m == 0 or n == 0, 'layer': layer, 'overlap_mm': over, 'loc1': self.ends(a), 'loc2': self.ends(b), 'closest_pt1': p, 'closest_pt2': q}
            # (far enough apart for their classes, and not for a rule of the board's between two tracks)
            least = max(self.of_class.get(self.net(k), self.clearance) for k in (m, n))
            if r['by'][0] == 'rule' and r['by'][1] in self.of_tracks and need - over >= least - cd._grade_tol(least, self.margin):
                row.update(type='segment-segment-track-rule', track_rule=r['by'][1])
            self.add(self.priced(row, need, r['by']), a, b)
        crosses, at = cd.segments_cross(a, b, touching=not (a.graphic or b.graphic))
        if crosses and not cd._graphic_own_pad_pair(a, b, m, n):
            # (three tracks through one point cross there once for each two nets)
            key = ('crossing', min(m, n), max(m, n), layer, round(at[0], 3), round(at[1], 3))
            if key not in self.worst:
                self.worst[key] = True
                self.bad.append({'type': 'segment-crossing', 'net1': self.net(m), 'net2': self.net(n), 'item1': cd.graphic_item_label(a), 'item2': cd.graphic_item_label(b),
                                 'no_net': m == 0 or n == 0, 'layer': layer, 'cross_point': at, 'loc1': self.ends(a), 'loc2': self.ends(b), '_by': r['by']})

    def segments_of_one_net(self, a, b, need, layer, r):
        if self.place[id(a)] > self.place[id(b)]:
            a, b = b, a
        crosses, at = cd.segments_cross(a, b)
        if crosses:
            net = self.net(a.net_id)
            self.bad.append({'type': 'segment-crossing-same-net', 'net1': net, 'net2': net, 'layer': layer, 'cross_point': at, 'loc1': self.ends(a), 'loc2': self.ends(b)})

    def vias_of_one_net(self, a, b, need, layer, r):
        self.via_via(a, b, need, layer, r, 'via-via-same-net')

    @staticmethod
    def ends(s):
        return s.start_x, s.start_y, s.end_x, s.end_y

    def forced(self, drawn, copper, net, layer, at, need, gap):
        """whether copper meets what is drawn only where no way leads round it: an accepted row"""
        row = cd._forced_accept(self.pcb, drawn, copper, net, layer, at, need, self.margin, gap)
        if row:
            self.accepted.append(row)
        return row is not None

    def via_segment(self, s, v, need, layer, r):
        bad, over = cd.check_via_segment_overlap(v, s, need, self.margin)
        self.beside = self.beside or over > 0
        one = cd._graphic_pair_is_same_net(s, None, s.net_id, v.net_id)
        if not bad and over > 0 and not one:
            self.within.append((v.net_id, s.net_id, over))
        if bad and one:
            self.own_copper(s, v, v.net_id, layer, need - over, (v.x, v.y))
        elif bad and not (cd._FORCED_WINDOWS and self.forced(s, v, v.net_id, layer, (v.x, v.y), need, need - over)):
            self.add(self.priced({'type': 'via-segment', 'item2': cd.graphic_item_label(s), 'net1': self.net(v.net_id), 'net2': self.net(s.net_id), 'layer': layer,
                                  'overlap_mm': over, 'via_loc': (v.x, v.y), 'seg_loc': self.ends(s)}, need, r['by']), v, s)

    def pad_segment(self, p, s, need, layer, r):
        bad, over, at = cd.check_pad_segment_overlap(p, s, need, self.layers or [layer], self.margin)
        self.beside = self.beside or over > 0
        one = cd._graphic_pair_is_same_net(s, None, s.net_id, p.net_id, pad=True)
        if not bad and over > 0 and not one:
            self.within.append((p.net_id, s.net_id, over))
        if not bad:
            return
        # (a pad that is tied to one of the track's net: KiCad lets the track come to it or not by which of the two it asks about first, and where
        # the net's own pad lies inside the other one nothing else is left)
        tied = (id(p) in self.pcb.net_tie_exempt_pad_ids(s.net_id) and cd._net_tie_span_waived(self.pcb, s, s.net_id, p, self.clearance)
                and cd.net_tie_landing_forced(self.pcb, s.net_id, p))
        lies_on = self.pcb.overlaid_pads(s.net_id).get(id(p))
        touch = (tied or lies_on) and bool(cd.check_pad_segment_overlap(p, s, 0.0, self.layers or [layer], 0.0)[0])
        if tied:
            self.accepted.append(cd._net_tie_order_row(self.pcb, s, s.net_id, p, contact=touch))
        elif lies_on:
            row = cd._forced_contact_row(self.pcb, p, s.net_id, layer, (p.global_x, p.global_y), touch, s, lies_on[0][0])
            self.accepted.extend([row] if row else [])
        elif one:
            self.own_copper(s, p, p.net_id, layer, need - over, at or (p.global_x, p.global_y))
        else:
            self.add(self.priced({'type': 'pad-segment', 'item2': cd.graphic_item_label(s), 'no_net': p.net_id == 0 or s.net_id == 0, 'net1': self.net(p.net_id), 'net2': self.net(s.net_id),
                                  'layer': layer, 'overlap_mm': over, 'pad_loc': (p.global_x, p.global_y), 'pad_ref': self.pad_name(p), 'seg_loc': self.ends(s), 'closest_pt': at}, need, r['by']), p, s)

    @staticmethod
    def pad_name(p):
        return f'{p.component_ref}.{p.pad_number}'

    def via_via(self, a, b, need, layer, r, name='via-via'):
        if self.place[id(a)] > self.place[id(b)]:
            a, b = b, a
        bad, over = cd.check_via_via_overlap(a, b, need, self.margin)
        if bad:
            self.bad.append(self.priced({'type': name, 'net1': self.net(a.net_id), 'net2': self.net(b.net_id), 'overlap_mm': over, 'loc1': (a.x, a.y), 'loc2': (b.x, b.y)}, need, r['by']))
        elif over > 0 and a.net_id != b.net_id:
            self.within.append((a.net_id, b.net_id, over))

    def pad_via(self, p, v, need, layer, r):
        bad, over = cd.check_pad_via_overlap(p, v, need, self.layers or [layer], self.margin)
        if bad:
            self.bad.append(self.priced({'type': 'pad-via', 'net1': self.net(p.net_id), 'net2': self.net(v.net_id), 'overlap_mm': over, 'pad_loc': (p.global_x, p.global_y),
                                         'pad_ref': self.pad_name(p), 'via_loc': (v.x, v.y)}, need, r['by']))
        elif over > 0:
            self.within.append((p.net_id, v.net_id, over))

    def pad_pad(self, a, b, need, layer, r):
        parts = self.part.get(id(a)), self.part.get(id(b))
        own = parts[0] is not None and parts[0] == parts[1]
        if (self.pads_at[id(a)] > self.pads_at[id(b)]) if own else self.place[id(a)] > self.place[id(b)]:
            a, b, parts = b, a, parts[::-1]
        if own and cd.own_pad_pair_exemption(a, b, self.pcb.footprints[parts[0]].net_tie_groups):
            return
        bad, over, at = cd.check_pad_pad_overlap(a, b, need, self.layers or [layer], self.margin)
        if not bad:
            if over > 0:
                self.within.append((a.net_id, b.net_id, over))
            return
        row = self.priced({'type': 'pad-pad', 'net1': self.net(a.net_id), 'net2': self.net(b.net_id), 'no_net': a.net_id == 0 or b.net_id == 0, 'parts': list(parts), 'layer': layer, 'overlap_mm': over,
                           'pad_ref': self.pad_name(a), 'pad_ref2': self.pad_name(b), 'pad_loc': (a.global_x, a.global_y), 'pad_loc2': (b.global_x, b.global_y), 'closest_pt': at}, need, r['by'])
        if not own:
            self.bad.append(row)
            return
        # two pads of one part: a contact counts, a gap is how the part is made
        del row['parts']
        row.update(own_footprint=True, overlap_mm=round(over, 4), _pads=(parts[0], *(self.pads_at[id(p)] - self.pads_at[id(self.pcb.footprints[parts[0]].pads[0])] for p in (a, b))))
        if over >= need - 1e-9:
            self.bad.append(row)
        elif (said := cd.effective_severity('clearance', r['by'][2], self.severities)) != 'ignore':
            self.accepted.append(dict(row, accepted='own-footprint-gap', kicad_severity=said, required_mm=need, gap_mm=round(need - round(over, 4), 4), **({'rule': r['by'][1]} if r['by'][0] == 'rule' else {})))

    def hole(self, r, who, seen):
        which = r['hole']
        (_, h), (kind, c) = who[which], who[1 - which]
        holes, copper = self.pieces(h), self.pieces(c)
        need = r['asked']
        if not holes or not copper or need <= 0:
            return
        a = holes[0]
        via = not hasattr(a, 'pad_number')
        (x1, y1), (x2, y2), wide = ((a.x, a.y), (a.x, a.y), a.drill / 2) if via else pad_drill_capsule(a)
        off = {'track': lambda c: cd._seg_seg_dist_coords(x1, y1, x2, y2, *self.ends(c)) - cd.copper_width(c) / 2, 'via': lambda c: cd.point_to_segment_distance(c.x, c.y, x1, y1, x2, y2) - c.size / 2,
               'pad': lambda c: cd.segment_pad_gap(x1, y1, x2, y2, c)}[kind]
        b = min(copper, key=off) if len(copper) > 1 else copper[0]
        # (KiCad says of copper over the hole that there is nothing between them: the row has how far over it is, and in the middle of a filled drawing how deep)
        shape = self.filled.get(b.uuid) if kind == 'track' and b.graphic else None
        deep = max((shape.boundary_distance(*q) for q in ((x1, y1), (x2, y2)) if shape.contains(*q)), default=None) if shape else None
        gap = r['found'] or (off(b) if deep is None else -deep) - wide
        into = self.in_its_pad(a, b, kind, need, gap)
        if into is None:
            return
        need, known = into
        short = round(need - gap, 6)
        if not self.meant(a.net_id, b.net_id) or short <= cd._grade_tol(need, self.margin):
            return
        row = {'type': NAMES['hole_clearance', kind], 'net1': self.net(a.net_id), 'net2': self.net(b.net_id), 'hole_ref': 'via' if via else self.pad_name(a), 'hole_kind': 'via' if via else 'pad',
               'overlap_mm': short, 'hole_loc': ((x1 + x2) / 2, (y1 + y2) / 2), 'required_mm': need,
               'required_source': {'pad': 'pad override', 'rule': f"rule '{r['by'][1]}'"}.get(r['by'][0], self.of_bare(need, kind) if r['by'][0] == 'floor' else 'declared hole clearance')}
        row['_by'] = r['by']
        if r['by'][0] == 'rule':
            row['rule'] = r['by'][1]
        if kind == 'track':
            row.update(layer=b.layer, seg_loc=self.ends(b), **({'item2': cd.graphic_item_label(b)} if b.graphic else {}), **self.own_hole(a, b, via))
        elif kind == 'via':
            row['via_loc'] = b.x, b.y
        else:
            row.update(layer=r['layer'], pad_ref=self.pad_name(b), pad_loc=(b.global_x, b.global_y))
        row.update(known)
        key, into = ('hole', frozenset((id(a), id(b)))), self.accepted if 'accepted' in row else self.bad
        if key not in self.worst:
            self.worst[key] = len(into)
            into.append(row)
        elif short > into[self.worst[key]]['overlap_mm']:
            into[self.worst[key]] = row

    def in_its_pad(self, hole, copper, kind, need, gap):
        """(what is asked of COPPER beside the HOLE, the keys of an accepted row), where the hole stands in the middle of a pad of its part and asks more room
        round itself than that pad is wide: no copper of that pad's net reaches the pad without coming into it. None: nothing to say"""
        ring = getattr(hole, 'ring_in_pad', 0.0)
        about = [q for q in self.pcb.footprints[self.part[id(hole)]].pads if q is not hole and q.net_id and cd.point_to_pad_distance(hole.global_x, hole.global_y, q) <= 0.0] if ring else ()
        its = [q for q in about if q.net_id == copper.net_id]
        if its and kind == 'pad':
            return None
        on = [copper.layer] if kind == 'track' else via_copper_layers(copper, self.layers) if kind == 'via' else ()
        if not its or any(hole_ring_on(hole, l) for l in on):
            return need, {}
        else_ = max(self.hole_least, self.own['bare'], self.own['bare_via' if kind == 'via' else 'bare_track'])
        if round(else_ - gap, 6) > cd._grade_tol(else_, self.margin):
            return else_, {}
        return ring, {'accepted': 'forced-contact', 'pad_ref': self.pad_name(its[0]), 'ring_mm': ring, 'required_source': 'pad override', 'kicad_class': 'hole_clearance',
                      'why': "the hole stands in the pad and asks more room round itself than the pad is wide: no copper reaches the pad without it"}

    def of_bare(self, need, kind):
        """whose word the room is that KIND of copper keeps from a hole with no copper round it"""
        return ('declared hole clearance' if abs(need - self.own['bare']) < 1e-9 else 'NPTH fab floor' if kind == 'track' and abs(need - NPTH_TO_TRACK_CLEARANCE) < 1e-9
                else 'clearance')

    def own_hole(self, hole, drawn, via):
        """what a row is accepted for where the copper is a part's own drawing, and the hole that of its own pad or of the one net its pads give it"""
        if not drawn.graphic:
            return {}
        more = {'kicad_class': 'hole_clearance', 'kicad_report': cd._OWN_HOLE_KICAD_REPORT}
        if not via and cd.own_part_hole(drawn, self.part.get(id(hole))):
            return dict(more, accepted='own-part-hole', owner_ref=drawn.owner_ref, why="the part's own copper against its own pad's hole: no pose can create or remove it")
        if not drawn.net_id and hole.net_id and cd._FOOTPRINT_OWN_COPPER_NETS.get(drawn.owner_ref or '') == frozenset((hole.net_id,)):
            part = self.pcb.footprints.get(drawn.owner_ref)
            return dict(more, accepted='footprint-own-copper', owner=getattr(part, 'reference', '') or drawn.owner_ref, why="the part's copper is the net its own pads give it (#995); KiCad gives it none")
        return {}

    def drills(self, r, who, seen):
        (ka, aa), (kb, bb) = self.two(who)
        name = NAMES.get((r['type'], ka, kb))
        if name is None or not aa or not bb or (name, id(aa[0]), id(bb[0])) in seen:
            return
        a, b = aa[0], bb[0]
        seen.add((name, id(a), id(b)))
        laser = [q for q in (a, b) if not hasattr(q, 'pad_number') and laser_drilled_span(q.via_type, via_copper_layers(q, self.pcb.board_info.copper_layers), self.pcb.board_info.copper_layers)]
        need = r.get('asked', self.holes_apart)
        if kb == 'via' == ka:
            gap = math.hypot(a.x - b.x, a.y - b.y) - a.drill / 2 - b.drill / 2
        else:
            (x1, y1), (x2, y2), rad = pad_drill_capsule(a)
            gap = cd.point_to_segment_distance(b.x, b.y, x1, y1, x2, y2) - rad - b.drill / 2
        over = need - gap
        if not self.meant(a.net_id, b.net_id) or over <= cd._grade_tol(need, 0.05):
            return
        # (KiCad grades no two holes that are both drilled by laser: they are counted)
        if len(laser) == 2:
            self.by_laser += 1
            return
        row = {'type': name + ('-same-net' if ka == 'pad' and a.net_id == b.net_id else ''), 'net1': self.net(a.net_id), 'net2': self.net(b.net_id), 'overlap_mm': over}
        row.update(dict(loc1=(a.x, a.y), loc2=(b.x, b.y)) if ka == 'via' else dict(pad_loc=(a.global_x, a.global_y), pad_ref=self.pad_name(a), via_loc=(b.x, b.y)))
        what, rule, _severity = row['_by'] = r['by']
        if rule:
            row.update(required_mm=need, rule=rule, required_source=f"rule '{rule}'" if what == 'rule' else f"fab floor, over rule '{rule}'")
        if laser:
            row.update(laser_drilled=True, required_mm=need)
        self.bad.append(row)

    def by_edge(self, r, who, seen):
        (_, line), (kind, thing) = who
        its = self.pieces(thing)
        if not its or kind == 'pad' and not self.pad_edge or r['by'][0] == 'rule' and r['by'][2] == 'ignore':
            return
        what = {'pad': 'npth-slot', 'margin': 'Margin'}.get(line['kind'], 'edge')
        # (the fab's own floor is of the edge itself, not of a line on the Margin layer)
        need, is_ = r['asked'] if what != 'Margin' or r['by'][0] == 'rule' else min(r['asked'], margin_asked(self.pcb)), r['found']
        for a in its:
            # (of an arc or a shape in several pieces each that comes too near by itself)
            over = need - is_ if len(its) == 1 or what != 'edge' else need + cd.copper_width(a) / 2 - cd._segment_to_rings_distance(*self.ends(a), self.rings)
            if over <= 0.0 or not self.meant(a.net_id) or (id(a), what) in self.at_edge and self.at_edge[id(a), what]['overlap_mm'] >= over:
                continue
            row = {'type': NAMES['copper_edge_clearance', kind], 'net1': self.net(a.net_id), 'edge': what, 'overlap_mm': over, '_by': r['by']}
            past = next((q for q in ((a.start_x, a.start_y), (a.end_x, a.end_y)) if not cd._point_on_board(*q, self.outer, self.cutouts)), None) if kind == 'track' and a.graphic else None
            if past:
                row.update(edge='off-board', overlap_mm=need + cd.copper_width(a) / 2 + cd._point_to_rings_distance(*past, self.rings))
            row.update(dict(item1=cd.graphic_item_label(a), layer=a.layer, seg_loc=self.ends(a)) if kind == 'track' else dict(via_loc=(a.x, a.y)) if kind == 'via' else
                       dict(pad_ref=self.pad_name(a), pad_loc=(a.global_x, a.global_y)))
            if what == 'edge' and kind != 'pad' and not past and self.on_pads_as_near(a, need):
                row['accepted'] = 'edge-exempt-pad'
            elif kind == 'track' and a.graphic:
                row.update(accepted='immutable-graphic', _drawn=a)
            elif over <= cd._grade_tol(need, self.margin):
                row['accepted'] = 'quantization-margin'
            self.at_edge[id(a), what] = row

    def size(self, r, who, seen):
        (kind, thing), = who
        name = NAMES.get((r['type'], kind))
        its = self.pieces(thing)
        if name is None or not its:
            return
        a, need, is_ = its[0], r['asked'], r['found']
        if r['by'][0] == 'rule' and r['by'][2] == 'ignore':
            # (a rule that says to ignore a size decides it: what the fab can make holds all the same)
            need = self.own[{'track-width': 'track', 'via-size': 'via', 'via-annular': 'ring'}.get(name) or ('through' if a.via_type == 'through' else 'hole')]
            if is_ >= need:
                return
        if not self.meant(a.net_id) or abs(need - is_) <= max(self.size_margin, cd.SIZE_EPS_MM):
            return
        row = {'type': name, 'net1': self.net(a.net_id), '_by': r['by'] if need == r['asked'] else ('floor', '', None)}
        most = 'max' if is_ > need else 'min'
        if name == 'track-width':
            row.update(layer=a.layer, width=a.width, **{most + '_width': need}, seg_loc=self.ends(a))
        else:
            row.update({'via-size': lambda: dict(size=a.size, **{most + '_size': need}), 'via-drill-size': lambda: dict(drill=a.drill, **{most + '_drill': need}),
                        'via-annular': lambda: dict(size=a.size, drill=a.drill, ring=(a.size - a.drill) / 2, **{most + '_ring': need})}[name](), via_loc=(a.x, a.y))
            if a.via_type == 'micro' and name != 'via-annular':
                row['via_type'] = 'micro'
                if laser_drilled_span(a.via_type, via_copper_layers(a, self.pcb.board_info.copper_layers), self.pcb.board_info.copper_layers):
                    row['laser_drilled'] = True
            elif name == 'via-drill-size' and self.aspect and a.via_type == 'through' and a.drill > 0:
                row.update(aspect_ratio=round(self.pcb.board_info.board_thickness / a.drill, 2), max_aspect_ratio=self.aspect, board_thickness_mm=self.pcb.board_info.board_thickness)
        row['shortfall_mm'] = abs(need - is_)
        self.bad.append(row)

    def on_pads_as_near(self, a, need):
        """whether copper comes too near the edge only where it lies on a pad that stands as near to it: no way to the pad keeps off further"""
        track = hasattr(a, 'start_x')
        half, far = (a.width if track else a.size) / 2, cd._point_to_rings_distance
        long = math.hypot(a.end_x - a.start_x, a.end_y - a.start_y) if track else 0.0
        mid = ((a.start_x + a.end_x) / 2, (a.start_y + a.end_y) / 2) if track else (a.x, a.y)
        near = [p for p in self.pads if math.hypot(p.global_x - mid[0], p.global_y - mid[1]) <= long / 2 + half + p.size_x + p.size_y]
        gap = {id(p): min((far(x, y, self.rings) for x, y in cd._pad_perimeter_points(p)), default=far(p.global_x, p.global_y, self.rings)) for p in near}
        met = False
        steps = max(2, int(long / 0.05) + 1) if track else 0
        for k in range(steps + 1):
            x, y = (a.start_x + (a.end_x - a.start_x) * k / steps, a.start_y + (a.end_y - a.start_y) * k / steps) if track else mid
            off = far(x, y, self.rings) - half
            if off < need:
                met = True
                if not any(cd.point_to_pad_distance(x, y, p) <= half + 0.025 and gap[id(p)] <= off + 1e-6 for p in near):
                    return False
        return met

    def off_the_board(self, need):
        """KiCad has no word for copper that lies off the board, or in a cut-out of it, farther from the edge than it has to keep"""
        for a in (*(s for s in self.pcb.segments if not s.graphic), *self.pcb.vias) if self.rings else ():
            track = hasattr(a, 'start_x')
            for x, y in ((a.start_x, a.start_y), (a.end_x, a.end_y)) if track else ((a.x, a.y),):
                if self.meant(a.net_id) and not cd._point_on_board(x, y, self.outer, self.cutouts):
                    over = need + (a.width if track else a.size) / 2 + cd._point_to_rings_distance(x, y, self.rings)
                    self.at_edge[id(a), 'edge'] = {'type': ('segment' if track else 'via') + '-board-edge', 'net1': self.net(a.net_id), 'edge': 'off-board', 'overlap_mm': over,
                                                   **(dict(item1='', layer=a.layer, seg_loc=self.ends(a)) if track else dict(via_loc=(a.x, a.y)))}
                    break

    def not_allowed(self, r, who, seen):
        """a thing where a rule area or a rule forbids it: what it is is measured in `areas`"""
        for k, i in who:
            if k in ('track', 'via'):
                for a in self.pieces(i):
                    self.forbidden.setdefault(id(a), (a, []))[1].append(r)

    def areas(self):
        """The rows of what `not_allowed` was told of: how far a track or via reaches into an area, and the rule that forbids it"""
        its = [(a, found) for a, found in self.forbidden.values() if self.meant(a.net_id) and not getattr(a, 'graphic', False)]
        if not its:
            return
        tracks, vias = ([a for a, _ in its if hasattr(a, 'start_x') is track] for track in (True, False))
        self.bad += cd.keepout_census(self.pcb, self.layers, tol=cd._grade_tol(self.clearance, self.margin), segments=tracks, vias=vias)
        for a, found in its:
            for _what, rule, severity in (r['by'] for r in found if r['by'][0] == 'rule'):
                row = dict(item='track', layer=a.layer, seg_loc=self.ends(a)) if hasattr(a, 'start_x') else dict(item='via', layer=','.join(via_copper_layers(a, self.layers)), via_loc=(a.x, a.y))
                self.bad.append({'type': 'items-not-allowed', **row, 'net1': self.net(a.net_id), 'rule': rule, 'severity': severity})
                break
