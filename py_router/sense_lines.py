"""THE LINES BY WHICH A CHIP READS A CURRENT OR A VOLTAGE FAR AWAY: which they are, by the board's record (circuit_record, kind 'sensing') or by its circuit.

A current is read over a resistor of a few thousandths of an ohm. The chip has two inputs beside one another, one for each end of the resistor (one input, where the other end
is ground), and a line leads to each, straight or over a filter resistor. The net at an end of the resistor carries the load's current too, and a copper track is half a
thousandth of an ohm for each square of it: a line that leaves from the load's track reads that track as well. So it has to leave from the resistor's own pad. Where a net tie
stands at the resistor, or the resistor has two pads more for it, the line is a net of its own and leaves right in any case; a supply's voltage at its load is read so too.
The two lines carry millivolts: they run side by side, so that what one of them picks up the other does too.

TOLD BY THE CIRCUIT, where nothing is recorded:
- the resistor: its value says SENSE_MAX_OHM or less;
- the inputs: two pins of one chip beside one another, one on each end's net, straight or behind one resistor in series (less than a pull-up's). Of several, the two whose
  names differ by their sign alone (IN+, IN-; SRP, SRN), then those that are no supply's, then the nearest. A pin the chip has twice on that net carries the current (VIN, VIN)
  and reads nothing. Two supply pins read nothing: that resistor is a filter's;
- where one end is ground: a pin of the chip on the other end's net, beside what the current comes from (a transistor, a coil, a plug, the chip's own output);
- a net tie to a supply, a ground or such a resistor, or that resistor's own pad for it: its net leads to such an input and to nothing that takes a current. (A tie between two
  signals is a jumper.)
"""
import contextlib
import io
import math
import re
from dataclasses import dataclass

import _placer_path  # noqa: F401  (placement lives in py_placer/)
from circuit_record import Found, on_record
from crystals_and_antennas import copper_pads
from geometry_utils import point_to_segment_distance_seg as _off
from progress_stages import doing, ticking
from small_supplies import PULL_OHMS, ohms

#: A resistor of so many ohms and less is there to read a current by: the way of a load has two to twenty squares of copper (1 to 10 mOhm), a hundredth and more of it.
#: What the number bounds is where the line's start still counts, not how it is laid
SENSE_MAX_OHM = 0.2
#: What is no load on a net: it takes no steady current
_NO_LOAD = {'capacitor', 'test point', 'fiducial', 'mounting hole'}
_JUMPER = re.compile(r'(?:JP|SJ|SB|J|SW)\d')
_SUPPLY_PIN = re.compile(r'(?:[AD]|P)?V(?:CC|DD|BB|BAT|IN|S|M|\+)\w*|VS\+?|V\+|PWR\w*|SUPPLY', re.I)


@dataclass
class Leg:
    """One line to lay: from the pad START, the resistor's or the tie's, to the pad END, the chip's or that of the part in series. BRANCH: its net carries the load too, so
    that it may meet the net's other copper at START alone"""
    net_id: int
    start: object
    end: object
    branch: bool

    @property
    def mm(self):
        return math.hypot(self.start.global_x - self.end.global_x, self.start.global_y - self.end.global_y)


def _role(pcb, ref):
    from placement.roles import infer_role
    fp = pcb.footprints[ref]
    said = getattr(fp, '_sense_role', None)
    if said is None:
        said = infer_role(fp, ref.split('~')[0], None)['role']
        if said == 'unknown':
            said = 'integrated circuit' if len(copper_pads(fp)) >= 5 and not re.match(r'(?:J|P|X|CN|CON|K|SW|T|RN|RP|BT)\w*\d', ref) else said
        if re.match(r'R(?![NPTV]\d)[A-Z_]*\d', ref) and said != 'resistor' and len(copper_pads(fp)) in (2, 4):
            said = 'resistor'
        fp._sense_role = said
    return said


def _chip(pcb, ref):
    return _role(pcb, ref) in ('integrated circuit', 'regulator') and len(copper_pads(pcb.footprints[ref])) >= 5


def _function(pad):
    from placement.roles import pin_function_name
    return re.sub(r'[~{}]', '', pin_function_name(pad))


def _supply_pin(pad):
    """whether the chip is fed by PAD. (Not power_paths._is_supply_pad: to that VIN+ and VIN- are supplies, and they are what a chip reads a current by)"""
    return 'power' in (pad.pintype or '') or bool(_SUPPLY_PIN.fullmatch(_function(pad)))


def _mates(a, b):
    """whether two names differ by their sign alone: IN1+ and IN1-, SRP and SRN, SPA and SNA"""
    off = [{x, y} for x, y in zip(a.upper(), b.upper()) if x != y]
    return len(a) == len(b) and len(off) == 1 and off[0] in ({'+', '-'}, {'P', 'N'})


def _beside(fp, a, b):
    """whether the pads A and B of the chip FP stand beside one another: no more than one pin between them, along a row or round the package's end"""
    pads = [p for p in copper_pads(fp)]
    if str(a.pad_number).isdigit() and str(b.pad_number).isdigit():
        last = max((int(p.pad_number) for p in pads if str(p.pad_number).isdigit()), default=0)
        last -= any(int(p.pad_number) == last and p.size_x * p.size_y > 3 * a.size_x * a.size_y for p in pads if str(p.pad_number).isdigit())      # (the pad under the chip)
        d = abs(int(a.pad_number) - int(b.pad_number))
        if min(d, last - d) <= 2:
            return True
    at = lambda p, q: math.hypot(p.global_x - q.global_x, p.global_y - q.global_y)             # noqa: E731
    pitch = min((at(a, p) for p in pads if p is not a), default=0.0)
    return at(a, b) <= 2.2 * pitch


def _inputs(pcb, net, but, grounds):
    """{chip: [(its pin, the resistor in series or None, that resistor's pad on NET)]} of the pins that may read NET; BUT: the parts that are none"""
    out = {}
    for p in pcb.pads_by_net.get(net, ()):
        ref = p.component_ref
        if ref in but or ref not in pcb.footprints:
            continue
        if _chip(pcb, ref):
            out.setdefault(ref, []).append((p, None, p))
        elif _role(pcb, ref) == 'resistor':
            pads = [q for q in copper_pads(pcb.footprints[ref]) if q.net_id]
            far = {q.net_id for q in pads} - {net}
            if len(pads) != 2 or len(far) != 1 or far & grounds or getattr(pcb.footprints[ref], 'dnp', False):
                continue
            of = ohms(pcb.footprints[ref].value)
            if of is None or 0 < of <= SENSE_MAX_OHM or of >= PULL_OHMS:         # (a filter's, or a link; no second shunt, no pull-up, none that is not fitted)
                continue
            behind = pcb.pads_by_net.get(next(iter(far)), ())
            if len(behind) > 6:
                continue
            for q in behind:
                if q.component_ref != ref and q.component_ref in pcb.footprints and _chip(pcb, q.component_ref):
                    out.setdefault(q.component_ref, []).append((q, ref, p))
    for ref, pins in out.items():
        # (a function the chip has twice here is the current's way)
        many = {}
        for q, _r, at in pins:
            if at is q and _function(q):
                many[_function(q)] = many.get(_function(q), 0) + 1
        out[ref] = [x for x in pins if many.get(_function(x[0]), 0) < 2 or x[2] is not x[0]]
    return {ref: pins for ref, pins in out.items() if pins}


def _loads(pcb, net, legs):
    """the pads of NET that carry the load, LEGS (pads) and the parts that take no current left out"""
    keep = {id(p) for p in legs}
    return [p for p in pcb.pads_by_net.get(net, ()) if id(p) not in keep and p.component_ref in pcb.footprints and _role(pcb, p.component_ref) not in _NO_LOAD]


def _ties(pcb, small, feeds):
    """{net id: [the pad of a net tie or of a resistor's own sensing pad on it]} of the nets that begin at one and carry no current: a chip's pins, resistors and capacitors else.
    SMALL: the resistors a current is read by; FEEDS: the grounds' and supplies' ids"""
    out, ends = {}, set(feeds) | {p.net_id for r in small for p in copper_pads(pcb.footprints[r])}
    for ref, fp in sorted(pcb.footprints.items()):
        pads = [p for p in copper_pads(fp) if p.net_id]
        nets = {p.net_id for p in pads}
        four = ref in small and len(nets) == 4
        if not four and (len(nets) < 2 or not getattr(fp, 'net_tie_groups', None) or _JUMPER.match(ref)):
            continue
        for p in pads:
            to = {q.net_id for g in fp.net_tie_groups or () if p.pad_number in g for q in pads if q.pad_number in g} - {p.net_id}
            if not four and not to & ends:
                continue
            rest = [q for q in pcb.pads_by_net.get(p.net_id, ()) if q.component_ref != ref]
            if 1 <= len(rest) <= 6 and all(q.component_ref in pcb.footprints and (_chip(pcb, q.component_ref) or _role(pcb, q.component_ref) in ('resistor', *_NO_LOAD)) for q in rest):
                out.setdefault(p.net_id, []).append(p)
    return out


def _best(pcb, ref, a, b):
    """(how good, x, y): of A and B, _inputs' of one chip REF, the two whose pins stand beside one another; the ones whose functions differ by their sign alone before those whose
    nets do, both behind a resistor or neither (a pull-up is on one side), no supply's pin before one that is, the nearest; None where there are none"""
    fp, found = pcb.footprints[ref], []
    name = lambda p: pcb.nets[p.net_id].name if p.net_id in pcb.nets else ''                    # noqa: E731
    for x in a:
        for y in b:
            signs = [re.sub(r'[^+-]', '', _function(p))[-1:] for p in (x[0], y[0])]
            if x[0] is y[0] or _supply_pin(x[0]) and _supply_pin(y[0]) or signs[0] and signs[0] == signs[1] or not _beside(fp, x[0], y[0]):
                continue
            d = math.hypot(x[0].global_x - y[0].global_x, x[0].global_y - y[0].global_y)
            found.append(((not _mates(_function(x[0]), _function(y[0])), not _mates(name(x[2]), name(y[2])), bool(x[1]) != bool(y[1]),
                           _supply_pin(x[0]) + _supply_pin(y[0]), round(d, 3), str(x[0].pad_number), str(y[0].pad_number)), x, y))
    return min(found, key=lambda t: t[0]) if found else None


def _small(pcb):
    """{resistor: its ohms} of those that are there to read a current by"""
    return {r: o for r, fp in pcb.footprints.items() for o in (ohms(fp.value),) if o is not None and 0 < o <= SENSE_MAX_OHM and _role(pcb, r) == 'resistor'}


def over_resistors(pcb, grounds):
    """The rows of sensing() that have a resistor, 'part': on the way of a current that a chip reads there. GROUNDS: the ids of the board's grounds. (It asks no more of the
    nets' roles, which are told by it: small_supplies)"""
    said = on_record(pcb, 'sensing')
    if said is not None:
        return [r for r in said if r.get('part') in pcb.footprints]
    small, rows = _small(pcb), []
    for ref in sorted(small):
        fp, by = pcb.footprints[ref], {}
        for p in copper_pads(fp):
            if p.net_id:
                by.setdefault(p.net_id, p)
        if len(by) != 2 or set(by) <= grounds:
            continue
        what = f'{ref} is {small[ref] * 1000:g} mOhm'
        ends = sorted(by, key=lambda n: (n in grounds, n))
        if ends[1] not in grounds:
            sides = [_inputs(pcb, n, {ref}, grounds) for n in ends]
            for chip in sorted(set(sides[0]) & set(sides[1])):
                pair = (_best(pcb, chip, sides[0][chip], sides[1][chip]) or ())[1:]
                if pair:
                    rows.append({'part': ref, 'chip': chip, 'pins': [str(x[0].pad_number) for x in pair], 'ohms': small[ref],
                                 **({'series': [x[1] for x in pair if x[1]]} if any(x[1] for x in pair) else {}),
                                 'why': f"{what}, and {chip} has two pins beside one another on its two ends"})
            continue
        for chip, pins in sorted(_inputs(pcb, ends[0], {ref}, grounds).items()):
            good = [x for x in pins if not _supply_pin(x[0]) and (x[1] or 'output' not in (x[0].pintype or ''))]
            good.sort(key=lambda x: (x[1] is None, str(x[0].pad_number)))
            x = next((x for x in good if _loads(pcb, ends[0], [by[ends[0]], x[2]])), None)
            if x:
                rows.append({'part': ref, 'chip': chip, 'pins': [str(x[0].pad_number)], 'ohms': small[ref], **({'series': [x[1]]} if x[1] else {}),
                             'why': f"{what} to ground, and {chip} has a pin on its other end, beside what the current comes from"})
    # (resistors side by side, read as one: the line begins at the one nearest to it)
    first = {}
    for r in rows:
        first.setdefault((r['chip'], *r['pins']), []).append(r)
    return [min(its, key=lambda r: (round(sum(l.mm for pair in legs(pcb, r) for l in pair if l), 3), r['part'])) for its in first.values()]


def sensing(pcb):
    """What the board's chips read by lines of their own: Found, rows {'chip', 'pins', 'part': the resistor, or 'nets': the two lines from net ties, 'series', 'ohms', 'why'}, as
    recorded, or as the circuit tells it (the module's text)"""
    said = on_record(pcb, 'sensing')
    if said is not None:
        return said
    from crystals_and_antennas import roles_of
    small = _small(pcb)
    if not small and not any(getattr(fp, 'net_tie_groups', None) for fp in pcb.footprints.values()):
        return Found()
    (grounds, supplies), taken = roles_of(pcb), set()
    rows, ties = over_resistors(pcb, grounds), _ties(pcb, small, grounds | supplies)
    # the lines that begin at a tie, two of one chip
    at = {}
    for n in ties:
        for chip, pins in _inputs(pcb, n, {p.component_ref for p in ties[n]}, grounds).items():
            at.setdefault(chip, {})[n] = pins
    for chip, by in sorted(at.items()):
        found = []
        for a in by:
            for b in by:
                if a < b:
                    best = _best(pcb, chip, by[a], by[b])
                    if best:
                        found.append((best[0], a, b, best[1:]))
        for _how, a, b, pair in sorted(found, key=lambda t: t[:3]):
            if {a, b} & taken:
                continue
            taken |= {a, b}
            rows.append({'nets': [pcb.nets[a].name, pcb.nets[b].name], 'chip': chip, 'pins': [str(x[0].pad_number) for x in pair],
                         **({'series': [x[1] for x in pair if x[1]]} if any(x[1] for x in pair) else {}),
                         'why': f"both nets begin at a tie ({ties[a][0].component_ref}, {ties[b][0].component_ref}) and lead to two pins of {chip} beside one another"})
    return Found(rows)


def legs(pcb, row):
    """The lines of a ROW of sensing(): [(Leg, its mate's Leg or None)], from the resistor or the ties to the chip; first those to the parts in series, where there are any"""
    fp = pcb.footprints[row['chip']]
    pins = [next(p for p in copper_pads(fp) if str(p.pad_number) == str(n)) for n in row['pins']]
    part, series = row.get('part'), set(row.get('series') or ())
    lines = []
    for pin in pins:
        way, net = [], pin.net_id
        r = next((p for p in pcb.pads_by_net.get(net, ()) if p.component_ref in series), None)
        if r is not None:
            near = next((q for q in copper_pads(pcb.footprints[r.component_ref]) if q.net_id and q.net_id != net), None)
            if near is not None and (part is None or any(q.component_ref == part for q in pcb.pads_by_net.get(near.net_id, ()))):
                way.append(Leg(net, r, pin, False))
                net, pin = near.net_id, near
        start = next((p for p in pcb.pads_by_net.get(net, ()) if p.component_ref == part), None) if part else None
        if start is None:
            start = next((p for p in pcb.pads_by_net.get(net, ()) if p.component_ref in pcb.footprints and p is not pin and (
                getattr(pcb.footprints[p.component_ref], 'net_tie_groups', None) or _role(pcb, p.component_ref) == 'resistor' and len({q.net_id for q in copper_pads(pcb.footprints[p.component_ref])}) == 4)), None)
        if start is not None:
            way.append(Leg(net, start, pin, bool(part) and bool(_loads(pcb, net, [start, pin]))))
        lines.append(way[::-1])
    if len(lines) == 1:
        return [(leg, None) for leg in lines[0]]
    a, b = lines
    if len(a) == len(b) or not a or not b:
        return [(a[i] if i < len(a) else None, b[i] if i < len(b) else None) for i in range(max(len(a), len(b)))]
    # (a resistor in one line and none in the other: the whole line runs beside the longer piece of the one in two, wherever its resistor stands)
    two, one = (a, b[0]) if len(a) > len(b) else (b, a[0])
    long = max(two, key=lambda leg: leg.mm)
    return [((leg, one) if two is a else (one, leg)) if leg is long else ((leg, None) if two is a else (None, leg)) for leg in two]


# ---- laying them ---------------------------------------------------------------------------------------------------------------------------------------------------------

#: A mm on which the two lines run apart costs as much as so many mm more of track, in the search and where two ways of laying them are compared: a pair parts round a small
#: thing, and does not dive under it by two vias each (a via costs what it does in the run)
APART_MM = 3.0
#: ...and a mm on the ground the other line needs to come off its own pads as much as this many more: of ways as long as each other the one that leaves it room
ROOM_MM = 0.5
#: (mm) from edge to edge: lines no farther from each other than this run together
TOGETHER_MM = 1.0
#: How often the lines are laid anew, the ones without a way before the others
ROUNDS = 3
#: Two lines of which one has no way on the run's grid are asked for once more on half of it, in the ground this far (mm) round their pads: a pad between two others leaves a track
#: no more than one place to come out, and no line of the grid need lie in it
FINER_MM = 5.0


@dataclass
class _Line:
    """a leg on its way to the board: `net` the id it has on the board of its own (_apart), `real` the net's, `stub` ([segments], [vias]) what the chip's fan-out laid at its end"""
    leg: Leg
    net: int
    real: int
    start: object
    end: object
    stub: tuple
    segs: list = None
    vias: list = None
    path: list = None


def _stub(pcb, pad):
    """([segments], [vias], [the other pads]) of the copper of the pad's net that hangs on PAD"""
    from geometry_utils import via_on_layer
    from sense_branch import _in_pad
    point_in_pad = lambda x, y, p: _in_pad(p, x, y, 0.01)                                       # noqa: E731
    net = pad.net_id
    segs = [s for s in pcb.segments if s.net_id == net and not getattr(s, 'graphic', False)]
    vias = [v for v in pcb.vias if v.net_id == net]
    pads = [p for p in pcb.pads_by_net.get(net, ()) if p is not pad]
    on = lambda p, l: l in p.layers or '*.Cu' in p.layers or bool(p.drill)                      # noqa: E731
    got_s, got_v, got_p, new = [], [], [], [('pad', pad)]
    left_s, left_v = {id(s): s for s in segs}, {id(v): v for v in vias}

    def meets(kind, a, s):
        if kind == 'pad':
            return on(a, s.layer) and (point_in_pad(s.start_x, s.start_y, a) or point_in_pad(s.end_x, s.end_y, a))
        if kind == 'via':
            return via_on_layer(a, s.layer) and min(math.hypot(s.start_x - a.x, s.start_y - a.y), math.hypot(s.end_x - a.x, s.end_y - a.y)) <= a.size / 2
        return a.layer == s.layer and min(_off(s.start_x, s.start_y, a), _off(s.end_x, s.end_y, a),
                                          _off(a.start_x, a.start_y, s), _off(a.end_x, a.end_y, s)) <= max(a.width, s.width) / 2
    while new:
        kind, a = new.pop()
        for i in [i for i, s in left_s.items() if meets(kind, a, s)]:
            got_s.append(left_s.pop(i))
            new.append(('seg', got_s[-1]))
        for i, v in list(left_v.items()):
            if (kind == 'pad' and any(on(a, l) and via_on_layer(v, l) for l in pcb.board_info.copper_layers) and point_in_pad(v.x, v.y, a)
                    or kind == 'seg' and via_on_layer(v, a.layer) and _off(v.x, v.y, a) <= v.size / 2):
                got_v.append(left_v.pop(i))
                new.append(('via', got_v[-1]))
        for p in list(pads):
            if (kind == 'seg' and on(p, a.layer) and (point_in_pad(a.start_x, a.start_y, p) or point_in_pad(a.end_x, a.end_y, p))
                    or kind == 'via' and point_in_pad(a.x, a.y, p) and any(on(p, l) and via_on_layer(a, l) for l in pcb.board_info.copper_layers)):
                pads.remove(p)
                got_p.append(p)
                new.append(('pad', p))
    return got_s, got_v, got_p


def _board(pcb, **other):
    """PCB with OTHER fields, and the keep-outs that the run holds single nets to (net_keepouts), which are no field of it"""
    from dataclasses import replace
    from net_keepouts import attach
    board = replace(pcb, **other)
    attach(board, getattr(pcb, '_net_keepouts', None))
    return board


def _apart(pcb, config, lines):
    """(the board, the run's settings) as the search has to see them: the pads and the stubs of the branches from one pad are a net of their own there, so that the rest of their
    net is foreign to them. LINES get the ids and the pads of that board"""
    from dataclasses import replace
    nets, by_net, own, pads = dict(pcb.nets), dict(pcb.pads_by_net), {}, {}
    of_seg, of_via, clear = {}, {}, dict(getattr(config, 'net_clearances', None) or {})
    for line in lines:
        if line.leg.branch:
            line.net = own.setdefault(id(line.leg.start), max(nets, default=0) + 1 + len(own))
            for p in (line.leg.start, line.leg.end):
                if id(p) not in pads:
                    pads[id(p)] = replace(p, net_id=line.net)
            of_seg.update({id(s): line.net for s in line.stub[0]})
            of_via.update({id(v): line.net for v in line.stub[1]})
            if line.real in clear:
                clear[line.net] = clear[line.real]
    for line in lines:
        line.start, line.end = pads.get(id(line.leg.start), line.start), pads.get(id(line.leg.end), line.end)
    for real, new in sorted({(x.real, x.net) for x in lines if x.leg.branch}):
        mine = [p for p in pads.values() if p.net_id == new]
        nets[new], by_net[new] = replace(pcb.nets[real], net_id=new, pads=mine), mine
        nets[real] = replace(nets[real], pads=[p for p in nets[real].pads if id(p) not in pads])
        by_net[real] = [p for p in by_net.get(real, ()) if id(p) not in pads]
    prints = {r: replace(f, pads=[pads.get(id(p), p) for p in f.pads]) if any(id(p) in pads for p in f.pads) else f for r, f in pcb.footprints.items()}
    board = _board(pcb, nets=nets, pads_by_net=by_net, footprints=prints,
                   segments=[replace(s, net_id=of_seg[id(s)]) if id(s) in of_seg else s for s in pcb.segments],
                   vias=[replace(v, net_id=of_via[id(v)]) if id(v) in of_via else v for v in pcb.vias])
    # (a line is as wide as the run's tracks. The chip's pin on it may be its supply's as well, and the net then one that is asked for a width: a few milliamperes)
    mine = {x.net for x in lines}
    thin = {f: {n: w for n, w in was.items() if n not in mine} for f in ('power_net_widths', 'net_track_widths', 'net_layer_widths') for was in (getattr(config, f, None),) if was}
    return board, replace(config, **thin, **({'net_clearances': clear} if clear else {}))


def _lifted(obstacles, board, net, config):
    """the base map as the ordinary search has it for the net NET: open where the net tie joins the pad it begins at, where its own part is drawn round that pad, and
    across the one pad of another part that pad lies on (a tie on the resistor's). The pair step's maps have none of the three: no pair that begins at a tie got off it"""
    for rows in (getattr(board, '_net_tie_lift', None) or {}).get(net, ()):
        if len(rows):
            obstacles.remove_blocked_cells_batch(rows)
    for key, take in (('_graphic_own_pad_lift', obstacles.remove_blocked_cell_spans_batch), ('_graphic_own_pad_via_lift', obstacles.remove_blocked_via_spans_batch)):
        rows = (getattr(board, key, None) or {}).get(net)
        if rows is not None and len(rows):
            take(rows)
    from obstacle_cache import open_overlaid_cells, overlaid_cells
    open_overlaid_cells(obstacles, overlaid_cells(obstacles, board, net, config, {}))
    return obstacles


def _cells(shape, config):
    """the grid cells whose middle lies in the shapely SHAPE, an (n, 2) array"""
    import numpy as np
    import shapely
    from routing_config import GridCoord
    coord, g = GridCoord(config.grid_step), config.grid_step
    x0, y0, x1, y1 = shape.bounds
    (a, b), (c, d) = coord.to_grid(x0, y0), coord.to_grid(x1, y1)
    gx, gy = np.meshgrid(np.arange(a, c + 1), np.arange(b, d + 1))
    gx, gy = gx.ravel(), gy.ravel()
    inside = shapely.contains_xy(shape, gx * g, gy * g)
    return np.column_stack([gx[inside], gy[inside]]).astype(np.int32)


def _closed(obstacles, config, real_zones, near=None):
    """close to a line the ground its own net is poured over: the fill would join it there, off the resistor's pad. No track of it on the pour's layer, no via of it through
    the pour. REAL_ZONES: the net's pours; NEAR: a shape, what of them is of interest (None: all)"""
    import numpy as np
    import shapely
    for z in real_zones:
        if z.layer not in config.layers or len(z.polygon) < 3:
            continue
        shape = shapely.Polygon(z.polygon, [h for h in (z.holes or ()) if len(h) > 2]).buffer(config.track_width / 2)
        shape = shape if near is None else shape.intersection(near)
        cells = () if shape.is_empty else _cells(shape, config)
        if len(cells):
            obstacles.add_blocked_cells_batch(np.column_stack([cells, np.full(len(cells), config.layers.index(z.layer), dtype=np.int32)]).astype(np.int32))
            obstacles.add_blocked_vias_batch(cells)


def _room_for(obstacles, board, config, mate):
    """price for a line the ground its MATE needs to come off its own pads: a track's room round each, and round the pads of other parts they lie on. The one laid first
    would else pass so near to the corner of the resistor that the other has no way but across it"""
    import numpy as np
    from geometry_utils import pad_copper_shape, shape_geom
    far = config.track_width / 2 + config.clearance + config.track_width + config.clearance
    for p in (mate.start, mate.end, *(p for _ours, p in board.overlaid_pads(mate.net).values())):
        cells = _cells(shape_geom(*pad_copper_shape(p)).buffer(far), config)
        for li, name in enumerate(config.layers):
            if len(cells) and (name in p.layers or '*.Cu' in p.layers):
                obstacles.set_layer_proximity_batch(np.column_stack(
                    [np.full(len(cells), li), cells, np.full(len(cells), int(1000 * ROOM_MM))]).astype(np.int32))


def _search(board, config, obstacles, line, mate):
    """LINE's way from the resistor's pad to the chip's, beside its MATE where that is laid: (segments, vias, path) or None"""
    from dataclasses import replace
    from diff_pair_routing import _pad_obstacle_segments, _route_hybrid_leg, _terminal_island_taps
    from routing_config import GridCoord
    coord, names = GridCoord(config.grid_step), config.layers
    at = lambda p: next((i for i, l in enumerate(names) if l in p.layers or '*.Cu' in p.layers), 0)                       # noqa: E731
    end = (line.end.global_x, line.end.global_y, at(line.end))
    start = (line.start.global_x, line.start.global_y, at(line.start))
    others = [] if mate is None else list(board.pads_by_net.get(mate.net, ()))
    segs = [s for p in others for s in _pad_obstacle_segments(p, names)] + ([] if mate is None else [*(mate.segs or ()), *(s for s in board.segments if s.net_id == mate.net)])
    vias = [] if mate is None else [*(mate.vias or ()), *(v for v in board.vias if v.net_id == mate.net)]
    own_s, own_v = [s for s in board.segments if s.net_id == line.net], [v for v in board.vias if v.net_id == line.net]
    taps = _terminal_island_taps(end[:2], own_s, own_v, coord, names)
    # (first for the shortest way, with the fewest corners: the run's hurried search bends a line at every step that costs it nothing, and nothing straightens a held line later.
    # Where that has not come through by the run's limit of steps, the hurried one)
    for weight in dict.fromkeys((1.0, config.heuristic_weight)):
        with contextlib.redirect_stdout(io.StringIO()):         # (what the search says of each trial is no news: what came of it is said at the end)
            got = _route_hybrid_leg(board, line.net, replace(config, heuristic_weight=weight), obstacles, names, coord, end, start, segs, vias, own_v, partner_pads=others,
                                    mid_vias=own_v, attract_path=mate.path if mate is not None and mate.path else None,
                                    sibling_margin=int(math.ceil((config.track_width + config.clearance) / config.grid_step)) if mate is not None and not mate.path else 0,
                                    target_taps=taps or None, apart_cost=APART_MM)
        if got[0] is not None:
            return got[0], got[1], got[3]
    return None


def _mm(segs):
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs or ())


def _alone_mm(a, b):
    """mm of the tracks A that run farther than TOGETHER_MM from every track of B on their layer"""
    out = 0.0
    for s in a or ():
        n = max(1, int(_mm([s]) / 0.2))
        near = [t for t in b or () if t.layer == s.layer]
        far = sum(1 for k in range(n + 1) if min((_off(s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n, t) - (s.width + t.width) / 2
                                                  for t in near), default=9e9) > TOGETHER_MM)
        out += _mm([s]) * far / (n + 1)
    return out


def _across_mm(board, x):
    """mm of the line X that touch a pad of another part its own pad lies on (PCBData.overlaid_pads): a way across it is allowed, and dear"""
    under = board.overlaid_pads(x.net)
    if not under:
        return 0.0
    from geometry_utils import pad_copper_shape, shape_geom
    from shapely.geometry import LineString
    on = [(shape_geom(*pad_copper_shape(p)), p) for _ours, p in under.values()]
    return sum(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).intersection(shape.buffer(s.width / 2)).length
               for s in x.segs or () for shape, p in on if s.layer in p.layers or '*.Cu' in p.layers)


def _price(board, config, its):
    """what the lines ITS cost: their mm, their vias at the run's price, the mm they run apart, the mm across a pad of another net"""
    from routing_defaults import OVERLAID_PAD_COST
    via_mm = config.via_cost_units() / 1000.0 * config.grid_step
    return sum(_mm(x.segs) + via_mm * len(x.vias) + OVERLAID_PAD_COST * _across_mm(board, x) for x in its) + APART_MM * (
        sum(_alone_mm(x.segs, y.segs) for x in its for y in its if x is not y))


def _near(board, its, mm=3.0):
    """BOARD with what stands within MM of the lines ITS alone, and no pour: a way of theirs is judged there"""
    from dataclasses import replace
    pts = [(x, y) for l in its for s in l.segs or () for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
    x0, x1, y0, y1 = min(p[0] for p in pts) - mm, max(p[0] for p in pts) + mm, min(p[1] for p in pts) - mm, max(p[1] for p in pts) + mm
    on = lambda ax, ay, bx, by: min(ax, bx) <= x1 and max(ax, bx) >= x0 and min(ay, by) <= y1 and max(ay, by) >= y0                       # noqa: E731
    pads = lambda ps: [p for p in ps if on(p.global_x - p.size_x, p.global_y - p.size_y, p.global_x + p.size_x, p.global_y + p.size_y)]   # noqa: E731
    prints = {r: replace(f, pads=kept) for r, f in board.footprints.items() for kept in (pads(f.pads),) if kept}
    return _board(board, footprints=prints, pads_by_net={n: kept for n, ps in board.pads_by_net.items() for kept in (pads(ps),) if kept}, zones=[],
                  segments=[s for s in board.segments if on(s.start_x, s.start_y, s.end_x, s.end_y)], vias=[v for v in board.vias if on(v.x, v.y, v.x, v.y)])


def _straightened(board, config, its, rest=()):
    """the lines ITS without the search's needless corners (pcb_modification.smooth_octolinear_chains, as the run does with its routes), one line at a time and first over
    long pieces, then over shorter ones: a shortcut that takes a line off its mate is not taken. REST: the other lines laid so far"""
    from pcb_modification import smooth_octolinear_chains
    price = lambda: _price(board, config, its)                                                           # noqa: E731
    board = _near(_board(board, segments=[*board.segments, *(s for y in rest for s in y.segs)], vias=[*board.vias, *(v for y in rest for v in y.vias)]), its)
    for _again in range(2):
        some = False
        for x in its:
            others = [y for y in its if y is not x]
            for reach in (100, 12):
                had, before = x.segs, price()
                view = _board(board, segments=[*board.segments, *(s for y in its for s in y.segs)], vias=[*board.vias, *(v for y in its for v in y.vias)])
                result = {'new_segments': list(x.segs), 'new_vias': list(x.vias)}
                smooth_octolinear_chains([result], view, scope_net_ids={x.net}, clearance=config.clearance, net_clearances=config.net_clearances,
                                         board_edge_clearance=getattr(config, 'board_edge_clearance', 0.0) or 0.0, config=config, max_chain_segs=reach)
                x.segs = result['new_segments']
                if len(x.segs) >= len(had) or price() > before + 1e-6 or _refused([x, *others], board, config):
                    x.segs = had
                else:
                    some = True
        if not some:
            break


def _to_the_pad(segs, vias, pads, hair):
    """SEGS without the bits that lie in one of PADS from end to end where the track that goes on from such a bit ends half its width deep in the pad's copper all the same, or
    the bit is a HAIR (mm) from the pad's middle to the grid. (A tie's pad lies on the resistor's, and KiCad names every piece that touches the resistor there)"""
    from sense_branch import _pad_sd
    ends = lambda s: ((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4)))                      # noqa: E731
    segs, held = list(segs), {(round(v.x, 4), round(v.y, 4)) for v in vias}

    def needless(s, many):
        """whether S leads from its free end to where another begins, in a pad all the way, and the pad holds that other by itself"""
        free, on = sorted(ends(s), key=lambda q: many[q])
        return (many[free], many[on]) == (1, 2) and not held & {free, on} and any(
            _in_the_pad(s, p) and (_mm([s]) < hair or _pad_sd(p, *on)[0] <= -s.width / 2) for p in pads)
    while len(segs) > 1:
        many = {}
        for s in segs:
            for q in ends(s):
                many[q] = many.get(q, 0) + 1
        bit = next((s for s in segs if needless(s, many)), None)
        if bit is None:
            break
        segs.remove(bit)
    return segs


def _off_the_next(segs, pad, board, config, net_id):
    """SEGS, their end in PAD moved out along its track as far as the track then keeps its distance from the pads that PAD lies on or is tied to, or as far off them as it can
    end in PAD: from the middle of a tie at the edge of the resistor's pad a track stands too near to that pad, or on it, and KiCad says so"""
    from dataclasses import replace
    from sense_branch import _pad_on, _pad_sd
    import numpy as np
    tied = board.net_tie_exempt_pad_ids(net_id)
    others = [p for _ours, p in board.overlaid_pads(net_id).values()] + [p for f in board.footprints.values() for p in f.pads if id(p) in tied]
    for k, s in enumerate(segs):
        near = [p for p in others if _pad_on(p, s.layer)] if _pad_on(pad, s.layer) else []
        for x, y, u, v, first in ((s.start_x, s.start_y, s.end_x, s.end_y, True), (s.end_x, s.end_y, s.start_x, s.start_y, False)):
            alone = not any(o is not s and (abs(q - x) + abs(r - y) < 1e-6) for o in segs for q, r in ((o.start_x, o.start_y), (o.end_x, o.end_y)))
            long = max(abs(u - x), abs(v - y))
            if not near or not alone or long < 1e-6 or _pad_sd(pad, x, y)[0] > 0:
                continue
            at = np.arange(0.0, long, 0.001)                    # (by whole micrometres along the greater of the two sides, so that 45 degrees stay 45 degrees)
            px, py = x + at * ((u > x) - (u < x)) * (abs(u - x) > 1e-6), y + at * ((v > y) - (v < y)) * (abs(v - y) > 1e-6)
            inside = _pad_sd(pad, px, py) <= -0.01
            short = np.max([config.pair_clearance(net_id, p.net_id, s.layer) + s.width / 2 - _pad_sd(p, px, py) for p in near], axis=0)
            short = np.where(inside, np.maximum(short, 0.0), np.inf)
            i = int(np.argmin(np.round(short, 6)))
            if i and short[i] < short[0]:
                ends = dict(start_x=round(float(px[i]), 6), start_y=round(float(py[i]), 6)) if first else dict(end_x=round(float(px[i]), 6), end_y=round(float(py[i]), 6))
                return [*segs[:k], replace(s, **ends), *segs[k + 1:]]
    return segs


def _between(config, a, b):
    """a line that is nobody's: straight from between the pads A and B begin at to between those they end at. A first line drawn to it comes to the middle, and so does the second.
    From a resistor's two pads each else takes its own shortest way to the chip, neither of the two worth leaving while the other stays"""
    from routing_config import GridCoord
    mid = lambda p, q: GridCoord(config.grid_step).to_grid((p.global_x + q.global_x) / 2, (p.global_y + q.global_y) / 2)              # noqa: E731
    (x, y), (u, v) = mid(a.start, b.start), mid(a.end, b.end)
    layer = next((i for i, l in enumerate(config.layers) if l in a.start.layers and l in b.start.layers), None)
    n = max(abs(u - x), abs(v - y))
    if layer is None or not n:
        return None
    return _Line(None, b.net, b.real, b.start, b.end, ([], []), path=[(x + round((u - x) * k / n), y + round((v - y) * k / n), layer) for k in range(n + 1)])


def _pair(board, config, maps, a, b, rest=()):
    """lay the lines A and B (B None: A by itself), the one drawn to the other: the best of both orders, and of both drawn to the middle first, each line laid again beside the
    other as that stands. MAPS {net: its obstacle map}; REST: the lines laid before. Whether both were laid; the lines hold their copper"""
    if b is None:
        a.segs, a.vias, a.path = _search(board, config, maps[a.net], a, None) or (None, None, None)
        if a.segs is not None and _refused([a], board, config, rest):
            a.segs = a.vias = a.path = None
        return a.segs is not None
    best = None
    for first, second, middle in ((a, b, None), (b, a, None), (a, b, _between(config, a, b))):
        for x in (a, b):
            x.segs = x.vias = x.path = None
        for turn, (me, mate) in enumerate(((first, second), (second, first), (first, second))):
            got = _search(board, config, maps[me.net], me, mate if turn or middle is None else middle)
            if got is None and turn < 2:
                break
            me.segs, me.vias, me.path = got or (me.segs, me.vias, me.path)
            if turn and all(x.segs is not None for x in (a, b)):
                price = _price(board, config, (a, b))
                if (best is None or price < best[0] - 1e-6) and not _refused([a, b], board, config, rest):
                    best = (price, [(x.segs, x.vias, x.path) for x in (a, b)])
    for x, had in zip((a, b), best[1] if best else ((None, None, None),) * 2):
        x.segs, x.vias, x.path = had
    return best is not None


def _refused(its, board, config, rest=()):
    """what of the board, of its rules, of each other or of the REST of the lines the copper of the lines ITS would break; '' for nothing"""
    from diff_pair_hand import legs_refusal
    from pour_guard import barrier_entered
    for x in its:
        others = [y for y in (*its, *rest) if y.net != x.net and y.segs]
        view = _board(board, segments=[*board.segments, *(s for y in others for s in y.segs)], vias=[*board.vias, *(v for y in others for v in y.vias)]) if others else board
        why = legs_refusal({'add_segs': x.segs or [], 'add_vias': x.vias or []}, view, config) or barrier_entered(config, board, x.segs or [], x.vias or [])
        if why:
            return why
    return ''


def _against(pcb, config, segs, vias):
    """what the board's rules have against a line as copper of its net; '' for nothing. In the search it is a net of its own, which a rule that names the net (a width, a distance, a
    keep-out) does not bind"""
    from diff_pair_hand import legs_refusal
    if any(abs(config.rule_width_bounds(s.net_id, s.layer, s.width) - s.width) > 1e-6 for s in segs):
        return 'a width of their own for its tracks'
    return legs_refusal({'add_segs': segs, 'add_vias': vias}, pcb, config)


def lay(pcb, config, net_ids, net_clearances=None, log=print):
    """THE SENSING LINES of the nets NET_IDS laid on the board PCB, before any other line of the run: ([segments], [vias], [report]). A line that shares its net with the load is
    held as a sensing branch from then on (sense_branch: the net's other copper may meet it at the resistor's pad alone); PCB has the copper and the branches. A report's
    row: 'part' or 'nets', 'chip', 'pins', 'lines' [{'net', 'from', 'to', 'mm', 'vias', 'held'}], 'together' (0 to 1), 'left': why a line was not laid, or ''"""
    rows, asked, pcb._laid_sense_groups = sensing(pcb), set(net_ids), []       # (the plugin's board serves one step after another)
    if not rows:
        return [], [], []
    from dataclasses import replace
    from kicad_parser import pour_zones
    from obstacle_map import add_net_pads_as_obstacles, add_segments_list_as_obstacles, add_vias_list_as_obstacles, build_base_obstacle_map
    from plane_pad_tap import make_local_window
    from routing_defaults import RESCUE_GRID_STEP
    done = {id(p) for b in getattr(pcb, 'sense_branches', None) or () for p in b.sense_pads}
    zones, report, plan = [z for z in pour_zones(pcb.zones or []) if len(z.polygon) > 2], [], []
    import shapely
    for row in rows:
        said = {k: row[k] for k in ('part', 'nets', 'chip', 'pins') if k in row} | {'lines': [], 'together': None, 'left': ''}
        report.append(said)
        for pair in legs(pcb, row):
            its = []
            for leg in pair:
                name = '' if leg is None else f'{leg.end.component_ref}.{leg.end.pad_number}'
                if leg is None or leg.net_id not in asked or id(leg.end) in done:
                    its.append(None)
                    continue
                segs, vias, pads = _stub(pcb, leg.end)
                over = [z for z in zones if z.net_id == leg.net_id and (z.layer in leg.end.layers or '*.Cu' in leg.end.layers)
                        and shapely.Polygon(z.polygon, [h for h in (z.holes or ()) if len(h) > 2]).buffer(0).contains(shapely.Point(leg.end.global_x, leg.end.global_y))]
                if pads or over and leg.branch:
                    said['left'] = f"{name} is joined to {pads[0].component_ref}.{pads[0].pad_number} already" if pads else f"{name} stands in its net's pour"
                    its.append(None)
                    continue
                its.append(_Line(leg, leg.net_id, leg.net_id, leg.start, leg.end, (segs, vias)))
            if any(its):
                plan.append((said, its))
    lines = [x for _s, its in plan for x in its if x]
    if not lines:
        return [], [], report
    doing('the lines that read a current')
    board, cfg = _apart(pcb, config, lines)
    ids = sorted({x.net for x in lines})
    base = build_base_obstacle_map(board, cfg, ids, net_clearances=cfg.net_clearances or net_clearances or {})
    shut = {x.net: [z for z in zones if z.net_id == x.real] for x in lines if x.leg.branch}

    def maps_for(its, on, cfg, base, near=None):
        mine, maps = {x.net for x in its}, {}
        there = lambda s: near is None or near.intersects(shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]))      # noqa: E731
        for x in its:
            m = maps[x.net] = _lifted(base.clone_fresh(), on, x.net, cfg)
            for n in ids:                       # (the other sensing lines: their pads, their stubs, and what is laid of them)
                if n not in mine:
                    add_net_pads_as_obstacles(m, on, n, cfg)
            others = [y for y in lines if y not in its and y.net != x.net]
            add_segments_list_as_obstacles(m, [s for s in on.segments if s.net_id in ids and s.net_id not in mine] + [s for y in others for s in y.segs or () if there(s)], cfg)
            add_vias_list_as_obstacles(m, [v for v in on.vias if v.net_id in ids and v.net_id not in mine] + [v for y in others for v in y.vias or ()], cfg)
            _closed(m, cfg, shut.get(x.net, ()), near)
            for y in its:
                if y is not x and y.net != x.net:
                    _room_for(m, on, cfg, y)
        return maps

    def has_no_way(k, on, cfg, base, near=None):
        """lay the pair K on the board ON -> whether a line of it has no way there"""
        a, b = plan[k][1] if plan[k][1][0] else plan[k][1][::-1]
        maps = maps_for([x for x in (a, b) if x], on, cfg, base, near)
        rest = [y for y in lines if y is not a and y is not b and y.segs]
        if not _pair(on, cfg, maps, a, b, rest) and b is not None:
            # (no way for the two: each by itself, from its own pad all the same)
            for x, mate in ((a, b), (b, a)):
                x.segs, x.vias, x.path = _search(on, cfg, maps[x.net], x, mate if mate.segs else None) or (None, None, None)
                if x.segs and _refused([y for y in (x, mate) if y.segs], on, cfg, rest):
                    x.segs = x.vias = x.path = None
        return any(x is not None and x.segs is None for x in (a, b))

    def one_round(order):
        for x in lines:
            x.segs = x.vias = x.path = None
        return [k for k in ticking(order) if has_no_way(k, board, cfg, base)]
    # (of lines that shut in one another the ones left without a way go first in the next round; the round that leaves the fewest stands, the first of equals)
    order, tried = sorted(range(len(plan)), key=lambda k: (sum(x.leg.mm for x in plan[k][1] if x), k)), []
    for _turn in range(ROUNDS):
        without = one_round(order)
        tried.append((sum(1 for x in lines if x.segs is None), order, [(x.segs, x.vias, x.path) for x in lines]))
        again = without + [k for k in order if k not in without]
        if not without or any(again == o for _n, o, _c in tried):
            break
        order = again
    for x, had in zip(lines, min(tried, key=lambda r: r[0])[2]):
        x.segs, x.vias, x.path = had
    fine = replace(cfg, grid_step=max(cfg.grid_step / 2, RESCUE_GRID_STEP))
    for k in ticking([k for k in range(len(plan)) if any(x is not None and x.segs is None for x in plan[k][1])] if fine.grid_step < cfg.grid_step else []):
        its = [x for x in plan[k][1] if x is not None]
        had = [(x.segs, x.vias, x.path) for x in its]
        xs, ys = zip(*[(p.global_x, p.global_y) for x in its for p in (x.start, x.end)])
        on = make_local_window(board, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (max(xs) - min(xs)) / 2 + FINER_MM, (max(ys) - min(ys)) / 2 + FINER_MM)
        there = build_base_obstacle_map(on, fine, ids, net_clearances=fine.net_clearances or net_clearances or {})
        if has_no_way(k, on, fine, there, shapely.box(*on.board_info.board_bounds)) and sum(x.segs is not None for x in its) <= sum(h[0] is not None for h in had):
            for x, h in zip(its, had):
                x.segs, x.vias, x.path = h
    out_s, out_v, laid, beside = [], [], [], {}
    for said, (a, b) in plan:
        if any(x is not None and x.segs for x in (a, b)):
            _straightened(board, cfg, [x for x in (a, b) if x is not None and x.segs], [y for y in lines if y is not a and y is not b and y.segs])
        for x in (a, b):
            if x is not None and x.segs is None:
                said['left'] = f'no way from {x.start.component_ref}.{x.start.pad_number} to {x.end.component_ref}.{x.end.pad_number}'
            elif x is not None:
                x.segs = _off_the_next(_to_the_pad(x.segs, x.vias, (x.start, x.end), cfg.grid_step), x.start, board, cfg, x.net)
                why = x.leg.branch and _against(pcb, config, [replace(s, net_id=x.real) for s in x.segs], [replace(v, net_id=x.real) for v in x.vias])
                if why:
                    said['left'] = f'no line from {x.start.component_ref}.{x.start.pad_number} to {x.end.component_ref}.{x.end.pad_number} by the rules for its net: {why}'
                    x.segs = x.vias = x.path = None
        both = [x for x in (a, b) if x is not None and x.segs is not None]
        if len(both) == 2:
            whole = beside.setdefault(id(said), [said, 0.0, 0.0])
            whole[1] += _mm(a.segs) + _mm(b.segs)
            whole[2] += _alone_mm(a.segs, b.segs) + _alone_mm(b.segs, a.segs)
        for x in both:
            said['lines'].append({'net': pcb.nets[x.real].name, 'from': f'{x.start.component_ref}.{x.start.pad_number}', 'to': f'{x.end.component_ref}.{x.end.pad_number}',
                                  'mm': round(_mm(x.segs), 1), 'vias': len(x.vias), 'held': x.leg.branch})
            laid.append(x)
    for said, mm, alone in beside.values():
        said['together'] = round(1 - alone / mm, 2) if mm else None
    import uuid
    from sense_branch import GROUP_PREFIX
    groups = {}
    for x in laid:
        segs = [replace(s, net_id=x.real, uuid=str(uuid.uuid4())) for s in x.segs if _mm([s]) > 1e-6]
        vias = [replace(v, net_id=x.real, uuid=str(uuid.uuid4())) for v in x.vias]
        out_s += segs
        out_v += vias
        if x.leg.branch or len(pcb.pads_by_net.get(x.real, ())) == 2:       # (a net of its own with a third pad goes on to that one: it stays the run's to finish)
            its = groups.setdefault(f'{GROUP_PREFIX}{x.start.component_ref}.{x.start.pad_number}', (str(uuid.uuid4()), [], []))
            its[1].extend(segs + x.stub[0])
            its[2].extend(vias + x.stub[1])
    pcb.segments.extend(out_s)
    pcb.vias.extend(out_v)
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb)
    if groups:
        from sense_branch import resolve_sense_branches
        groups = [(name, own, segs, vias) for name, (own, segs, vias) in groups.items()]
        new = resolve_sense_branches(pcb, [(name, own, [o.uuid for o in (*segs, *vias)]) for name, own, segs, vias in groups])
        pcb.sense_branches = list(getattr(pcb, 'sense_branches', None) or ()) + new
        pcb._laid_sense_groups = [(name, own, _members(pcb, (*segs, *vias))) for name, own, segs, vias in groups]
    for said in report:
        what = said.get('part') or ' / '.join(n.rsplit('/', 1)[-1] for n in said.get('nets', ()))
        if said['lines']:
            log(f"  {what} at {said['chip']}.{', '.join(said['pins'])}: " + '; '.join(f"{l['from']} to {l['to']} {l['mm']:g} mm, {l['vias']} via(s)" for l in said['lines'])
                + (f", {said['together'] * 100:.0f} % side by side" if said['together'] is not None else ''))
        if said['left'] and not said['left'].endswith(' already'):
            log(f"  {what} at {said['chip']}: {said['left']}")
    return out_s, out_v, report


def _place(o):
    """where a track or a via stands, to the micrometre: the same in the run's copper, in a file written of it and on the open board"""
    if hasattr(o, 'layer'):
        return (o.layer, *sorted(((round(o.start_x, 3), round(o.start_y, 3)), (round(o.end_x, 3), round(o.end_y, 3)))))
    return (round(o.x, 3), round(o.y, 3))


def _in_the_pad(o, pad):
    """whether a track lies in the PAD's copper from end to end"""
    from sense_branch import _in_pad
    return hasattr(o, 'layer') and (o.layer in pad.layers or '*.Cu' in pad.layers) and _in_pad(pad, o.start_x, o.start_y, 0.001) and _in_pad(pad, o.end_x, o.end_y, 0.001)


def _members(pcb, items):
    """[(net name, place, whether it may be gone)] of a line's tracks and vias: one that lies in a pad from end to end is taken off by whoever tidies up, and nothing is missed"""
    return [(pcb.nets[o.net_id].name, _place(o), any(_in_the_pad(o, p) for p in pcb.pads_by_net.get(o.net_id, ()))) for o in items]


def groups_on(pcb):
    """the lines held on the board PCB as lay() leaves them to declare(): [(group, its uuid, _members)]"""
    return [(b.name, b.group_uuid, _members(pcb, (*b.segments, *b.vias))) for b in getattr(pcb, 'sense_branches', None) or () if b.protected]


def group_members(groups, at, log=print):
    """[(group, its uuid, the values of AT for its members)] of the GROUPS (lay's) that stand on a board as laid; AT: {(net name, place): a track or via of that board}"""
    out = []
    for name, own, its in groups:
        lost = [m for m in its if m[:2] not in at and not m[2]]
        if lost:
            log(f"  {name}: {len(lost)} of its {len(its)} pieces are not on the board as laid: not declared, and later steps may move it")
        elif any(m[:2] in at for m in its):
            out.append((name, own, list({id(at[m[:2]]): at[m[:2]] for m in its if m[:2] in at}.values())))      # (an arc is several tracks; pcbnew's items have no hash)
    return out


def declare(path, pcb, log=print):
    """Declare in the board file PATH, written of PCB, the lines lay() has laid: a KiCad group `sense:<REF>.<PAD>` for each, its tracks and vias the members, so that every later
    pass and step holds them as this one did (sense_branch); a group the board has by that name takes them in. Returns how many it declared"""
    groups = getattr(pcb, '_laid_sense_groups', None)
    if not groups:
        return 0
    from kicad_parser import parse_kicad_pcb
    from sense_branch import regrouped, sense_groups_from_text
    with open(path, encoding='utf-8', newline='') as f:
        text = f.read()
    have, board = {n: set(m) for n, _u, m in sense_groups_from_text(text)}, parse_kicad_pcb(path)
    at = {(board.nets[o.net_id].name if o.net_id in board.nets else '', _place(o)): o.uuid for o in (*board.segments, *board.vias) if o.uuid}
    rows, was = group_members(groups, at, log), text
    for name, own, uuids in rows:
        if name in have:
            text = regrouped(text, name, (), [u for u in uuids if u not in have[name]])
        else:
            cut = text.rstrip().rindex(')')
            text = text[:cut] + f'\t(group "{name}"\n\t\t(uuid "{own}")\n\t\t(members {" ".join(chr(34) + u + chr(34) for u in uuids)})\n\t)\n' + text[cut:]
    if text != was:
        with open(path, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
    return len(rows)
