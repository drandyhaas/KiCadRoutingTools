#!/usr/bin/env python3
"""A NET AT A HIGH VOLTAGE KEEPS THE DISTANCE ITS VOLTAGE ASKS

    python3 py_router/high_voltage.py board.kicad_pcb

A chain routes a board at a fine clearance, 0.1 mm or so, and no net's shape tells that it stands at 170 V. A designer gives such a net a
class of its own; where the board has none, this writes one into the project beside it, before the first step of a chain
(autoroute.py does it by itself, in the chain's own copy).

WHICH NETS. Those on the board's record (circuit_record's kind `high_voltage`: an agent has read the datasheets; a row's own `mm` goes
before the table). Where nobody has looked, those whose name says a voltage itself, `+45V` or `/PSU/120VAC_HOT`. A signal about such a rail
(`48V_EN`, `HV_SENSE`) is not at its voltage. Some names say "mains" or "high voltage" and not how high, and as many of them are a fast pair's
leg (`TX0_AC_N`) or 20 V. There THE PARTS DECIDE (_by_name): a net counts only where none of its parts has a pad of another net nearer than
PADS_APART. The mains are taken for 230 V. `HV_IN` is taken for what the weakest capacitor or fuse on it is made for; where none says that,
it is named and given nothing, for that would be a guess.

AND WHAT THEY LEAD ON TO (carried). The line that a relay or a triac switches to the mains stands at the mains as well, and no name says so:
Net-(J1-Pin_1), Net-(Q1-G). The voltage goes on through what conducts by itself or once it is switched on, part by part.

HOW FAR. IPC-2221, table 6-1, by the peak voltage between two conductors, outer layers under a coating (the solder mask), which is more than
the table asks of inner ones. Tracks and vias by revision B: 0.13 mm from 31 V, 0.4 from 101 V, 0.8 from 301 V, and 0.00305 mm more a volt
over 500. Pours by revision C (2023), 0.3, 0.8 and 1.6 mm, since a pour that stands off costs no way: that column was read off one copy, the
table of an open-source calculator, and not checked against the standard. This is the distance for the copper to work, not for a hand
to be safe: mains against what can be touched is a `barrier` of the record.

HOW IT IS KEPT. As a net class, `high voltage 0.4 mm`, which every step, the plugin and KiCad's own check read, and for the pours as a rule
in the board's `.kicad_dru`, by which KiCad fills them. `--clearance-ceiling` caps no class of that name (fab_tiers.asks_more). What does not
close at the distance is routed nearer at last, named, and shown by KiCad. Two pads of one part may stand nearer to each other than that, as an
optocoupler's pins do; KiCad would name them for this class alone, so a second rule lets those two be, and nothing else comes nearer by it.
"""
import argparse
import json
import math
import os
import re
import sys

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: (up to so many volts, mm for a track or a via, mm for a pour)
TABLE = ((100.0, 0.13, 0.3), (300.0, 0.4, 0.8), (500.0, 0.8, 1.6))
#: up to here the table asks no more than any fab's clearance
FROM = 30.0
#: mm a volt over the last row, twice that for a pour
PER_VOLT = 0.00305
_NAMED = re.compile(r'[~{]*[+\-]?(\d{1,4})(?:[.,](\d+))?\s?(k?)V(\d?)(?:(AC|DC)\d?)?(?![A-Za-z0-9])', re.I)
_HIGH = re.compile(r'(?<![A-Za-z0-9])HV(?:DC|AC|IN|OUT|BUS)?\d?(?![A-Za-z0-9])', re.I)
_MAINS = re.compile(r'(?<![A-Za-z0-9])(?:MAINS|VAC|AC_?(?:L|N|IN|OUT|LINE|LIVE|HOT|NEUTRAL)_?\d?)(?![A-Za-z0-9])', re.I)
#: ...and two that say it together, one of each, as whole names
_LIVE, _NEUTRAL = {'L', 'LINE', 'LIVE', 'HOT'}, {'N', 'NEUTRAL'}
#: V, the peak of 230 V alternating: what the mains are taken for where nothing says it
MAINS = 325.0
#: mm between the pads of a part. The parts for the mains leave more between theirs, a triac in a TO-220 case 0.63 as the least of them; an 0402, a TSSOP, a QFN, a ball array
#: leave 0.5 and less. (650 boards: of 39 nets named as the mains 26 have a pad of another net nearer than this, and none of these is at the mains; the other 13 all are)
PADS_APART = 0.6
#: W: more than a resistor on such a board bears. One that a voltage would load beyond it never has all of that voltage across it, so both its ends stand at it: a triac's gate, its snubber
BURNS = 2.0
#: How the reason begins where a name says the voltage without its volts
NAMED_AS = 'named as '
#: How small_supplies calls the parts on a net that lead its voltage on, by themselves or switched on
_LEADS = {'series', 'link', 'load', 'channel', 'bridge', 'relay'}
#: Where no voltage goes on to: a net whose name says another one, the mains' earth
_SAYS_VOLTS, _EARTH = re.compile(r'(\d+)V(AC)?', re.I), re.compile(r'(?:PE|EARTH|CHASSIS|SHIELD)\d*', re.I)
_RATED = re.compile(r'(?<![\d.])(\d+(?:\.\d+)?)\s?(k?)V(\d?)(AC|DC)?(?![A-Za-z0-9])', re.I)
_ABOUT = re.compile(r'_(EN\w*|DET\w*|ZC\w*|DIAG\w*|SN[SB]\w*|SENSE\w*|LATCH\w*|FB\w*|PWM\w*|FAULT\w*|PG\w*|OK|MON\w*|CTRL\w*|ADC\w*|REF|ILIM|ON|OFF)(?=_|\}|$)', re.I)
#: The rules it writes, by how their names begin, and what stands over each
POURS, PADS = 'kicad_routing_tools pours off ', 'kicad_routing_tools pads of '
NOTES = {POURS: 'Written by KiCadRoutingTools (docs/power-nets.md, "A high voltage"): how far a pour keeps from the nets of that class.',
         PADS: 'Written by KiCadRoutingTools (docs/power-nets.md, "A high voltage"): pads of one part, nearer to each other than the class of their nets asks. No track, via or pour comes nearer by it.'}


def asks(volts):
    """(mm a track or a via keeps from other nets, mm a pour does) at so many VOLTS; (0, 0) where the table asks nothing"""
    v = abs(float(volts))
    if v <= FROM:
        return 0.0, 0.0
    for up, track, pour in TABLE:
        if v <= up:
            return track, pour
    more = (v - TABLE[-1][0]) * PER_VOLT
    return tuple(math.ceil(100 * mm - 1e-6) / 100 for mm in (TABLE[-1][1] + more, TABLE[-1][2] + 2 * more))


def said_by_name(name):
    """The volts a net's name says by itself, the peak of an alternating one; None"""
    name = (name or '').rsplit('/', 1)[-1]
    m = _NAMED.match(name)
    if not m or _ABOUT.search(name):
        return None
    whole, part, kilo, tenth, kind = m.groups()
    return float(f'{whole}.{part or tenth or 0}') * (1000 if kilo else 1) * (math.sqrt(2) if (kind or '').upper() == 'AC' else 1)


def _own(name):
    """a net's name without its sheets'"""
    return name.rsplit('/', 1)[-1]


def _volts_in(name, alternates=False):
    """the volts that a net's name says anywhere, the peaks of alternating ones"""
    return [float(m[1]) * (math.sqrt(2) if m[2] or alternates else 1) for m in _SAYS_VOLTS.finditer(_own(name))]


def _parts_on(pcb, i):
    """[(reference, footprint, its pads on net I)]"""
    refs = sorted({p.component_ref for p in pcb.pads_by_net.get(i, ())} & pcb.footprints.keys())
    return [(ref, pcb.footprints[ref], [p for p in pcb.footprints[ref].pads if p.net_id == i]) for ref in refs]


def _nearer(pcb, i, mm):
    """(mm between them, the part, net I's pad, the other, their layers) for each pad of another net that stands nearer than MM to one of net I's on the same part, copper to copper, of those that KiCad compares"""
    from check_drc import own_pad_pair_exemption, pad_copper_gap, pad_copper_layers
    from domains import _near
    from list_nets import copper_pads
    cu = pcb.board_info.copper_layers
    for ref, fp, mine in _parts_on(pcb, i):
        for q in copper_pads(fp.pads):
            for p in mine if q.net_id != i else ():
                # (by the boxes round them first: never farther apart than the copper, and soon told)
                both = _near(p, q) < mm - 1e-6 and pad_copper_layers(p, cu) & pad_copper_layers(q, cu)
                if both and not own_pad_pair_exemption(p, q, fp.net_tie_groups) and pad_copper_gap(p, q) < mm - 1e-6:
                    yield pad_copper_gap(p, q), ref, p, q, sorted(both)


def _bear(pcb, i, mm):
    """can net I stand at a voltage that asks MM? Not where one of its parts has a pad of another net nearer than that; nearer than PADS_APART, where it asks more"""
    return next(_nearer(pcb, i, min(mm, PADS_APART)), None) is None


def rated(pcb, i):
    """The volts that the weakest of the capacitors and fuses on net I is made for, by their values (`120uF@400V`, `F_50mA_420V`, `100n/275VAC`); None where none says it"""
    values = [re.sub(r'(?<=\d),(?=\d)', '.', str(fp.value)) for ref, fp, _pads in _parts_on(pcb, i) if re.match(r'(?:C|F|FU)\d', ref)]
    return min((float(f'{m[1]}.{m[3]}' if m[3] else m[1]) * (1000 if m[2] else 1) * (math.sqrt(2) if (m[4] or '').upper() == 'AC' else 1)
                for v in values for m in _RATED.finditer(v)), default=None)


def _mains(pcb):
    """{the nets of the board PCB that are named as the mains}"""
    names = {n.name for n in pcb.nets.values() if n.name and len(n.pads) > 1 and not n.name.startswith('Net-(')}
    whole = {_own(n).upper() for n in names}
    pair = _LIVE | _NEUTRAL if whole & _LIVE and whole & _NEUTRAL else set()
    return {n for n in names if _MAINS.search(_own(n)) or _own(n).upper() in pair}


def _by_name(pcb):
    """([([net], volts, None, why)], [the nets named as a high voltage of which nothing says how high]) by the names and the parts of the board PCB"""
    rows, unsaid, mains = [], [], _mains(pcb)
    for n, i in sorted((n.name, i) for i, n in pcb.nets.items() if n.name and len(n.pads) > 1 and not n.name.startswith('Net-(')):
        v, why = said_by_name(n), 'its name'
        if v is None and (n in mains or _HIGH.search(_own(n))) and not _ABOUT.search(_own(n)):
            v = max(_volts_in(n, n in mains), default=None)                      # (`MAINS_230V`, and `AC_IN_9V`, which is none)
            if v is None and _bear(pcb, i, PADS_APART):
                if n in mains:
                    v, why = MAINS, f'{NAMED_AS}the mains, taken for 230 V'
                else:
                    v, why = rated(pcb, i), f'{NAMED_AS}a high voltage, and a capacitor or a fuse on it is made for that'
                    unsaid += [n] if v is None else []
        if v and v > FROM:
            rows.append(([n], v, None, why))
    return rows, unsaid


def carried(pcb, known):
    """{net id: (volts, mm on record or None, the net id it comes from, the part between)}: WHAT THE NETS KNOWN {net id: (volts, mm)} LEAD THEIR VOLTAGE ON TO, through each part that small_supplies' reading of the
    circuit has as one a current runs through or is switched by: a fuse, a bead, a choke, a current sensor; a switch, a relay's contacts, the channel of a transistor or a triac; the load between a supply and its
    switch, or the plug to it; a rectifier, and a diode forwards, or both ways where the voltage alternates: the four diodes of a bridge. And through a resistor too small to bear it (BURNS): a triac's gate and the
    snubber beside it. Not through a transformer, an optocoupler, a capacitor or a larger resistor. None at a ground, the earth, a net KNOWN or one whose name says a lower voltage; none that a resistor too small to
    bear it holds to a ground (a transistor's measuring resistor), nor one whose parts do not leave it room (_bear)"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from placement.roles import pin_function_name
    from small_supplies import ohms, stands_on
    stands, out, mains = stands_on(pcb), {}, _mains(pcb)
    role = stands.role
    r_of = lambda ref: ohms(pcb.footprints[ref].value) if role[ref] == 'resistor' and len(stands.nets_of[ref]) == 2 else None                # noqa: E731
    burns = lambda ref, v: r_of(ref) is not None and r_of(ref) * BURNS < v * v                                                    # noqa: E731
    ends = lambda pads: {pin_function_name(p)[:1] or str(p.pad_number) for p in pads}                                              # noqa: E731
    # (called so by its reference or by its pins)
    diode = lambda ref: role[ref] == 'diode' or ends(pcb.footprints[ref].pads) == {'A', 'K'}                                       # noqa: E731

    def takes(i, v, by):
        """may net I stand at V, led there by the part BY?"""
        n = pcb.nets[i].name
        return not (i in stands.ground or i in known or i in out or any(said < v - 1 for said in _volts_in(n)) or _EARTH.fullmatch(_own(n)) or n.startswith('unconnected-') or any(
            q != by and burns(q, v) and stands.nets_of[q] - {i} <= stands.ground for q, _fp, _p in _parts_on(pcb, i))) and _bear(pcb, i, asks(v)[0])
    for v in sorted({v for v, _mm in known.values() if v > FROM}, reverse=True):         # (the highest first: what it leads to stands at that)
        todo = [(mm, i, pcb.nets[i].name in mains or 'VAC' in pcb.nets[i].name.upper()) for i, (w, mm) in sorted(known.items()) if w == v]
        for mm, i, alternates in todo:                       # (it grows while it is read)
            for ref, _fp, here in _parts_on(pcb, i):
                kind, far, _pads = stands.way(ref, i)
                one_way = kind == 'link' and diode(ref)
                leads = kind in _LEADS and role[ref] != 'capacitor' and (not one_way or alternates or not ends(here) & {'K', 'C', '1'}) or burns(ref, v)
                for j in sorted(far) if leads else ():
                    if takes(j, v, ref):
                        out[j] = v, mm, i, ref
                        todo.append((mm, j, alternates and not one_way and kind != 'bridge'))
    return out


def of_board(pcb, input_file=None):
    """([{'nets', 'volts', 'mm', 'pour_mm', 'why', 'by'}], [the nets named as a high voltage of which nothing says how high]) of the board. `by`: the part that leads the voltage there, where neither
    the record nor a name says it"""
    from circuit_record import on_record
    found, unsaid = on_record(pcb, 'high_voltage', input_file), []
    if found is not None:
        rows = [(sorted(r['nets']), float(r['volts']), r.get('mm'), r.get('why') or found.by) for r in found]
    else:
        rows, unsaid = _by_name(pcb)
    ids, known = {n.name: i for i, n in pcb.nets.items() if n.name}, {}
    for nets, volts, mm, _why in rows:
        for i in (ids[n] for n in nets if n in ids):
            known[i] = max(known.get(i, (0.0, None)), (abs(volts), mm), key=lambda q: q[0])
    rows = [(*r, None) for r in rows]
    if any(v > FROM for v, _mm in known.values()):
        rows += [([pcb.nets[j].name], v, mm, f'behind {ref}, from {pcb.nets[i].name}', ref) for j, (v, mm, i, ref) in carried(pcb, known).items()]
    out = []
    for nets, volts, mm, why, by in rows:
        track, pour = asks(volts)
        track, pour = float(mm) if mm else track, max(float(mm or 0), pour)
        if track > 0:
            out.append({'nets': nets, 'volts': round(volts, 1), 'mm': track, 'pour_mm': pour, 'why': why, 'by': by})
    return out, unsaid


def classes_of(rows, asked=lambda net: 0.0):
    """{class: {'clearance', 'pour', 'nets', 'volts', 'behind': {a net of these: the part that leads the voltage to it}, 'taken': [what a name alone was taken for]}} that the ROWS of a board make, without the
    nets that keep as much anyway (ASKED: the mm a net keeps by the class it is in). A net of two rows keeps the greater distance"""
    from fab_tiers import STATED
    of = {}
    for r in rows:
        for n in r['nets']:
            if r['mm'] > max(asked(n), of.get(n, {'mm': 0.0})['mm']) + 1e-9:
                of[n] = r
    out = {}
    for n, r in sorted(of.items()):
        c = out.setdefault(f"{STATED}{r['mm']:g} mm", {'clearance': r['mm'], 'pour': 0.0, 'nets': [], 'volts': 0.0, 'behind': {}, 'taken': []})
        c.update(pour=max(c['pour'], r['pour_mm']), volts=max(c['volts'], r['volts']))
        c['nets'].append(n)
        if r.get('by'):
            c['behind'][n] = r['by']
        elif r['why'].startswith(NAMED_AS) and r['why'] not in c['taken']:
            c['taken'].append(r['why'])
    return out


def kept_anyway(pcb, board):
    """net name -> the mm it keeps from others without a class for its voltage: its own net class's where that asks more than the board's ordinary
    nets, else 0"""
    from fab_tiers import asks_more
    from list_nets import board_ordinary_clearance, net_clearance_map_by_id
    names = {i: n.name for i, n in pcb.nets.items() if n.name}
    ordinary = board_ordinary_clearance(board, {i: n for i, n in names.items() if len(pcb.nets[i].pads) > 1})
    own = {names[i]: mm for i, mm in net_clearance_map_by_id(board, names).items() if asks_more(mm, ordinary)}
    return lambda net: own.get(net, 0.0)


def _own_pads(pcb, board, c, asked, clearance):
    """{a part: mm, a hair under what it leaves between two of its own pads}, where KiCad would name these for the class C alone: one of their nets is in it, and they stand nearer to each other than it asks, but no
    nearer than they had to without it, by their own classes (ASKED) or the CLEARANCE the run routes the others at. None where a rule of the board's own or a pad's clearance decides between the two"""
    from design_rules import DesignRules
    from net_queries import kicad_grades_shortfall
    ids, rules, made, named = {n.name: i for i, n in pcb.nets.items()}, None, {}, {}
    for n in c['nets']:
        for gap, ref, p, q, layers in _nearer(pcb, ids[n], c['clearance']) if n in ids else ():
            rules = rules or DesignRules.from_project(pcb, board)
            by = [rules.resolve('clearance', rules.item_for_pad(p), rules.item_for_pad(q), at) for at in layers]
            by = [r.min or 0.0 for r in by if r.min_rule is None and r.source != 'pad override']
            if by and kicad_grades_shortfall(c['clearance'] - gap):
                before = max(asked(p.net_name), asked(q.net_name), min(max(by), clearance))
                if kicad_grades_shortfall(before - gap):
                    named.setdefault(ref, []).append(gap)
                else:
                    made.setdefault(ref, []).append(max(before, math.floor(100 * gap - 0.1) / 100))
    # A rule goes by the part's name: none where another part has the same one, or KiCad would read it as a pattern. And none that would hide a pair which KiCad named before
    plain = [ref for ref in sorted(made) if re.fullmatch(r"[^#~'\"\\*?]+", ref) and ref not in pcb.duplicate_references]
    return {ref: min(made[ref]) for ref in plain if not any(gap >= min(made[ref]) for gap in named.get(ref, ()))}


def _put_rule(board, name, condition, mm):
    from fix_kicad_drc_settings import put_rule
    put_rule(board, name, f'(condition "{condition}")', {'clearance': mm}, before_all=next(note for kind, note in NOTES.items() if name.startswith(kind)))


def declare(board, classes):
    """CLASSES (`classes`) written into the project beside BOARD, each net in its class by a pattern of its own, above every class there is, and into the rules file, before every rule of the board's own, the rule by
    which KiCad fills every pour so far off the nets of the class, and that class's own pours off all others, and the one that lets a part's own pads be (_own_pads)"""
    import tool_records
    from design_rules import exact_net_pattern, net_settings_for_patterns
    from fix_kicad_drc_settings import find_project
    pro = find_project(board)
    proj = tool_records.load_project(pro) if os.path.isfile(pro) else {
        'board': {'design_settings': {'rules': {}, 'rule_severities': {}}}, 'meta': {'filename': os.path.basename(pro), 'version': 1}, 'net_settings': {'classes': []}}
    ns = net_settings_for_patterns(proj)
    there = [c for c in ns.get('classes') or [] if isinstance(c, dict) and c.get('name') not in classes]
    first = min([int(c['priority']) for c in there if isinstance(c.get('priority'), (int, float))] + [0]) - 1
    ns['classes'] = there + [{'name': name, 'clearance': c['clearance'], 'priority': first, 'tuning_profile': ''} for name, c in classes.items()]
    ns['netclass_patterns'] = [p for p in ns.get('netclass_patterns') or [] if not (isinstance(p, dict) and p.get('netclass') in classes)] + [
        {'netclass': name, 'pattern': exact_net_pattern(n)} for name, c in classes.items() for n in c['nets']]
    tool_records.stamp_revision(proj)
    with open(pro + '.tmp', 'w', encoding='utf-8') as fh:
        json.dump(proj, fh, indent=2)
    os.replace(pro + '.tmp', pro)
    for name, c in sorted(classes.items(), key=lambda q: -q[1]['pour']):        # (each before the one put last, and KiCad goes by the last of the file: between nets of two of them the widest)
        in_it = f"(A.NetClass == '*{name}*' || B.NetClass == '*{name}*')"          # (KiCad 9.0.0 compares the names of all the classes a net is in; `hasNetclass` is no word of KiCad 8's)
        for ref, mm in c['pads'].items():
            _put_rule(board, f'{PADS}{ref}, {name}', f"A.Type == 'Pad' && B.Type == 'Pad' && A.memberOfFootprint('{ref}') && B.memberOfFootprint('{ref}') && {in_it}", mm)
        if c['pour'] > c['clearance'] + 1e-9:
            _put_rule(board, POURS + name, f"A.Type == 'Zone' && {in_it}", c['pour'])


def classes(pcb, board, clearance=math.inf):
    """(the classes of the voltages of the board PCB, read from the file BOARD, as `classes_of` has them, each with its 'pads', `_own_pads`; [the nets named as a high voltage that keep no distance, since nothing says
    how high]). CLEARANCE: what the run routes the other nets at"""
    asked = kept_anyway(pcb, board)
    rows, unsaid = of_board(pcb, board)
    found = classes_of(rows, asked)
    for c in found.values():
        c['pads'] = _own_pads(pcb, board, c, asked, clearance)
    return found, [n for n in unsaid if not asked(n)]


def _rules(board):
    """{name: (condition, mm)} of the rules that `declare` writes, of those in the rules file beside BOARD"""
    try:
        with open(os.path.splitext(board)[0] + '.kicad_dru', encoding='utf-8') as fh:
            text = fh.read()
    except (OSError, TypeError):
        return {}
    return {name: (condition, float(mm)) for name, condition, mm in re.findall(
        '\\(rule "((?:' + '|'.join(map(re.escape, NOTES)) + r')[^"]*)"\s*\(condition "([^"]*)"\)\s*\(constraint clearance \(min ([0-9.]+)mm\)', text)}


def carry_rules(result, board):
    """The rules that `declare` wrote into the rules file of the board RESULT put into the one beside BOARD, for the plugin, which takes a finished run over
    (its classes: result_apply.apply_classes)"""
    here = _rules(board)
    for name, rule in reversed(_rules(result).items()) if board else ():            # (each goes before the one put last, so they stand as in the result)
        if rule != here.get(name):
            _put_rule(board, name, *rule)


def said(classes, unsaid, most=6):
    """The lines a run says of it"""
    few = lambda names, most=most: ', '.join(names[:most]) + (f' and {len(names) - most} more' if len(names) > most else '')        # noqa: E731
    out = []
    for name, c in classes.items():
        behind = [f'{n} (behind {ref})' for n, ref in c['behind'].items()]
        own = few([n for n in c['nets'] if n not in c['behind']])
        out.append(f"{own or few(behind, 2 * most)}: up to {c['volts']:g} V{''.join(f' ({t})' for t in c['taken'])}, kept {c['clearance']:g} mm from other nets, pours {c['pour']:g} mm "
                   f"(net class '{name}', IPC-2221{'; the pads of ' + few(list(c['pads'])) + ' stand nearer to each other and have a rule that lets them be' if c['pads'] else ''})" + (f"; and what this voltage is led on to: {few(behind, 2 * most)}" if own and behind else ''))
    if unsaid:
        out.append(f"{few(unsaid)}: named as a high voltage, but no capacitor or fuse on it says how high, so it is given NO distance: give it a net class with the clearance it needs, "
                   "or put its volts on record (docs/circuit-record.md, high_voltage)")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board')
    args = ap.parse_args(argv)
    from kicad_parser import parse_kicad_pcb
    pcb = parse_kicad_pcb(args.board)
    found, unsaid = classes(pcb, args.board)
    for line in said(found, unsaid) or ['no net of this board is known to stand at a high voltage, but for those whose net class says so already']:
        print(line)
    if found:
        declare(args.board, found)
    return 0


if __name__ == '__main__':
    sys.exit(main())
