#!/usr/bin/env python3
"""A NET AT A HIGH VOLTAGE KEEPS THE DISTANCE ITS VOLTAGE ASKS

    python3 py_router/high_voltage.py board.kicad_pcb

A chain routes a board at a fine clearance, 0.1 mm or so, and no net's shape tells that it stands at 170 V. A designer gives such a net a
class of its own; where the board has none, this writes one into the project beside it, before the first step of a chain
(autoroute.py does it by itself, in the chain's own copy).

WHICH NETS. Those on the board's record (circuit_record's kind `high_voltage`: an agent has read the datasheets; a row's own `mm` goes
before the table). Where nobody has looked, those whose name says a voltage itself, `+45V` or `/PSU/120VAC_HOT`. A name that says "high
voltage" and not how high (`HV_IN`, `MAINS`) is named and given nothing: on as many boards it is 24 V or a logic level as not. A signal
about such a rail (`48V_EN`, `HV_SENSE`) is not at its voltage.

HOW FAR. IPC-2221, table 6-1, by the peak voltage between two conductors, outer layers under a coating (the solder mask), which is more than
the table asks of inner ones. Tracks and vias by revision B: 0.13 mm from 31 V, 0.4 from 101 V, 0.8 from 301 V, and 0.00305 mm more a volt
over 500. Pours by revision C (2023), 0.3, 0.8 and 1.6 mm, since a pour that stands off costs no way: that column was read off one copy, the
table of an open-source calculator, and not checked against the standard. This is the distance for the copper to work, not for a hand
to be safe: mains against what can be touched is a `barrier` of the record.

HOW IT IS KEPT. As a net class, `high voltage 0.4 mm`, which every step, the plugin and KiCad's own check read, and for the pours as a rule
in the board's `.kicad_dru`, by which KiCad fills them. `--clearance-ceiling` caps no class of that name (fab_tiers.asks_more). What does not
close at the distance is routed nearer at last, named, and shown by KiCad.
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
_NAMED = re.compile(r'[~{]*[+\-]?(\d{1,4})(?:[.,](\d+))?\s?(k?)V(\d?)(AC|DC)?(?![A-Za-z0-9])', re.I)
_UNSAID = re.compile(r'(?<![A-Za-z0-9])(HV(?:DC|AC|IN|OUT|BUS)?|MAINS|VAC|AC_?(?:L|N|IN|LINE|LIVE|NEUTRAL))(?![A-Za-z0-9])', re.I)
_ABOUT = re.compile(r'_(EN\w*|DIAG\w*|SN[SB]\w*|SENSE\w*|LATCH\w*|FB\w*|PWM\w*|FAULT\w*|PG\w*|OK|MON\w*|CTRL\w*|ADC\w*|REF|ILIM|ON|OFF)(?=_|\}|$)', re.I)
NOTE = 'Written by KiCadRoutingTools (docs/power-nets.md, "A high voltage"): how far a pour keeps from the nets of that class.'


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


def of_board(pcb, input_file=None):
    """([{'nets', 'volts', 'mm', 'pour_mm', 'why'}], [names that say a high voltage and not how high]) of the board"""
    from circuit_record import on_record
    found = on_record(pcb, 'high_voltage', input_file)
    if found is not None:
        rows, unsaid = [(sorted(r['nets']), float(r['volts']), r.get('mm'), r.get('why') or found.by) for r in found], []
    else:
        nets = sorted(n.name for n in pcb.nets.values() if n.name and len(n.pads) > 1)
        volts = {n: said_by_name(n) for n in nets}
        rows = [([n], v, None, 'its name') for n, v in volts.items() if v and v > FROM]
        unsaid = [n for n, own in ((n, n.rsplit('/', 1)[-1]) for n in nets) if volts[n] is None and _UNSAID.search(own) and not _ABOUT.search(own)]
    out = []
    for nets, volts, mm, why in rows:
        track, pour = asks(volts)
        track, pour = float(mm) if mm else track, max(float(mm or 0), pour)
        if track > 0:
            out.append({'nets': nets, 'volts': round(volts, 1), 'mm': track, 'pour_mm': pour, 'why': why})
    return out, unsaid


def classes_of(rows, asked=lambda net: 0.0):
    """{class: {'clearance', 'pour', 'nets', 'volts'}} that the ROWS of a board make, without the nets that keep as much anyway (ASKED: the
    mm a net keeps by the class it is in). A net of two rows keeps the greater distance"""
    from fab_tiers import STATED
    of = {}
    for r in rows:
        for n in r['nets']:
            if r['mm'] > max(asked(n), of.get(n, {'mm': 0.0})['mm']) + 1e-9:
                of[n] = r
    out = {}
    for n, r in sorted(of.items()):
        c = out.setdefault(f"{STATED}{r['mm']:g} mm", {'clearance': r['mm'], 'pour': 0.0, 'nets': [], 'volts': 0.0})
        c.update(pour=max(c['pour'], r['pour_mm']), volts=max(c['volts'], r['volts']))
        c['nets'].append(n)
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


RULE = 'kicad_routing_tools pours off '


def _put_rule(board, name, mm):
    """The rule by which KiCad fills every pour MM off the nets of the class NAME, and that class's own pours off all others"""
    from fix_kicad_drc_settings import put_rule
    put_rule(board, RULE + name, f"(condition \"A.Type == 'Zone' && (A.NetClass == '{name}' || B.NetClass == '{name}')\")", {'clearance': mm}, before_all=NOTE)


def declare(board, classes):
    """CLASSES (classes_of) written into the project beside BOARD, each net in its class by a pattern of its own, above every class there is, and
    the rule of its pours into the rules file, before every rule of the board's own"""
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
    for name, c in classes.items():
        if c['pour'] > c['clearance'] + 1e-9:
            _put_rule(board, name, c['pour'])


def _pours(board):
    """{class: mm} of these rules in the rules file beside BOARD"""
    try:
        with open(os.path.splitext(board)[0] + '.kicad_dru', encoding='utf-8') as fh:
            text = fh.read()
    except (OSError, TypeError):
        return {}
    return {name: float(mm) for name, mm in re.findall(r'\(rule "' + re.escape(RULE) + r'([^"]*)"\s*\(condition "[^"]*"\)\s*\(constraint clearance \(min ([0-9.]+)mm\)', text)}


def carry_rules(result, board):
    """The rules of the pours in the rules file of the board RESULT put into the one beside BOARD, for the plugin, which takes a finished run over
    (its classes: result_apply.apply_classes)"""
    there, here = _pours(result), _pours(board)
    for name, mm in there.items() if board else ():
        if mm != here.get(name):
            _put_rule(board, name, mm)


def said(classes, unsaid, most=6):
    """The lines a run says of it"""
    few = lambda names: ', '.join(names[:most]) + (f' and {len(names) - most} more' if len(names) > most else '')        # noqa: E731
    out = [f"{few(c['nets'])}: up to {c['volts']:g} V, kept {c['clearance']:g} mm from other nets, pours {c['pour']:g} mm "
           f"(net class '{name}', IPC-2221)" for name, c in classes.items()]
    if unsaid:
        out.append(f"{few(unsaid)}: named as a high voltage, but nothing says how high, so routed as any other net "
                   "(put it on record: docs/circuit-record.md, high_voltage)")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board')
    args = ap.parse_args(argv)
    from kicad_parser import parse_kicad_pcb
    pcb = parse_kicad_pcb(args.board)
    rows, unsaid = of_board(pcb, args.board)
    classes = classes_of(rows, kept_anyway(pcb, args.board))
    for line in said(classes, unsaid) or ['no net of this board is known to stand at a high voltage']:
        print(line)
    if classes:
        declare(args.board, classes)
    return 0


if __name__ == '__main__':
    sys.exit(main())
