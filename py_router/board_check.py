#!/usr/bin/env python3
"""What KiCad's design rule check says of a board file, worked out by our own: in hundredths of a second.

    python3 py_router/board_check.py BOARD.kicad_pcb [--given OTHER.kicad_pcb] [--json-out REPORT.json]

`board_check` gives the report `kicad-cli pcb drc --refill-zones --severity-all --all-track-errors --format json` writes: the
same kinds, severities, words and uuids, by the rules of the project and the rules file beside the board. The pours are filled
anew first (`filled`); the checks are the compiled `grid_router.BoardCheck`. How KiCad measures each thing was learnt by
measuring its answers (10.0.6) on boards made for it and on several hundred real ones.

Beside KiCad's own keys the report holds
- `ours`: what is wrong with the board and KiCad does not say, each row with `"ours": true` and the reason in its words (two
  nets in one another where the clearance asked for is 0). No row of it is in `violations`, nor counted with them;
- `ignored_checks`: KiCad's kinds that are not looked for (NOT_LOOKED_FOR): drawings, texts, the library, parts beside parts;
- `unread_rules`: the rules of the board's rules file that ask for something this check does not know;
- `refused_rules`: why KiCad loads none of that file's rules (one constraint it does not know is enough, and it says nothing of
  it). None of them holds here either, then.
"""
import argparse
import collections
import json
import os
import re
import sys

from design_rules import TUNING_PROFILE_SEVERITY, _via_clause_tested, dru_refusals, parse_dru, patterns_read, project_class_membership
from fix_kicad_drc_settings import find_project

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from grid_router import BoardCheck  # noqa: E402

KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

#: what KiCad takes of Board Setup where a project does not say, mm
LEAST = {'min_clearance': 0.0, 'min_track_width': 0.2, 'min_via_diameter': 0.5, 'min_through_hole_diameter': 0.3, 'min_via_annular_width': 0.1,
         'min_hole_to_hole': 0.25, 'min_hole_clearance': 0.25, 'min_copper_edge_clearance': 0.5, 'min_connection': 0.0, 'min_microvia_diameter': 0.2,
         'min_microvia_drill': 0.1, 'min_resolved_spokes': 2, 'min_silk_clearance': 0.0, 'solder_mask_to_copper_clearance': 0.0}
#: ...and of the net class Default
DEFAULT = {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'microvia_diameter': 0.3,
           'microvia_drill': 0.1, 'diff_pair_gap': 0.25, 'diff_pair_width': 0.2}
#: KiCad's kinds that are not looked for here: what is drawn, the library and the schematic, parts beside parts, slivers of copper and mask
NOT_LOOKED_FOR = {
    'silk_over_copper': 'Silkscreen clipped by solder mask', 'silk_overlap': 'Silkscreen overlap', 'silk_edge_clearance': 'Silkscreen clipped by board edge',
    'text_height': 'Text height out of range', 'text_thickness': 'Text thickness out of range', 'text_on_edge_cuts': 'Text on Edge.Cuts layer',
    'mirrored_text_on_front_layer': 'Mirrored text on front layer', 'nonmirrored_text_on_back_layer': 'Non-mirrored text on back layer',
    'courtyards_overlap': 'Courtyards overlap', 'missing_courtyard': 'Footprint has no courtyard defined', 'malformed_courtyard': 'Footprint has malformed courtyard',
    'pth_inside_courtyard': 'PTH inside courtyard', 'npth_inside_courtyard': 'NPTH inside courtyard', 'duplicate_footprints': 'Duplicate footprints',
    'missing_footprint': 'Missing footprint', 'extra_footprint': 'Extra footprint', 'net_conflict': 'Pad net doesn\'t match schematic',
    'footprint_type_mismatch': 'Footprint component type doesn\'t match footprint pads', 'lib_footprint_issues': 'Footprint not found in libraries',
    'lib_footprint_mismatch': 'Footprint doesn\'t match copy in library', 'footprint_symbol_mismatch': 'Footprint attributes don\'t match symbol',
    'unresolved_variable': 'Unresolved text variable', 'assertion_failure': 'Assertion failure',
    'connection_width': 'Copper connection too narrow', 'copper_sliver': 'Copper sliver', 'item_on_disabled_layer': 'Item on a disabled copper layer',
    'creepage': 'Creepage violation'}


def rules_of(project, names):
    """What BoardCheck.check reads of a PROJECT (a .kicad_pro as JSON) for a board whose nets are NAMES: (Board Setup's least values, [the
    net classes met, and those that set their pairs nearer together than their nets may be to others], each net's place among them,
    {kind: severity})"""
    setup = (project.get('board') or {}).get('design_settings') or {}
    rules, nets = setup.get('rules') or {}, project.get('net_settings') or {}
    number = lambda v: isinstance(v, (int, float))                                                   # noqa: E731
    given = {c.get('name', 'Default'): c for c in nets.get('classes') or () if isinstance(c, dict)}
    given.setdefault('Default', DEFAULT)
    assigned, patterns = project_class_membership(nets)
    of_pattern = patterns_read(patterns).classes
    values = ('clearance', 'track_width', 'via_diameter', 'via_drill', 'microvia_diameter', 'microvia_drill', 'diff_pair_gap', 'diff_pair_width')
    classes, place, class_of = [], {}, []

    def made(name, of, among):
        """a class of that NAME, made OF these, each of its values that of the first AMONG the classes that has one"""
        has = {v: next((c for c in among if number(given[c].get(v))), None) for v in values}
        return {'name': name, 'of': of, **{v: c and given[c][v] for v, c in has.items()}, 'clearance_of': has['clearance'] or name, 'pair_gap_of': has['diff_pair_gap'] or name}
    for name in names:
        # (of a net in several classes the first by priority that has a value gives it; what none of them has, Default gives)
        mine = tuple(sorted({c for c in (*assigned.get(name, ()), *of_pattern(name)) if c in given and c != 'Default'},
                            key=lambda c: (given[c].get('priority') or 0, c))) if name else ()
        if mine not in place:
            of = [*mine, *(['Default'] if not mine or any(not any(number(given[c].get(v)) for c in mine) for v in (*values, 'wire_width', 'bus_width')) else [])]
            place[mine] = len(classes)
            classes.append(made(','.join(of), of, (*mine, 'Default')))
        class_of.append(place[mine])
    near = [c for c, its in given.items() if number(its.get('clearance')) and number(its.get('diff_pair_gap')) and 0 < its['diff_pair_gap'] < its['clearance']]
    classes += [made(c, [c], (c,)) for c in near]
    return ({k: float(rules[k] if number(rules.get(k)) else v) for k, v in LEAST.items()}, classes, class_of,
            {k: str(v) for k, v in (setup.get('rule_severities') or {}).items()})


def beside(board, all_the_same=False):
    """(the project beside the file BOARD as JSON, the text of its rules file, why KiCad loads none of those rules: the text is empty then, unless they are
    wanted ALL_THE_SAME)"""
    try:
        with open(find_project(board), encoding='utf-8') as f:
            project = json.load(f)
    except (OSError, ValueError):
        project = {}
    try:
        with open(os.path.splitext(board)[0] + '.kicad_dru', encoding='utf-8') as f:
            rules = f.read()
    except OSError:
        rules = ''
    refused = [r['reason'] for r in dru_refusals(rules, parse_dru(rules)[0])] if rules else []
    rules = '' if refused and not all_the_same else rules
    return project, '\n'.join(filter(None, (profile_rules(board, project, rules), rules))), refused


def on_front(rules):
    """{'via_on_front': 1}, for BoardCheck.check's least values, where RULES say a via's size on certain layers and the KiCad that is here (from 10.0.7 on)
    takes such a rule for one of the front; to KiCad 10.0.6 it is one of every via. No process of KiCad's is started to know it where no rule asks"""
    asks = re.search(r'\(\s*layer\b', rules) and re.search(r'\bvia_diameter\b', rules)
    return {'via_on_front': 1.0} if asks and _via_clause_tested('via_diameter') else {}


def profile_rules(board, project, rules):
    """The rules KiCad makes by itself of the tuning profiles that net classes of PROJECT name, as the text of a rules file: on a layer the
    profile has a word for, its width is the least and the most at once, and so is its gap for a pair. They stand before the board's own
    RULES, and are as grave as the project has copper off its profile (to be ignored, until the user says otherwise). The gap is a clearance
    between the two nets of a pair only on a board whose clearances go by rules: RULES have one, or a class has its pairs nearer together"""
    classes = (project.get('net_settings') or {}).get('classes') or ()
    if not any(c.get('tuning_profile') for c in classes if isinstance(c, dict)):
        return ''
    from tuning_profiles import read_tuning_profiles
    profiles, named = read_tuning_profiles(board)
    value = {c.get('name'): c for c in classes if isinstance(c, dict)}
    of = lambda c, k: value.get(c, {}).get(k) or value.get('Default', DEFAULT).get(k) or DEFAULT[k]                                                # noqa: E731
    by_rules = re.search(r'\(\s*constraint\s+"?clearance\b', rules) or any(of(c, 'diff_pair_gap') < of(c, 'clearance') for c in value)
    how = (((project.get('board') or {}).get('design_settings') or {}).get('rule_severities') or {}).get(TUNING_PROFILE_SEVERITY, 'ignore')
    out = []
    # (of a net in several classes the first by priority that names a profile counts: its rules come last)
    for _priority, of_class, name in sorted(named, key=lambda q: (q[0], q[1]), reverse=True):
        profile = profiles.get(name)
        for layer in {**profile.layer_width_mm, **profile.layer_gap_mm} if profile else ():
            width, gap = profile.geometry(layer, True)
            when = f"A.hasNetclass('{of_class}') && A.Layer == '{layer}'" + (" && A.inDiffPair('*')" if profile.differential else '')
            for kind, v in (('track_width', width), ('diff_pair_gap', gap)):
                if v:
                    out.append(f'(rule "tuning profile \'{name}\'" (condition "{when}") (constraint {kind} (min {v}mm) (opt {v}mm) (max {v}mm)) (severity {how}))')
            if gap and by_rules and gap < of(of_class, 'clearance'):
                out.append(f'(rule "tuning profile \'{name}\'" (condition "{when} && AB.isCoupledDiffPair()") (constraint clearance (min {gap}mm)) (severity {how}))')
    return '\n'.join(out)


def board_check(board, project_from=None, refill=True, fills=None):
    """KiCad's report on the file BOARD as a dict (see above). PROJECT_FROM: the board whose project and rules file hold, where that is not
    BOARD itself. REFILL: its pours are filled anew first, as `--refill-zones` does; without it they are judged as the file has them, or as
    FILLS says: [(a pour's uuid or its net's name, layer, (N, 2) array of a piece's corners, mm)]."""
    at = os.path.abspath(project_from or board)
    project, rules, refused = beside(at)
    with open(board, 'rb') as f:
        on = BoardCheck(f.read())
    if fills is not None:
        on.fill(fills)
    elif refill and dict(on.counts())['pours']:
        on = BoardCheck(filled(board, at))
    least, classes, class_of, severities = rules_of(project, on.nets())
    got = on.check({**least, **on_front(rules)}, classes, class_of, rules, severities)
    unread = list(got['unread_rules'])
    if re.search(r'\(\s*constraint\s+"?(length|skew|diff_pair_uncoupled)\b', rules):
        rows, more = _by_length(board, at, on, severities)
        got['violations'] += rows
        unread += more
    return {'source': os.path.basename(board), 'coordinate_units': 'mm', 'violations': got['violations'], 'unconnected_items': got['unconnected_items'],
            'schematic_parity': [], 'ours': got['ours'], 'unread_rules': unread, 'refused_rules': refused,
            'ignored_checks': [{'key': k, 'description': v} for k, v in NOT_LOOKED_FOR.items()]}


def filled(board, project_from=None):
    """The file BOARD, as bytes, with its pours filled anew by the project and the rules beside it, or by those beside PROJECT_FROM
    (kicad_exact_fill.filled, the one place where a board is filled). A RuntimeError says why there is none"""
    from kicad_exact_fill import filled as fill
    return fill(board, project_from, text=True)[1].encode('utf-8')


def links(board, project_from=None, refill=True, fills=None, why=None):
    """[(the net's name, (x, y, its layer or None, 'pad' / 'via' / 'track' / 'zone'), (the other end))]: the links the file BOARD still lacks, the
    shortest that make each of its nets one, as KiCad's check has them. Its pours are filled anew (by the rules of PROJECT_FROM, where BOARD has
    none beside it), once for all that is asked of this board (kicad_exact_fill); without REFILL they are as the file has them, or as FILLS
    says (`board_check`). None where nobody fills them: WHY, a list, gets the reason then"""
    with open(board, 'rb') as f:
        on = BoardCheck(f.read())
    if refill and fills is None and dict(on.counts())['pours']:
        from kicad_exact_fill import refill_islands_ex
        islands, status = refill_islands_ex(board, project_from=project_from, packed=True)
        if islands is None:
            (why if why is not None else []).append(status.why())
            return None
        fills = [(net, layer, ring) for (net, layer), rings in islands.items() for ring in rings]
    if fills is not None:
        on.fill(fills)
    return on.links()


def _by_length(board, at, on, severities):
    """([KiCad's rows for the length, the skew and the uncoupled length of the nets that a rule beside AT binds], the rules not read). KiCad
    measures a net that is not laid yet too: as long as what is there"""
    import contextlib
    import io
    from check_drc import length_rule_nets, skew_rule_groups
    from design_rules import DesignRules
    from kicad_dru import binding_length_rule, coupled_net_pairs, read_board_length_rules
    from kicad_parser import parse_kicad_pcb
    from net_queries import CopperIndex, diff_pair_coupling, net_copper_length, net_match_pad_to_die, net_pads_joined
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    pcb.source_path = at
    nets = length_rule_nets(at, pcb)
    rules, _notes = read_board_length_rules(at, kinds=('skew', 'diff_pair_uncoupled'))
    names = nets.names or {i: n.name for i, n in pcb.nets.items() if i and n.name}
    if not nets.member:
        from list_nets import net_class_memberships
        nets = nets._replace(names=names, member=net_class_memberships(at, names))
    rows, lengths, unread = [], {}, {r.name for r in (*nets.rules, *rules) if r.unsupported}

    def length(i):
        if i not in lengths:
            lengths[i] = net_copper_length(pcb, i) + net_match_pad_to_die(pcb, i)
        return lengths[i]

    def said(kind, rule, words, uuids):
        severity = severities.get(kind, 'error') if rule.severity == 'error' else rule.severity
        if severity != 'ignore':
            rows.append({'type': kind, 'severity': severity, 'description': words, 'items': [on.item(u) for u in uuids if u][:2]})

    def first(i, n=1):
        return [s.uuid for s in pcb.segments if s.net_id == i and not s.graphic][:n]

    def bound(rule, x):
        return ('min', rule.min_mm) if rule.min_mm is not None and x < rule.min_mm - 1e-6 else ('max', rule.max_mm) if rule.max_mm is not None and x > rule.max_mm + 1e-6 else None

    for i, rule in nets.bound.items():
        by = bound(rule, length(i))
        if by:
            pads = [p.uuid for p in pcb.pads_by_net[i]]
            said('length_out_of_range', rule, f"Track length out of range (rule '{rule.name}' {by[0]} length {by[1]:.4f} mm; actual {length(i):.4f} mm)",
                 pads if len(pads) == 2 and (not first(i) or net_pads_joined(pcb, i)) else first(i) + pads)
    groups, undecided = skew_rule_groups(at, pcb, [r for r in rules if r.kind == 'skew'], names=names, member=nets.member)
    for rule, members in groups:
        top = max(members, key=lambda i: (length(i), names[i]))
        for i in members:
            by = bound(rule, length(top) - length(i))
            if by:
                said('skew_out_of_range', rule, f"Skew between tracks out of range (rule '{rule.name}' {by[0]} skew {by[1]:.4f} mm; actual {length(i) - length(top):.4f} mm; "
                     f"target net length {length(top):.4f} mm (from {names[top]}); actual {length(i):.4f} mm)", [pcb.pads_by_net[i][-1].uuid])
    apart, copper = [r for r in rules if r.kind == 'diff_pair_uncoupled'], None
    for p, n in coupled_net_pairs(names) if apart else ():
        rule, blocker = binding_length_rule(apart, names[p], nets.member.get(p), set(names.values()))
        if blocker is not None or rule is None or rule.max_mm is None:
            unread.update([blocker.name] if blocker else ())
            continue
        copper = copper or CopperIndex(pcb)
        gap = DesignRules.from_project(pcb, at)
        gap = gap.resolve('diff_pair_gap', gap.item_for_net(p, 'track'))
        off = diff_pair_coupling(pcb, p, n, gap.kicad_min if gap.kicad_min is not None else gap.min, gap.max, index=copper)['uncoupled_mm']
        if off > rule.max_mm + 1e-6:
            said('diff_pair_uncoupled_length_too_long', rule, f"Differential uncoupled length too long ({rule.name} maximum uncoupled length {rule.max_mm:.4f} mm; actual {off:.4f} mm)",
                 first(p) + first(n))
    return rows, sorted(unread | set(nets.undecided) | set(undecided))


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('board', help='the board')
    p.add_argument('--given', metavar='BOARD', help="the board whose project and rules file hold, where that is not BOARD's own")
    p.add_argument('--json-out', metavar='FILE', help="the report as JSON, in KiCad's form")
    args = p.parse_args()
    for path in filter(None, (args.board, args.given)):
        if not os.path.isfile(path):
            p.error(f'no board at {path}')
    got = board_check(args.board, args.given)
    for what, rows in (('', got['violations']), (' that KiCad does not say', got['ours'])):
        for (kind, severity), n in sorted(collections.Counter((v['type'], v['severity']) for v in rows).items(), key=lambda t: (t[0][1], -t[1], t[0][0])):
            print(f'{kind} {n} ({severity}{what})')
    print(f"{len(got['violations'])} violation(s), {len(got['unconnected_items'])} unconnected item(s)" + (f"; rules not read: {', '.join(got['unread_rules'])}" if got['unread_rules'] else ''), *got['refused_rules'], sep='\n')
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(got, f, indent=1)
    return 1 if got['unconnected_items'] or any(v['severity'] == 'error' for v in got['violations'] + got['ours']) else 0


if __name__ == '__main__':
    sys.exit(main())
