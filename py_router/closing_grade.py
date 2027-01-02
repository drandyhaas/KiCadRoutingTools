#!/usr/bin/env python3
"""What a routed board is by the rules the board CAME with, as KiCad's check finds it.

    python3 py_router/closing_grade.py ROUTED.kicad_pcb --given BOARD.kicad_pcb

A route may write the project of the board it ships down to what it routed: the net classes to its ceiling, a Board
Setup minimum to the narrowest thing it laid. Every check of that board then reads the lowered project, and "0 DRC"
says that the route kept the rules it wrote. So the last word is a check of the ROUTED board by the project and the
rules file of the GIVEN one (board_check.py: KiCad's answer, worked out by our own), and what it finds there and not on
the given board itself is the route's (`errors`, by KiCad's kinds). What is wrong with the route and KiCad says nothing
of stands apart (`unsaid`). `lowered` is every rule the ROUTED board's project holds below the GIVEN one's: which, from
what and to what.

`python3 py_router/autoroute.py` ends with these lines; after a chain of steps run by hand or by an agent this
command says them. No verdict on what is not joined: check_connected.py's.
"""
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

import argparse
import collections
import json
import os
import re
import sys

#: The rules of Board Setup a route's writeback lowers, as the closing line names them
RULES = {'min_clearance': 'least clearance', 'min_track_width': 'least track', 'min_connection': 'least neck of a pour',
         'min_via_diameter': 'least via', 'min_through_hole_diameter': 'least hole', 'min_via_annular_width': 'least ring',
         'min_hole_clearance': 'copper to hole', 'min_hole_to_hole': 'hole to hole', 'min_copper_edge_clearance': 'copper to edge',
         'min_microvia_diameter': 'least micro via', 'min_microvia_drill': 'least micro via hole',
         'solder_mask_to_copper_clearance': 'mask to copper'}
CLASS_VALUES = {'clearance': 'clearance', 'track_width': 'track', 'via_diameter': 'via', 'via_drill': 'via hole',
                'diff_pair_gap': 'pair gap', 'diff_pair_width': 'pair track'}
#: ...those of them that are the size of a thing on the board, by the name fix_kicad_drc_settings.board_size_values reads it under
SIZES = {'least track': 'min_track_width', 'track': 'min_track_width', 'least via': 'min_via_diameter', 'via': 'min_via_diameter', 'via hole': 'min_via_drill',
         'least hole': 'min_through_hole_diameter', 'least ring': 'min_via_annular_width'}
#: KiCad's kinds that measure a net along its tracks: the net of one is not the given board's own fault once the route has laid it
ALONG_THE_NET = ('length_out_of_range', 'skew_out_of_range', 'diff_pair_uncoupled_length_too_long', 'too_many_vias')


def _project(board):
    try:
        with open(os.path.splitext(board)[0] + '.kicad_pro', encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def lowered(given, board):
    """[{rule, net_class (None: Board Setup's), from, to}]: what the project of BOARD holds below the project of GIVEN, the
    net classes first; and for a net with a rule of its own nearer to the board's edge (edge_descent) its 'net' beside. A rule
    GIVEN's project leaves out is none it came with. Of a size (SIZES) also `laid`, the least there is on BOARD (None: none), where
    that is more than its project allows: a floor is only ever lowered, and the thing may have been drawn larger since"""
    was, now = _project(given), _project(board)
    mine = {c.get('name'): c for c in ((now.get('net_settings') or {}).get('classes') or ())}
    pairs = [(word, c.get('name'), c.get(key), (mine.get(c.get('name')) or {}).get(key))
             for key, word in CLASS_VALUES.items() for c in (was.get('net_settings') or {}).get('classes') or ()]
    a, b = (((p.get('board') or {}).get('design_settings') or {}).get('rules') or {} for p in (was, now))
    pairs += [(word, None, a.get(key), b.get(key)) for key, word in RULES.items()]
    less = lambda x, y: isinstance(x, (int, float)) and isinstance(y, (int, float)) and y < x - 1e-6        # noqa: E731
    from edge_descent import rules_beside
    edge, came = a.get('min_copper_edge_clearance'), rules_beside(given)
    return _with_the_sizes([{'rule': word, 'net_class': name, 'from': x, 'to': y} for word, name, x, y in pairs if less(x, y)], board) + [
        {'rule': RULES['min_copper_edge_clearance'], 'net_class': None, 'net': n, 'from': edge, 'to': mm}
        for n, mm in sorted(rules_beside(board).items()) if less(came.get(n, edge), mm)]


def _with_the_sizes(rows, board):
    """ROWS of `lowered`, those of a size with their `laid`"""
    if any(r['rule'] in SIZES for r in rows):
        import contextlib
        import io
        from fix_kicad_drc_settings import board_size_values
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            on = board_size_values(parse_kicad_pcb(board))
        for r in rows:
            least = min(on.get(SIZES.get(r['rule'])) or (), default=None)
            if r['rule'] in SIZES and (least is None or least > r['to'] + 1e-6):
                r['laid'] = least and round(least, 6)
    return rows


def finer_words(rows):
    """'clearance 0.1 mm where they ask 0.15 to 0.2, copper to hole 0.2 where 0.25': what the route was held to and what the
    board's rules ask, net classes and Board Setup together, and the nets that alone were held to less. A size is the least there is on the
    board, for whoever has it made reads this; one that is as large as asked for is left out"""
    at = {}
    for r in rows:
        mm = r.get('laid', r['to'])
        if mm is None or mm > r['from'] - 1e-6:
            continue
        lo, hi = at.setdefault(r['rule'].removeprefix('least ') if not r.get('net') else f"{r['net']} to edge", ([], []))
        lo.append(mm)
        hi.append(r['from'])
    span = lambda v: f'{min(v):g}' + f' to {max(v):g}' * (max(v) > min(v) + 1e-6)                    # noqa: E731
    return ', '.join(f"{rule} {span(lo)} {'where' if n else 'mm where they ask'} {span(hi)}" for n, (rule, (lo, hi)) in enumerate(at.items()))


def allows_words(rows):
    """'via 0.25, hole 0.15': the sizes that the board's project still allows and no thing on it has any more; '' where there are none"""
    less = {}
    for r in rows:
        if 'laid' in r:
            word = r['rule'].removeprefix('least ')
            less[word] = min(less.get(word, r['to']), r['to'])
    return ', '.join(f'{word} {mm:g}' for word, mm in less.items())


def _key(v):
    return v['type'], tuple(sorted(i['uuid'] or i['description'] for i in v['items'])), v['description'] if v['type'] in ALONG_THE_NET else ''


def _of_the_route(rows, came):
    """those of ROWS that are not among CAME, the given board's"""
    had = collections.Counter(map(_key, came))
    out = []
    for v in rows:
        if had[_key(v)]:
            had[_key(v)] -= 1
        else:
            out.append(v)
    return out


def closing_grade(board, given):
    """{'by': who says so, 'errors': {kind: how many}, 'worst': {kind: [the rule in mm, the value found farthest from it]}, 'came_with': how
    many errors are GIVEN's own, 'shared': how many of the openings of the mask with an error of GIVEN's own have one of the route's too,
    'unsaid': {kind: how many} of the route's faults that KiCad does not name, 'unread': [the rules of GIVEN's rules
    file that the check does not know], 'refused': [why KiCad loads none of that file's], 'lowered': [..]} for BOARD, routed from GIVEN, under the rules GIVEN came with. `by` None: nobody could say"""
    try:
        from board_check import board_check
        now, was = (board_check(b, given) for b in (board, given))
    except Exception as e:                                   # noqa: BLE001 -- a check that fails is no answer, never the end of a run
        return {'by': None, 'why': f'{type(e).__name__}: {e}', 'errors': {}, 'worst': {}, 'lowered': lowered(given, board)}
    errors, came = ([v for v in r['violations'] if v['severity'] == 'error'] for r in (now, was))
    rows, worst = _of_the_route(errors, came), {}
    for v in rows:
        m = re.search(r'([\d.]+) mm; actual (-?[\d.]+) mm', v['description'])
        if m and (v['type'] not in worst or abs(float(m.group(2)) - float(m.group(1))) > abs(worst[v['type']][1] - worst[v['type']][0])):
            worst[v['type']] = [float(m.group(1)), float(m.group(2))]
    openings = [{v['items'][0]['uuid'] for v in its if v['type'] == 'solder_mask_bridge'} - {''} for its in (rows, _of_the_route(errors, rows))]
    return {'by': 'our own check', 'errors': dict(collections.Counter(v['type'] for v in rows)), 'worst': worst, 'came_with': len(errors) - len(rows),
            'shared': len(openings[0] & openings[1]),
            'unsaid': dict(collections.Counter(v['type'] for v in _of_the_route(now['ours'], was['ours']))), 'unread': now['unread_rules'],
            'refused': now['refused_rules'], 'lowered': lowered(given, board)}


def said(g, held_to="routed finer than the board's rules ask"):
    """[the lines] of a closing_grade: what the route was held to where that is finer than the board's rules -- `held_to`, the caller's
    word for it, says why --, how many errors of each kind it has by those rules, and what is wrong beside them that KiCad does not name"""
    own = f" (and {g['came_with']} the board came with)" if g.get('came_with') else ''
    finer, less = finer_words(g['lowered']), allows_words(g['lowered'])
    out = [f"{held_to}: {finer}" + (f" (its project still allows less: {less})" if less else '')] if finer else []
    if g['by'] is None:
        return out + ['by the rules the board came with: not known, no check gave an answer' + (f" ({g['why']})" if g.get('why') else '')]
    n = sum(g['errors'].values())
    many = f"{n} error{'s' * (n != 1)}"
    # (how far off, where nothing says it yet)
    kinds = ', '.join(f"{k.replace('_', ' ')} {c}"
                      + (f" (at the worst {g['worst'][k][1]:g} of {g['worst'][k][0]:g} mm)" if k in g['worst'] and not finer else '')
                      for k, c in sorted(g['errors'].items(), key=lambda t: (-t[1], t[0])))
    what = (f"finds no error of the route's making{own}" if not n else f'counts {many} for that{own}: {kinds}' if finer else
            f"finds {many} of the route's making{own}: {kinds}")
    out.append(f"by the rules the board came with {g['by']} {what}" + (f"; it does not know the rule(s) {', '.join(g['unread'])}" if g.get('unread') else '')
               + (f"; {g['refused'][0]}" if g.get('refused') else ''))
    if g.get('shared'):
        out.append(f"KiCad may count other bridges of the mask: {g['shared']} opening(s) bared two nets as the board came and have copper of the route in them too, and which"
                   ' of the things in an opening it names goes by its own order')
    if g.get('unsaid'):
        out.append('wrong beside that, though KiCad would not say so: ' + ', '.join(f"{k.replace('_', ' ')} {c}" for k, c in sorted(g['unsaid'].items())))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('board', help='the routed board')
    p.add_argument('--given', required=True, metavar='BOARD', help='the board as it came, its project and its rules file beside it')
    p.add_argument('--json-out', metavar='FILE', help='the grade as JSON')
    args = p.parse_args()
    for path in (args.board, args.given):
        if not os.path.isfile(path):
            p.error(f'no board at {path}')
    g = closing_grade(args.board, args.given)
    for line in said(g):
        print(line[0].upper() + line[1:])
    if args.json_out:
        with open(args.json_out, 'w', encoding='utf-8') as f:
            json.dump(g, f, indent=1)
    return 1 if g['by'] is None or g['errors'] or g['unsaid'] else 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
