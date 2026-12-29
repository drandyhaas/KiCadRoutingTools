#!/usr/bin/env python3
"""What a routed board is by the rules the board CAME with, in KiCad's own words.

    python3 py_router/closing_grade.py ROUTED.kicad_pcb --given BOARD.kicad_pcb

A route may write the project of the board it ships down to what it routed: the net classes to its ceiling, a Board
Setup minimum to the narrowest thing it laid. Every check of that board then reads the lowered project, and "0 DRC"
says that the route kept the rules it wrote. So the last word is asked of KiCad (`kicad-cli pcb drc`) on a copy of
the ROUTED board beside the project and the rules file of the GIVEN one, and what KiCad reports there and not on the
given board itself is the route's (`errors`, by KiCad's kinds). Without a KiCad our own check answers under the same
project (`by` says whose answer it is). `lowered` is every rule the ROUTED board's project holds below the GIVEN
one's: which, from what and to what.

`python3 py_router/autoroute.py` ends with these lines; after a chain of steps run by hand or by an agent this
command says them. No verdict on what is not joined: check_connected.py's.
"""
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

import argparse
import collections
import json
import os
import re
import shutil
import sys
import tempfile

#: KiCad's kinds that say nothing of the copper: drawings, texts, the library, parts beside parts
NOT_COPPER = ('silk_over_copper', 'silk_overlap', 'silk_edge_clearance', 'silk_mask_clearance', 'text_height', 'text_thickness',
              'courtyards_overlap', 'malformed_courtyard', 'pth_inside_courtyard', 'npth_inside_courtyard', 'missing_courtyard',
              'duplicate_footprints', 'missing_footprint', 'extra_footprint', 'net_conflict', 'footprint_type_mismatch',
              'lib_footprint_issues', 'lib_footprint_mismatch', 'footprint_symbol_mismatch', 'unresolved_variable', 'assertion_failure')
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


#: KiCad counts so many errors of one kind and no more
COUNTED_TO = (199, 499)
_UUID = re.compile(r'\((?:uuid|tstamp) "?([0-9a-fA-F-]{36})')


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


def _beside(board, given, where):
    """a copy of BOARD in the folder WHERE beside the project and the rules file of GIVEN: its path"""
    to = os.path.join(where, 'board.kicad_pcb')
    shutil.copyfile(board, to)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = os.path.splitext(given)[0] + ext
        if os.path.isfile(src):
            shutil.copyfile(src, to[:-len('.kicad_pcb')] + ext)
    return to


def _kicad_errors(board, given, cli):
    """KiCad's errors on BOARD under GIVEN's project, but for those of kinds that say nothing of the copper: its report's
    rows, or None where it gave no answer"""
    from kicad_oracle import ORACLE_DRC_TIMEOUT, _refilled_drc, version_read
    with tempfile.TemporaryDirectory(prefix='closing_') as d:
        staged, pro = _beside(board, given, d), os.path.join(d, 'board.kicad_pro')
        proj = _project(staged)
        sev = proj.setdefault('board', {}).setdefault('design_settings', {}).setdefault('rule_severities', {})
        sev.update({k: 'ignore' for k in NOT_COPPER})      # (the drawings' checks take most of the time)
        proj.setdefault('meta', {'filename': 'board.kicad_pro', 'version': 1})
        with open(pro, 'w', encoding='utf-8') as f:
            json.dump(proj, f)
        out = os.path.join(d, 'report.json')
        try:
            if _refilled_drc(cli, staged, out, ORACLE_DRC_TIMEOUT, every_track=True).returncode not in (0, 5):
                return None
            with open(out, encoding='utf-8') as f:
                report = json.load(f)
            version_read(cli, report)
            return [v for v in report.get('violations') or () if v.get('severity') == 'error' and v.get('type') not in NOT_COPPER]
        except Exception:                                    # noqa: BLE001 -- a check that fails is no answer, never the end of a run
            return None


def _key(v):
    return v.get('type'), tuple(sorted(i.get('uuid') or i.get('description', '') for i in v.get('items') or ()))


def _full(rows):
    """the kinds KiCad stopped counting in ROWS"""
    return {k for k, n in collections.Counter(v.get('type') for v in rows).items() if n in COUNTED_TO}


def _moved(given, board):
    """the uuids of every part, and of all it holds, that stands elsewhere on BOARD than on GIVEN"""
    from kicad_parser import footprint_at_match, iter_footprint_blocks
    at = []
    for path in (given, board):
        with open(path, encoding='utf-8') as f:
            text = f.read()
        at.append({u: pose and tuple(round(float(x or 0), 4) for x in pose.groups()[:3])
                   for _s, _e, fp, _ref, _key_ in iter_footprint_blocks(text) for pose in [footprint_at_match(fp)] for u in _UUID.findall(fp)})
    return {u for u, pose in at[1].items() if at[0].get(u) != pose}


def _by_kicad(board, given, cli):
    """([KiCad's errors on BOARD, routed from GIVEN, that are not GIVEN's own], the kinds it stopped counting, how many are
    GIVEN's own), or None"""
    rows = _kicad_errors(board, given, cli)
    if rows is None:
        return None
    with open(given, encoding='utf-8') as f:
        came = set(_UUID.findall(f.read()))

    def between_given(v):
        return all((i.get('uuid') or '') in came for i in v.get('items') or ())
    if not any(map(between_given, rows)):
        return rows, _full(rows), 0
    # (between things the board came with: its own where KiCad reports it on the given board too. Where KiCad stopped counting there --
    # and then it gives the pair the next kind's name --, where nothing of it has moved, nor is a pour, which the run's tracks cut)
    given_rows = _kicad_errors(given, given, cli) or ()
    had, uncounted, out = collections.Counter(map(_key, given_rows)), _full(given_rows), []
    moved = _moved(given, board) if uncounted else ()
    for v in rows:
        if had[_key(v)] > 0:
            had[_key(v)] -= 1
        elif not (uncounted and between_given(v) and not any(i.get('uuid') in moved or i.get('description', '').startswith('Zone')
                                                             for i in v['items'])):
            out.append(v)
    return out, _full(rows), len(rows) - len(out)


def _by_our_check(board, given):
    """check_drc's report on BOARD under GIVEN's project, GIVEN as its baseline, or None"""
    import subprocess
    with tempfile.TemporaryDirectory(prefix='closing_') as d:
        staged, out = _beside(board, given, d), os.path.join(d, 'report.json')
        subprocess.run([sys.executable, '-X', 'utf8', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'check_drc.py'), staged, '--quiet',
                        '--json', out, '--baseline', given], capture_output=True, text=True)
        try:
            with open(out, encoding='utf-8') as f:
                return [v for v in json.load(f).get('items') or () if not v.get('accepted')]
        except (OSError, ValueError):
            return None


def closing_grade(board, given):
    """{'by': who says so ('KiCad 10.0.6', 'our own check (no KiCad here to ask)'), 'errors': {kind: how many}, 'or_more': [the kinds
    KiCad stopped counting, the board's own errors among them], 'worst': {kind: [the rule in mm, the least found]}, 'came_with': how many KiCad finds that are GIVEN's
    own, 'lowered': [..]} for BOARD, routed from GIVEN, under the rules GIVEN came with. `by` None: nobody could say"""
    from kicad_oracle import find_kicad_cli, kicad_cli_version
    cli, by, errors, worst, full, own = find_kicad_cli(warn=False), None, collections.Counter(), {}, (), 0
    got = _by_kicad(board, given, cli) if cli else None
    if got is not None:
        rows, full, own = got
        by = f"KiCad {kicad_cli_version(cli) or ''}".rstrip()
        for v in rows:
            errors[v['type']] += 1
            m = re.search(r'([\d.]+) mm; actual (-?[\d.]+) mm', v.get('description') or '')
            if m and (v['type'] not in worst or float(m.group(2)) - float(m.group(1)) < worst[v['type']][1] - worst[v['type']][0]):
                worst[v['type']] = [float(m.group(1)), float(m.group(2))]
    else:
        rows = _by_our_check(board, given)
        if rows is not None:
            by = 'our own check (' + ('KiCad gave no answer' if cli else 'no KiCad here to ask') + ')'
            errors.update(v.get('type') or '?' for v in rows)
    return {'by': by, 'errors': dict(errors), 'or_more': sorted(full), 'worst': worst, 'came_with': own,
            'lowered': lowered(given, board)}


def said(g, held_to="routed finer than the board's rules ask"):
    """[the lines] of a closing_grade, two at most: what the route was held to where that is finer than the board's rules -- `held_to`,
    the caller's word for it, says why --, and how many errors of each kind KiCad counts for it by those rules"""
    own, more = f" (and {g['came_with']} the board came with)" if g.get('came_with') else '', g.get('or_more') or ()
    finer, less, unseen = finer_words(g['lowered']), allows_words(g['lowered']), [k for k in more if k not in g['errors']]
    out = [f"{held_to}: {finer}" + (f" (its project still allows less: {less})" if less else '')] if finer else []
    if g['by'] is None:
        return out + ['by the rules the board came with: not known, no check gave an answer']
    n = sum(g['errors'].values())
    many = f"{n} error{'s' * (n != 1)}{' or more' if set(more) - set(unseen) else ''}"
    # (how far off, where nothing says it yet)
    kinds = ', '.join(f"{k.replace('_', ' ')} {c}{' or more' if k in more else ''}"
                      + (f" (at the worst {g['worst'][k][1]:g} of {g['worst'][k][0]:g} mm)" if k in g['worst'] and not finer else '')
                      for k, c in sorted(g['errors'].items(), key=lambda t: (-t[1], t[0])))
    what = (f"finds no error of the route's making{own}" if not n else f'counts {many} for that{own}: {kinds}' if finer else
            f"finds {many} of the route's making{own}: {kinds}")
    return out + [f"by the rules the board came with {g['by']} {what}"
                  + (f"; it stopped counting {', '.join(k.replace('_', ' ') for k in unseen)} at those the board came with" if unseen else '')]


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
    return 1 if g['by'] is None or g['errors'] else 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
