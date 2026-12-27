"""#1936: a net is routed at its tuning profile's width on each layer.

KiCad 10's tuning profile stores, per signal layer, the track width that meets
its target impedance there (`layer_entries[].width`, nanometres). The reader
took the delays (#1846) and ignored the widths, so a net of a class that names
a profile was drawn at the class's one `track_width` on every layer.

To KiCad a profile is a rule, between the net classes and the custom rules:
on a layer it has an entry for, its width is the minimum, the width drawn and
the maximum at once, and it is graded where the project's severity for it is
on or where a custom rule of the kind matches the track too
(tests/oracle/constraint_agreement.py asks KiCad itself). `DesignRules`
resolves it there, so every step that asks a width has it.

The board is #1846's fixture (nets P and Q of class TIMED, profile PROF6, class
track width 0.1 mm, Board Setup minimum 0.09 mm) with the tracks taken off and
the profile's widths edited (F.Cu 0.2, B.Cu 0.13, none on In1.Cu).

  1. the reader: a width per layer, none for a layer that stores 0; a
     differential profile sizes only a net in a pair, only where the entry
     stores a width and a gap;
  2. the resolver: what is drawn, and what is graded, with no custom rule,
     with one, and with the severity on; a layer without an entry keeps the
     class width;
  3. route.py with no --track-width draws Q at the profile's F.Cu width and
     says so, counting the nets it routes;
  4. an explicit --track-width sizes the other nets, not one with a profile
     (as a stored --impedance keeps its net's, #521); --power-nets-widths,
     which names the net, wins;
  5. a class that names no profile is drawn at the class width, as before;
  6. --impedance, and a stored impedance declaration, outrank the profile;
  7. so does a `.kicad_dru` rule with a minimum and a maximum of its own; one
     that gives a width alone does not (KiCad then grades the track at the
     profile's width), and the run says so; a rule scoped to another layer
     leaves the profile its own;
  8. a width below Board Setup's minimum, or above a rule's maximum, is drawn
     at that and named;
  9. where KiCad grades the profile, check_drc reports a track off it either
     way, and no neck goes below it.
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import run_utils  # noqa: E402
import test_1846_time_domain_rules as t1846  # noqa: E402

PY = [sys.executable]
FAILS = []
F_W, B_W = 0.2, 0.13          # the widths the edited profile gives F.Cu and B.Cu
LINE = 'Tuning-profile widths:'


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def _widths(proj):
    prof = t1846._profile(proj)
    prof['layer_entries'][0]['width'] = int(F_W * 1e6)
    prof['layer_entries'].append(dict(t1846.BCU, width=int(B_W * 1e6)))
    prof['layer_entries'].append(dict(t1846.BCU, signal_layer='In1.Cu', width=0))


def _edit(*edits):
    def edit(proj):
        _widths(proj)
        for e in edits:
            e(proj)
    return edit


def _f_width(mm):
    return lambda proj: t1846._profile(proj)['layer_entries'][0].update(
        width=int(round(mm * 1e6)))


def _board_min(mm):
    return lambda proj: proj['board']['design_settings']['rules'].update(min_track_width=mm)


def _graded(proj):
    proj['board']['design_settings'].setdefault('rule_severities', {})[
        'tuning_profile_track_geometries'] = 'error'


def _only_q(proj):
    proj['net_settings']['netclass_patterns'] = [{'netclass': 'TIMED', 'pattern': 'Q'}]


def _stored(proj):
    proj['kicad_routing_tools'] = {'net_impedance': {
        'Q': {'ohms': 60.0, 'differential': False}}}


RULE = ('(version 1)\n(rule "W"\n  %s(constraint track_width %s)\n'
        '  (condition "A.hasNetclass(\'TIMED\')"))\n')
WHOLE = '(min 0.3mm) (opt 0.3mm) (max 0.3mm)'


def stage(td, name, edit, dru='', tracks=False):
    """The fixture with its tracks taken off and the project edited."""
    board = t1846.stage(td, name, dru or '(version 1)\n', False, edit)
    with open(board, encoding='utf-8') as fh:
        text = fh.read()
    if not tracks:
        text, n = re.subn(r'\t\(segment\s*\(start.*?\n\t\)\n', '', text, flags=re.S)
        assert n == 2, "BROKEN TEST: the fixture has P's track and Q's"
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return run_utils.evidence(board)


def widths(board, net='Q'):
    """The widths of a net's routed segments, by layer."""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    nid = next(i for i, n in pcb.nets.items() if n.name == net)
    out = {}
    for s in pcb.segments:
        if s.net_id == nid:
            out.setdefault(s.layer, set()).add(round(s.width, 4))
    return out


def route(td, board, tag, extra=(), nets=('Q',)):
    out = os.path.join(td, tag + '.kicad_pcb')
    r = subprocess.run(PY + [os.path.join('py_router', 'route.py'), board, out,
                             '--nets', *nets, '--layers', 'F.Cu'] + list(extra),
                       capture_output=True, text=True, cwd=REPO)
    line = next((ln for ln in r.stdout.splitlines()
                 if ln.startswith('JSON_SUMMARY_MIN:')), None)
    doc = json.loads(line[len('JSON_SUMMARY_MIN:'):]) if line else {}
    assert doc.get('routed') == len(nets), (f"BROKEN TEST: the nets did not route ({tag})\n"
                                            f"{(r.stdout + r.stderr)[-800:]}")
    return run_utils.evidence(out), r.stdout


def rules_of(board):
    """(the board's DesignRules, {net name: id})."""
    from kicad_parser import parse_kicad_pcb
    from design_rules import DesignRules
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(board)
        return DesignRules.from_project(pcb, board), {n.name: i for i, n in pcb.nets.items()}


def reader(td):
    print('1. the reader')
    from tuning_profiles import read_tuning_profiles
    prof = read_tuning_profiles(stage(td, 'rd', _widths))[0]['PROF6']
    got = {l: prof.geometry(l, False) for l in ('F.Cu', 'B.Cu', 'In1.Cu', 'In2.Cu')}
    ok(got == {'F.Cu': (F_W, None), 'B.Cu': (B_W, None), 'In1.Cu': (None, None),
               'In2.Cu': (None, None)} and not prof.differential,
       f"a width for each layer that stores one: {got}")

    def pair(proj):
        _widths(proj)
        p = t1846._profile(proj)
        p['type'] = 1
        p['layer_entries'][0]['diff_pair_gap'] = 150000
    prof = read_tuning_profiles(stage(td, 'rp', pair))[0]['PROF6']
    ok(prof.differential and prof.geometry('F.Cu', True) == (F_W, 0.15)
       and prof.geometry('F.Cu', False) == (None, None)
       and prof.geometry('B.Cu', True) == (None, None),
       "a differential profile sizes a net in a pair, where its entry stores both")


def resolver(td):
    print('2. the resolver')

    def ask(tag, edit, dru=''):
        dr, ids = rules_of(stage(td, tag, edit, dru))
        out = {}
        for l in ('F.Cu', 'B.Cu', 'In1.Cu'):
            c = dr.resolve('track_width', dr.item_for_net(ids['Q'], 'track', l), None, l)
            out[l] = (c.min, c.opt, c.max)
        return out, dr, ids
    got, dr, ids = ask('r0', _widths)
    ok(got == {'F.Cu': (0.09, F_W, None), 'B.Cu': (0.09, B_W, None), 'In1.Cu': (0.09, 0.1, None)},
       f"no custom rule: drawn at the profile, graded at Board Setup's minimum: {got}")
    ok(dr.track_draw_widths(ids['Q'], ['F.Cu', 'B.Cu', 'In1.Cu'])
       == (0.1, {'F.Cu': F_W, 'B.Cu': B_W, 'In1.Cu': 0.1}), 'and the steps draw it so')
    got, _dr, _ids = ask('r1', _edit(_graded))
    ok(got['F.Cu'] == (F_W, F_W, F_W) and got['In1.Cu'] == (0.09, 0.1, None),
       f"with the severity on it is a minimum and a maximum too: {got['F.Cu']}")
    got, _dr, _ids = ask('r2', _widths, RULE % ('', '(min 0.12mm)'))
    ok(got['F.Cu'] == (0.12, F_W, F_W) and got['B.Cu'] == (0.12, B_W, B_W)
       and got['In1.Cu'] == (0.12, 0.1, None),
       f"what a matching custom rule leaves open is graded at the profile's: {got['F.Cu']}")
    got, _dr, _ids = ask('r3', _widths, RULE % ('', '(min 0.15mm)'))
    ok(got['B.Cu'] == (0.15, B_W, 0.15),
       f"a rule's bound that excludes the profile holds: {got['B.Cu']}")


def routed(td):
    print('3-5. routed')
    board = stage(td, 'rt', _widths)
    out, log = route(td, board, 'rt_o')
    ok(widths(out) == {'F.Cu': {F_W}},
       f"with no --track-width Q is drawn at the profile's F.Cu width: {widths(out)}")
    line = next((ln for ln in log.splitlines() if ln.startswith(LINE)), '')
    ok('1 net(s)' in line and 'PROF6: 1' in line,
       f"two nets have the profile, the step routes one and says so: {line!r}")
    board = stage(td, 'tw', _edit(_only_q))
    out, log = route(td, board, 'tw_o', ['--track-width', '0.15'], ('P', 'Q'))
    ok(widths(out) == {'F.Cu': {F_W}} and widths(out, 'P') == {'F.Cu': {0.15}} and LINE in log,
       f"an explicit --track-width sizes the other net alone: Q {widths(out)}, "
       f"P {widths(out, 'P')}")
    out, log = route(td, board, 'pw_o', ['--power-nets', 'Q', '--power-nets-widths', '0.3'])
    ok(widths(out) == {'F.Cu': {0.3}}, f"--power-nets-widths names the net and wins: {widths(out)}")
    board = stage(td, 'np', _edit(t1846._no_profile))
    out, log = route(td, board, 'np_o')
    ok(widths(out) == {'F.Cu': {0.1}} and LINE not in log,
       f"a class that names no profile is drawn at the class width: {widths(out)}")


def precedence(td):
    print('6-7. what outranks the profile')
    out, log = route(td, stage(td, 'pi', _widths), 'pi_o', ['--impedance', '60'])
    w_imp = widths(out)
    ok(len(w_imp['F.Cu']) == 1 and abs(min(w_imp['F.Cu']) - F_W) > 0.01 and LINE not in log,
       f"--impedance outranks the profile: Q at {w_imp}, not {F_W}")
    out, log = route(td, stage(td, 'ps', _edit(_stored)), 'ps_o')
    ok(widths(out) == w_imp and 'Reapplying stored 60 ohm' in log and LINE not in log,
       f"a stored impedance declaration outranks it: Q at {widths(out)}")
    out, log = route(td, stage(td, 'pr', _widths, RULE % ('', WHOLE)), 'pr_o')
    ok(widths(out) == {'F.Cu': {0.3}} and 'F.Cu: .kicad_dru rule "W" sets the width' in log,
       f"so does a .kicad_dru rule with bounds of its own: {widths(out)}")
    out, log = route(td, stage(td, 'po', _widths, RULE % ('', '(opt 0.3mm)')), 'po_o')
    ok(widths(out) == {'F.Cu': {F_W}} and 'asks width 0.3 mm, but KiCad then holds the net to '
       '0.2 mm' in log, f"one that gives a width alone does not, and the run says why: "
                        f"{widths(out)}")
    board = stage(td, 'pl', _widths, RULE % ('(layer "B.Cu")\n  ', WHOLE))
    out, log = route(td, board, 'pl_o')
    dr, ids = rules_of(board)
    got = dr.profile_widths(ids['Q'], ['F.Cu', 'B.Cu', 'In1.Cu'])
    ok(widths(out) == {'F.Cu': {F_W}} and 'B.Cu: .kicad_dru rule "W" sets the width' in log
       and got == {'F.Cu': F_W, 'B.Cu': 0.3},
       f"a rule scoped to B.Cu leaves the profile F.Cu: {got}")


def clamped(td):
    print('8. the bounds')
    out, log = route(td, stage(td, 'cm', _edit(_f_width(0.11), _board_min(0.127))), 'cm_o')
    ok(widths(out) == {'F.Cu': {0.127}} and 'F.Cu: width 0.11 mm is below' in log
       and 'drawn at 0.127 mm' in log,
       f"a profile width under Board Setup's minimum is drawn at the minimum: {widths(out)}")
    out, log = route(td, stage(td, 'cx', _widths, RULE % ('', '(max 0.15mm)')), 'cx_o')
    ok(widths(out) == {'F.Cu': {0.15}} and 'F.Cu: width 0.2 mm is above' in log,
       f"and one over a rule's maximum at the maximum: {widths(out)}")


def graded(td):
    print('9. graded')
    from design_rules import install_design_rules
    from routing_config import GridRouteConfig
    from kicad_parser import parse_kicad_pcb
    for tag, edit, want in (('go', _widths, (0, 0)), ('gg', _edit(_graded), (1, 1))):
        board = stage(td, tag, edit, tracks=True)
        with open(board, encoding='utf-8') as fh:       # P 0.1 mm: too thin; Q 0.25: too wide
            text = fh.read()
        head, tail = text.split('(start 3 6)')
        with open(board, 'w', encoding='utf-8') as fh:
            fh.write(head + '(start 3 6)' + tail.replace('(width 0.1)', '(width 0.25)', 1))
        doc, _text = t1846.grade(board)
        rows = [v for v in doc['items'] if v['type'] == 'track-width']
        got = (sum(v['net1'] == 'P' and v.get('min_width') == F_W for v in rows),
               sum(v['net1'] == 'Q' and v.get('max_width') == F_W for v in rows))
        ok(got == want and len(rows) == sum(want),
           f"severity {'on' if want[0] else 'off'}: check_drc names the track too thin and the "
           f"one too wide {want}: {got}")
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            pcb = parse_kicad_pcb(board)
            config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.1)
            install_design_rules(config, None, pcb)
        q = next(i for i, n in pcb.nets.items() if n.name == 'Q')
        ok(config.neck_floor(q, 'F.Cu', 0.1) == (F_W if want[0] else 0.1),
           f"and a neck to 0.1 mm goes to {config.neck_floor(q, 'F.Cu', 0.1):g} mm")


def main():
    td = tempfile.mkdtemp(prefix='krt1936_')
    try:
        reader(td)
        resolver(td)
        routed(td)
        precedence(td)
        clamped(td)
        graded(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'FAIL: {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
