"""#1936 part 2: a differential pair is coupled at its tuning profile's width
and gap on each layer.

A KiCad 10 differential tuning profile (`type` 1) stores, per signal layer,
the member width and the P/N gap of a pair at its target impedance
(`layer_entries[].width` / `.diff_pair_gap`, nanometres). route_diff drew such
a pair at its net class's one `diff_pair_width` / `diff_pair_gap` on every
layer.

The board is cap_chain's two pairs (DPA_*, DPB_*; SMD pads on F.Cu, the
connector's through-hole pads on every layer) in class DP (0.25 mm pair width
and gap, 0.2 mm clearance) that names the differential profile D90, in a
project as KiCad 10 writes one. Every routed board is DRC clean at its
clearance with every pair net joined; and where a KiCad 10 is installed it
grades each one with its own severity for profiles switched on: no track off
its width, no pair off its gap.

  1. `pair_geometry.layer_geometry` gives a pair its (width, gap) per layer:
     the profile's on the layers it stores both for, the class's on another;
     none for a single-ended profile or a pair without one;
  2. route_diff.py on F.Cu alone: every leg is the profile's F.Cu width at the
     profile's F.Cu pitch, connectors included, and the run says which profile;
  3. F.Cu priced up so the pairs run on B.Cu: on each layer all the copper,
     connectors included, is at that layer's width, the coupled run at its
     pitch;
  4. a profile gap under the class clearance is built at the clearance where
     KiCad grades P against N there, and named; at the profile's gap where the
     class's own pair gap is under its clearance, for then KiCad takes the
     profile's gap for that clearance (tests/oracle/constraint_agreement.py);
  5. an explicit --track-width / --diff-pair-gap sizes the other pairs, not
     one with a profile (as a stored --impedance keeps its pair's, #521);
  6. two pairs of two profiles in one call are each built at their own, and so
     is each of two pairs a layer-scoped `.kicad_dru` rule sizes differently;
  7. no profile: nothing printed, the class geometry, as before;
  8. --impedance outranks the profile, and so does a stored impedance
     declaration;
  9. a `.kicad_dru` rule with a minimum and a maximum of its own sets the
     width, or the gap, and the run names it; one that gives a size alone does
     not (KiCad then holds the pair to the profile's);
 10. the profile's width is clamped into Board Setup's minimum track and its
     gap into a rule's minimum, each named;
 11. a profile's pair narrowed to fit (#1742) is routed, with the narrowed
     copper at the profile's gap;
 12. the P/N via offset reads each layer's own gap: at the offset
     `_pair_via_offset` gives, every layer's tracks at their own half-pitch
     clear the partner's via, for a pair narrowed by `narrowed_pair_config`
     and for a profile's gaps under the class gap. With the default
     --routing-clearance-margin 1.0 and a gap no narrower than the P/N
     clearance the via-to-via distance already covers it, so the offset is
     what it was;
 13. a pair taken up again in a run is routed on its own settings and maps
     (`pair_geometry.pair_frame`), and what it lays is stamped on the maps the
     whole run shares at the run's track width, not the pair's;
 14. a leg laid alone beside its partner keeps the pair's gap on that layer
     too: it goes round what stands in the way on the far side rather than
     nearer than the gap, and one a grid step off is laid at the gap itself.
     From the partner's pad it keeps the clearance, whatever the parts' pitch.
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'oracle'))
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import run_utils  # noqa: E402
import constraint_agreement as agree  # noqa: E402
from test_diff_dru_layer_widths import _coupled_pitches  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
BOARD = os.path.join(REPO, 'kicad_files', 'cap_chain.kicad_pcb')
NETS = ['DPA_*', 'DPB_*']
LINE = 'Tuning-profile pair geometry:'
CLR = 0.2
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def entry(layer, width, gap):
    return {"signal_layer": layer, "top_reference_layer": "",
            "bottom_reference_layer": "", "delay": 6000000,
            "diff_pair_gap": int(round(gap * 1e6)), "width": int(round(width * 1e6))}


def profile(name, entries, kind=1):
    return dict(agree._profile(name, {}, kind == 1), layer_entries=entries)


def project(entries, kind=1, pattern='DP*', cls_gap=0.25, more=()):
    """`more`: (net pattern, class name, its profile or None) of further classes."""
    size = {"clearance": CLR, "track_width": 0.25, "diff_pair_gap": 0.25,
            "diff_pair_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3}
    default = dict(agree.DEFAULT_CLASS, tuning_profile="", **size)
    named = dict(default, priority=0)
    return {
        "board": {"design_settings": {
            "rules": {"min_clearance": 0.0, "min_track_width": 0.0},
            "rule_severities": {"tuning_profile_track_geometries": "error"}}},
        "meta": {"filename": "cc.kicad_pro", "version": 3},
        "net_settings": {
            "classes": [default, dict(named, name="DP", tuning_profile="D90",
                                      diff_pair_gap=cls_gap)]
            + [dict(named, name=c, priority=k, tuning_profile=p["profile_name"] if p else "")
               for k, (_n, c, p) in enumerate(more, 1)],
            "meta": {"version": 5},
            "netclass_patterns": [{"netclass": "DP", "pattern": pattern}]
            + [{"netclass": c, "pattern": n} for n, c, _p in more]},
        "tuning_profiles": {"meta": {"version": 0}, "tuning_profiles_impedance_geometric":
                            [profile("D90", entries, kind)] + [p for _n, _c, p in more if p]}}


def stage(td, tag, proj, dru=None, src=None):
    sub = os.path.join(td, tag)
    os.makedirs(sub)
    board = os.path.join(sub, 'cc.kicad_pcb')
    shutil.copy(run_utils.evidence(src or BOARD), board)
    if dru:
        with open(os.path.join(sub, 'cc.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write(dru)
    for stem in ('cc', 'o'):
        with open(os.path.join(sub, stem + '.kicad_pro'), 'w', encoding='utf-8') as fh:
            json.dump(proj, fh)
    return run_utils.evidence(board), os.path.join(sub, 'o.kicad_pcb')


def graded(out):
    """(parsed board, clearance violations past the writer's rounding, open
    pair nets) of a routed board."""
    from kicad_parser import parse_kicad_pcb
    from check_drc import run_drc
    from check_connected import run_connectivity_check
    from kicad_writer import EDGE_ROUNDING_MM
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(run_utils.evidence(out))
        drc = run_drc(out, clearance=CLR, quiet=True, print_summary=False,
                      check_sizes=False, clearance_margin=0.0)
        conn = run_connectivity_check(out, net_patterns=NETS, quiet=True)
    assert any(s.net_id for s in pcb.segments), 'BROKEN TEST: nothing was routed'
    return pcb, [v for v in drc if v.get('overlap_mm', 1.0) > EDGE_ROUNDING_MM], conn


_KICAD = []


def kicad_rows(out):
    """What KiCad's own DRC says of widths, pair gaps and clearances, [] where
    no KiCad 10 is installed (said once)."""
    if not _KICAD:
        path = agree.find_kicad_cli()
        said = subprocess.run([path, 'version'], capture_output=True,
                              text=True).stdout.strip() if path else ''
        _KICAD.append(path if said.split('.')[0].isdigit()
                      and int(said.split('.')[0]) >= 10 else None)
        if _KICAD[0] is None:
            print('  (no KiCad 10 here: its own grade of the boards is left out)')
    if _KICAD[0] is None:
        return []
    kinds = ('track_width', 'diff_pair_gap_out_of_range', 'clearance')
    return sorted({v for v in agree.kicad_violations(_KICAD[0], out) if v[0] in kinds})


def cli(td, tag, proj, extra=(), dru=None, src=None):
    board, out = stage(td, tag, proj, dru, src)
    # (at the price of a via these pairs were laid out for: at a dearer one they stay on F.Cu)
    r = subprocess.run(PY + [os.path.join('py_router', 'route_diff.py'), board, out,
                             '--nets'] + NETS + ['--via-cost', '75'] + list(extra),
                       capture_output=True, text=True, encoding='utf-8',
                       errors='replace', cwd=REPO)
    assert r.returncode == 0 and 'Traceback' not in r.stderr, (
        f"BROKEN TEST: route_diff.py did not run ({tag})\n{(r.stdout + r.stderr)[-1200:]}")
    return (r.stdout,) + graded(out)


def own_grade(td, tag):
    rows = kicad_rows(os.path.join(td, tag, 'o.kicad_pcb'))
    ok(not rows, f"{tag}: and KiCad's own DRC finds no track or pair off its profile: {rows[:3]}")


def widths(pcb, layer=None):
    return sorted({round(s.width, 4) for s in pcb.segments
                   if s.net_id and (layer is None or s.layer == layer)})


def clean(tag, drc, conn):
    ok(not drc and not conn, f"{tag}: DRC clean at {CLR} and every pair net joined "
                             f"({len(drc)} violation(s), {len(conn)} open)")


def reader(td):
    print('1. the geometry')
    from kicad_parser import parse_kicad_pcb
    from design_rules import DesignRules
    from net_queries import find_differential_pairs
    from pair_geometry import layer_geometry

    def ask(tag, proj, name='DPA', ends=('F.Cu',)):
        board, _out = stage(td, tag, proj)
        with contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()):
            pcb = parse_kicad_pcb(board)
            rules = DesignRules.from_project(pcb, board)
            pair = find_differential_pairs(pcb, ['DP*'])[name]
        return layer_geometry(rules, name, pair, ['F.Cu', 'B.Cu'], ['F.Cu', 'B.Cu'], ends,
                              0.25, True, lambda _l, asked: asked or 0.25)
    one = [entry('F.Cu', 0.15, 0.3), entry('B.Cu', 0.1, 0)]
    geom, prof = ask('rd', project(one))
    ok(prof == 'D90' and geom.layers == (('F.Cu', 0.15, 0.3), ('B.Cu', 0.25, 0.25))
       and (geom.width, geom.gap) == (0.15, 0.3),
       f"the profile's where it stores both, the class's elsewhere, its ends as their "
       f"layer: {geom}")
    ok(ask('rd_se', project([entry('F.Cu', 0.15, 0.3)], kind=0))[0].layers[0]
       == ('F.Cu', 0.15, 0.25), 'a single-ended profile gives the members its width, no gap')
    ok(ask('rd_no', project(one, pattern='DPA_*'), 'DPB') == (None, None),
       'a pair of a class without one has no layers of its own')


def routed(td):
    two = [entry('F.Cu', 0.15, 0.3), entry('B.Cu', 0.2, 0.35)]
    both = ['--layers', 'F.Cu', 'B.Cu', '--layer-costs', '20', '1']

    print('2. F.Cu alone')
    log, pcb, drc, conn = cli(td, 'f', project(two), ['--layers', 'F.Cu'])
    ok(LINE in log and "2 pair(s) of profile 'D90'" in log and 'F.Cu=0.15mm/gap 0.3mm' in log,
       'the run says which profile gave the geometry')
    ok(widths(pcb) == [0.15], f"every leg is the profile's F.Cu width: {widths(pcb)}")
    pitches = _coupled_pitches(pcb, 0.15)
    ok(pitches and min(pitches) > 0.45 - 1e-3 and pitches.count(0.45) > len(pitches) / 2,
       f"coupled at the profile's F.Cu pitch 0.15 + 0.3: {sorted(set(pitches))}")
    clean('F.Cu alone', drc, conn)
    own_grade(td, 'f')

    print('3. each layer its own')
    log, pcb, drc, conn = cli(td, 'fb', project(two), both)
    ok('F.Cu=0.15mm/gap 0.3mm, B.Cu=0.2mm/gap 0.35mm' in log, 'the run names both layers')
    ok(widths(pcb, 'F.Cu') == [0.15] and widths(pcb, 'B.Cu') == [0.2],
       f"all copper at its layer's width, connectors too: {widths(pcb, 'F.Cu')}, "
       f"{widths(pcb, 'B.Cu')}")
    pb, pf = _coupled_pitches(pcb, 0.2), _coupled_pitches(pcb, 0.15)
    # (the short legs either side of a via sit off the pitch)
    ok(pb and min(pb) > 0.5
       and sum(abs(p - 0.55) <= 0.002 for p in pb) > len(pb) / 2,
       f"the B.Cu run at its pitch 0.2 + 0.35: {sorted(pb)}")
    ok(pf and 0.45 in pf, f"the F.Cu run at its pitch 0.15 + 0.3: {sorted(set(pf))}")
    clean('each layer', drc, conn)
    own_grade(td, 'fb')

    print('4. a gap under the class clearance')
    near = [entry('F.Cu', 0.15, 0.15)]
    log, pcb, drc, conn = cli(td, 'gap', project(near), ['--layers', 'F.Cu'])
    ok('F.Cu=0.15mm/gap 0.2mm' in log
       and "profile 'D90' F.Cu: gap 0.15 mm is below the clearance KiCad grades P against N "
           "at, built at 0.2 mm" in log, 'the gap is raised to the clearance and named')
    pitches = _coupled_pitches(pcb, 0.15)
    ok(pitches and min(pitches) > 0.35 - 1e-3, f"built at 0.15 + 0.2: {sorted(set(pitches))}")
    clean('raised gap', drc, conn)
    log, pcb, drc, conn = cli(td, 'gapc', project(near, cls_gap=0.18), ['--layers', 'F.Cu'])
    pitches = _coupled_pitches(pcb, 0.15)
    ok('F.Cu=0.15mm/gap 0.15mm' in log and pitches and min(pitches) > 0.3 - 1e-3
       and pitches.count(0.3) > len(pitches) / 2,
       f"a class whose own pair gap is under its clearance: built at 0.15 + 0.15: "
       f"{sorted(set(pitches))}")
    clean('the class allows it', drc, conn)
    own_grade(td, 'gapc')

    print('5. explicit sizes are the other pairs\'')
    log, pcb, drc, conn = cli(td, 'tw', project(two, pattern='DPA_*'), [
        '--layers', 'F.Cu', '--track-width', '0.22', '--diff-pair-gap', '0.4'])
    got = by_pair(pcb)
    ok("1 pair(s) of profile 'D90' (DPA)" in log and got == {'DPA': [0.15], 'DPB': [0.22]},
       f"DPA at its profile, DPB at the call's width: {got}")
    ok(0.45 in _coupled_pitches(pcb, 0.15) and 0.62 in _coupled_pitches(pcb, 0.22),
       'and each at its gap')
    clean('explicit', drc, conn)
    own_grade(td, 'tw')

    print('6. two geometries in one call')
    other = profile('D100', [entry('F.Cu', 0.12, 0.25), entry('B.Cu', 0.16, 0.3)])
    log, pcb, drc, conn = cli(td, 'pp', project(
        two, pattern='DPA_*', more=[('DPB_*', 'DP2', other)]), both)
    got = {l: by_pair(pcb, l) for l in ('F.Cu', 'B.Cu')}
    ok("of profile 'D90' (DPA)" in log and "of profile 'D100' (DPB)" in log
       and got == {'F.Cu': {'DPA': [0.15], 'DPB': [0.12]},
                   'B.Cu': {'DPA': [0.2], 'DPB': [0.16]}},
       f"each pair at its own profile's widths: {got}")
    ok(all(p in _coupled_pitches(pcb, w) for w, p in ((0.15, 0.45), (0.12, 0.37))),
       'and at its own pitch')
    clean('two profiles', drc, conn)
    own_grade(td, 'pp')
    rule = ('(version 1)\n(rule "in" (layer "B.Cu") (constraint track_width (min 0.18mm) '
            '(opt 0.18mm) (max 0.18mm))\n  (condition "A.hasNetclass(\'DP\')"))\n')
    plain = project(two, pattern='DPA_*')
    plain['net_settings']['classes'][1]['tuning_profile'] = ''
    log, pcb, drc, conn = cli(td, 'rl', plain, both, dru=rule)
    got = {l: by_pair(pcb, l) for l in ('F.Cu', 'B.Cu')}
    ok('Design-rule layer widths of 1 pair(s) (DPA)' in log
       and got == {'F.Cu': {'DPA': [0.25], 'DPB': [0.25]},
                   'B.Cu': {'DPA': [0.18], 'DPB': [0.25]}},
       f"a layer rule that sizes one of the two pairs is drawn: {got}")
    clean('layer rule', drc, conn)
    own_grade(td, 'rl')

    print('7. no profile')
    proj = project(two)
    proj['net_settings']['classes'][1]['tuning_profile'] = ''
    log, pcb, drc, conn = cli(td, 'none', proj, ['--layers', 'F.Cu'])
    ok('uning-profile' not in log and widths(pcb) == [0.25],
       f"the class geometry and no line: {widths(pcb)}")
    clean('no profile', drc, conn)


def by_pair(pcb, layer=None):
    """{pair: the widths of its tracks}."""
    out = {}
    for s in pcb.segments:
        if s.net_id and (layer is None or s.layer == layer):
            out.setdefault(pcb.nets[s.net_id].name[:-2], set()).add(round(s.width, 4))
    return {k: sorted(v) for k, v in sorted(out.items())}


RULE = ('(version 1)\n(rule "W"\n  (constraint %s)\n'
        '  (condition "A.hasNetclass(\'DP\')"))\n')


def with_stackup(td):
    """cap_chain with a 2-layer stackup, which a stored impedance needs."""
    import test_1747_narrowed_pair_gap as t47
    with open(run_utils.evidence(BOARD), encoding='utf-8') as fh:
        text = fh.read()
    i = text.index('\n', text.index('(setup')) + 1
    path = os.path.join(td, 'stackup.kicad_pcb')
    with open(path, 'w', encoding='utf-8', newline='') as fh:
        fh.write(text[:i] + t47.STACKUP + text[i:])
    return run_utils.evidence(path)


def precedence(td):
    two = [entry('F.Cu', 0.15, 0.3), entry('B.Cu', 0.2, 0.35)]

    print('8. --impedance and a stored declaration')

    def ungraded():
        """KiCad's own default: it draws a pair at its profile and grades nothing by it."""
        proj = project(two)
        proj['board']['design_settings']['rule_severities'] = {}
        return proj
    imp, src = ['--layers', 'F.Cu', '--impedance', '90'], with_stackup(td)
    log, pcb, drc, conn = cli(td, 'imp', ungraded(), imp, src=src)
    solved = widths(pcb)
    ok(LINE not in log and 0.15 not in solved, f"--impedance outranks the profile: {solved}")
    clean('--impedance', drc, conn)
    log, pcb, drc, conn = cli(td, 'impg', project(two), imp, src=src)
    ok('Impedance widths held by' in log and widths(pcb) == [0.15],
       f"but where KiCad grades the profile it holds the width, as a rule does: {widths(pcb)}")
    clean('--impedance, graded', drc, conn)
    proj = ungraded()
    proj['kicad_routing_tools'] = {'net_impedance': {
        n: {'ohms': 90.0, 'differential': True, 'pair_gap': 0.25}
        for n in ('DPA_P', 'DPA_N', 'DPB_P', 'DPB_N')}}
    log, pcb, drc, conn = cli(td, 'sto', proj, ['--layers', 'F.Cu'], src=src)
    ok(LINE not in log and 'Reapplying stored 90 ohm differential' in log
       and 0.15 not in widths(pcb),
       f"a stored impedance declaration outranks it: {widths(pcb)}")
    clean('stored', drc, conn)

    print('9. a .kicad_dru rule')
    whole = 'track_width (min 0.2mm) (opt 0.2mm) (max 0.2mm)'
    log, pcb, drc, conn = cli(td, 'rw', project(two), ['--layers', 'F.Cu'], dru=RULE % whole)
    pitches = _coupled_pitches(pcb, 0.2)
    ok(widths(pcb) == [0.2] and 'F.Cu: .kicad_dru rule "W" sets the width' in log
       and 'F.Cu=0.2mm/gap 0.3mm' in log,
       f"a rule with bounds of its own sets the width: {widths(pcb)}")
    ok(pitches and min(pitches) > 0.5 - 1e-3 and pitches.count(0.5) > len(pitches) / 2,
       f"and the profile still gives the gap, 0.2 + 0.3: {sorted(set(pitches))}")
    clean('width rule', drc, conn)
    own_grade(td, 'rw')
    log, pcb, drc, conn = cli(td, 'rg', project(two), ['--layers', 'F.Cu'],
                              dru=RULE % 'diff_pair_gap (min 0.4mm) (opt 0.4mm) (max 0.4mm)')
    pitches = _coupled_pitches(pcb, 0.15)
    ok(widths(pcb) == [0.15] and 'F.Cu: .kicad_dru rule "W" sets the gap' in log
       and pitches and min(pitches) > 0.55 - 1e-3
       and pitches.count(0.55) > len(pitches) / 2,
       f"a diff_pair_gap rule sets the gap, 0.15 + 0.4: {sorted(set(pitches))}")
    clean('gap rule', drc, conn)
    own_grade(td, 'rg')
    log, pcb, drc, conn = cli(td, 'ro', project(two), ['--layers', 'F.Cu'],
                              dru=RULE % 'track_width (opt 0.2mm)')
    ok(widths(pcb) == [0.15] and 'asks width 0.2 mm, but KiCad then holds the net to 0.15 mm'
       in log, f"a rule that gives a width alone does not: {widths(pcb)}")
    clean('width alone', drc, conn)
    own_grade(td, 'ro')

    print('10. the bounds')
    proj = project(two)
    proj['board']['design_settings']['rules']['min_track_width'] = 0.2
    log, pcb, drc, conn = cli(td, 'cm', proj, ['--layers', 'F.Cu'])
    ok(widths(pcb) == [0.2] and "F.Cu: width 0.15 mm is below" in log
       and 'drawn at 0.2 mm' in log,
       f"a profile width under Board Setup's minimum track is drawn at the "
       f"minimum: {widths(pcb)}")
    clean('minimum track', drc, conn)
    log, pcb, drc, conn = cli(td, 'cg', project(two), ['--layers', 'F.Cu'],
                              dru=RULE % 'diff_pair_gap (min 0.35mm)')
    pitches = _coupled_pitches(pcb, 0.15)
    ok("F.Cu: gap 0.3 mm is below" in log and pitches
       and min(pitches) > 0.5 - 1e-3 and pitches.count(0.5) > len(pitches) / 2,
       f"a profile gap under a rule's minimum is built at the minimum, "
       f"0.15 + 0.35: {sorted(set(pitches))}")
    clean('minimum gap', drc, conn)


def narrowed(td):
    print("11. a profile's pair narrowed to fit")
    import math
    import test_1747_narrowed_pair_gap as t47
    sub = os.path.join(td, 'gate')
    os.makedirs(sub)
    src = t47._board(sub)
    proj = project([entry('F.Cu', 0.4, 0.17), entry('B.Cu', 0.4, 0.17)])
    for c in proj['net_settings']['classes']:
        c['clearance'] = t47.CLR
    # (where KiCad grades the profile the pair may not be narrowed at all)
    proj['board']['design_settings']['rule_severities'] = {}
    for stem in ('cc', 'o'):
        with open(os.path.join(sub, stem + '.kicad_pro'), 'w', encoding='utf-8') as fh:
            json.dump(proj, fh)
    out = os.path.join(sub, 'o.kicad_pcb')
    r = subprocess.run(PY + [os.path.join('py_router', 'route_diff.py'), src, out,
                             '--nets', 'DPA_*', '--via-size', '0.6', '--via-drill', '0.3',
                             '--layers', 'F.Cu', 'B.Cu'],
                       capture_output=True, text=True, encoding='utf-8',
                       errors='replace', cwd=REPO)
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    assert line, f"BROKEN TEST: route_diff.py did not run\n{(r.stdout + r.stderr)[-1200:]}"
    doc = json.loads(line.split(': ', 1)[1])
    rep = next((p for p in doc['pair_reports'] if p['pair'] == 'DPA'), {})
    nar = rep.get('narrowed_to_mm')
    assert doc['routed_diff_pairs'] == ['DPA'] and nar and nar < 0.4 - 1e-6, (
        f"BROKEN TEST: the pair did not route narrowed: {rep}")
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(run_utils.evidence(out))
    names = {n.net_id: n.name for n in pcb.nets.values()}
    segs = {'DPA_P': [], 'DPA_N': []}
    for g in pcb.segments:
        if names.get(g.net_id) in segs:
            segs[names[g.net_id]].append(g)
    gaps = []
    for a in segs['DPA_P']:
        if abs(a.width - nar) < 1e-4 and \
                math.hypot(a.end_x - a.start_x, a.end_y - a.start_y) > 0.3:
            eg = t47._edge_gap(a, [b for b in segs['DPA_N'] if b.layer == a.layer])
            if eg is not None and eg < 0.3:
                gaps.append(round(eg, 3))
    ok(gaps and all(abs(g - 0.17) < 0.005 for g in gaps),
       f"narrowed to {nar:g}, the narrowed copper sits at the profile's gap "
       f"0.17, not the class's 0.25: {sorted(gaps)}")


def via_offset(td):
    print('12. the P/N via offset')
    from routing_config import GridRouteConfig
    from diff_pair_loop import narrowed_pair_config
    from diff_pair_routing import _pair_via_offset, layer_pair_spacing

    def base(margin, **kw):
        return GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.25, clearance=0.15,
                               via_size=0.6, via_drill=0.3, grid_step=0.05,
                               diff_pair_gap=0.25, routing_clearance_margin=margin, **kw)

    def short(cfg):
        """The furthest any layer's track, at its own half-pitch, sits inside
        the partner via's clearance when the vias are at the offset."""
        off = _pair_via_offset(cfg, (cfg.track_width + cfg.diff_pair_gap) / 2)
        sp = layer_pair_spacing(cfg)
        return max((cfg.clearance + cfg.get_track_width(l) / 2 + cfg.via_size / 2)
                   * cfg.routing_clearance_margin - (off + sp(l)) for l in cfg.layers)

    wide = base(1.3, layer_widths={'F.Cu': 0.41, 'B.Cu': 0.3})
    nc = narrowed_pair_config(wide, 0.2, {'F.Cu': 0.16})
    ok(nc.pair_layer_gaps == {'F.Cu': 0.16} and short(nc) <= 1e-9,
       f"a pair narrowed to 0.2 at gap 0.16: its tracks clear the partner's "
       f"via at the offset (short by {max(short(nc), 0):.4f})")
    prof = base(1.3, layer_widths={'F.Cu': 0.15, 'B.Cu': 0.2},
                pair_layer_gaps={'F.Cu': 0.16, 'B.Cu': 0.2})
    ok(short(prof) <= 1e-9,
       f"a profile's gaps under the class gap: the same "
       f"(short by {max(short(prof), 0):.4f})")
    kept = narrowed_pair_config(prof, 0.15, {'B.Cu': 0.18})
    ok(kept.pair_layer_gaps == {'F.Cu': 0.16, 'B.Cu': 0.18},
       f"a layer a narrowing does not re-solve keeps its gap: {kept.pair_layer_gaps}")
    # inert at the default margin while a gap is no narrower than the clearance
    plain = narrowed_pair_config(base(1.0, layer_widths={'F.Cu': 0.41, 'B.Cu': 0.3}),
                                 0.2, {'F.Cu': 0.16})
    sp0 = (plain.track_width + plain.diff_pair_gap) / 2
    from dataclasses import replace
    ok(abs(_pair_via_offset(plain, sp0)
           - _pair_via_offset(replace(plain, pair_layer_gaps={}), sp0)) < 1e-9
       and short(plain) <= 1e-9,
       f"at margin 1.0 the via-to-via distance already covers it: the offset "
       f"is {_pair_via_offset(plain, sp0):g} with the layer's gap or without")


def taken_up_again():
    print('13. a pair taken up again')
    from types import SimpleNamespace
    from pair_geometry import PairGeometry, pair_frame
    from routing_config import GridRouteConfig
    config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.3, diff_pair_gap=0.2,
                             clearance=0.1, grid_step=0.05, reserve_layer_widths=True)
    geom = PairGeometry(0.15, 0.3, (('F.Cu', 0.15, 0.3), ('B.Cu', 0.2, 0.35)))
    state = SimpleNamespace(
        config=config, diff_pair_base_obstacles='the run\'s', diff_pair_extra_clearance=0.25,
        base_obstacles='its legs\'', pair_diff_geom={1: geom},
        diff_pair_base_obstacles_by_geom={geom: 'the pair\'s'},
        pair_base_obstacles_by_geom={geom: 'its own legs\''})
    mine = pair_frame(state, SimpleNamespace(p_net_id=1))
    other = pair_frame(state, SimpleNamespace(p_net_id=3))
    ok(mine.config.get_track_width('B.Cu') == 0.2 and mine.config.pair_layer_gaps['B.Cu'] == 0.35
       and (mine.centreline_map, mine.base_map) == ("the pair's", "its own legs'")
       and other == (config, "the run's", 0.25, "its legs'"),
       'its own settings and maps; another pair has the run\'s')
    config._history_cong = 'contested ground'
    ok(getattr(pair_frame(state, SimpleNamespace(p_net_id=1), again=True).config,
               '_history_cong', None) == 'contested ground'
       and not hasattr(pair_frame(state, SimpleNamespace(p_net_id=1)).config, '_history_cong'),
       'one that was ripped sees what the run has learnt of contested ground (#590)')
    ok(mine.config.route_reserve_width('F.Cu') == 0.15
       and mine.config.shared_config() is config and config.shared_config() is config
       and config.route_reserve_width('F.Cu') == 0.3,
       "its own maps reserve its width, the maps all nets share the run's")


def legs():
    print("14. a leg beside its partner")
    import diff_pair_routing as dpr
    from kicad_parser import BoardInfo, Net
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridCoord, GridRouteConfig
    from synth import make_pad, make_pcb, make_seg
    P, N, width, gap = 1, 2, 0.13, 0.2
    n = make_seg(10.0, 10.0, 14.0, 10.0, width=width, net_id=N)
    # a third net's track leaves a leg at the clearance room between it and N
    way = make_seg(11.5, 10.55, 12.5, 10.55, width=width, net_id=3)
    pcb = make_pcb(segments=[n, way],
                   nets={i: Net(i, name) for i, name in ((P, '/D_P'), (N, '/D_N'), (3, 'X'))},
                   board_info=BoardInfo(layers={0: 'F.Cu'}, copper_layers=['F.Cu'],
                                        board_bounds=(5.0, 5.0, 20.0, 15.0)))

    def nearest(segs):
        return min((dpr._seg_to_seglist_min_edge(s.start_x, s.start_y, s.end_x, s.end_y, s.width,
                                                 s.layer, [n]) for s in segs or []), default=0.0)

    def config(own):
        return GridRouteConfig(
            layers=['F.Cu'], track_width=width, clearance=0.1, grid_step=0.1, diff_pair_gap=gap,
            coupled_pair_clearances={frozenset((P, N)): {
                'track': {'F.Cu': 0.1}, 'layer': {}, 'pad': {}, 'stack': None}},
            **(dict(layer_widths={'F.Cu': width}, pair_layer_gaps={'F.Cu': gap},
                    legs_at_layer_width=True) if own else {}))

    got = {}
    for own in (False, True):
        cfg = config(own)
        got[own] = nearest(dpr._route_hybrid_leg(
            pcb, P, cfg, build_base_obstacle_map(pcb, cfg, nets_to_route=[P, N]), ['F.Cu'],
            GridCoord(0.1), (13.9, 10.4, 0), (10.1, 10.4, 0), [n], [], [])[0])
    ok(0.1 - 1e-6 <= got[False] < gap - 1e-3 and got[True] >= gap - 1e-6,
       f"it comes no nearer than the pair's {gap:g} mm (got {got[True]:.3f}; "
       f"{got[False]:.3f} where the layer has no gap of its own)")
    # from its pad, 0.4 mm from N's, whose copper is nearer than a gap of 0.26
    wide = GridRouteConfig(
        layers=['F.Cu'], track_width=width, clearance=0.1, grid_step=0.1, diff_pair_gap=0.26,
        layer_widths={'F.Cu': width}, pair_layer_gaps={'F.Cu': 0.26}, legs_at_layer_width=True)
    pads = dpr._pad_obstacle_segments(
        make_pad(N, 10.0, 10.0, ref='J1', num='2', size_x=1.2, size_y=0.2), ['F.Cu'])
    clear = make_pcb(segments=[n], nets=dict(pcb.nets), board_info=pcb.board_info)
    segs = dpr._route_hybrid_leg(
        clear, P, wide, build_base_obstacle_map(clear, wide, nets_to_route=[P, N]), ['F.Cu'],
        GridCoord(0.1), (13.9, 10.4, 0), (10.0, 10.4, 0),
        [make_seg(10.6, 10.0, 14.0, 10.0, width=width, net_id=N)] + pads, [], [])[0]
    ok(segs and max(max(s.start_y, s.end_y) for s in segs) < 10.41,
       "it leaves its pad straight past the partner's")
    leg = [make_seg(9.6, 10.8, 10.0, 10.4, width=width, net_id=P),
           make_seg(10.0, 10.4, 14.0, 10.4, width=width, net_id=P),
           make_seg(14.0, 10.4, 14.4, 10.8, width=width, net_id=P)]
    bare = make_pcb(segments=[], nets=dict(pcb.nets), board_info=pcb.board_info)
    for own, above in ((True, 0.0), (False, 0.001)):
        moved = [s for s in dpr.pull_to_pair_gap([n] + leg, bare, P, N, P, config(own)) if s.net_id == P]
        ok(abs(nearest(moved) - gap - above) < 1e-6,
           f"a run a grid step off is laid at {gap + above:g} mm: {nearest(moved):.4f}")


def main():
    td = tempfile.mkdtemp(prefix='krt1936p_')
    try:
        reader(td)
        routed(td)
        precedence(td)
        narrowed(td)
        via_offset(td)
        taken_up_again()
        legs()
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'FAIL: {len(FAILS)}: ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
