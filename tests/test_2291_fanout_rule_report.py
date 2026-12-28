#!/usr/bin/env python3
"""#2291: a fan-out says which of the board's custom rules it does not hold,
once, and what it says is true; a quiet read of the rules leaves no trace.

The fan-outs read the rules first for questions of their own, with stdout
redirected. Such a read recorded the report as printed while its lines were
thrown away, so the fan-out's own read had nothing left to say; and it ran the
strict check (KICAD_RULES_STRICT=1), so of two fan-outs in one process the
first was refused and the second went through, and the rescue's fan-out ended a
route run on a rule the route step holds.

On the 64-ball array of fixture_rule_area_bga and the generated QFN-64 bench of
tests/stress/qfn_synth:

  1. a quiet read prints nothing, records nothing as said and refuses nothing,
     whichever of the readers makes it; the step's own read after it says it
     all, and a strict one is refused, the second time as the first;
  2. no source file throws a rule read's lines away any other way;
  3. every BGA escape (channel, auto, under-pad, dog-bone, joint), the QFN
     stubs, their via-drop and the lattice name a ban they break, once a call,
     in each of two calls; strict, both calls are refused;
  4. the board's edge: the BGA escapes and the lattice keep one distance and
     name a rule that asks more, the stubs keep the rule's;
  5. rule regions: held where the part stands, named where its escapes only
     cross, not named where they do not come; the lattice says the same;
  6. what binds none of the copper is not named: a ban on a layer without a
     track of it, a via rule where no via was laid. A net a rule allows no via
     (#865) gets none of any escape's, the others theirs, and that is said;
  7. a route run in strict mode, with a net that is rescued by a fan-out, ends
     with its board: the outer step spoke, once, for the whole run. So do a
     plane step, whose closing passes read the rules again and called the ban
     it holds not honoured, and the caps' clearance step, which reads them
     quietly alone;
  8. the length step is not refused for the rules it is there to meet. The bus
     step is refused by its own list of what it cannot hold and by nothing it
     runs inside itself, a process of its own or not: its fan-outs refused, and
     it ended with every net open and exit code 0;
  9. an engine called by another inside a `try` cannot end the run by
     SystemExit;
  10. with KiCad at hand, its own count of violations of each such rule is the
      report's.

    python3 tests/test_2291_fanout_rule_report.py
"""
import ast
import collections
import contextlib
import glob
import importlib.util
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import fixture_rule_area_bga as fx  # noqa: E402
import run_utils  # noqa: E402

FAILS = []
BAN = '''(rule "ban" (condition "A.NetClass == 'GRP_A' && A.Layer == '%s'") (constraint disallow track))\n'''


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


@contextlib.contextmanager
def strict(on=True):
    was = os.environ.pop('KICAD_RULES_STRICT', None)
    if on:
        os.environ['KICAD_RULES_STRICT'] = '1'
    try:
        yield
    finally:
        os.environ.pop('KICAD_RULES_STRICT', None)
        if was is not None:
            os.environ['KICAD_RULES_STRICT'] = was


# ------------------------------------------------------------------ the boards
def uid(n):
    return f'00000000-0000-4000-8000-{n:012x}'


def bga(td, name, dru, edge=None, courtyard=None, beside=None):
    """The 64-ball board with rules `dru`: its right edge at x = `edge`, U1's
    courtyard `courtyard` mm to each side of it, and a part U2 with a courtyard
    of 4 x 4 mm at the point `beside`."""
    path = fx.write(td, name, dru)
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    if edge is not None:
        text = text.replace('(gr_rect (start 0 0) (end 30 30)', f'(gr_rect (start 0 0) (end {edge} 30)')

    def yard(h, n):
        return (f'\t\t(fp_rect (start {-h} {-h}) (end {h} {h}) (stroke (width 0.05) (type solid)) (fill no) '
                f'(layer "F.CrtYd") (uuid "{uid(n)}"))\n')
    if courtyard:
        text = text.replace('\t\t(attr smd)\n', '\t\t(attr smd)\n' + yard(courtyard, 0xc1), 1)
    if beside:
        text = text.replace('\t(zone\n', (
            f'\t(footprint "test:MARK" (layer "F.Cu") (uuid "{uid(0xd1)}") (at {beside[0]} {beside[1]})\n'
            f'\t\t(property "Reference" "U2" (at 0 0 0) (layer "F.SilkS") (uuid "{uid(0xd2)}") '
            f'(effects (font (size 1 1))))\n\t\t(attr smd)\n' + yard(2.0, 0xd3)
            + f'\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net "A00") '
              f'(uuid "{uid(0xd4)}"))\n\t)\n\t(zone\n'), 1)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return run_utils.evidence(path, 'the array board')


class Bench:
    """The generated 0.5 mm QFN-64 on four layers, U1 in a courtyard."""

    def __init__(self, td):
        self.td = td
        raw = os.path.join(td, 'bench.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                        '--family', 'q64p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True,
                       capture_output=True)
        with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
            self.spec = json.load(fh)
        with open(raw, encoding='utf-8') as fh:
            text = fh.read()
        head = '(25 "Edge.Cuts" user))'
        fp = re.search(r'\(footprint "[^"]*" \(layer "F\.Cu"\) \(uuid "[^"]*"\) \(at 30 30\)\n', text)
        if head not in text or fp is None or '(end 60.0 60.0)' not in text:
            raise AssertionError('BROKEN TEST: the bench is not the one this test reads')
        text = text.replace(head, '(25 "Edge.Cuts" user) (31 "F.CrtYd" user "F.Courtyard"))', 1)
        self.text = (text[:fp.end()] + '    (fp_rect (start -5.25 -5.25) (end 5.25 5.25) (stroke (width 0.05) '
                     f'(type solid)) (fill no) (layer "F.CrtYd") (uuid "{uid(0xe1)}"))\n' + text[fp.end():])

    def board(self, name, dru, edge=60.0):
        path = os.path.join(self.td, name + '.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(self.text.replace('(end 60.0 60.0)', f'(end {edge} 60.0)'))
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru)
        return run_utils.evidence(path, 'the QFN board')

    @property
    def sizes(self):
        s = self.spec
        return dict(clearance=s['clearance'], track_width=s['track'], via_size=s['via'], via_drill=s['drill'])


# ------------------------------------------------------------------ one fan-out
Run = collections.namedtuple('Run', 'tracks vias lines refused log')


def fan(board, kind='bga', times=1, **kw):
    """`times` fan-outs of U1 in this process, as the plugin runs them:
    [Run]. ``lines``: what each said of the rules, the guard's list apart."""
    from kicad_parser import parse_kicad_pcb
    import bga_fanout
    import qfn_fanout
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    out = []
    for _k in range(times):
        said, refused, got = io.StringIO(), '', ([], [])
        with contextlib.redirect_stdout(said):
            try:
                got = (bga_fanout.generate_bga_fanout if kind == 'bga' else qfn_fanout.generate_qfn_fanout)(
                    pcb.footprints['U1'], pcb, **kw)
            except SystemExit as e:
                refused = str(e)
        lines = [ln.strip() for ln in said.getvalue().splitlines() if re.match(r"  \.kicad_dru rule '", ln)]
        out.append(Run(got[0], got[1], lines, refused, said.getvalue()))
    return out


def named(run, rule):
    """The report's lines that name `rule` as not honoured."""
    return [ln for ln in run.lines if ln.startswith(f".kicad_dru rule '{rule}': NOT honoured")]


def about(run, rule):
    return [ln for ln in run.lines if f"rule '{rule}'" in ln]


# ------------------------------------------------------------------ the checks
def quiet_reads(td):
    print('1. a quiet read leaves no trace')
    import kicad_dru
    from area_clearance import part_region_floors
    from bga_fanout.area_view import part_view
    from bga_fanout.class_clearance import rules_bind
    from check_drc import board_design_rules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    dru = (BAN % 'B.Cu' + '(rule "outer" (layer outer) (constraint clearance (min 0.12mm)))\n'
           + "(rule \"apart\" (condition \"A.NetClass == 'GRP_A' && B.NetClass == 'GRP_B'\") "
             "(constraint clearance (min 0.11mm)))\n"
           + "(rule \"tracks\" (condition \"A.Type == 'track' && B.Type == 'track' && A.NetClass == 'GRP_B'\") "
             "(constraint clearance (min 0.11mm)))\n")

    sys.path.append(os.path.join(ROOT, 'awx'))
    from connect import make_config

    def pair_rules(pcb, _fp):
        kicad_dru.install_pair_rule_channels(GridRouteConfig(layers=['F.Cu', 'B.Cu']), pcb, None)
    readers = {
        'the rule regions over a part': lambda pcb, fp: part_region_floors(pcb, fp, None, 0.1, 0.1),
        'the room over a ball field': part_view,
        'the class check of an escape': lambda pcb, fp: rules_bind(pcb, fp, 0.1),
        'the rules between two nets': pair_rules,
        'the table of the hole gate': lambda pcb, _fp: board_design_rules(pcb),
        "the bus step's connections": lambda pcb, _fp: make_config(pcb, 0.1, 0.1, 0.3, 0.15),
    }

    def own(pcb):
        """what a step's own read says, and its refusal"""
        out, why = io.StringIO(), ''
        with contextlib.redirect_stdout(out):
            try:
                cfg = GridRouteConfig(layers=list(pcb.board_info.copper_layers))
                kicad_dru.install_layer_clearances(cfg, None, None, pcb)
                kicad_dru.install_track_clearances(cfg, None, None, pcb)
            except SystemExit as e:
                why = str(e)
        return out.getvalue(), why
    for k, (what, read) in enumerate(readers.items()):
        board = bga(td, f'quiet{k}', dru)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(board)
        heard, refused = io.StringIO(), ''
        with strict(), contextlib.redirect_stdout(heard):
            try:
                read(pcb, pcb.footprints['U1'])
            except SystemExit as e:
                refused = str(e)
        ok(f'{what}: prints nothing and refuses nothing', not refused and not heard.getvalue(),
           refused or heard.getvalue()[:200])
        text, _why = own(pcb)
        for line in ("rule 'ban': NOT honoured", 'RULE GUARD: ', 'Per-layer clearance rules',
                     "(#1491): 'apart'", "'tracks' class"):
            ok(f"{what}: the step's own read then says \"{line}\", once", text.count(line) == 1,
               f'{text.count(line)} times')
        with strict():
            first, second = own(pcb)[1], own(pcb)[1]
        ok(f'{what}: and a strict step is refused, twice in a row', 'RULE GUARD' in first and first == second,
           f'{first[:80]!r} / {second[:80]!r}')


#: what reads a board's rules and reports on them, or hands the reader on
RULE_READS = {'install_layer_clearances', 'install_track_clearances', 'install_scoped_clearances',
              'install_design_rules', 'install_pair_rule_channels', 'from_project', 'rules_of'}
#: the engines' entries, as other engines call them
ENGINES = {'batch_route', 'batch_route_diff_pairs', 'create_plane', 'repair_planes', 'generate_bga_fanout',
           'generate_qfn_fanout', 'stub_fanout', 'lay_part'}


def called(node):
    """The names called anywhere in `node`."""
    return {n.func.id if isinstance(n.func, ast.Name) else getattr(n.func, 'attr', '')
            for n in ast.walk(node) if isinstance(n, ast.Call)}


def sources(*dirs):
    for d in dirs:
        for path in sorted(glob.glob(os.path.join(ROOT, d, '**', '*.py'), recursive=True)):
            with open(path, encoding='utf-8') as fh:
                yield os.path.relpath(path, ROOT), ast.parse(fh.read())


def one_way():
    print('2. and there is one way to read quietly')
    found, quiet = [], 0
    for path, tree in sources('py_router', 'py_placer', 'awx', 'kicad_routing_plugin'):
        for node in ast.walk(tree):
            if not isinstance(node, ast.With):
                continue
            ways = {n.func.attr if isinstance(n.func, ast.Attribute) else getattr(n.func, 'id', '')
                    for it in node.items for n in ast.walk(it.context_expr) if isinstance(n, ast.Call)}
            reads = set().union(*(called(b) for b in node.body)) & RULE_READS
            quiet += 'quietly' in ways and bool(reads)
            to = [ast.unparse(it.context_expr) for it in node.items]
            if 'redirect_stdout' in ways and reads and not any('sys.stderr' in t for t in to):
                found.append(f'{path}:{node.lineno} ({", ".join(sorted(reads))})')
    ok('no rule read is silenced by a bare redirect_stdout', not found, '; '.join(found))
    ok('(the quiet readers were found)', quiet >= 5, f'{quiet}')


def every_engine(td, bench):
    print('3. every escape names the ban it breaks, once a call, in each of two calls')
    ways = [('bga', m, dict(escape_method=m)) for m in ('channel', 'auto', 'underpad', 'dogbone', 'jointescape')]
    boards = {'bga': bga(td, 'ban', BAN % 'F.Cu'),
              'qfn': bench.board('ban_q', '(rule "ban" (condition "A.Layer == \'F.Cu\'") '
                                          '(constraint disallow track))\n')}
    ways += [('qfn', 'stubs', dict(method='stubs', **bench.sizes)),
             ('qfn', 'stubs, by via-drop', dict(method='stubs', escape_method='underpad', **bench.sizes)),
             ('qfn', 'lattice', dict(method='lattice', **bench.sizes))]
    for kind, what, kw in ways:
        with strict(False):
            runs = fan(boards[kind], kind, times=2, **kw)
        n = [len(named(r, 'ban')) for r in runs]
        ok(f'{what}: said once in each call', n == [1, 1] and all('RULE GUARD: 1 rule(s)' in r.log for r in runs),
           f'{n}, {len(runs[0].tracks)} tracks')
        laid = sum(1 for t in runs[0].tracks if t['layer'] == 'F.Cu' and (kind == 'qfn' or _group(t) == 'A'))
        said = ''.join(named(runs[0], 'ban'))
        ok(f'{what}: with the number of tracks it binds', laid and f'laid {laid} track' in said,
           f'{laid} on F.Cu; {said}')
        with strict():
            runs = fan(boards[kind], kind, times=2, **kw)
        ok(f'{what}: strict, both calls are refused', all('RULE GUARD' in r.refused for r in runs),
           [r.refused[:60] for r in runs])


_NAMES = {}


def _group(track):
    """'A' or 'B': the class of the net of a track of the 64-ball board."""
    if not _NAMES:
        from kicad_parser import parse_kicad_pcb
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            _NAMES.update({i: n.name for i, n in parse_kicad_pcb(fx.write(td, 'n', '')).nets.items()})
    return (_NAMES.get(track['net_id']) or '?')[0]


def edges(td, bench):
    print("4. the board's edge")

    def rim(v):
        return f'(rule "rim" (constraint edge_clearance (min {v}mm)))\n'
    # the fixture's project declares 0.3 mm
    for m in ('channel', 'underpad'):
        far, = fan(bga(td, f'rim1_{m}', rim(1.0), edge=19.0), escape_method=m, plane_drop='off')
        near, = fan(bga(td, f'rim2_{m}', rim(0.25), edge=19.0), escape_method=m, plane_drop='off')
        ok(f'{m}: a rule of 1 mm is named, with the one distance kept',
           any('keep one distance' in ln and '0.3 mm' in ln for ln in named(far, 'rim')), about(far, 'rim'))
        ok(f'{m}: a rule of 0.25 mm is held at it', not named(near, 'rim')
           and any('keep 0.3 mm from Edge.Cuts' in ln for ln in about(near, 'rim')), about(near, 'rim'))
    other, = fan(bga(td, 'rim3', '(rule "rim" (condition "A.NetClass == \'NONE\'") '
                                 '(constraint edge_clearance (min 1mm)))\n'), escape_method='underpad')
    ok('a rule that binds no net of the part is not named', not about(other, 'rim'), about(other, 'rim'))

    def gap(run, x):
        return min([x - max(t['start'][0], t['end'][0]) - t['width'] / 2 for t in run.tracks]
                   + [x - v['x'] - v['size'] / 2 for v in run.vias])
    board = bench.board('rim_q', rim(1.5), edge=37.2)
    stubs, = fan(board, 'qfn', method='stubs', **bench.sizes)
    ok('the QFN stubs hold a rule of 1.5 mm, and say so', not named(stubs, 'rim') and gap(stubs, 37.2) >= 1.5 - 1e-6
       and any('keep 1.5 mm from Edge.Cuts' in ln for ln in about(stubs, 'rim')),
       f"{gap(stubs, 37.2):.3f} mm; {about(stubs, 'rim')}")
    lattice, = fan(board, 'qfn', method='lattice', **bench.sizes)
    ok('the lattice does not, and says so', bool(named(lattice, 'rim')) and gap(lattice, 37.2) < 1.5,
       f"{gap(lattice, 37.2):.3f} mm; {about(lattice, 'rim')}")


def regions(td, bench):
    print('5. rule regions')

    def yard(ref, what):
        return f'(rule "yard" (condition "A.insideCourtyard(\'{ref}\')") (constraint {what}))\n'
    kw = dict(escape_method='channel', plane_drop='off')
    own, = fan(bga(td, 'own', yard('U1', 'clearance (min 0.12mm)'), courtyard=3.3), **kw)
    ok('the part stands in it: held', not named(own, 'yard') and any(
        'in the courtyard of U1, clearance min 0.12 mm: tracks and vias are routed to it there' in ln
        for ln in about(own, 'yard')), about(own, 'yard'))
    for what, word in (('clearance (min 0.2mm)', 'spaced at 0.1 mm'), ('track_width (min 0.2mm)', 'drawn at 0.1 mm')):
        kind = what.split()[0]
        cross, = fan(bga(td, f'cross_{kind}', yard('U2', what), courtyard=3.3, beside=(20.5, 15.0)), **kw)
        n = sum(1 for t in cross.tracks if max(t['start'][0], t['end'][0]) + 0.05 >= 18.5
                and max(t['start'][1], t['end'][1]) + 0.05 >= 13.0 and min(t['start'][1], t['end'][1]) - 0.05 <= 17.0)
        ok(f'{kind}: its escapes only cross it: named, with how many and at what', n and any(
            'in the courtyard of U2, where U1 does not stand' in ln and f'{n} tracks of its escapes cross' in ln
            and word in ln for ln in named(cross, 'yard')), f"{n}; {about(cross, 'yard')}")
    wide, = fan(bga(td, 'cross_wide', yard('U2', 'clearance (min 0.08mm)'), courtyard=3.3, beside=(20.5, 15.0)), **kw)
    ok('one they cross that asks less than they keep is not named', not about(wide, 'yard'), about(wide, 'yard'))
    far, = fan(bga(td, 'far', yard('U2', 'clearance (min 0.2mm)'), courtyard=3.3, beside=(26.5, 5.0)), **kw)
    ok('one they do not come to is not named', not about(far, 'yard'), about(far, 'yard'))
    lat, = fan(bench.board('own_q', yard('U1', 'clearance (min 0.2mm)')), 'qfn', method='lattice', **bench.sizes)
    ok('the lattice: held where the part stands', not named(lat, 'yard') and any(
        'in the courtyard of U1' in ln and 'routed to it there' in ln for ln in about(lat, 'yard')), about(lat, 'yard'))
    beside = bench.board('beside_q', '(rule "yard" (condition "A.insideArea(\'BESIDE\')") '
                                     '(constraint clearance (min 0.5mm)))\n')
    with open(beside, encoding='utf-8') as fh:
        text = fh.read()
    cut = text.rstrip().rfind(')')
    with open(beside, 'w', encoding='utf-8') as fh:
        fh.write(text[:cut] + f'  (zone (net 0) (net_name "") (layers "*.Cu") (uuid "{uid(0xf1)}") (name "BESIDE") '
                 '(hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25) (keepout (tracks allowed) '
                 '(vias allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) '
                 '(thermal_bridge_width 0.5)) (polygon (pts (xy 35.3 24) (xy 45 24) (xy 45 36) (xy 35.3 36))))\n)\n')
    lat, = fan(beside, 'qfn', method='lattice', **bench.sizes)
    ok('the lattice: named where its lanes only cross', any(
        "in rule area 'BESIDE', where U1 does not stand" in ln for ln in named(lat, 'yard')), about(lat, 'yard'))


def nothing_bound(td, bench):
    print('6. a rule that binds none of the copper is not named')
    ban = '(rule "ban" (condition "A.Layer == \'B.Cu\'") (constraint disallow track))\n'
    ring = '(rule "ring" (constraint annular_width (min 0.1mm)))\n(rule "few" (constraint via_count (max 1)))\n'
    with strict():
        run, = fan(bench.board('none_q', ban + ring), 'qfn', method='stubs', **bench.sizes)
    ok('stubs on F.Cu, without a via: none of a ban on B.Cu and two via rules, and strict lets them stand',
       run.tracks and not run.vias and not run.lines and not run.refused, run.lines or run.refused)
    board = bga(td, 'ring', ring)
    with open(board, encoding='utf-8') as fh:
        text = fh.read()
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(text.replace('(net "A35")', '(net "A34")', 1))         # (two balls of one net, a via each)
    vias, = fan(board, escape_method='underpad', plane_drop='off', via_size=0.3, via_drill=0.15)
    n = len(vias.vias)
    ok('an escape with vias: each of the two, with the number of vias', n and all(
        named(vias, r) and w in named(vias, r)[0] for r, w in
        (('ring', f'{n} of the {n} via(s)'), ('few', '1 net(s) have more'))), vias.lines)


def no_vias(td, bench):
    print('   and a net a rule allows no via gets none (#865)')
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pins = {i: n.name for i, n in parse_kicad_pcb(bench.board('bare_q', '')).nets.items()}
    odd = [f'S{k:02d}' for k in range(1, 65, 2)]
    ways = [('bga', m, dict(escape_method=m)) for m in ('channel', 'auto', 'underpad', 'dogbone', 'jointescape')]
    ways += [('qfn', 'stubs, by via-drop', dict(method='stubs', escape_method='underpad', **bench.sizes)),
             ('qfn', 'lattice', dict(method='lattice', **bench.sizes))]
    for kind, what, kw in ways:
        cond = "A.NetClass == 'GRP_A'" if kind == 'bga' else ' || '.join(f"A.NetName == '{n}'" for n in odd)
        dru = f'(rule "novia" (condition "{cond}") (constraint disallow via))\n'
        with strict():
            run, = fan(bga(td, 'novia', dru) if kind == 'bga' else bench.board('novia_q', dru), kind, **kw)
        bound = [_group(v) == 'A' if kind == 'bga' else pins[v['net_id']] in odd for v in run.vias]
        ok(f'{what}: no via for a net it binds, vias for the others', bound and not any(bound),
           f'{sum(bound)} of {len(bound)} vias; {run.refused[:80]}')
        ok(f'{what}: which it says, and strict lets it stand', not run.refused and len(about(run, 'novia')) >= 1
           and re.search(r"honoured: \d+ net\(s\) of U1 get no via$", about(run, 'novia')[-1]), about(run, 'novia'))


def in_a_route_run(td):
    print('7. inside a route run the outer step has spoken')
    pitch, fx.PITCH = fx.PITCH, 0.5
    try:
        board = fx.write(td, 'rescue', BAN % 'B.Cu', margin=0.3)
    finally:
        fx.PITCH = pitch
    with open(board, encoding='utf-8') as fh:
        text = fh.read()
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(text.replace('(size 0.4 0.4)', '(size 0.3 0.3)').replace('(vias allowed)', '(vias not_allowed)'))
    out = os.path.join(td, 'rescued.kicad_pcb')
    env = dict(os.environ, KICAD_RULES_STRICT='1')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), board, out,
                        '--nets', 'A44', 'A45', '--track-width', '0.1', '--clearance', '0.1', '--via-size', '0.3',
                        '--via-drill', '0.15'], cwd=ROOT, env=env, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', timeout=900)
    log = r.stdout + r.stderr
    if 'Rescuing A44' not in log:
        raise AssertionError(f'BROKEN TEST: no net was rescued\n{log[-1500:]}')
    ok('the strict run ends with its board, the net rescued by a fan-out', r.returncode == 0 and os.path.isfile(out)
       and 'BGA Grid Analysis for U1' in log, f'exit {r.returncode}: {log[-300:]}')
    ok('it says it holds the ban, once', log.count("rule 'ban': honoured as forbidden layers") == 1,
       log.count("rule 'ban': honoured as forbidden layers"))
    ok('and nothing in it says otherwise', 'NOT honoured' not in log and 'RULE GUARD' not in log,
       [ln for ln in log.splitlines() if 'NOT honoured' in ln or 'RULE GUARD' in ln][:3])


def in_the_other_steps(td):
    board, env = bga(td, 'steps', BAN % 'B.Cu'), dict(os.environ, KICAD_RULES_STRICT='1')
    for tool, args, says in (
            ('route_planes.py', ['--nets', 'A00', '--plane-layers', 'In1.Cu', '--via-size', '0.3', '--via-drill',
                                 '0.15', '--track-width', '0.1', '--clearance', '0.1'], 1),
            ('place_fanout_clearance.py', ['--clearance', '0.1'], 0)):
        out = os.path.join(td, f'steps_{tool[:5]}.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', tool), board, out, *args],
                           cwd=ROOT, env=env, capture_output=True, text=True, encoding='utf-8', errors='replace',
                           timeout=600)
        log = r.stdout + r.stderr
        ok(f'{tool}, strict: ends with its board', r.returncode == 0 and os.path.isfile(out),
           f'exit {r.returncode}: {log[-300:]}')
        ok(f'{tool}: and calls the ban it holds nothing else', 'NOT honoured' not in log
           and log.count("rule 'ban': honoured as forbidden layers") == says,
           [ln.strip()[:120] for ln in log.splitlines() if "rule 'ban'" in ln])


def by_their_own_account(td):
    print('8. a step that speaks in its own words is refused by them')
    from design_rules import MATCHED_KINDS, DesignRules, say_rules
    from kicad_parser import parse_kicad_pcb
    board = bga(td, 'match', '(rule "even" (condition "A.NetClass == \'GRP_A\'") (constraint skew (max 0.1mm)))\n')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)

    def refusal(ask):
        with strict(), contextlib.redirect_stdout(io.StringIO()):
            try:
                ask()
            except SystemExit as e:
                return str(e)
        return ''
    ok('a skew rule refuses a step', 'skew' in refusal(lambda: say_rules(DesignRules.from_project(pcb, board))))
    ok('but not the one that is there to meet it',
       not refusal(lambda: say_rules(DesignRules.from_project(pcb, board), met=MATCHED_KINDS)))
    import route_bus
    ok("the bus step's list of what its sizes cannot hold refuses it", "'few': via_count" in refusal(
        lambda: route_bus.refuse_unheld({route_bus.REGION: {'not_obeyed': [
            {'rule': 'few', 'kind': 'via_count', 'why': 'via_count: counted against no rule'}]}})))
    ok('and an empty one does not', not refusal(lambda: route_bus.refuse_unheld({})))

    import rules
    board = bga(td, 'ask', '(rule "ring" (constraint annular_width (min 0.09mm)))\n')
    with contextlib.redirect_stdout(io.StringIO()):
        sizes = route_bus.resolve_rules(board, clearance=0.1, track_width=0.1, via_size=0.3, via_drill=0.15)
    before = rules.active()
    rules.install(sizes)
    try:
        with strict(), route_bus.insides():
            answer = route_bus.plan_boxed(board)
    finally:
        rules.install(before)
    ok('a route.py that the bus step asks which nets are walled in answers it, strict or not', answer is not None)
    if importlib.util.find_spec('ortools') is None:
        print('  (no ortools: the whole step is not run)')
        return
    board, out = os.path.join(td, 'twelve.kicad_pcb'), os.path.join(td, 'twelve_out.kicad_pcb')
    run_utils.check([sys.executable, os.path.join(ROOT, 'awx', 'synth_bus.py'), board, '--pattern', 'sorted', '--k',
                     '12', '--cols', '7', '--depth', '4', '--copper', '4'], accept=True)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), board, out,
                        '--clearance-ceiling', '0.1', '--track-width', '0.1', '--via-size', '0.35', '--via-drill',
                        '0.15'], cwd=td, env=dict(os.environ, KICAD_RULES_STRICT='1'), capture_output=True, text=True,
                       encoding='utf-8', errors='replace', timeout=900)
    graded = [ln.strip() for ln in (r.stdout + r.stderr).splitlines() if 'on the board:' in ln]
    ok('the whole bus step, strict, lays the twelve nets of a bus', r.returncode == 0 and os.path.isfile(out)
       and graded and '0 bus net(s) open of 12' in graded[-1],
       f'exit {r.returncode}: {(graded or [(r.stdout + r.stderr)[-300:]])[-1][:200]}')


def no_way_out():
    print('9. an engine called by another cannot end the run')
    found, seen = [], 0
    for path, tree in sources('py_router'):
        for node in ast.walk(tree):
            if not isinstance(node, ast.Try) or not set().union(*(called(b) for b in node.body)) & ENGINES:
                continue
            names = [ast.unparse(h.type) if h.type else 'SystemExit' for h in node.handlers]
            if not any(n in ('Exception', '(Exception, SystemExit)') for n in names):
                continue
            seen += 1
            if not any('SystemExit' in n for n in names):
                found.append(f'{path}:{node.lineno}')
    ok('every `except Exception` round an inner engine catches SystemExit too', not found, '; '.join(found))
    ok('(the calls were found)', seen >= 6, f'{seen}')


def beside_kicad(td):
    print("10. the report beside KiCad's own count")
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('  (no kicad-cli: not asked)')
        return
    rules = {
        'ban': (BAN % 'B.Cu', 'items_not_allowed', {}),
        'yard': ('(rule "yard" (condition "A.insideCourtyard(\'U2\')") (constraint track_width (min 0.2mm)))\n',
                 'track_width', dict(courtyard=3.3, beside=(20.5, 15.0))),
        'ring': ('(rule "ring" (constraint annular_width (min 0.1mm)))\n', 'annular_width', {}),
        'thin': ('(rule "thin" (condition "A.NetClass == \'GRP_B\'") (constraint track_width (max 0.08mm)))\n',
                 'track_width', {}),
    }
    for name, (dru, kind, more) in rules.items():
        board = bga(td, f'k_{name}', dru, **more)
        out = os.path.join(td, f'k_{name}_out.kicad_pcb')
        r = run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'bga_fanout.py'), board,
                             '-o', out, '-c', 'U1', '--escape-method', 'channel' if name == 'yard' else 'underpad',
                             '--track-width', '0.1', '--clearance', '0.1', '--via-size', '0.3', '--via-drill', '0.15',
                             '--no-fix-drc-settings'], accept=True)
        rep = os.path.join(td, f'k_{name}.json')
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, out], capture_output=True)
        with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
            flagged = sum(1 for v in json.load(fh)['violations']
                          if v['type'] == kind and f"rule '{name}'" in v['description'])
        line = next((ln for ln in r.stdout.splitlines() if f"rule '{name}': NOT honoured" in ln), '')
        said = re.search(r'(\d+) (?:of the|tracks)', line)
        ok(f"'{name}': KiCad flags what the report counts", said and flagged == int(said.group(1)) > 0,
           f'KiCad {flagged}; {line.strip()[:200]}')


def main():
    with tempfile.TemporaryDirectory() as td:
        bench = Bench(td)
        quiet_reads(td)
        one_way()
        every_engine(td, bench)
        edges(td, bench)
        regions(td, bench)
        nothing_bound(td, bench)
        no_vias(td, bench)
        in_a_route_run(td)
        in_the_other_steps(td)
        by_their_own_account(td)
        no_way_out()
        beside_kicad(td)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
