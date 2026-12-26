#!/usr/bin/env python3
"""A bus net's earlier copper comes off the board before its group's field is laid (awx/group_ends.py,
make_bench.strip_unlocked).

  python3 tests/test_622_old_escapes_off.py

Every lane of a bus is laid whole, both its ends the search's. A board can come with escapes of its nets already -- a
fan-out run before the bus step, a hand's stubs. Left where they stood, the field was laid over them: on a bench whose
source array came fanned out, 957 violations on the field, and most of the bus put back.

1. strip_unlocked: a bus net's segments, arcs and vias go, in either spelling of a net; one the board locks stays (both
   spellings of the lock), and so does every other net's;
2. on a generated bus of eight lanes, each source ball with an old escape that runs across its neighbours' ways out, the
   step routes every lane, clean, and none of those tracks is left -- but the one track of a bus net the board LOCKS (a
   ball's first stretch straight out), which stands as it came, its lane laid with it.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile
import types

try:
    import ortools  # noqa: F401  (the whole route's solve is a CP-SAT solve)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import make_bench as mb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def quiet(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


# ---- 1. the text
SEG = '(segment (start 0 0) (end 1 0) (width 0.1){lock} (layer "F.Cu") (net {net}))'
TXT = '\n'.join(['(kicad_pcb', SEG.format(lock='', net='"/A"'), SEG.format(lock='', net='2'),
                 SEG.format(lock=' (locked yes)', net='"/A"'), '(segment locked (start 0 0) (end 1 0) (width 0.1) (layer "F.Cu") (net 2))',
                 '(arc (start 0 0) (mid 1 1) (end 2 0) (width 0.1) (layer "F.Cu") (net "/A"))',
                 '(via (at 0 0) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net "/B"))',
                 '(via (at 0 0) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))', SEG.format(lock='', net='"/B"'), ')'])
nets = types.SimpleNamespace(nets={i: types.SimpleNamespace(name=n) for i, n in ((2, '/A'), (3, '/B'))})
out, n = mb.strip_unlocked(TXT, nets, ['/A'])
check('1. a bus net\'s segments, arc and via off, in either spelling of the net', n == 4 and '(arc' not in out, (n, out))
check('1. ...those the board locks stay, and another net\'s', out.count('locked') == 2 and out.count('"/B"') == 2, out)

# ---- 2. the step on a bus whose source came fanned out
with tempfile.TemporaryDirectory() as td:
    raw = os.path.join(td, 'raw.kicad_pcb')
    r = subprocess.run([sys.executable, 'synth_bus.py', raw, '--k', '8', '--gap', '4', '--copper', '2'],
                       cwd=os.path.join(ROOT, 'awx'), capture_output=True, text=True, timeout=300)
    if r.returncode:
        raise SystemExit(f'BROKEN TEST: synth_bus failed:\n{r.stdout[-1000:]}{r.stderr[-1000:]}')
    pcb = quiet(raw)
    balls = [p for p in pcb.footprints['SU1'].pads if p.net_id and {'SU1', 'SD1'} <= {q.component_ref for q in
                                                                                    pcb.nets[p.net_id].pads}]
    dx = 1.0 if pcb.footprints['SD1'].x > pcb.footprints['SU1'].x else -1.0
    ys = sorted(p.global_y for p in balls)
    # (each ball's old escape: out past the array's edge, then across the ways of the three balls beside it)
    old = []
    for k, p in enumerate(sorted(balls, key=lambda p_: p_.global_y)):
        x = p.global_x + dx * (0.9 + 0.25 * k)
        old += [((p.global_x, p.global_y), (x, p.global_y), p.net_id), ((x, p.global_y), (x, p.global_y + 2.4), p.net_id)]
    # (...and the last ball's first stretch locked, its second not laid: nothing it locks stands in another lane's way)
    old, held = old[:-1], old[-2]
    line = lambda a, b, nid, w=0.127: (f'  (segment (start {a[0]:.4f} {a[1]:.4f}) (end {b[0]:.4f} {b[1]:.4f}) (width {w}) '   # noqa: E731
                                       f'(layer "F.Cu"){" (locked yes)" if (a, b, nid) == held else ""} (net "{pcb.nets[nid].name}"))\n')
    txt = open(raw).read()
    end = txt.rstrip().rfind(')')
    with open(raw, 'w') as fh:
        fh.write(txt[:end] + ''.join(line(a, b, i) for a, b, i in old) + txt[end:])
    came = quiet(raw)
    if len(came.segments) != len(pcb.segments) + len(old):
        raise SystemExit(f'BROKEN TEST: the old escapes are not on the board: {len(came.segments)}')
    if sum(bool(s_.locked) for s_ in came.segments) != 1:
        raise SystemExit('BROKEN TEST: no locked track on the board')
    out_b, js = os.path.join(td, 'out.kicad_pcb'), os.path.join(td, 'out.json')
    r = subprocess.run([sys.executable, '-X', 'utf8', 'route_bus.py', raw, out_b, '--bus', 'SU1:SD1', '--json-out', js, '--clearance',
                        '0.1', '--track-width', '0.127', '--fanout-track-width', '0.1', '--via-size', '0.25', '--via-drill', '0.15'],
                       cwd=os.path.join(ROOT, 'awx'), capture_output=True, text=True, timeout=900,
                       env=dict(os.environ, ROUTE_LAYERS='F.Cu,B.Cu'))
    graded = [ln for ln in r.stdout.splitlines() if 'bus net(s) open of' in ln]
    check('2. the step routes every lane, clean', r.returncode == 0 and graded and '0 bus net(s) open of 8,' in graded[-1]
          and ' drc 0 ' in graded[-1] and 'walled 0' in graded[-1], (r.returncode, graded or (r.stdout + r.stderr)[-1500:]))
    key = lambda a, b: frozenset(((round(a[0], 3), round(a[1], 3)), (round(b[0], 3), round(b[1], 3))))      # noqa: E731
    now = {key((s_.start_x, s_.start_y), (s_.end_x, s_.end_y)) for s_ in quiet(out_b).segments}
    left = [o for o in old if o != held and key(o[0], o[1]) in now]
    check('2. ...none of the old escapes is left', not left, left)
    check('2. ...but the locked one, where it came', key(held[0], held[1]) in now, held)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
