#!/usr/bin/env python3
"""A pair's end connector onto a pose of a heading its dozen best lack (whole_snap POSE_HEADS).

  python3 tests/test_622_pose_heads.py

The snap lays a pair pose to pose, each end's candidates ranked by their legs' length and how far each pose stands off
the plan's line, the dozen best kept. The dozen can all stand straight ahead of the tips, and a line arriving across
the escape -- a pair berthing on the destination's side face, its lane coming round the corner -- cannot turn onto any
of them: the pair was refused ("no end connector with a body between them"), open. Where no pair of the dozen has a
body between them, the best of each heading they lack are searched too.

The bench: a generated bus of six pairs on four copper layers, every one berthing on the destination's SOUTH face
(synth_bus --k 12 --pairs 6 --ring-s 6 --dst-cols 10 --copper 4 --gap 2.5), its ends and its smooth plan recorded
(tests/fixtures/pose_heads). whole_snap lays its pairs, in seconds. Pinned: some pair is laid onto an end pose of a
heading its dozen lacked (the snap says so in its log), and every pair is laid.
"""
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
FIXTURE = os.path.join(ROOT, 'tests', 'fixtures', 'pose_heads')
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

LAYERS = 'F.Cu,B.Cu,In1.Cu,In2.Cu'
HEADED = 'an end pose of a heading its dozen lacked'
REFUSED = 'no end connector with a body between them'


def main():
    print('=' * 60)
    print("a pair's end connector onto a pose of a heading its dozen lack")
    print('=' * 60)
    with tempfile.TemporaryDirectory() as td:
        # (a copy: a stage may write beside its bench)
        for x in ('bench.kicad_pcb', 'bench.kicad_pro', 'bench.plan.json', 'plan.json'):
            shutil.copy(evidence(os.path.join(FIXTURE, x)), td)
        nets = [ln.strip() for ln in open(evidence(os.path.join(FIXTURE, 'bench.nets'))) if ln.strip()]
        out = os.path.join(td, 'out.json')
        r = subprocess.run([sys.executable, 'whole_snap.py', os.path.join(td, 'plan.json'), out, '--pairs'], cwd=AWX,
                           capture_output=True, text=True, timeout=900,
                           env=dict(os.environ, BENCH=os.path.join(td, 'bench.kicad_pcb'), NETS=','.join(nets), DEST='SD1',
                                    ROUTE_LAYERS=LAYERS))
        if r.returncode != 0 or not os.path.isfile(out):
            raise SystemExit(f'BROKEN TEST: whole_snap laid nothing: exit {r.returncode}\n{r.stdout[-1500:]}{r.stderr[-2000:]}')
        headed = sorted({ln.split()[0] for ln in r.stdout.splitlines() if HEADED in ln})
        refused = sorted({ln.split()[0] for ln in r.stdout.splitlines() if REFUSED in ln})
        print(f'  pairs laid onto a pose of another heading: {headed or "none"}')
        print(f'  pairs refused at their end connectors: {refused or "none"}')
        if refused or not headed:
            print(f'  FAIL {len(headed)} pair(s) laid onto a pose of another heading (want one at least), {len(refused)} '
                  'refused at their end connectors (want none)')
            print('1 FAILURE(S)')
            sys.exit(1)
    print('PASS')
    sys.exit(0)


if __name__ == '__main__':
    main()
