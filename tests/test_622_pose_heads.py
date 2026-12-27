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
(tests/fixtures/pose_heads). whole_snap lays its pairs, in seconds: with the dozen, every pair is laid (at once, or in
its sweep against the copper of the others); with the two best alone in its place, which stand straight ahead of the
tips, every pair is laid all the same, some onto an end pose of a heading the two lacked (the snap says so in its log).
"""
import json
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
# (whole_snap with so many poses kept an end)
RUN = ("import sys; keep = sys.argv.pop(1); src = open('whole_snap.py').read(); assert src.count('POSE_KEEP = 12 ') == 1; sys.argv[0] = 'whole_snap.py'; "
       "exec(compile(src.replace('POSE_KEEP = 12 ', f'POSE_KEEP = {keep} '), 'whole_snap.py', 'exec'), {'__name__': '__main__', '__file__': __import__('os').path.abspath('whole_snap.py')})")


def main():
    print('=' * 60)
    print("a pair's end connector onto a pose of a heading its dozen lack")
    print('=' * 60)
    with tempfile.TemporaryDirectory() as td:
        # (a copy: a stage may write beside its bench)
        for x in ('bench.kicad_pcb', 'bench.kicad_pro', 'bench.plan.json', 'plan.json'):
            shutil.copy(evidence(os.path.join(FIXTURE, x)), td)
        nets = [ln.strip() for ln in open(evidence(os.path.join(FIXTURE, 'bench.nets'))) if ln.strip()]
        bad = 0
        for keep in (12, 2):
            out = os.path.join(td, f'out{keep}.json')
            r = subprocess.run([sys.executable, '-c', RUN, str(keep), os.path.join(td, 'plan.json'), out, '--pairs'], cwd=AWX,
                               capture_output=True, text=True, timeout=900,
                               env=dict(os.environ, BENCH=os.path.join(td, 'bench.kicad_pcb'), NETS=','.join(nets), DEST='SD1',
                                        ROUTE_LAYERS=LAYERS))
            if r.returncode != 0 or not os.path.isfile(out):
                raise SystemExit(f'BROKEN TEST: whole_snap laid nothing: exit {r.returncode}\n{r.stdout[-1500:]}{r.stderr[-2000:]}')
            with open(out) as f:
                got = json.load(f)
            headed = sorted({ln.split()[0] for ln in r.stdout.splitlines() if HEADED in ln})
            laid = 0 if got['failed'] else sum(n in got['lanes'] for n in got['pairs'])
            print(f'  the {keep} best poses an end: {laid} of {len(got["pairs"])} pairs laid, onto a pose of another heading: {headed or "none"}')
            if laid != len(got['pairs']) or len(got['pairs']) != 6 or keep == 2 and not headed:
                print('  FAIL (want all six laid, and of the two best alone one at least onto a pose of another heading)')
                bad += 1
        if bad:
            print(f'{bad} FAILURE(S)')
            sys.exit(1)
    print('PASS')
    sys.exit(0)


if __name__ == '__main__':
    main()
