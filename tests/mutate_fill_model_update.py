#!/usr/bin/env python3
"""Mutation battery for the fill model's update in place of a rebuild: each
row breaks ONE part of ZoneFillModel.updated and must turn
tests/test_fill_model_update_exact.py red, or, where it is of the pieces too
small for KiCad to pour (OF_SMALL), tests/test_fill_model_small_pieces.py, or, of
a pour under another (OF_ABOVE), tests/test_fill_model_update_above.py. A row
that SURVIVES means that test does not gate that part.

Run it after touching the updater:

    python3 tests/mutate_fill_model_update.py
"""
import os
import subprocess
import sys

# The runner is at module scope: importing this file would rewrite an engine
# file in place (#877). To read its rows use
# tests/mutation_anchors.resolve_static(path), which parses instead.
if __name__ != '__main__':                                 # pragma: no cover
    raise ImportError(
        'tests/mutate_fill_model_update.py is a SCRIPT, not a module: '
        'importing it runs the battery and rewrites an engine file in place. '
        'To read its rows, use tests/mutation_anchors.resolve_static(path).')

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PFM = os.path.join(ROOT, 'py_router/plane_fill_model.py')
TEST = os.path.join(ROOT, 'tests/test_fill_model_update_exact.py')
SMALL = os.path.join(ROOT, 'tests/test_fill_model_small_pieces.py')
OF_SMALL = {'small-pieces-leave-their-numbers', 'small-pieces-stay'}
ABOVE = os.path.join(ROOT, 'tests/test_fill_model_update_above.py')
OF_ABOVE = {'held-model-is-changed-too', 'pour-above-that-moved-not-seen', 'pour-above-gone-not-seen',
            'teardrop-that-moved-not-seen'}

ROWS = [
  ('ripped-copper-stays-stamped', PFM,
   "            reached.append(self._reached(gone + new, was.static + moving + gone, was))",
   "            reached.append(self._reached(new, was.static + moving + gone, was))"),
  ('copper-moved-in-place-not-seen', PFM,
   "                n = [k for i, k in b.items() if a.get(i) != k]",
   "                n = [k for i, k in b.items() if i not in a]"),
  ('changed-boxes-forget-the-reach', PFM,
   "                         p[:, 4] + max(made.rho, 0.0)) + er + 3.0 * fc",
   "                         p[:, 4] + max(made.rho, 0.0)) * 0.3"),
  ('part-made-from-too-few-knock-outs', PFM,
   "                made.rho + 2.0 * cells.step, 2.0 * _PINCH_REACH + _PINCH_BAND + _KICAD_ARC_SURPLUS + 2.0 * cells.step))))",
   "                -1.0, -1.0))))"),
  ('pinches-not-redone', PFM,
   "        links |= _round_pinches(knocks, made.clip, cells, fine, made.er)",
   "        links |= _round_pinches(knocks if where is None else _Knocks(), made.clip, cells, fine, made.er)"),
  ('free-cells-not-redone', PFM,
   "            free = (made.free - where) | (free & where)",
   "            free = made.free"),
  ('core-that-was-there-stays', PFM,
   "            links = (made.links - there) | (links & there)",
   "            links = made.links | (links & there)"),
  ('dilation-reads-no-margin', PFM,
   "            clip = clip & where.grown(math.ceil(max(made.rho, 0.0) / cells.step) + 1)",
   "            clip = clip & where"),
  ('moved-pad-not-seen', PFM,
   "                and _static_sig(pcb_data, zone) == made.sig)",
   "                and True)"),
  ('largest-piece-carried-over', PFM,
   "        for memo in ('_kept_memo', '_largest_memo', '_label_boxes_memo'):",
   "        for memo in ():"),
  ('held-model-is-changed-too', PFM,
   "        made = m._made = copy.copy(was)",
   "        made = m._made = was"),
  ('pour-above-that-moved-not-seen', PFM,
   "            boxes = a.changed(old)",
   "            boxes = a.changed(old) if old is None else np.zeros((0, 5))"),
  ('pour-above-gone-not-seen', PFM,
   "        moved = np.concatenate(moved + [a.changed(None) for rest in before.values() for a in rest] + [np.zeros((0, 5))])",
   "        moved = np.concatenate(moved + [np.zeros((0, 5))])"),
  ('teardrop-that-moved-not-seen', PFM,
   "        old = was.drops if was is not None else {}",
   "        old = was.drops if was is not None else self.drops"),
  ('cache-rebuilds-instead', PFM,
   "        m = old.updated(pcb_data, zone) if old is not None else None",
   "        m = None"),
  ('small-pieces-leave-their-numbers', PFM,
   "                n -= int(np.count_nonzero(small))",
   "                pass"),
  ('small-pieces-stay', PFM,
   "                core = core.renumbered(np.where(small, 0, np.cumsum(~small) - 1))",
   "                pass"),
]

# Every anchor must match its target exactly once BEFORE anything is
# rewritten (#877).
from mutation_anchors import preflight   # noqa: E402
preflight(__file__)
killed = surv = broken = 0

# A dirty target would be RESTORED to its committed text, destroying
# uncommitted work.
_dirty = subprocess.run(
    ['git', 'status', '--porcelain', '--'] + sorted({r[1] for r in ROWS}),
    cwd=ROOT, capture_output=True, text=True).stdout.strip()
if _dirty:
    print('REFUSED: the files this battery rewrites have uncommitted changes.\n'
          'Restoring them writes the COMMITTED text back over your work.\n'
          + _dirty)
    sys.exit(2)

for name, path, old, new in ROWS:
    raw = open(path, 'rb').read()
    orig = raw.decode('utf-8').replace('\r\n', '\n')
    if orig.count(old) != 1:
        print(f'  BROKEN {name}: anchor count {orig.count(old)}')
        broken += 1
        continue
    open(path, 'w', encoding='utf-8', newline='').write(orig.replace(old, new))
    try:
        r = subprocess.run([sys.executable, SMALL if name in OF_SMALL else ABOVE if name in OF_ABOVE else TEST],
                           capture_output=True, text=True, cwd=ROOT, timeout=900)
        out = r.stdout + r.stderr
        # a red test names its checks; a crash or a refusal names none and
        # is not a kill
        n = out.count('  FAIL ')
        if r.returncode != 0 and n:
            print(f'  killed  {name}  ({n} check(s) red)')
            killed += 1
        elif r.returncode != 0:
            print(f'  BROKEN {name}: the test died without a red check\n'
                  + out[-600:])
            broken += 1
        else:
            print(f'  SURVIVED {name}')
            surv += 1
    finally:
        open(path, 'wb').write(raw)          # byte-exact, from what was read
print(f'\n{killed} killed, {surv} SURVIVED, {broken} broken')
sys.exit(1 if surv or broken else 0)
