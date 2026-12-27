#!/usr/bin/env python3
"""Mutation battery for the fill model's update in place of a rebuild: each
row breaks ONE part of ZoneFillModel.updated and must turn
tests/test_fill_model_update_exact.py red, or, where it is of the pieces too
small for KiCad to pour (OF_SMALL), tests/test_fill_model_small_pieces.py. A row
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
OF_SMALL = {'small-piece-not-seen-whole', 'change-forgets-a-small-piece',
            'small-pieces-leave-their-numbers', 'window-keeps-small-pieces'}

ROWS = [
  ('ripped-copper-stays-stamped', PFM,
   "            inc.index.remove(op)",
   "            pass"),
  ('copper-moved-in-place-not-seen', PFM,
   "                n = [k for i, k in b.items() if a.get(i) != k]",
   "                n = [k for i, k in b.items() if i not in a]"),
  ('changed-tiles-forget-the-reach', PFM,
   "            a0 = max(0, int(math.floor((bx0 - m - x0) / fc)) - 1)",
   "            a0 = max(0, int(math.floor((bx0 - x0) / fc)) + 1)"),
  ('window-stamped-from-too-few-knock-outs', PFM,
   "        grow = max(base + rmax + er + _KICAD_ARC_SURPLUS, (kd + 2) * fc)",
   "        grow = -1.0"),
  ('pinch-bridge-not-redone', PFM,
   "        _bridge_round_pinches(links, ops, inc.clips, inc.outer_rings,",
   "        _bridge_round_pinches(links, [], inc.clips, inc.outer_rings,"),
  ('free-mask-not-redone', PFM,
   "                     self._free_window(inc, ops, i0, i1, j0, j1, ways))",
   "                     inc.free.get(i0, i1, j0, j1))"),
  ('dilation-reads-no-margin', PFM,
   "        ca0, ca1 = max(0, a0 - kd), min(fnx, a1 + kd)",
   "        ca0, ca1 = a0, a1"),
  ('inflate-reads-no-margin', PFM,
   "        s0, s1 = max(0, i0 - ks), min(self.nx, i1 + ks)",
   "        s0, s1 = i0, i1"),
  ('inflate-run-window-by-window', PFM,
   "            local = m._update_window(inc, *w, local, ways, beside)",
   "            local = m._update_window(inc, *w, local, ways, beside)\n"
   "            if local:\n"
   "                m._inflate_window(inc, *w)\n"
   "                wins = [q for q in wins if q is not w]"),
  ('moved-pad-not-seen', PFM,
   "                    or _static_sig(pcb_data, zone) != inc.sig)",
   "                    or False)"),
  ('split-not-noticed', PFM,
   "        if nb != na:\n            return False",
   "        if False:\n            return False"),
  ('rim-partition-not-compared', PFM,
   "                or np.unique(rb * (na + 1) + ra).size != na):",
   "                or False):"),
  ('first-cell-not-checked', PFM,
   "        if not np.all(np.where(held, low == f, low > f)):",
   "        if False:"),
  ('held-model-shares-its-labels', PFM,
   "        m.labels = self.labels.copy()",
   "        m.labels = self.labels"),
  ('cache-rebuilds-instead', PFM,
   "    m = _upd(pcb_data, zone) if _upd is not None else None",
   "    m = None"),
  ('small-piece-not-seen-whole', PFM,
   "        g = self._small or 0",
   "        g = min(self._small or 0, 4)"),
  ('change-forgets-a-small-piece', PFM,
   "        whole = (self._small or 0) * fc",
   "        whole = 0.0"),
  ('small-pieces-leave-their-numbers', PFM,
   "                self._n = int(kept.sum())",
   "                pass"),
  ('window-keeps-small-pieces', PFM,
   "                links[small[lab]] = False",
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
        r = subprocess.run([sys.executable, SMALL if name in OF_SMALL else TEST],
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
