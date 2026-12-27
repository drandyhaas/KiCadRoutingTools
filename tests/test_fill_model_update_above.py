#!/usr/bin/env python3
"""A pour that gives way to a pour of higher priority is brought up to later
copper too (`ZoneFillModel.updated`), and ends as a fresh build makes it.

What it gives way to is the higher pour's KEPT fill, which moves with the
copper: a track through that pour cuts it, and an island no pad or via of its
net is left on is filled by the pour below. A model used to refuse the update
for that, so with several pours a layer nearly every model was built anew at
every query.

  A. after each change of copper the updated model of the lower pour is the
     fresh build, run for run: tracks and vias in the open, through the
     higher pour, one that cuts it in two, its own via ripped so that an
     island goes, and the higher pour emptied and filled again
  B. it was updated, not refused, and what the higher pour keeps did change
  C. a higher pour whose outline moved, one more pour above and one gone are
     followed too, and each ends as a fresh build
  F. one model brought up to two boards: a sequence of changes on both
     boards in turn, each model a fresh build's after each
  D. a teardrop above is given way to as its outline; and so are two, one that moved, and one after another is gone
  E. a class clearance no larger than the pour's own changes nothing it is
     stamped at, and does not refuse the update; a larger one does

    python3 tests/test_fill_model_update_above.py
"""
import copy
import os
import random
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment, Via  # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
from pcb_modification import bump_copper_epoch          # noqa: E402
from test_fill_model_update_exact import differences    # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


pcb = parse_kicad_pcb(evidence(os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')))
low = next(z for z in pcb.zones if z.layer == 'B.Cu' and z.net_id and z.polygon)
nets = [n for n in pcb.nets if n and n != low.net_id]
mine, other = nets[0], nets[1]
xs, ys = [p[0] for p in low.polygon], [p[1] for p in low.polygon]
x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
W, H = x1 - x0, y1 - y0
# the higher pour: a five-cornered piece in the middle of the lower one
high = copy.copy(low)
high.net_id, high.net_name = mine, pcb.nets[mine].name
high.priority = (getattr(low, 'priority', 0) or 0) + 3
high.polygon = [(x0 + .3 * W, y0 + .3 * H), (x0 + .7 * W, y0 + .32 * H), (x0 + .72 * W, y0 + .6 * H),
                (x0 + .5 * W, y0 + .7 * H), (x0 + .28 * W, y0 + .62 * H)]
pcb.zones.append(high)


def via(fx, fy, net):
    return Via(x=round(x0 + fx * W, 3), y=round(y0 + fy * H, 3), size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=net)


def seg(ax, ay, bx, by, w=0.2, net=None):
    return Segment(start_x=round(x0 + ax * W, 3), start_y=round(y0 + ay * H, 3), end_x=round(x0 + bx * W, 3),
                   end_y=round(y0 + by * H, 3), width=w, layer='B.Cu', net_id=net or other)


left, right = via(.36, .45, mine), via(.64, .45, mine)
pcb.vias.extend([left, right])
bump_copper_epoch(pcb)
kept = lambda: pfm.kept_fill(pcb, high, pfm.get_zone_model(pcb, high))
model, moved, took = pfm.ZoneFillModel(pcb, low), 0, 0
check('the model can be updated', model.can_update(pcb, low))
was = kept()


def step(label, fn):
    global model, was, moved, took
    fn()
    bump_copper_epoch(pcb)
    new = model.updated(pcb, low)
    fresh = pfm.ZoneFillModel(pcb, low)
    now = kept()
    if (now is None) != (was is None) or (now is not None and not now.same(was)):
        moved += 1
    was = now
    if new is None:
        check(f'B. {label}: updated in place of a rebuild', False)
    else:
        took += 1
        d = differences(new, fresh)
        check(f'A. {label}: equals a fresh build', not d, '; '.join(d))
    model = new or fresh


cut = seg(.5, .2, .5, .8, 0.3)
step('a track beside the higher pour', lambda: pcb.segments.append(seg(.1, .1, .2, .2)))
step('a track into it', lambda: pcb.segments.append(seg(.2, .5, .33, .5)))
step('a track that cuts it in two', lambda: pcb.segments.append(cut))
step('the via of one half ripped, so that half goes', lambda: (pcb.vias.remove(right), pcb.segments.append(seg(.8, .1, .85, .1))))
step('the via back', lambda: (pcb.vias.append(right), pcb.segments.append(seg(.8, .2, .85, .2))))
step('the cut ripped', lambda: pcb.segments.remove(cut))
step('both vias ripped', lambda: (pcb.vias.remove(left), pcb.vias.remove(right), pcb.segments.append(seg(.8, .3, .85, .3))))
step('both back', lambda: (pcb.vias.extend([left, right]), pcb.segments.append(seg(.8, .4, .85, .4))))
rng = random.Random(11)
laid = []
for k in range(24):
    def change():
        if laid and rng.random() < .35:
            pcb.segments.remove(laid.pop(rng.randrange(len(laid))))
        ax, ay = rng.uniform(.2, .8), rng.uniform(.2, .8)
        s = seg(ax, ay, ax + rng.uniform(-.15, .15), ay + rng.uniform(-.15, .15), rng.choice([.15, .2, .4]))
        laid.append(s)
        pcb.segments.append(s)
    step(f'random track {k}', change)
check('B. updated every time', took == 32, str(took))
check('B. what the higher pour keeps moved', moved >= 12, str(moved))

# C. another outline
high.polygon = [(x + .4, y) for x, y in high.polygon]
pcb.segments.append(seg(.1, .8, .2, .8))
bump_copper_epoch(pcb)
new = model.updated(pcb, low)
d = ['refused'] if new is None else differences(new, pfm.ZoneFillModel(pcb, low))
check('C. a higher pour whose outline moved: equals a fresh build', not d, '; '.join(d))
model = new
top = copy.copy(high)
top.net_id, top.net_name, top.priority = other, pcb.nets[other].name, high.priority + 1
top.polygon = [(x0 + .4 * W, y0 + .4 * H), (x0 + .55 * W, y0 + .4 * H), (x0 + .5 * W, y0 + .65 * H)]
pcb.vias.append(via(.48, .46, other))
for said, change in (('one more pour above', lambda: pcb.zones.append(top)), ('and gone again', lambda: pcb.zones.remove(top))):
    change()
    bump_copper_epoch(pcb)
    new = model.updated(pcb, low)
    d = ['refused'] if new is None else differences(new, pfm.ZoneFillModel(pcb, low))
    check(f'C. {said}: equals a fresh build', not d, '; '.join(d))
    model = new or pfm.ZoneFillModel(pcb, low)
# D. a teardrop
high.teardrop = True
high.polygon = [(x0 + .2 * W, y0 + .2 * H), (x0 + .2 * W + 1.2, y0 + .2 * H), (x0 + .2 * W + .6, y0 + .2 * H + 1.4)]
bump_copper_epoch(pcb)
model = pfm.ZoneFillModel(pcb, low)
step('D. a track beside a teardrop', lambda: pcb.segments.append(seg(.19, .19, .21, .19)))
n = model.query_component(*(sum(c) / 3 for c in zip(*high.polygon)))
check('D. no fill of the lower pour under it', n == 0, str(n))
second = copy.copy(high)
second.polygon = [(x + .5 * W, y + .1 * H) for x, y in high.polygon]
step('D. a second teardrop', lambda: pcb.zones.append(second))
middle = tuple(sum(c) / 3 for c in zip(*second.polygon))
check('D. no fill under it either', model.query_component(*middle) == 0)
step('D. it moves', lambda: setattr(second, 'polygon', [(x + 3.0, y) for x, y in second.polygon]))
check('D. where it was there is fill again, where it is there is none',
      (model.query_component(*middle) or 0) > 0 and model.query_component(middle[0] + 3.0, middle[1]) == 0)
step('D. the first one gone', lambda: pcb.zones.remove(high))
check('D. the ground where it stood is filled', (model.query_component(*(sum(c) / 3 for c in zip(*high.polygon))) or 0) > 0)
step('D. the last one gone', lambda: pcb.zones.remove(second))
step('D. the first one back, where there was none', lambda: pcb.zones.append(high))

# E. class clearances
gap = low.clearance if low.clearance is not None else pfm.defaults.PLANE_ZONE_CLEARANCE
setattr(pcb, pfm._NC_ATTR, {other: gap, mine: gap / 2, low.net_id: gap})
step('E. classes no larger than the clearance', lambda: pcb.segments.append(seg(.6, .1, .7, .1)))
setattr(pcb, pfm._NC_ATTR, {other: gap + .1})
check('E. a larger class is refused', not model.can_update(pcb, low))
model = pfm.ZoneFillModel(pcb, low)
step('E. and updated from a model that has it', lambda: pcb.segments.append(seg(.6, .15, .7, .15)))
setattr(pcb, pfm._NC_ATTR, {})
check('E. the class gone is refused', not model.can_update(pcb, low))

# F. one model, two boards
high.teardrop = False
high.polygon = [(x0 + .3 * W, y0 + .3 * H), (x0 + .7 * W, y0 + .32 * H), (x0 + .72 * W, y0 + .6 * H), (x0 + .28 * W, y0 + .62 * H)]
setattr(pcb, pfm._NC_ATTR, {})
twin = copy.copy(pcb)
twin.segments, twin.vias, twin.zones = list(pcb.segments), list(pcb.vias), list(pcb.zones)
for b in (pcb, twin):
    b.__dict__.pop(pfm._CACHE_ATTR, None)
bump_copper_epoch(pcb)
mine_ = pfm.ZoneFillModel(pcb, low)
twin.segments.append(seg(.45, .2, .55, .5, .3))
theirs = mine_.updated(twin, low)
bad = []
for k in range(12):
    for b, m in ((pcb, mine_), (twin, theirs)):
        bad += [f'{k}: {x}' for x in differences(m, pfm.ZoneFillModel(b, low))]
    b = pcb if k % 2 else twin
    if k % 3 == 2:
        b.segments.pop(rng.randrange(len(b.segments)))
    ax, ay = rng.uniform(.25, .75), rng.uniform(.25, .7)
    b.segments.append(seg(ax, ay, ax + rng.uniform(-.1, .1), ay + rng.uniform(-.1, .1), .2))
    bump_copper_epoch(b)
    if b is pcb:
        mine_ = mine_.updated(pcb, low)
    else:
        theirs = theirs.updated(twin, low)
    if mine_ is None or theirs is None:
        bad.append(f'{k}: refused')
        break
check('F. one model for two boards, both going on: each equals a fresh build', not bad, '; '.join(bad[:4]))

print('\nALL PASS' if not FAILS else f'\n{len(FAILS)} FAILED: ' + '; '.join(FAILS))
sys.exit(1 if FAILS else 0)
