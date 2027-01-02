"""The anneal knows where a part lets no other part's copper in past its courtyard.

An antenna drawn in copper beyond its courtyard, a fiducial whose pad asks for
1 mm around it: the seat refuses a pad there (`LegalityContext.pair_shortfall`),
and the anneal, which paired parts by their courtyards alone, called such an
arrangement clean. So a run ended with parts to move, or was begun again for
them. Now it charges a part beside such a one just where the seat refuses their
copper (but for a few hundredths of a mm2 at a rounded corner: the anneal
measures in boxes).
"""
import contextlib
import io
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_router', 'py_placer'):
    sys.path.insert(0, os.path.join(ROOT, _p))

from kicad_parser import parse_kicad_pcb                    # noqa: E402
from placement.quench import QuenchState                    # noqa: E402
from placement.simple import Model                          # noqa: E402
from placement.simple_anneal import _place                  # noqa: E402

FAILS = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}  {name}"
          + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def beside(board, owner, ref, reach):
    """`ref` at 1500 random poses up to `reach` mm from `owner`'s copper, the
    other parts away: what the seat says of the two and what the anneal
    charges for them."""
    path = os.path.join(ROOT, 'kicad_files', board)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        st = QuenchState(parse_kicad_pcb(path), path, 0.2, 0.3)
        zero = dict.fromkeys(('crossing_weight', 'claim_weight', 'decap_weight', 'group_weight'), 0.0)
        pl = Model(st, st.pcb_data, rails=set(), claims=[], decaps=[], supply={}, decap_pins={},
                   groups=[], **zero).placement(list(st.parts))
    ctx, home = st.legality_ctx, st.parts[owner]
    for i, r in enumerate(sorted(st.parts)):
        if r not in (owner, ref):
            _place(st, r, 1000.0 + 60.0 * i, 1000.0, st.parts[r].rot)
    where = (home.x, home.y, home.rot)
    copper = [g.extent(*where) for g in (ctx.parts.get(owner), ctx.graphics.get(owner)) if g is not None]
    x0, y0 = (min(q[k] for q in copper) - reach for k in (0, 1))
    x1, y1 = (max(q[k] for q in copper) + reach for k in (2, 3))
    court, rng, rows = home.rect(), random.Random(7), []
    for _ in range(1500):
        rot = rng.choice((0.0, 90.0))
        st.parts[ref].ensure_rotation(rot)
        _place(st, ref, rng.uniform(x0, x1), rng.uniform(y0, y1), rot)
        p = st.parts[ref]
        q = p.rect()
        if max(q[0] - court[2], court[0] - q[2], q[1] - court[3], court[1] - q[3]) < st.clearance:
            continue            # the courtyards speak for these
        said = ctx.pair_shortfall(ref, owner, pose_a=(p.x, p.y, p.rot))
        with_it = pl.sync().core.overlap(pl.ids([ref]))
        _place(st, owner, 900.0, 900.0, home.rot)
        alone = pl.sync().core.overlap(pl.ids([ref]))
        _place(st, owner, *where)
        rows.append((said.pad > 1e-3 or said.gpad > 1e-3 or said.gstack, with_it - alone))
    return rows


def main():
    for what, board, owner, ref in (
            ('a drawn antenna', 'watchy.kicad_pcb', 'AE1', 'R1'),
            ('a fiducial that asks for 1 mm', 'esp_prog.kicad_pcb', 'Ref*', 'R4')):
        rows = beside(board, owner, ref, 1.5)
        refused = [v for said, v in rows if said]
        free = [v for said, v in rows if not said]
        ok(f'{what}: poses of both kinds', len(refused) > 50 and len(free) > 50, (len(refused), len(free)))
        ok(f'{what}: all the seat refuses are charged', all(v > 1e-6 for v in refused),
           sum(v <= 1e-6 for v in refused))
        ok(f'{what}: what it admits is not, but for a rounded corner', max(free) < 0.05, max(free))
    print('ALL PASS' if not FAILS else f'FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
