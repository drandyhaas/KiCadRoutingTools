"""A proximity claim's (and a link's) own `weight` in the intent.

Every `proximity[]` claim used to be priced at the same global weights
(`--claim-weight` for its distance, `--claim-limit-weight` per mm past its
`max_mm`), so an intent had no way to say that one claim matters more than
another: a part pulled two ways by two claims settled wherever the two equal
prices balanced. An optional `weight` on the row multiplies both of that
claim's priced terms (default 1, the old behaviour); `links[]` rows take the
same key, a multiplier on the link's `within` term.

A synthetic board: U1 and U2 locked 40 mm apart, R1 free with one pad on a
net of each, and R1 claimed near BOTH (max 2 mm each), so the two claims
cannot both hold. Pinned here:

  1. the loader accepts `weight` on a proximity and a link row and refuses
     0, a negative, NaN/inf and a bool;
  2. with the U2 claim weighted 20, place_simple seats R1 by U2; with the
     U1 claim weighted 20, by U1 -- the weight, not the row order, decides.

    python3 tests/test_proximity_claim_weight.py
"""
import json
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_placer', 'py_router', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _p))

from run_utils import check as run_check, tool      # noqa: E402

FAILS = []
NETS = ['GND', 'NA', 'NB']
ID = {n: i + 1 for i, n in enumerate(NETS)}


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  ({detail})" if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def _fp(ref, x, y, pads, locked=False):
    out = [f'  (footprint "R:R_0603"' + (' (locked yes)' if locked else '')
           + f' (layer "F.Cu") (at {x} {y})',
           f'    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") '
           f'(hide yes))',
           '    (fp_rect (start -1.5 -0.8) (end 1.5 0.8) (stroke (width 0.05) '
           '(type default)) (layer "F.CrtYd"))']
    for k, net in enumerate(pads):
        out.append(f'    (pad "{k + 1}" smd rect (at {-0.8 + k * 1.6:.2f} 0) '
                   f'(size 0.8 0.9) (layers "F.Cu" "F.Paste" "F.Mask") '
                   f'(net {ID[net]} "{net}"))')
    return '\n'.join(out) + '\n  )\n'


def _board(path):
    parts = [_fp('U1', 10, 20, ['NA', 'GND'], locked=True),
             _fp('U2', 50, 20, ['NB', 'GND'], locked=True),
             _fp('R1', 30, 30, ['NA', 'NB'])]
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "tcw")\n'
                 '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) '
                 '(44 "Edge.Cuts" user))\n  (net 0 "")\n'
                 + ''.join(f'  (net {ID[n]} "{n}")\n' for n in NETS)
                 + '  (gr_rect (start 0 0) (end 60 40) (stroke (width 0.1) '
                 '(type default)) (layer "Edge.Cuts"))\n'
                 + ''.join(parts) + ')\n')


def _intent(w1, w2):
    rows = [{'ref': 'R1', 'near': 'U1', 'max_mm': 2.0},
            {'ref': 'R1', 'near': 'U2', 'max_mm': 2.0}]
    for row, w in zip(rows, (w1, w2)):
        if w is not None:
            row['weight'] = w
    from placement import floorplan as fp
    return {'schema': fp.SCHEMA_VERSION, 'kind': fp.KIND, 'units': 'mm',
            'proximity': rows}


def _loader():
    from placement import floorplan as fp
    base = _intent(None, 3)
    base['links'] = [{'name': 'l', 'a': ['U1'], 'b': ['R1'], 'max_mm': 5,
                      'weight': 2.5}]
    try:
        intent = fp.intent_from_dict(base)
        ok = intent.links[0]['weight'] == 2.5
        why = repr(intent.links)
    except Exception as e:            # noqa: BLE001
        ok, why = False, repr(e)
    check('1. the loader accepts a proximity and a link weight', ok, why)
    for bad in (0, -1, float('nan'), float('inf'), True, 'x'):
        for where in ('proximity', 'links'):
            doc = _intent(None, None)
            if where == 'proximity':
                doc['proximity'][0]['weight'] = bad
            else:
                doc['links'] = [{'name': 'l', 'a': ['U1'], 'b': ['R1'],
                                 'max_mm': 5, 'weight': bad}]
            try:
                fp.intent_from_dict(doc)
                refused = False
            except fp.IntentError as e:
                refused = 'weight' in str(e)
            check(f'...and refuses {where} weight {bad!r}', refused)


def _seat(tmp, board, w1, w2):
    ip = os.path.join(tmp, f'intent_{w1}_{w2}.json')
    with open(ip, 'w', encoding='utf-8') as fh:
        json.dump(_intent(w1, w2), fh)
    groups = os.path.join(tmp, 'groups.json')
    with open(groups, 'w', encoding='utf-8') as fh:
        json.dump({'schema': 1, 'groups': [
            {'name': 'all', 'refs': ['U1', 'U2', 'R1']}]}, fh)
    out = os.path.join(tmp, f'placed_{w1}_{w2}.kicad_pcb')
    run_check([sys.executable, tool('place_simple.py'), board, out,
               '--groups', groups, '--intent', ip, '--seed', '0'], accept=True)
    from kicad_parser import parse_kicad_pcb
    fp_ = parse_kicad_pcb(out).footprints
    r = fp_['R1']
    return (math.dist((r.x, r.y), (fp_['U1'].x, fp_['U1'].y)),
            math.dist((r.x, r.y), (fp_['U2'].x, fp_['U2'].y)))


def main():
    _loader()
    tmp = tempfile.mkdtemp(prefix='tcw_')
    try:
        board = os.path.join(tmp, 'b.kicad_pcb')
        _board(board)
        d1, d2 = _seat(tmp, board, None, 20)
        check('2. the U2 claim weighted 20: R1 seats by U2', d2 < d1,
              f"R1 {d1:.2f} mm from U1, {d2:.2f} mm from U2")
        d1, d2 = _seat(tmp, board, 20, None)
        check('...and the U1 claim weighted 20: R1 seats by U1', d1 < d2,
              f"R1 {d1:.2f} mm from U1, {d2:.2f} mm from U2")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        return 1
    print("all checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
