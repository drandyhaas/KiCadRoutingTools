#!/usr/bin/env python3
"""The under-pad fan-out drops both vias of a pair on one side of its pad row.

A row whose vias are wider than the pitch lets them alternate, one pad outward,
the next inward. For the two pads of a pair that put the row itself between the
members, and the pair step found no start where the two run side by side. On two
facing rows of pairs with a ground pad between them, under plain and under hostile
board rules:
* every pad gets its via, and both of a pair lie on the same side of the row;
* where copper takes the room for the second via on that side, it still gets one,
  across the row, as before: the wish costs no pad its escape;
* where the pitch lets every via lie on its own pad, off the grid as pads are, they
  all lie there: a via off its pad's middle by the grid alone is on no side;
* KiCad's own DRC under the board's rules finds nothing on the laid copper
  (exit 77, skipped, without kicad-cli, once the rest has passed).
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests')]
from run_utils import evidence  # noqa: E402

CX, CY, PAIRS = 120.0, 120.0, 5
# pitch, pad across and along the escape, half the rows' distance, how far out the nearest via site is, and the board's rules
PLAIN = dict(pitch=0.4, wide=0.2, long=0.7, half=2.0, site=0.9, track=0.13, clearance=0.1, via=0.45, drill=0.2)
HOSTILE = dict(pitch=0.9, wide=0.4, long=1.5, half=4.5, site=1.75, track=0.3, clearance=0.25, via=0.95, drill=0.45)


def board(path, q, wall=False):
    """Two rows, each GND P N GND P N .. GND; every net again on a part far off."""
    ids, near, far = {'GND': 1}, '', ''
    n = 3 * PAIRS + 1
    for row in (0, 1):
        for k in range(n):
            name = 'GND' if k % 3 == 0 else f"D{row}{k // 3}_{'PN'[k % 3 - 1]}"
            nid = ids.setdefault(name, len(ids) + 1)
            x, y = (k - (n - 1) / 2) * q['pitch'], (-1, 1)[row] * q['half']
            near += (f'(pad "{1 + k + row * n}" smd rect (at {x:.4f} {y}) (size {q["wide"]} {q["long"]}) '
                     f'(layers "F.Cu" "F.Mask" "F.Paste") (net {nid} "{name}"))\n')
            far += (f'(pad "{1 + k + row * n}" smd rect (at {2 * x:.4f} {y}) (size {q["wide"]} {q["long"]}) '
                    f'(layers "F.Cu" "F.Mask" "F.Paste") (net {nid} "{name}"))\n')
    parts = ''.join(f'(footprint "t:J" (layer "F.Cu") (at {CX} {y})\n(property "Reference" "{ref}" (at 0 0 0) '
                    f'(layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))\n{pads})\n'
                    for ref, y, pads in (('J1', CY, near), ('J2', CY + 8 * q['half'], far)))
    ids['WALL'] = len(ids) + 1
    # (foreign copper out from the upper row's first pair: it leaves the nearest site for a via there, and no second one further out)
    copper = ''
    if wall:
        near_y = CY - q['half'] - q['site'] - q['via'] / 2 - q['clearance'] - q['track'] / 2
        for k in (1, 2):
            x = CX + (k - (n - 1) / 2) * q['pitch']
            copper += (f'(segment (start {x:.4f} {near_y:.4f}) (end {x:.4f} {CY - 3 * q["half"] + 0.7:.4f}) (width {q["track"]}) '
                       f'(layer "B.Cu") (net {ids["WALL"]}) (uuid "00000000-0000-0000-0000-00000000000{k}"))\n')
    half = n * q['pitch'] + 3
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('(kicad_pcb (version 20241229) (generator "test_pair_vias") (general (thickness 1.6))\n'
                '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
                ' (1 "F.Mask" user) (13 "F.Paste" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))\n(net 0 "")\n'
                + ''.join(f'(net {v} "{k}")\n' for k, v in ids.items()) + parts + copper
                + f'(gr_rect (start {CX - half} {CY - 3 * q["half"]}) (end {CX + half} {CY + 11 * q["half"]})'
                  ' (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': q['clearance'], 'min_track_width': q['track'], 'min_via_diameter': q['via'],
            'min_through_hole_diameter': q['drill'], 'min_hole_clearance': q['clearance'],
            'min_hole_to_hole': q['clearance'], 'min_copper_edge_clearance': 0.5}}},
            'net_settings': {'classes': [{'name': 'Default', 'clearance': q['clearance'], 'track_width': q['track'],
                                          'via_diameter': q['via'], 'via_drill': q['drill']}]}}, f)


def fan(path, q):
    """(the vias' offsets across their row by net, the nets dropped, {uuids laid})"""
    from kicad_parser import parse_kicad_pcb
    from kicad_writer import add_tracks_and_vias_to_pcb
    from qfn_fanout import generate_qfn_fanout
    pcb = parse_kicad_pcb(evidence(path))
    with contextlib.redirect_stdout(io.StringIO()):
        tracks, vias, dropped = generate_qfn_fanout(
            pcb.footprints['J1'], pcb, net_filter=['D*'], layer='F.Cu', track_width=q['track'],
            clearance=q['clearance'], grid_step=0.05, escape_method='underpad', via_size=q['via'],
            via_drill=q['drill'], allow_via_in_pad=True)
        names = {i: n.name for i, n in pcb.nets.items()}
        had = set(re.findall(r'uuid "([^"]+)"', open(path, encoding='utf-8').read()))
        add_tracks_and_vias_to_pcb(path, path, tracks, vias, net_id_to_name=names)
    ours = set(re.findall(r'uuid "([^"]+)"', open(path, encoding='utf-8').read())) - had
    return {names[v['net_id']]: v['y'] - CY - (-1, 1)[names[v['net_id']][1] == '1'] * q['half'] for v in vias}, dropped, ours


def kicad_drc(path, ours):
    """KiCad's violations that name laid copper; None without kicad-cli."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    assert ours, 'laid copper carries no uuid: the DRC filter would be vacuous'
    rep = path + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '--output', rep, path], capture_output=True,
                   timeout=300, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(evidence(rep, 'kicad-cli DRC report'), encoding='utf-8') as f:
        found = json.load(f)['violations']
    # (a dangling end is for the router to complete)
    return [v['type'] for v in found if v['type'] not in ('via_dangling', 'track_dangling')
            and any(i.get('uuid') in ours for i in v['items'])]


def main():
    errs, no_kicad = [], False
    with tempfile.TemporaryDirectory(prefix='t_pair_vias_') as d:
        for rules, q in (('plain', PLAIN), ('hostile', HOSTILE)):
            for case in ('open', 'walled', 'roomy'):
                path, what = os.path.join(d, f'{rules}_{case}.kicad_pcb'), f'{rules} rules, {case}'
                if case == 'roomy':
                    q = dict(q, pitch=2.5 * q['via'], wide=1.2 * q['via'], half=q['half'] + 0.01)
                board(path, q, wall=case == 'walled')
                off, dropped, ours = fan(path, q)
                pairs = sorted({n[:-1] for n in off})
                split = [p[:-1] for p in pairs if off.get(p + 'P', 0) * off.get(p + 'N', 0) <= 0] if case != 'roomy' else []
                stray = [n for n, d in sorted(off.items()) if abs(d) > 0.025 + 1e-6] if case == 'roomy' else []
                bad = kicad_drc(path, ours)
                no_kicad |= bad is None
                print(f"  {what}: {len(off)} vias, dropped {dropped or 'none'}, pairs with a via on each side of the row: "
                      f"{split or 'none'}, KiCad DRC {'skipped' if bad is None else bad or 'clean'}")
                if dropped or len(off) != 4 * PAIRS:
                    errs.append(f'{what}: a pad got no via')
                if split != (['D00'] if case == 'walled' else []):
                    errs.append(f'{what}: split pairs {split}')
                if stray:
                    errs.append(f'{what}: vias off their pads {stray}')
                if bad:
                    errs.append(f'{what}: KiCad DRC {bad}')
    if errs:
        print('FAIL: ' + '; '.join(errs))
        return 1
    print("PASS: a pair's fan-out vias lie on one side of its pad row" + (' (KiCad DRC skipped)' if no_kicad else ''))
    if no_kicad:
        print('SKIP: no kicad-cli for the last check')
    return 77 if no_kicad else 0


if __name__ == '__main__':
    raise SystemExit(main())
