#!/usr/bin/env python3
"""#2143: one shared via per bus net under a chip mirrored on the other face.

`mirror_pads.lay_mirror_pads`, as route.py calls it, on small boards:
* two mirrored pairs side by side: every bus net gets one via per pair, a stub
  on each face and an inner trunk; pins that face the same net get nothing;
* the same under rules far from the defaults, declared by the board: KiCad's
  own DRC finds nothing on the laid copper (skipped without kicad-cli);
* pins swapped along a column, net-class vias, layer costs, blind vias;
* no mirrored pair (parts on one face, a back part one pin off, an array with
  few nets), or a file without a layer table: nothing laid, nothing printed, the
  board object unchanged.
"""
import contextlib
import io
import itertools
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402
from geometry_utils import segments_intersect  # noqa: E402

CX, CY, PITCH, COL, PAIR_DX = 110.0, 110.0, 0.8, 5.0, 15.0
BOX = (CX - 12, CY - 8, CX + PAIR_DX + 12, CY + 8)
RULES = {'track': 0.18, 'clearance': 0.1016, 'via': 0.6, 'drill': 0.3, 'edge': 0.5}
HOSTILE = {'track': 0.3, 'clearance': 0.25, 'via': 0.9, 'drill': 0.45, 'edge': 1.0}


def board(bus_rows=5, faces=('F.Cu', 'B.Cu'), back_dy=0.0, twist=False):
    """Two pairs. `bus_rows` rows carry two bus nets each (a back pin has the
    net of the other column, or with `twist` of the row beside it); two more
    rows face their own net."""
    ids, body, n = {}, '', bus_rows + 2
    for i in range(2):
        for face, layer in enumerate(faces):
            x, y0, pads = CX + i * PAIR_DX, CY + face * back_dy, ''
            for k in range(n):
                for side in (0, 1):
                    row, col = (k ^ face, side) if twist else (k, side ^ face)
                    name = f'BUS{row}_{col}' if k < bus_rows else f'D{i}_{k}_{side}'
                    nid = ids.setdefault(name, len(ids) + 1)
                    pads += (f'(pad "{1 + k + side * n}" smd rect (at {(-COL, COL)[side]} '
                             f'{(k - (n - 1) / 2) * PITCH:.4f}) (size 1.5 0.458) '
                             f'(layers "{layer}") (net {nid} "{name}"))\n')
            body += (f'(footprint "t:U" (layer "{layer}") (at {x} {y0})\n'
                     f'(property "Reference" "U{1 + 2 * i + face}" (at 0 -5 0) (layer "F.SilkS")'
                     f' (effects (font (size 1 1) (thickness 0.15))))\n{pads})\n')
    nets = '(net 0 "")\n' + ''.join(f'(net {v} "{k}")\n' for k, v in ids.items())
    return ('(kicad_pcb (version 20241229) (generator "test_2143") (general (thickness 1.6))\n'
            '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
            f' (44 "Edge.Cuts" user))\n{nets}{body}'
            f'(gr_rect (start {BOX[0]} {BOX[1]}) (end {BOX[2]} {BOX[3]})'
            ' (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))\n)\n')


def lay(d, name, text, q=RULES, **over):
    from kicad_parser import parse_kicad_pcb
    from mirror_pads import lay_mirror_pads
    from routing_config import GridRouteConfig
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': q['clearance'], 'min_track_width': q['track'],
            'min_via_diameter': q['via'], 'min_through_hole_diameter': q['drill'],
            'min_copper_edge_clearance': q['edge'], 'min_hole_clearance': q['clearance'],
            'min_hole_to_hole': q['clearance']}}},
            'net_settings': {'classes': [{
                'name': 'Default', 'clearance': q['clearance'], 'track_width': q['track'],
                'via_diameter': q['via'], 'via_drill': q['drill']}]}}, f)
    pcb = parse_kicad_pcb(evidence(path))
    cfg = GridRouteConfig(track_width=q['track'], clearance=q['clearance'], via_size=q['via'],
                          via_drill=q['drill'], grid_step=0.1, board_edge_clearance=q['edge'],
                          **{'layers': ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], **over})
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        vias, segs = lay_mirror_pads(pcb, cfg, [n for n in pcb.nets if n])
    return pcb, vias, segs, log.getvalue(), path


def kicad_drc(pcb, vias, segs, path):
    """KiCad's violations that name laid copper; None without kicad-cli."""
    from kicad_oracle import find_kicad_cli
    from kicad_writer import generate_segment_sexpr, generate_via_sexpr
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    laid = [generate_via_sexpr(v.x, v.y, v.size, v.drill, v.layers, v.net_id,
                               net_name=pcb.nets[v.net_id].name) for v in vias]
    laid += [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer,
                                    s.net_id, net_name=pcb.nets[s.net_id].name) for s in segs]
    with open(path, encoding='utf-8') as f:
        text = f.read().rstrip()[:-1]
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text + '\n'.join(laid) + '\n)\n')
    rep = path + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '--output', rep, path],
                   capture_output=True, timeout=300,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(evidence(rep, 'kicad-cli DRC report'), encoding='utf-8') as f:
        found = json.load(f)['violations']
    ours = set(re.findall(r'[(]uuid "([^"]+)"[)]', ''.join(laid)))
    assert ours, 'laid copper carries no uuid: the DRC filter would be vacuous'
    # A dangling end is unfinished, for the router to complete, not a violation.
    return [v['type'] for v in found if v['type'] not in ('via_dangling', 'track_dangling')
            and any(i.get('uuid') in ours for i in v['items'])]


def main():
    errs = []
    with tempfile.TemporaryDirectory(prefix='t_mirror_') as d:
        for name, q in (('plain', RULES), ('hostile', HOSTILE)):
            pcb, vias, segs, log, path = lay(d, name, board(), q)
            per = {}
            for v in vias:
                per.setdefault(pcb.nets[v.net_id].name, []).append(v)
            trunks = {s.net_id for s in segs if s.layer.startswith('In')}
            stubs = {(s.net_id, s.layer) for s in segs if not s.layer.startswith('In')}
            print(f"  {name}: {len(vias)} vias, {len(segs)} tracks, {len(trunks)} trunks")
            if any(not n.startswith('BUS') or len(v) > 2 for n, v in per.items()):
                errs.append(f"{name}: a net got a via it should not have")
            if any((v.size, v.drill) != (q['via'], q['drill']) for v in vias) \
                    or any(s.width != q['track'] for s in segs):
                errs.append(f"{name}: a size is not the board's")
            if name == 'plain' and not (len(vias) == 20 and len(trunks) == 10 and len(stubs) == 20):
                errs.append(f"{name}: expected 20 vias, 10 trunks and stubs of 10 nets on both faces")
            if not vias or 'Mirrored parts' not in log:
                errs.append(f"{name}: nothing laid, the check is vacuous")
            bad = kicad_drc(pcb, vias, segs, path)
            print(f"  {name}: KiCad DRC " + ('skipped, no kicad-cli' if bad is None else f'{len(bad)}'))
            if bad:
                errs.append(f"{name}: KiCad DRC {bad}")
        # Pins swapped along a column: stubs that would cross are not laid.
        pcb, vias, segs, _, _ = lay(d, 'twist', board(bus_rows=6, twist=True))
        cross = sum(a.layer == b.layer and a.net_id != b.net_id and segments_intersect(
            a.start_x, a.start_y, a.end_x, a.end_y, b.start_x, b.start_y, b.end_x, b.end_y)
            for a, b in itertools.combinations(segs, 2))
        print(f"  twist: {len(vias)} vias, {len(segs)} tracks, {cross} crossings")
        if not segs or cross:
            errs.append(f"twist: {len(segs)} tracks laid, {cross} crossings of two nets")
        # A net class's own via, the cheaper inner layer, and no copper at all
        # where a face is forbidden or vias do not reach both faces.
        pcb, vias, segs, _, _ = lay(d, 'class', board(), net_via_sizes={1: (0.8, 0.4)},
                                    layer_costs=[1.0, 3.0, 1.0, 1.0])
        if {(v.size, v.drill) for v in vias if v.net_id == 1} != {(0.8, 0.4)}:
            errs.append("class: the net's own via size is not used")
        if sum(s.layer == 'In2.Cu' for s in segs) <= sum(s.layer == 'In1.Cu' for s in segs):
            errs.append("class: trunks do not prefer the cheaper layer")
        for name, over in (('no_back', {'layer_costs': [1.0, 1.0, 1.0, -1.0]}),
                           ('blind', {'via_span': ('F.Cu', 'In1.Cu'), 'via_span_type': 'blind'})):
            _, vias, segs, _, _ = lay(d, name, board(), **over)
            if vias or segs:
                errs.append(f"{name}: laid copper the call does not allow")
        for name, text in (('one_face', board(faces=('F.Cu',))), ('one_pin_off', board(back_dy=PITCH)),
                           ('array', board(bus_rows=1)),
                           ('no_layer_table', re.sub(r'\(layers \(0 .*\n', '', board()))):
            pcb, vias, segs, log, _ = lay(d, name, text)
            if vias or segs or pcb.vias or pcb.segments or log:
                errs.append(f"{name}: laid copper or printed on a board without a mirrored pair")
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
