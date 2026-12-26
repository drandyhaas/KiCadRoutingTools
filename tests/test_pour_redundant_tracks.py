#!/usr/bin/env python3
"""A poured net ships no track between copper its own pour already joins.

A route step lays a power net's tracks when the pour is cut there; later
copper (a straightened staircase, a rip) can open the pour again, and the
shipped board then carries tracks under the asked width beside a pour that
joins their ends anyway. pcb_modification.prune_pour_redundant_tracks drops
them, on the finished board (route.py's _late_pour_redundant_prune), held to
the joins KiCad's fill is sure to make (#1581) -- never to a pour that is not
really there.

What must hold:
  * a GND track between two pads the GND pour joins is removed;
  * a track that is the only way across a cut in the pour (here on a layer
    with no pour, between two vias) is kept, and the net stays connected;
    the stretches beside it that the pour joins anyway go;
  * locked copper, and copper outside ``removable_ids``, is never removed;
  * a track whose pour is pinched shut (a foreign track cutting the pour
    across) is kept;
  * the end-of-run pass strips the written file and leaves input copper
    alone, in whatever pieces the run's passes left it, and the plane
    finalize's the same; a track beside it, or across it, is the run's;
  * check_net_connectivity(stable_zone_hubs=True): excluding a track from the
    graph keeps the pour's joins between the pads, as a rebuild does.

    python3 -X utf8 tests/test_pour_redundant_tracks.py
"""
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what
          + ('' if cond or not detail else '  -- ' + detail))
    if not cond:
        FAILURES.append(what)


def board_text(tracks, cut=False):
    """Two GND decoupling-cap pads in a GND pour on F.Cu; `tracks` is the
    GND copper; `cut` lays a foreign track across the pour between them."""
    def fp(ref, x, y, pads):
        p = ''.join(f'    (pad "{n}" smd rect (at {px} {py}) (size 1 1) '
                    f'(layers "F.Cu") (net {nid} "{nm}"))\n'
                    for n, px, py, nid, nm in pads)
        return (f'  (footprint "T:{ref}" (layer "F.Cu") (at {x} {y})\n'
                f'    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") '
                f'(hide yes) (effects (font (size 1 1) (thickness 0.15))))\n'
                f'    (attr smd)\n{p}  )\n')
    names = ['GND', '+3V3', '/SIG']
    b = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
         ' (general (thickness 1.6))\n (paper "A4")\n'
         ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
         ' (setup (pad_to_mask_clearance 0))\n (net 0 "")\n')
    b += ''.join(f' (net {i + 1} "{n}")\n' for i, n in enumerate(names))
    b += fp('C1', 110, 110, [('1', 0, -1.5, 2, '+3V3'), ('2', 0, 0, 1, 'GND')])
    b += fp('C2', 130, 110, [('1', 0, -1.5, 2, '+3V3'), ('2', 0, 0, 1, 'GND')])
    b += tracks
    if cut:
        b += ('  (segment (start 120 100.2) (end 120 119.8) (width 0.3) '
              '(layer "F.Cu") (net 3))\n')
    b += ('  (zone (net 1) (net_name "GND") (layer "F.Cu") (hatch edge 0.5) '
          '(connect_pads yes (clearance 0.2))\n'
          '    (min_thickness 0.2) (filled_areas_thickness no) '
          '(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2))\n'
          '    (polygon (pts (xy 100.5 100.5) (xy 139.5 100.5) (xy 139.5 119.5) '
          '(xy 100.5 119.5))))\n')
    for x1, y1, x2, y2 in ((100, 100, 140, 100), (140, 100, 140, 120),
                           (140, 120, 100, 120), (100, 120, 100, 100)):
        b += (f'  (gr_line (start {x1} {y1}) (end {x2} {y2}) (layer "Edge.Cuts") '
              f'(stroke (width 0.05) (type solid)))\n')
    return b + ')\n'


def write(d, name, tracks, cut=False):
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board_text(tracks, cut))
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({"board": {"design_settings": {"rules": {"min_clearance": 0.2}}},
                   "net_settings": {"classes": [
                       {"name": "Default", "clearance": 0.2, "track_width": 0.2,
                        "via_diameter": 0.6, "via_drill": 0.3}]}}, f)
    return path


STRAIGHT = ('  (segment (start 110 110) (end 120 110) (width 0.2) (layer "F.Cu") (net 1))\n'
            '  (segment (start 120 110) (end 130 110) (width 0.2) (layer "F.Cu") (net 1))\n')
ACROSS = ('  (segment (start 110 110) (end 116 110) (width 0.2) (layer "F.Cu") (net 1))\n'
          '  (via (at 116 110) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))\n'
          '  (segment (start 116 110) (end 124 110) (width 0.2) (layer "B.Cu") (net 1))\n'
          '  (via (at 124 110) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))\n'
          '  (segment (start 124 110) (end 130 110) (width 0.2) (layer "F.Cu") (net 1))\n')


def prune(path, **kw):
    import contextlib
    import io
    from kicad_parser import parse_kicad_pcb
    from pcb_modification import prune_pour_redundant_tracks
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    gnd = {nid for nid, n in pcb.nets.items() if n.name == 'GND'}
    if kw.pop('locked', False):
        for s in pcb.segments:
            s.locked = True
    if kw.pop('none_removable', False):
        kw['removable_ids'] = set()
    removed, nets = prune_pour_redundant_tracks(pcb, scope_net_ids=gnd, **kw)
    return pcb, removed, nets


def connected(pcb, removed):
    from check_connected import check_net_connectivity
    nid = [i for i, n in pcb.nets.items() if n.name == 'GND'][0]
    gone = {id(s) for s in removed}
    r = check_net_connectivity(
        nid, [s for s in pcb.segments if s.net_id == nid and id(s) not in gone],
        [v for v in pcb.vias if v.net_id == nid], pcb.pads_by_net.get(nid, []),
        [z for z in pcb.zones if z.net_id == nid], pcb_data=pcb)
    return r.get('connected')


def main():
    d = tempfile.mkdtemp(prefix='pour_redundant_')
    try:
        pcb, removed, nets = prune(write(d, 'straight', STRAIGHT))
        check(len(removed) == 2 and nets == 1,
              'a track between two pads the pour joins is removed', f'{len(removed)} removed')
        check(connected(pcb, removed), '...and the net stays connected by the pour')

        pcb, removed, _ = prune(write(d, 'across', ACROSS, cut=True))
        layers = sorted(s.layer for s in removed)
        check('B.Cu' not in layers, 'the run across the cut (no pour on its layer) is kept',
              str(layers))
        check(connected(pcb, removed), '...and the net stays connected')
        check(layers == ['F.Cu', 'F.Cu'],
              '...while the stretches the pour joins anyway go', str(layers))

        pcb, removed, _ = prune(write(d, 'cut', STRAIGHT, cut=False), locked=True)
        check(not removed, 'locked copper is never removed')
        pcb, removed, _ = prune(write(d, 'cut2', STRAIGHT), none_removable=True)
        check(not removed, 'copper outside removable_ids is never removed')

        # the foreign track cuts the pour in two: the straight GND track then
        # crosses it (a short, but this is about the pour) and is the only
        # join -- it must stay
        pcb, removed, _ = prune(write(d, 'pinched', STRAIGHT, cut=True))
        check(not removed, 'a track across a pour cut shut is kept',
              f'{len(removed)} removed')

        # stable_zone_hubs: the pour's joins survive excluding a track end
        import contextlib
        import io
        from kicad_parser import parse_kicad_pcb
        from check_connected import check_net_connectivity, analyze_conn_excluding
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(write(d, 'hubs', STRAIGHT))
        segs = [s for s in pcb.segments if s.net_id == 1]
        args = (1, segs, [], pcb.pads_by_net.get(1, []), [z for z in pcb.zones if z.net_id == 1])
        g = check_net_connectivity(*args, pcb_data=pcb, return_graph=True,
                                   stable_zone_hubs=True)['graph']
        check(analyze_conn_excluding(g, {0, 1})['connected'],
              'stable_zone_hubs: excluding the tracks leaves the pads joined by the pour')
        r = check_net_connectivity(1, [], [], args[3], args[4], pcb_data=pcb)
        check(r['connected'], '...as a rebuild without them says')

        # the end-of-run pass on a written file
        import route
        from collections import Counter
        from improvement_gate import copper_signature
        from kicad_parser import parse_kicad_pcb
        out = write(d, 'late', STRAIGHT)
        n = route._late_pour_redundant_prune(None, out, False, None, None, {},
                                             {'GND'}, False)
        b = parse_kicad_pcb(out)
        left = [s for s in b.segments if b.nets[s.net_id].name == 'GND']
        check(n == 2 and not left, 'the end-of-run pass strips the written file',
              f'{n} removed, {len(left)} left')
        out = write(d, 'late_input', STRAIGHT)
        b = parse_kicad_pcb(out)
        sig = copper_signature(b.segments, b.vias, {i: x.name for i, x in b.nets.items()}.get)
        n = route._late_pour_redundant_prune(None, out, False, None, None, sig,
                                             {'GND'}, False)
        check(n == 0, 'input copper (in the input signature) is left alone', f'{n} removed')
        one = '  (segment (start 110 110) (end 130 110) (width 0.2) (layer "F.Cu") (net 1))\n'
        half = {'GND': Counter({k: 1 for k in sig['GND'] if k[2] == (110.0, 110.0)})}
        for name, given, laid in (('joined into one piece', sig, None), ('joined to a piece of the run', half, None),
                                  ("the finalize's, joined into one piece", {}, sig)):
            out = write(d, 'late_one', one)
            n = route._late_pour_redundant_prune(None, out, False, None, None, given, {'GND'}, False,
                                                 finalize_laid=laid)
            check(n == 0, f'input copper {name} is left alone' if laid is None else f'{name}: left alone too',
                  f'{n} removed')
        for name, tracks in (('beside', '  (segment (start 110 110.3) (end 130 110.3) (width 0.2) (layer "F.Cu") (net 1))\n'),
                             ('across', '  (segment (start 120 108) (end 120 112) (width 0.2) (layer "F.Cu") (net 1))\n')):
            out = write(d, 'late_' + name, one + tracks)
            n = route._late_pour_redundant_prune(None, out, False, None, None, sig, {'GND'}, False)
            check(n == 1, f"a track of the run {name} the input's goes", f'{n} removed')
    finally:
        shutil.rmtree(d, ignore_errors=True)
    if FAILURES:
        print(f'\n{len(FAILURES)} FAILED: {FAILURES}')
        sys.exit(1)
    print('\nall checks passed')


if __name__ == '__main__':
    main()
