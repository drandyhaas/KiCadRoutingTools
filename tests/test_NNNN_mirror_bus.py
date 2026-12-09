#!/usr/bin/env python3
"""Mirror pads: a bus through mirrored part pairs.

Two parts mirrored at the same place, one on the front and one on the back
(a memory chip pair, say), carry the same bus nets on pins that face each
other through the board. Routed pin by pin, every pin takes its own via and
the bus is dense with them.

KICAD_MIRROR_PADS gives each bus net one through via per mirrored part pair:
the vias stand in row order in two staggered columns on the package centre
line, a stub joins each pad to its via on its own layer, and one straight
inner track per net joins the groups. After the route, a shared via whose
own net is still open leaves the board again. Loose front and back pads of
one net are not this stage's: it lays nothing for them.

Fixture 1, loose pads: one two-column part on the front, with back pads of
its nets one pin pitch away, right under a pin, 6 mm away and back to back
beside the board edge. No mirrored part pair: nothing is laid.
Fixture 2, groups: two mirrored part pairs side by side. Five rows carry
ten bus nets that run through all four parts; two more rows carry nets whose
front and back pins face each other at the same place (not a bus: no via).

Hostile rules: fixture 2 again under board rules far from the router's
defaults (clearance 0.25, tracks 0.3, vias 0.9/0.45, copper to edge 1.0 mm),
declared in the board's project file. Every limit the stage holds must be the
board's: KiCad's own DRC, under those rules, finds nothing on the laid copper
(skipped without kicad-cli).
"""
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence  # noqa: E402

KNOB = 'KICAD_MIRROR_PADS'
CX, CY = 110.0, 110.0
PITCH, PAD = 0.8, (1.5, 0.458)
SMALL = (0.6, 0.6)
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
VIA, CLR, EDGE = 0.6, 0.1016, 0.5
RULES = {'track': 0.18, 'clearance': CLR, 'via': VIA, 'drill': 0.3, 'edge': EDGE}
HOSTILE = {'track': 0.3, 'clearance': 0.25, 'via': 0.9, 'drill': 0.45, 'edge': 1.0}
# Fixture 1
COL, ROWS = 3.0, 8
BOX1 = (CX - 14, CY - 8, CX + 10, CY + 8)
EX, EY = BOX1[0] + 1.2, CY - 6.0
# Fixture 2
GCOL, GROWS, DATA, PAIR_DX = 5.0, 5, 2, 15.0
BOX2 = (CX - 12, CY - 8, CX + PAIR_DX + 12, CY + 8)


def _smd(num, x, y, net, name, layer, size=PAD):
    return (f'\t\t(pad "{num}" smd rect\n\t\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t\t(size {size[0]} {size[1]})\n\t\t\t(layers "{layer}")\n'
            f'\t\t\t(net {net} "{name}")\n\t\t)\n')


def _fp(ref, x, y, pads, layer):
    return (f'\t(footprint "test:{ref}"\n\t\t(layer "{layer}")\n'
            f'\t\t(at {x:.4f} {y:.4f})\n'
            f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -5 0)\n'
            f'\t\t\t(layer "F.SilkS")\n'
            f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n\t\t)\n'
            + ''.join(pads) + '\t)\n')


def _board(names, body, box):
    nets = ['(net 0 "")'] + [f'(net {1 + i} "{n}")' for i, n in enumerate(names)]
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test_NNNN_mirror_pads")\n'
            '\t(general\n\t\t(thickness 1.6)\n\t)\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n'
            '\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(44 "Edge.Cuts" user)\n\t)\n\t'
            + '\n\t'.join(nets) + '\n' + body +
            f'\t(gr_rect\n\t\t(start {box[0]:.4f} {box[1]:.4f})\n'
            f'\t\t(end {box[2]:.4f} {box[3]:.4f})\n'
            '\t\t(stroke (width 0.1) (type default))\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n)\n')


def _row(k):
    return (k - (ROWS - 1) / 2) * PITCH


def pairs_board():
    names = ([f'N{k}' for k in range(2 * ROWS)]
             + ['PA', 'PB', 'PC', 'PE', 'XA', 'XB', 'XC', 'XE', 'XF'])
    ids = {n: 1 + i for i, n in enumerate(names)}
    special = {(0, 2): 'PA', (1, 5): 'PB', (0, 6): 'PC'}     # (column, row) of U1
    u1 = []
    for k in range(ROWS):
        for c in (0, 1):
            net = special.get((c, k), f'N{k + c * ROWS}')
            u1.append(_smd(str(1 + k + c * ROWS), (-COL, COL)[c], _row(k), ids[net], net, 'F.Cu'))
    body = _fp('U1', CX, CY, u1, 'F.Cu')
    # J1 on the back: its PA pad sits one pin pitch below U1's PA pin.
    body += _fp('J1', CX - COL, CY + _row(3), [
        _smd('1', 0.0, 0.0, ids['PA'], 'PA', 'B.Cu', SMALL),
        _smd('2', 0.0, 1.0, ids['XA'], 'XA', 'B.Cu', SMALL)], 'B.Cu')
    # C1 on the back: its PB pad sits right under U1's PB pin.
    body += _fp('C1', CX + COL, CY + _row(5), [
        _smd('1', 0.0, 0.0, ids['PB'], 'PB', 'B.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XB'], 'XB', 'B.Cu', SMALL)], 'B.Cu')
    # R1 on the back: its PC pad is 6 mm from U1's PC pin.
    body += _fp('R1', CX - COL - 6.0, CY + _row(6), [
        _smd('1', 0.0, 0.0, ids['PC'], 'PC', 'B.Cu', SMALL),
        _smd('2', -1.0, 0.0, ids['XC'], 'XC', 'B.Cu', SMALL)], 'B.Cu')
    # E1 / E2 back to back, 1.2 mm from the board edge.
    body += _fp('E1', EX, EY, [
        _smd('1', 0.0, 0.0, ids['PE'], 'PE', 'F.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XE'], 'XE', 'F.Cu', SMALL)], 'F.Cu')
    body += _fp('E2', EX, EY, [
        _smd('1', 0.0, 0.0, ids['PE'], 'PE', 'B.Cu', SMALL),
        _smd('2', 1.0, 0.0, ids['XF'], 'XF', 'B.Cu', SMALL)], 'B.Cu')
    return _board(names, body, BOX1)


def groups_board():
    names = ([f'A{k}' for k in range(GROWS)] + [f'B{k}' for k in range(GROWS)]
             + [f'D{i}_{c}{k}' for i in range(2) for c in 'LR' for k in range(DATA)])
    ids = {n: 1 + i for i, n in enumerate(names)}
    body = ''
    n = GROWS + DATA
    for i in range(2):
        front, back = [], []
        for k in range(n):
            y = (k - (n - 1) / 2) * PITCH
            if k < GROWS:
                # The back part is the same part seen from below: a bus net
                # is on the same row in the other column.
                left, right = f'A{k}', f'B{k}'
                bleft, bright = right, left
            else:
                # Data: the facing pins carry the same net.
                left, right = f'D{i}_L{k - GROWS}', f'D{i}_R{k - GROWS}'
                bleft, bright = left, right
            front.append(_smd(str(1 + k), -GCOL, y, ids[left], left, 'F.Cu'))
            front.append(_smd(str(1 + k + n), GCOL, y, ids[right], right, 'F.Cu'))
            back.append(_smd(str(1 + k), GCOL, y, ids[bright], bright, 'B.Cu'))
            back.append(_smd(str(1 + k + n), -GCOL, y, ids[bleft], bleft, 'B.Cu'))
        x = CX + i * PAIR_DX
        body += _fp(f'U{1 + 2 * i}', x, CY, front, 'F.Cu') + _fp(f'U{2 + 2 * i}', x, CY, back, 'B.Cu')
    return _board(names, body, BOX2)


def _project(q):
    """A project file that declares the rules `q` as the board's own."""
    ring = (q['via'] - q['drill']) / 2
    return {'board': {'design_settings': {'rules': {
        'min_clearance': q['clearance'], 'min_track_width': q['track'],
        'min_via_diameter': q['via'], 'min_through_hole_diameter': q['drill'],
        'min_via_annular_width': ring, 'min_copper_edge_clearance': q['edge'],
        'min_hole_clearance': q['clearance'], 'min_hole_to_hole': q['clearance']}}},
        'net_settings': {'classes': [{
            'name': 'Default', 'clearance': q['clearance'], 'track_width': q['track'],
            'via_diameter': q['via'], 'via_drill': q['drill']}]}}


def _run(d, name, text, value='plan', q=RULES, proj=None, **cfg_kw):
    """The prepass as route.py calls it, twice, with the knob at `value` and
    the route given the board's rules `q` (project file `proj`, default the
    plain one), its net classes resolved as route.py resolves them."""
    import env_knobs
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = os.environ.get(KNOB)
    os.environ[KNOB] = value
    env_knobs.refresh()
    try:
        mode = env_knobs.MIRROR_PADS
        p = os.path.join(d, name + '.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(text)
        # The board's own copper-to-edge rule, in its project file.
        with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
            json.dump(proj or _project(q), f)
        pcb = parse_kicad_pcb(evidence(p))
        from list_nets import net_clearance_map_by_id
        classes = net_clearance_map_by_id(p, {nid: n.name for nid, n in pcb.nets.items()})
        cfg = GridRouteConfig(track_width=q['track'], clearance=q['clearance'],
                              via_size=q['via'], via_drill=q['drill'], grid_step=0.1,
                              # A second inner layer follows the back layer in a real run's list.
                              layers=list(LAYERS) + ['In2.Cu'],
                              net_clearances=classes, **cfg_kw)
        vias, segs, log = [], [], io.StringIO()
        from mirror_pads import mirror_pads_prepass
        nets = [n for n in pcb.nets if n]
        with contextlib.redirect_stdout(log):
            first = mirror_pads_prepass(pcb, cfg, nets, vias, segs)
            again = mirror_pads_prepass(pcb, cfg, nets, [], [])
    finally:
        if old is None:
            os.environ.pop(KNOB, None)
        else:
            os.environ[KNOB] = old
        env_knobs.refresh()
    return {'pcb': pcb, 'cfg': cfg, 'vias': vias, 'segs': segs, 'log': log.getvalue(),
            'mode': mode, 'first': first, 'again': again, 'path': p, 'text': text, 'q': q}


def _groups(pcb, nid):
    """Connected groups of a net's pads over its vias and segments."""
    pts = [(p.global_x, p.global_y, set(p.layers)) for p in pcb.pads_by_net[nid]]
    n_pads = len(pts)
    pts += [(v.x, v.y, None) for v in pcb.vias if v.net_id == nid]
    segs = [s for s in pcb.segments if s.net_id == nid]
    parent = list(range(len(pts) + len(segs)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for j, s in enumerate(segs):
        for ex, ey in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            for i, (x, y, layers) in enumerate(pts):
                if math.hypot(x - ex, y - ey) < 1e-3 and (layers is None or s.layer in layers):
                    parent[find(i)] = find(len(pts) + j)
            for k, t in enumerate(segs):
                if t.layer == s.layer and any(math.hypot(tx - ex, ty - ey) < 1e-3 for tx, ty in (
                        (t.start_x, t.start_y), (t.end_x, t.end_y))):
                    parent[find(len(pts) + k)] = find(len(pts) + j)
    return len({find(i) for i in range(n_pads)})


def _net_gap(r):
    """Smallest gap between the laid copper and copper of another net."""
    import mirror_pads as er
    vias, segs = r['vias'], r['segs']
    pads = [p for plist in r['pcb'].pads_by_net.values() for p in plist]
    gaps = []
    for v in vias:
        gaps += [er._pad_dist_pt(p, v.x, v.y) - v.size / 2 for p in pads if p.net_id != v.net_id]
        gaps += [math.hypot(w.x - v.x, w.y - v.y) - v.size / 2 - w.size / 2
                 for w in vias if w.net_id != v.net_id]
    for i, s in enumerate(segs):
        a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
        gaps += [er._pad_dist_seg(p, a, b) - s.width / 2 for p in pads
                 if p.net_id != s.net_id and s.layer in p.layers]
        gaps += [er._pt_seg(v.x, v.y, *a, *b) - v.size / 2 - s.width / 2
                 for v in vias if v.net_id != s.net_id]
        gaps += [er._seg_seg(a, b, (t.start_x, t.start_y), (t.end_x, t.end_y))
                 - s.width / 2 - t.width / 2
                 for t in segs[i + 1:] if t.net_id != s.net_id and t.layer == s.layer]
    return min(gaps) if gaps else None


def _edge_gap(r, box):
    """Smallest distance from the laid copper to the board outline."""
    def inside(x, y, half):
        return min(x - box[0], box[2] - x, y - box[1], box[3] - y) - half
    gaps = [inside(v.x, v.y, v.size / 2) for v in r['vias']]
    for s in r['segs']:
        gaps += [inside(x, y, s.width / 2) for x, y in
                 ((s.start_x, s.start_y), (s.end_x, s.end_y))]
    return min(gaps) if gaps else None


def _common(r, box, what, errs):
    print(f"  {r['log'].splitlines()[0]}")
    gap, edge, rule = _net_gap(r), _edge_gap(r, box), r['q']['edge']
    print(f"  {what}: {len(r['vias'])} via(s), {len(r['segs'])} segment(s), smallest gap "
          f"between nets {'-' if gap is None else format(gap, '.3f')} mm, to the edge "
          f"{'-' if edge is None else format(edge, '.3f')} mm")
    if gap is None or gap < r['cfg'].clearance - 1e-6:
        errs.append(f"{what}: copper of two nets is closer than the clearance ({gap})")
    # The outline is drawn 0.1 mm wide: its copper side is 0.05 mm inside.
    if edge is None or edge < rule - 1e-6:
        errs.append(f"{what}: copper is {edge} mm from the board edge, the rule is {rule}")
    if any(s.layer not in r['cfg'].layers for s in r['segs']):
        errs.append(f"{what}: a segment is on a layer outside the run")
    a = r['again']
    if a['vias'] or a['stubs'] or a['trunks']:
        errs.append(f"{what}: a second pass over the laid copper adds copper ({a})")


def check_loose(r, errs):
    """Loose front and back pads of one net, no mirrored part pair: nothing."""
    print(f"  {r['log'].splitlines()[0] if r['log'] else '(no log line)'}")
    if r['vias'] or r['segs']:
        name = {nid: n.name for nid, n in r['pcb'].nets.items()}
        errs.append(f"loose pads: copper laid on "
                    f"{sorted({name[c.net_id] for c in r['vias'] + r['segs']})}")
    if r['first']['groups'] or r['first']['vias']:
        errs.append(f"loose pads: counts {r['first']}")


def check_groups(r, errs):
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    _common(r, BOX2, 'groups', errs)
    name = {nid: n.name for nid, n in pcb.nets.items()}
    bus = sorted(nid for nid in name if name[nid][:1] in ('A', 'B'))
    by_net = {nid: sorted((v.x, v.y) for v in vias if v.net_id == nid) for nid in bus}
    if any(len(by_net[nid]) != 2 for nid in bus):
        errs.append(f"vias per bus net: {[len(by_net[n]) for n in bus]}, want one per group (2)")
    else:
        # Staggered columns at the package centre, row order kept.
        for i in range(2):
            c = CX + i * PAIR_DX
            col = [by_net[nid][i] for nid in sorted(bus, key=lambda n: (name[n][1:], name[n][0]))]
            if any(abs(x - c) > 1.0 for x, _ in col):
                errs.append(f"group {i}: a via is off the package centre line ({col})")
            if len({round(x, 3) for x, _ in col}) != 2:
                errs.append(f"group {i}: the vias are not in two columns ({col})")
            if any(b[1] <= a[1] for a, b in zip(col, col[1:])):
                errs.append(f"group {i}: the vias are not in row order ({col})")
        if any(abs(by_net[nid][0][1] - by_net[nid][1][1]) > 1e-6 for nid in bus):
            errs.append("a net's vias are not at the same height in both groups")
    trunks = [s for s in segs if s.layer not in ('F.Cu', 'B.Cu')]
    if len(trunks) != len(bus) or any(abs(s.start_y - s.end_y) > 1e-6 for s in trunks):
        errs.append(f"trunks: {len(trunks)} on inner layers, want {len(bus)} straight ones")
    not_joined = [name[nid] for nid in bus if _groups(pcb, nid) != 1]
    if not_joined:
        errs.append(f"bus nets not joined by the shared vias and trunks alone: {not_joined}")
    # The facing pins are not a bus: the stage leaves them to the route.
    data = sorted(nid for nid in name if name[nid][:1] == 'D')
    if any(c.net_id in data for c in vias + segs):
        errs.append("copper laid on a pair of facing pins (not a bus net)")
    f = r['first']
    if (f['groups'], f['trunks']) != (2, 10):
        errs.append(f"counts: {f}")


def check_back_down(r, errs):
    """An open bus net's shared vias, stubs and trunk spans leave the board;
    the other nets' stay."""
    import mirror_pads as mp
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    name = {nid: n.name for nid, n in pcb.nets.items()}
    ids = {n: nid for nid, n in name.items()}
    bus = sorted(nid for nid in name if name[nid][:1] in ('A', 'B'))
    with contextlib.redirect_stdout(io.StringIO()):
        if mp.open_nets(pcb, bus):
            errs.append(f"open before backing down: {mp.open_nets(pcb, bus)}")
        out = mp.blockers(pcb, r['cfg'], [ids['A0']])
        if {name[b['net']] for b in out} != {'A0'}:
            errs.append(f"blockers of A0: {sorted(name[b['net']] for b in out)}, want A0's")
        before = len(vias)
        mp.remove_bones(pcb, out, vias, segs)
        if any(c.net_id == ids['A0'] for c in vias + segs + pcb.vias + pcb.segments):
            errs.append("A0's copper is still on the board or the lists after backing down")
        if len(vias) != before - 2:
            errs.append(f"backing down A0 took {before - len(vias)} via(s), want its 2")
        if [name[n] for n in mp.open_nets(pcb, bus)] != ['A0']:
            errs.append("A0 is not the only open bus net after its vias left")
    # Kept only when fewer nets are open and none that was connected opens.
    for before, after, want in (([1, 2, 3], [1], True), ([1, 2, 3], [4], False),
                                ([1, 2, 3], [1, 2, 3], False), ([1, 2], [1, 4], False)):
        if mp.keep_back_down(before, after) != want:
            errs.append(f"keep_back_down({before}, {after}) is not {want}")


def _kicad_drc(r):
    """KiCad's own violations that name a laid track or via, under the rules
    of the board's project file; None without kicad-cli."""
    from kicad_oracle import find_kicad_cli
    from kicad_writer import generate_segment_sexpr, generate_via_sexpr
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    name = {nid: n.name for nid, n in r['pcb'].nets.items()}
    laid = [generate_via_sexpr(v.x, v.y, v.size, v.drill, ['F.Cu', 'B.Cu'], v.net_id,
                               net_name=name[v.net_id]) for v in r['vias']]
    laid += [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width,
                                    s.layer, s.net_id, net_name=name[s.net_id])
             for s in r['segs']]
    text = r['text'].rstrip()
    assert text.endswith(')')
    with open(r['path'], 'w', encoding='utf-8', newline='\n') as f:
        f.write(text[:-1] + '\n'.join(laid) + '\n)\n')
    rep = os.path.splitext(r['path'])[0] + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all',
                    '--output', rep, r['path']], capture_output=True, timeout=300,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(evidence(rep, 'kicad-cli DRC report'), encoding='utf-8') as f:
        data = json.load(f)
    # The fixture's own pads (a pad beside the edge) are not this test's subject,
    # and the stage leaves the rest of each net to the route: a via that waits
    # for its pad is unfinished, not against a rule. The laid items are told
    # apart by uuid: KiCad words its item labels in the user's language.
    import re
    ours = set(re.findall(r'[(]uuid "([^"]+)"[)]', ''.join(laid)))
    return [f"{v.get('type')}: {v.get('description')} "
            f"{[i.get('description') for i in v.get('items', [])]}"
            for v in data.get('violations', [])
            if v.get('type') not in ('via_dangling', 'track_dangling')
            and any(i.get('uuid') in ours for i in v.get('items', []))]


def check_hostile(d, errs):
    """The groups fixture under board rules far from the router's defaults."""
    laid = 0
    for what, text, box in (('hostile groups', groups_board(), BOX2),):
        r = _run(d, what.replace(' ', '_'), text, q=HOSTILE)
        _common(r, box, what, errs)
        laid += len(r['vias'])
        if any(abs(v.size - HOSTILE['via']) > 1e-6 or abs(v.drill - HOSTILE['drill']) > 1e-6
               for v in r['vias']):
            errs.append(f"{what}: a via is not the board's size "
                        f"({sorted({(v.size, v.drill) for v in r['vias']})})")
        if any(abs(s.width - HOSTILE['track']) > 1e-6 for s in r['segs']):
            errs.append(f"{what}: a track is not the board's width "
                        f"({sorted({s.width for s in r['segs']})})")
        bad = _kicad_drc(r)
        if bad is None:
            print(f"  [skip] kicad-cli not installed: KiCad's DRC on {what}")
        else:
            print(f"  {what}: KiCad DRC under the board's rules, "
                  f"{len(bad)} violation(s) on the laid copper")
            errs.extend(f"{what}: KiCad DRC: {b}" for b in bad[:6])
    if not laid:
        errs.append("hostile rules: no shared via was laid, the check is vacuous")


def check_restore(r, errs):
    """A back-down round that gains nothing leaves no trace."""
    import types
    import mirror_pads as mp
    pcb, vias, segs = r['pcb'], r['vias'], r['segs']
    result = {'new_segments': [1], 'path': 'p'}
    state = types.SimpleNamespace(
        pcb_data=pcb, config=r['cfg'], working_obstacles=None, net_obstacles_cache=None,
        routed_results={7: result}, results=[result], routed_net_ids=[7],
        queued_net_ids={3}, reroute_queue=[], successful=4, failed=1)
    held = (pcb.segments, pcb.vias, vias, segs, state.routed_results, state.routed_net_ids)
    was = [list(pcb.segments), list(pcb.vias), list(vias), list(segs)]
    bones = list(getattr(pcb, mp._STATE))
    snap = mp.snapshot(pcb, state, (vias, segs))
    mp.remove_bones(pcb, bones, vias, segs)
    if len(pcb.vias) == len(was[1]):
        errs.append("restore: removing the shared vias changed nothing, the check is vacuous")
    pcb.segments.append(was[0][0])
    state.routed_results.pop(7)
    state.results.append({'x': 1})
    state.routed_net_ids.clear()
    state.queued_net_ids.add(9)
    state.reroute_queue.append(('single', 'n', 9))
    state.successful, state.failed = 1, 5
    result['path'] = 'q'
    mp.restore(pcb, state, snap)
    now = [pcb.segments, pcb.vias, vias, segs]
    if any(a is not b for a, b in zip(held, now + [state.routed_results, state.routed_net_ids])):
        errs.append("restore: a container was replaced, its holders keep the old one")
    if any(len(a) != len(b) or any(x is not y for x, y in zip(a, b)) for a, b in zip(now, was)):
        errs.append("restore: the board's copper or the lists to write differ from the snapshot")
    if getattr(pcb, mp._STATE) != bones:
        errs.append("restore: the shared vias are not on the stage's books again")
    if (state.routed_results != {7: result} or state.results != [result] or result['path'] != 'p'
            or state.routed_net_ids != [7] or state.queued_net_ids != {3} or state.reroute_queue
            or (state.successful, state.failed) != (4, 1)):
        errs.append("restore: the routing state differs from the snapshot")


def _small_board(d, name, declared):
    """One front pad of net A at the centre, one of net B 2 mm to its right;
    the project declares the track floor only when `declared`."""
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    body = _fp('U1', CX, CY, [_smd('1', 0.0, 0.0, 1, 'A', 'F.Cu', SMALL),
                              _smd('2', 2.0, 0.0, 2, 'B', 'F.Cu', SMALL)], 'F.Cu')
    p = os.path.join(d, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(_board(['A', 'B'], body, (CX - 6, CY - 6, CX + 6, CY + 6)))
    pro = _project(RULES)
    if not declared:
        pro['board']['design_settings']['rules'].pop('min_track_width')
    with open(os.path.join(d, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump(pro, f)
    pcb = parse_kicad_pcb(evidence(p))
    cfg = GridRouteConfig(track_width=RULES['track'], clearance=CLR, via_size=VIA,
                          via_drill=RULES['drill'], grid_step=0.1, layers=['F.Cu', 'B.Cu'])
    return pcb, cfg


def check_graze(d, errs):
    """A shared via never grazes a same-net pad: its ring stays off the pad
    or overlaps it by at least the board's graded web floor. A board that
    declares no track floor is graded at the run's track width, so a ring
    that only touches the pad edge is refused there too."""
    import mirror_pads
    vr, half, w = VIA / 2, SMALL[1] / 2, RULES['track']
    for declared in (True, False):
        pcb, cfg = _small_board(d, f'graze{int(declared)}', declared)
        b = mirror_pads._Board(pcb, cfg)
        if abs(b.web - w) > 1e-9:
            errs.append(f"graze (declared={declared}): web floor {b.web}, want {w}")
        nid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'A')
        # Ring to pad edge overlap -> via allowed?
        for overlap, want in ((0.0, False), (w / 2, False), (-0.1, True), (w + 0.02, True)):
            y = CY - half - vr + overlap
            if b.via_ok(nid, CX, y, CLR) != want:
                errs.append(f"graze (declared={declared}): overlap {overlap:+.3f} mm "
                            f"{'refused' if want else 'allowed'}")


def check_join_centres(d, errs):
    """A track of a shared via's net that ends inside the via but off its
    centre is moved onto the centre; an end whose copper reaches past the
    ring, or a move that brings the track nearer another net, stays."""
    import mirror_pads
    from kicad_parser import Segment
    pcb, cfg = _small_board(d, 'join', True)
    nid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'A')
    vx, vy, r = CX, CY - 2.0, VIA / 2
    setattr(pcb, mirror_pads._STATE, [{'net': nid, 'kind': 'group', 'via': (vx, vy, VIA, 0.3),
                                       'segs': [], 'pads': []}])
    w = RULES['track']
    inside = Segment(start_x=vx - 3.0, start_y=vy, end_x=vx - 0.1, end_y=vy,
                     width=w, layer='B.Cu', net_id=nid)
    past = Segment(start_x=vx, start_y=vy - 3.0, end_x=vx, end_y=vy - r + 0.05,
                   width=w, layer='B.Cu', net_id=nid)
    # Net B's back track 1.5 mm right of the via and 1 mm down: the move
    # brings `inside` 0.08 mm nearer to it, but no nearer than the via pad
    # already stands, so it moves (far copper used to refuse every move).
    bid = next(n for n, net in pcb.nets.items() if getattr(net, 'name', None) == 'B')
    far = Segment(start_x=vx + 1.5, start_y=vy + 1.0, end_x=vx + 2.5, end_y=vy + 1.0,
                  width=w, layer='B.Cu', net_id=bid)
    # Net B's front track 0.55 mm left of the via, starting 0.6 mm below its
    # centre; this front track ends 0.1 mm right of the centre and runs down
    # past it, so the move brings its edge nearer than the via's or its own.
    foreign = Segment(start_x=vx - 0.55, start_y=vy + 0.6, end_x=vx - 0.55, end_y=vy + 2.0,
                      width=w, layer='F.Cu', net_id=bid)
    nearer = Segment(start_x=vx + 0.1, start_y=vy + 1.5, end_x=vx + 0.1, end_y=vy,
                     width=w, layer='F.Cu', net_id=nid)
    pcb.segments.extend([far, foreign])
    pcb.segments.extend([inside, past, nearer])
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        mirror_pads.join_centres(pcb)
    if (inside.end_x, inside.end_y) != (vx, vy):
        errs.append("join centres: an end inside the via was not moved onto its centre")
    if (past.end_x, past.end_y) != (vx, vy - r + 0.05):
        errs.append("join centres: an end reaching past the ring was moved")
    if (nearer.end_x, nearer.end_y) != (vx + 0.1, vy):
        errs.append("join centres: a move nearer another net than the via or the track was kept")


def _drc_clean(r, what, errs):
    bad = _kicad_drc(r)
    if bad is None:
        print(f"  [skip] kicad-cli not installed: KiCad's DRC on {what}")
    else:
        print(f"  {what}: KiCad DRC, {len(bad)} violation(s) on the laid copper")
        errs.extend(f"{what}: KiCad DRC: {b}" for b in bad[:6])


def check_pair_rules(d, errs):
    """A net class with a wider clearance on the data nets and a pad with its
    own clearance: the stage keeps every pair's own clearance, not its net's."""
    proj = _project(RULES)
    ns = proj['net_settings']
    ns['classes'].append(dict(ns['classes'][0], name='Wide', clearance=0.55))
    ns['netclass_patterns'] = [{'netclass': 'Wide', 'pattern': 'D*'}]
    # A1's front pad on U1 asks 0.6 mm of everything: A0's and A2's stubs pass it.
    text = groups_board().replace('\t\t\t(net 2 "A1")', '\t\t\t(net 2 "A1")\n\t\t\t(clearance 0.6)', 1)
    if '(clearance 0.6)' not in text:
        errs.append("pair rules: the pad override was not written")
    r = _run(d, 'pair_rules', text, proj=proj)
    print(f"  {r['log'].splitlines()[0]}")
    print(f"  pair rules: {len(r['vias'])} via(s), {len(r['segs'])} segment(s)")
    if not r['vias']:
        errs.append("pair rules: no shared via was laid, the check is vacuous")
    if not any(r['cfg'].get_net_clearance(n) > 0.5 for n in r['pcb'].nets if n):
        errs.append("pair rules: the Wide class did not reach the config")
    _drc_clean(r, 'pair rules', errs)


def check_plane_layer(d, errs):
    """An inner layer the run forbids (a plane): no trunk lands on it."""
    r = _run(d, 'plane', groups_board(), layer_costs=[1.0, -1.0, 1.0, 1.0])
    on = sorted({s.layer for s in r['segs']} - {'F.Cu', 'B.Cu'})
    print(f"  plane layer: {len(r['segs'])} segment(s), trunks on {on}")
    if not r['vias'] or not on:
        errs.append("plane layer: no trunk was laid, the check is vacuous")
    if 'In1.Cu' in on:
        errs.append("plane layer: a trunk is on the forbidden layer In1.Cu")


def check_trunk_room(d, errs):
    """Trunk layer: a routable inner layer per span, never a forbidden one;
    with every inner layer a plane the pre-pass lays nothing."""
    def run(costs, tag):
        r = _run(d, 'trunk_' + tag, groups_board(), layer_costs=costs)
        inner = [s for s in r['segs'] if s.layer not in ('F.Cu', 'B.Cu')]
        print(f"  trunk {tag}: {len(r['vias'])} via(s), inner {sorted({s.layer for s in inner})}"
              f" x{len(inner)}")
        return r, inner
    r, inner = run([1.0, 1.0, 1.0, 1.0], 'room')
    if r['first']['trunks'] != 10 or not {s.layer for s in inner} <= {'In1.Cu', 'In2.Cu'}:
        errs.append(f"trunk room: {r['first']['trunks']} span(s) on "
                    f"{sorted({s.layer for s in inner})}, want 10 on In1/In2")
    r, inner = run([1.0, -1.0, 1.0, -1.0], 'planes')
    if r['vias'] or r['segs']:
        errs.append("trunk, every inner layer a plane: the pre-pass laid copper")


KEEPOUT = (CX - 3.0, CY - 3.0, CX + 3.0, CY + 3.0)


def check_keepout(d, errs):
    """A rule area that forbids vias over one part pair: no via in it, the
    other pair still gets its vias."""
    x0, y0, x1, y1 = KEEPOUT
    zone = ('\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "00000000-0000-0000-0000-00000000ab01")'
            ' (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)'
            ' (keepout (tracks allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))'
            ' (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))'
            f' (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))\n')
    text = groups_board()
    i = text.index('\t(gr_rect')
    r = _run(d, 'keepout', text[:i] + zone + text[i:])
    inside = [(v.x, v.y) for v in r['vias'] if x0 <= v.x <= x1 and y0 <= v.y <= y1]
    print(f"  keepout: {len(r['vias'])} via(s), {len(inside)} inside the rule area")
    if inside:
        errs.append(f"keepout: via(s) inside the no-via rule area: {inside}")
    if not any(v.x > x1 for v in r['vias']):
        errs.append("keepout: the other part pair got no via, the check is vacuous")
    _drc_clean(r, 'keepout', errs)


def check_filled(d, errs):
    """A filled copper rectangle (no net) on the front layer over one part
    pair's via sites: no via or front stub of the stage touches it."""
    x0, y0, x1, y1 = KEEPOUT
    rect = (f'\t(gr_rect (start {x0 + 2.0} {y0}) (end {x1 - 2.0} {y1})'
            ' (stroke (width 0.1) (type solid)) (fill yes) (layer "F.Cu"))\n')
    text = groups_board()
    i = text.index('\t(gr_rect')
    r = _run(d, 'filled', text[:i] + rect + text[i:])
    inside = [(v.x, v.y) for v in r['vias'] if x0 <= v.x <= x1 and y0 <= v.y <= y1]
    print(f"  filled: {len(r['vias'])} via(s), {len(inside)} at the filled rectangle")
    if inside:
        errs.append(f"filled: via(s) in or at the filled copper: {inside}")
    if not any(v.x > x1 for v in r['vias']):
        errs.append("filled: the other part pair got no via, the check is vacuous")
    _drc_clean(r, 'filled', errs)


def main():
    d = tempfile.mkdtemp(prefix='t_mirror_pads_')
    errs = []
    try:
        r1 = _run(d, 'pairs', pairs_board())
        r2 = _run(d, 'groups', groups_board())
        import env_knobs
        os.environ.pop(KNOB, None)
        env_knobs.refresh()
        if r1['mode'] != 'plan' or env_knobs.MIRROR_PADS:
            errs.append(f"knob: 'plan' reads as {r1['mode']!r}, unset as {env_knobs.MIRROR_PADS!r}")
        check_loose(r1, errs)
        check_groups(r2, errs)
        check_hostile(d, errs)
        check_pair_rules(d, errs)
        check_plane_layer(d, errs)
        check_trunk_room(d, errs)
        check_keepout(d, errs)
        check_filled(d, errs)
        check_restore(r2, errs)
        check_back_down(r2, errs)
        check_graze(d, errs)
        check_join_centres(d, errs)
    finally:
        shutil.rmtree(d, ignore_errors=True)
    for e in errs:
        print(f"FAIL: {e}")
    print("PASS" if not errs else "FAILED")
    return 1 if errs else 0


if __name__ == '__main__':
    sys.exit(main())
