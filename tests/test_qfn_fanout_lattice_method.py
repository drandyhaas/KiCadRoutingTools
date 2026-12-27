#!/usr/bin/env python3
"""qfn_fanout's LATTICE METHOD (`--method lattice`, the KICAD_QFN_METHOD knob; qfn_fanout/lattice_method.py), on
generated benches (tests/stress/qfn_synth/synth_qfn.py): a 0.5 mm QFN-32 on two layers whose signals go to rings round
it in a shuffled order.

1. THE LATTICE LAYS THE PART: `qfn_fanout.py --method lattice` lays every lane of the part -- its JSON_SUMMARY says
   path `lattice` for the part with every lane out, the board carries the lattice's vias (the stub fanout lays none),
   and it is DRC-clean at the step's clearance. The step's --nets is not read (said in `lattice_ignored`). The same with
   the knob (KICAD_QFN_METHOD=lattice) and no --method. The witness: `--method stubs` takes path `stubs` and lays no
   via.
2. ON THE BACK: the same part mounted on the far side is laid by its lattice too, every lane out, each lane meeting
   its pad on the pad's own layer, DRC-clean -- also where the part's first pad is a paste aperture with no copper
   (the lattice read the pads' layer off the first pad, and so laid a far-side part on the near side).
3. A PART THE LATTICE CANNOT MODEL (its pads at 45 degrees) falls back to the stub fanout: path `stubs`, fallback
   `unmodelled`, and the very copper `--method stubs` lays.
4. A LANE LEFT WITH NO WAY gets the stub fanout for its net alone: with the lattice made to leave one lane in (its
   route taken out of what it lays), that net is `stubbed`, has copper at its pad, and the whole clears the board;
   every other lane is the lattice's.
5. THE LATTICE RAISES: its copper is never laid; the stub fanout runs (path `stubs`, fallback `error`).
7. A PAD'S OWN CLEARANCE: the check of the lattice's copper holds another net's track off a pad by the pad's own
   clearance where it asks more than the board's (KiCad's max of the two items'), as check_drc grades it.
8. AN OUTLINE NOTCHED IN FRONT OF A FACE (0.6 mm past the north pads, as wide as the part): the lattice keeps its
   copper on the board and the edge clearance off the notch (QfnArray: the room in front of a face read off the
   outline, and the edges kept off its points and via sites) -- laid by the lattice, DRC-clean at the floor the step
   wrote; before, its copper reached the notch and the step fell back to the stub fanout.
9. A LONG PAD (a 6 mm finger of no net on the pads' layer, its inner end 0.7 mm in front of the west pads, its centre
   past the lattice's box): the lattice reads it (QfnArray._pads_near: a pad whose copper reaches the box) -- laid by
   the lattice, DRC-clean; before, the lattice did not see it, its copper crossed the finger and the step fell back.
10. THE ESCALATION HOLDS THE CLASS: a part whose nets carry a net class above the step's clearance is laid at that
   class, and the rungs it is laid again at step down the track and the via, never the clearance below it.
11. THE CLEARANCE LADDER: a class a little wider than the step's on the part's exposed pad's net leaves the part laid at the
   step's clearance (its copper clears the class); on a lane, at the part's class (the step's does not clear it); a
   class too wide to clear either way leaves the part to the stubs. DRC-clean at the classes where laid.
12. A KEPT RUNG DECLARES A NET CLASS (the notched part of 8 keeps one): lattice_rung_<part> at the rung's sizes, above
   every other class in priority, the nets of the lanes that took the rung in it -- this repo's reader gives them its
   clearance -- and no other lane's, the Default class left at the step's clearance (the old writeback lowered it to
   the rung's), DRC-clean at the declared classes.
13. --EXTENSION is a floor on how far past the pads the lattice's boundary stands (QfnArray's 'extension' rule): the
   default leaves the boundary where the fan puts it; 4 mm stands it 4 mm out on every face.
14. A PIN WHOSE NET NO OTHER PART HAS (a no-connect pin with a net of its own): no lane pin, no corridor, no point a
   track may stand on within a track and a clearance of its pad; the part laid by the lattice with a lane past the pin
   a clearance off it, DRC-clean. Before, the pin's corridor was opened to every lane and a lane laid through it, the
   copper refused and the part left to the stubs.
15. A NEIGHBOUR'S PAD IN A WIDER CLASS (a two-pad part on a net of its own, its class 0.05 mm above the step's, 1 mm in
   front of the north pads): the lattice keeps every lane off the pad at its class from the first (QfnArray._pad_more,
   the step's net classes) -- laid at the step's clearance, DRC-clean at the classes. The witness: with the lattice
   pricing the pad at its own clearance alone (Array's _pad_more), the lattice at the step's clearance is refused and
   the part is laid at the class.
16. LOCAL ESCALATION (the notched part of 8): the part is laid once at the step's sizes, and only the lanes it leaves
   with no way are laid again at the rungs -- those lanes alone (the later lattices are given exactly their pins), every
   other lane's copper as the first lattice laid it, at the step's track; the lanes out at a rung at its track. Before,
   the whole part was laid again at each rung and every lane took the rung.
17. THE CLASS RUNG, LOCAL (11's 0.2 class on a lane): the lattice at the step's clearance is refused, and only the lanes
   whose copper breaks the class clearance are laid again at it -- the classed lane among them, not every lane --, every
   other lane's copper as the step's lattice laid it; DRC-clean at the classes. Before, the whole part was laid again at
   the class clearance.
18. A PAIR A LOCAL LATTICE LEFT NOT AS A PAIR (a 0.5 mm QFN-32 with differential pairs; the first lattice made to leave
   one pair's leg with no way, the next -- given that pair's two pins -- made to report it out but not as a pair): it is
   laid again as one (a lattice given exactly its two pins), and the part ships it as a pair.
19. A STEP THAT ASKS FOR VIAS AT OR IN THE PADS (`--escape-method underpad`, `--allow-via-in-pad`, either alone or
   both): the stub fanout, path `stubs`, fallback `via-in-pad`, and the very copper `--method stubs` lays with the same
   flags -- the lattice lays no via in a pad. The witness: the same step without them is laid by the lattice.
6. A SECOND STEP ON A PART THE LATTICE LAID lays nothing (path `already-laid`, the board passed through), whatever its
   --nets -- the step before recorded the part in the output's project (`qfn_lattice_parts`). With that record taken out
   of the project the copper itself says it. Both steps count the nets as escaped and as having had their way.
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def bench(td, family='q32p5', order='shuffle'):
    raw = os.path.join(td, f'{family}.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', family, '--order', order, '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, f'the generated {family} bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def _block(text, ref):
    i = text.find(f'(property "Reference" "{ref}"')
    s = text.rfind('(footprint ', 0, i)
    d = 0
    for j in range(s, len(text)):
        d += {'(': 1, ')': -1}.get(text[j], 0)
        if d == 0:
            return s, j + 1
    raise AssertionError(f'no footprint block for {ref}')


def edited(src, dst, ref, how):
    """`src` with part `ref` mounted on the far side ('back') or turned 45 degrees ('rot45'), and its siblings"""
    import re
    with open(src) as fh:
        t = fh.read()
    s, e = _block(t, ref)
    b = t[s:e]
    if how in ('back', 'back_paste'):
        b = b.replace('(layer "F.Cu")', '(layer "B.Cu")', 1).replace('"F.Cu" "F.Mask" "F.Paste"', '"B.Cu" "B.Mask"')
        if how == 'back_paste':
            # (its first pad a paste aperture with no copper, as many a library footprint's exposed pad is cut)
            i = b.find('    (pad ')
            b = b[:i] + '    (pad "" smd rect (at 0 0) (size 1 1) (layers "B.Paste"))\n' + b[i:]
    else:
        b = re.sub(r'^(\(footprint [^\n]*\(at [-\d.]+ [-\d.]+)\)', r'\1 45)', b, count=1)
        b = re.sub(r'(\(pad "[^"]*" \w+ \w+ \(at [-\d.]+ [-\d.]+)\)', r'\1 45)', b)
    with open(dst, 'w') as fh:
        fh.write(t[:s] + b + t[e:])
    from copy_board import copy_siblings
    copy_siblings(src, dst)
    run_utils.evidence(dst, f'the {how} bench')
    return dst


def fanout(board, out, spec, *extra, env=None):
    """qfn_fanout.py on `board` -> `out`: its JSON_SUMMARY"""
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'],
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill'])] + list(extra)
    r = run_utils.check(argv, accept=True, env=env)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return json.loads(line[len('JSON_SUMMARY: '):]) if line else {}


def drc(board, clearance):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=clearance, quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def path_of(js, ref):
    return (js.get('fanout_paths') or {}).get(ref) or {}


def copper(path):
    p = parse(path)
    return p, sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer)
                     for s in p.segments), sorted((round(v.x, 4), round(v.y, 4)) for v in p.vias)


def lays_the_part(td, raw, spec):
    print('1. the lattice lays the part')
    ref = spec['ref']
    out = os.path.join(td, 'lat.kicad_pcb')
    js = fanout(raw, out, spec, '--method', 'lattice', '--nets', 'S0*')
    r = path_of(js, ref)
    ok('the part took the lattice', r.get('path') == 'lattice', r or js.get('fanout_paths'))
    ok('every lane out', r.get('lanes') and r.get('out') == r.get('lanes') and not r.get('no_way'), r)
    ok('the step\'s --nets is not read, and it says so', any(s.startswith('--nets') for s in js.get('lattice_ignored') or ()),
       js.get('lattice_ignored'))
    p, segs, vias = copper(out)
    ok('the board carries the lattice\'s vias', len(vias) >= r.get('vias', 1) > 0, (len(vias), r.get('vias')))
    bad = drc(out, spec['clearance'])
    ok('DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])
    env = dict(os.environ, KICAD_QFN_METHOD='lattice')
    js_k = fanout(raw, os.path.join(td, 'knob.kicad_pcb'), spec, env=env)
    ok('the knob alone takes the lattice', path_of(js_k, ref).get('path') == 'lattice', js_k.get('fanout_paths'))
    ok('...and lays the same copper', copper(os.path.join(td, 'knob.kicad_pcb'))[1:] == (segs, vias))
    js_s = fanout(raw, os.path.join(td, 'stubs.kicad_pcb'), spec, '--method', 'stubs')
    ok('witness: --method stubs takes the stub fanout', path_of(js_s, ref).get('path') == 'stubs', js_s.get('fanout_paths'))
    ok('witness: ...which lays no via', not copper(os.path.join(td, 'stubs.kicad_pcb'))[2])
    return out, js


def on_the_back(td, raw, spec, how='back'):
    print('2. on the back' + (', its first pad a paste aperture' if how == 'back_paste' else ''))
    ref = spec['ref']
    back = edited(raw, os.path.join(td, f'{how}.kicad_pcb'), ref, how)
    out = os.path.join(td, f'{how}_lat.kicad_pcb')
    js = fanout(back, out, spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('the far-side part took the lattice, every lane out', r.get('path') == 'lattice' and r.get('out') == r.get('lanes'), r)
    p = parse(out)
    fp = p.footprints[ref]
    pad_layer = next(l_ for q in fp.pads for l_ in q.layers if l_ in p.board_info.copper_layers)
    ok('the part is on the far side', fp.layer == pad_layer and pad_layer != p.board_info.copper_layers[0], (fp.layer, pad_layer))
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    lanes = [q for q in fp.pads if q.net_id and q.net_name.startswith('S')]
    leaving = 0
    for q in lanes:
        on_layer = any(s.net_id == q.net_id and s.layer == pad_layer
                       and segment_to_pad_copper_distance(s.start_x, s.start_y, s.end_x, s.end_y, q) <= s.width / 2 + 1e-6
                       for s in p.segments)
        in_pad = any(v.net_id == q.net_id and point_to_pad_distance(v.x, v.y, q) <= 1e-6 for v in p.vias)
        leaving += on_layer or in_pad
    ok('each lane meets its pad on the pad\'s layer (a track there, or a via in it)', leaving == len(lanes),
       (leaving, len(lanes)))
    bad = drc(out, spec['clearance'])
    ok('DRC-clean', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])


def unmodelled(td, raw, spec):
    print('3. a part the lattice cannot model: the stub fanout')
    ref = spec['ref']
    r45 = edited(raw, os.path.join(td, 'r45.kicad_pcb'), ref, 'rot45')
    js = fanout(r45, os.path.join(td, 'r45_lat.kicad_pcb'), spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('path stubs, fallback unmodelled', r.get('path') == 'stubs' and r.get('fallback') == 'unmodelled', r)
    fanout(r45, os.path.join(td, 'r45_stubs.kicad_pcb'), spec, '--method', 'stubs')
    a, b = copper(os.path.join(td, 'r45_lat.kicad_pcb')), copper(os.path.join(td, 'r45_stubs.kicad_pcb'))
    ok('...laying what --method stubs lays', a[1:] == b[1:] and a[1], (len(a[1]), len(b[1])))


def in_process(raw, spec, patch, grid_step=0.1):
    """qfn_fanout's engine in this process, --method lattice, with qfn_lattice.lay_part patched by `patch`"""
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    QL, _RE = LM._lattice_modules()
    pcb = parse(raw)
    was = QL.lay_part
    QL.lay_part = patch(was)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = qfn_fanout.generate_qfn_fanout(
                pcb.footprints[spec['ref']], pcb, method='lattice', clearance=spec['clearance'],
                track_width=spec['track'], via_size=spec['via'], via_drill=spec['drill'], grid_step=grid_step)
    finally:
        QL.lay_part = was
    return pcb, got, dict(LM.LAST_PARTS.get(spec['ref']) or {})


def no_way_gets_a_stub(raw, spec):
    print('4. a lane left with no way gets the stub fanout')
    from qfn_fanout.lattice_method import clearance_refusals
    held = {}

    def patch(lay):
        def lay_one_left_in(board, ref, rules, **kw):
            rep, cop = lay(board, ref, rules, **kw)
            k = sorted(rep['exits'])[len(rep['exits']) // 2]
            nid = next(n.net_id for n in board.nets.values() if n.name == k)
            held['net'], held['nid'] = k, nid
            rep['exits'].pop(k)
            rep['no_way'] = sorted(rep['no_way'] + [k])
            cop = {'tracks': [t for t in cop['tracks'] if t['net_id'] != nid], 'vias': [v for v in cop['vias'] if v['net_id'] != nid]}
            return rep, cop
        return lay_one_left_in
    pcb, (tracks, vias, failed), r = in_process(raw, spec, patch)
    k = held.get('net')
    ok('the lane left in is stubbed', k and r.get('path') == 'lattice+stubs' and k in (r.get('stubbed') or ()), r)
    ok('...not failed', k not in failed, failed)
    mine = [t for t in tracks if t['net_id'] == held.get('nid')]
    ok('...its net has copper', bool(mine), len(mine))
    ok('the other lanes are the lattice\'s (its vias laid)', any(v['net_id'] != held.get('nid') for v in vias), len(vias))
    bad = clearance_refusals(pcb, tracks, vias, lambda a, b: spec['clearance'], 0.25, 0.3)
    ok('the whole clears the board', not bad, bad)


def lattice_raises(raw, spec):
    print('5. the lattice raises: the stub fanout')

    def patch(lay):
        def boom(*a, **k):
            raise RuntimeError('the lattice could not lay this part')
        return boom
    pcb, (tracks, vias, failed), r = in_process(raw, spec, patch)
    ok('path stubs, fallback error, said why', r.get('path') == 'stubs' and r.get('fallback') == 'error'
       and 'could not lay this part' in r.get('why', ''), r)
    ok('...the stub fanout\'s copper (tracks, no via)', tracks and not vias, (len(tracks), len(vias)))


def second_step(td, spec, laid):
    print('6. a second step on a part the lattice laid lays nothing')
    ref = spec['ref']
    out = os.path.join(td, 'again.kicad_pcb')
    js = fanout(laid, out, spec, '--method', 'lattice', '--nets', 'S1*')
    ok('path already-laid', path_of(js, ref).get('path') == 'already-laid', js.get('fanout_paths'))
    ok('...the board passed through', copper(out)[1:] == copper(laid)[1:])
    bare = os.path.join(td, 'norecord.kicad_pcb')
    shutil.copyfile(laid, bare)
    from copy_board import copy_siblings
    copy_siblings(laid, bare)
    pro = bare[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro) as fh:
        pj = json.load(fh)
    ok('the step before recorded the part', ref in ((pj.get('kicad_routing_tools') or {}).get('qfn_lattice_parts') or {}),
       (pj.get('kicad_routing_tools') or {}).keys())
    (pj.get('kicad_routing_tools') or {}).pop('qfn_lattice_parts', None)
    with open(pro, 'w') as fh:
        json.dump(pj, fh, indent=2)
    js2 = fanout(bare, os.path.join(td, 'norecord_out.kicad_pcb'), spec, '--method', 'lattice')
    r2 = path_of(js2, ref)
    ok('without the record the copper says it: nothing laid again', r2.get('path') == 'already-laid'
       and copper(os.path.join(td, 'norecord_out.kicad_pcb'))[1:] == copper(laid)[1:], js2.get('fanout_paths'))
    # (either way the step counts the nets whose way stands on the board, and says it laid nothing for them)
    ok('...and both steps say how many nets had their way', js['escaped'] == js['had_their_way'] > 0
       and js2['escaped'] == js2['had_their_way'] > 0 and js['failed'] == js2['failed'] == 0,
       [(j['escaped'], j['had_their_way'], j['failed']) for j in (js, js2)])


def pad_override(raw, spec):
    print('7. a pad\'s own clearance holds the lattice\'s copper off')
    from qfn_fanout.lattice_method import clearance_refusals
    pcb = parse(raw)
    fp = pcb.footprints[spec['ref']]
    p = next(q for q in fp.pads if q.net_id and q.net_name.startswith('S'))
    other = next(n for n in pcb.nets.values() if n.name.startswith('S') and n.net_id != p.net_id)
    layer = next(l_ for l_ in p.layers if l_ in pcb.board_info.copper_layers)
    w, c = spec['track'], spec['clearance']
    # (a track of another net across the pad's OUTER end, a clearance and a half off it: clear at the board's clearance)
    gap = 1.5 * c
    cx = sum(q.global_x for q in fp.pads) / len(fp.pads)
    cy = sum(q.global_y for q in fp.pads) / len(fp.pads)
    if p.size_x > p.size_y:
        sx = 1 if p.global_x > cx else -1
        x = p.global_x + sx * (p.size_x / 2 + gap + w / 2)
        t = [{'start': (x, p.global_y - 0.1), 'end': (x, p.global_y + 0.1), 'width': w, 'layer': layer, 'net_id': other.net_id}]
    else:
        sy = 1 if p.global_y > cy else -1
        y = p.global_y + sy * (p.size_y / 2 + gap + w / 2)
        t = [{'start': (p.global_x - 0.1, y), 'end': (p.global_x + 0.1, y), 'width': w, 'layer': layer, 'net_id': other.net_id}]
    clr = lambda a, b: c                                            # noqa: E731
    ok('clear at the board\'s clearance', not clearance_refusals(pcb, t, [], clr, 0.25, 0.3))
    p.local_clearance = 2 * c
    why = clearance_refusals(pcb, t, [], clr, 0.25, 0.3)
    ok('refused where the pad asks twice the clearance', why and f'pad {spec["ref"]}.{p.pad_number}' in why[0], why)


def notched(td, raw, spec):
    print('8. an outline notched in front of a face: the lattice keeps to the board')
    import re
    ref = spec['ref']
    pcb = parse(raw)
    fp = pcb.footprints[ref]
    ys = [q.global_y - q.size_y / 2 for q in fp.pads]
    xs = [q.global_x for q in fp.pads]
    # (a notch cut into the board from its top edge to 0.6 mm short of the part's north pads, as wide as the part)
    y_n, x0, x1 = min(ys) - 0.6, min(xs), max(xs)
    with open(raw) as fh:
        t = fh.read()
    m = re.search(r'\(gr_rect \(start ([-\d.]+) ([-\d.]+)\) \(end ([-\d.]+) ([-\d.]+)\) \(layer "Edge.Cuts"\)[^\n]*\n', t)
    ok('the bench is drawn as one rectangle', m is not None)
    bx0, by0, bx1, by1 = map(float, m.groups())
    pts = [(bx0, by0), (x0, by0), (x0, y_n), (x1, y_n), (x1, by0), (bx1, by0), (bx1, by1), (bx0, by1)]
    lines = ''.join(f'  (gr_line (start {a[0]:.4f} {a[1]:.4f}) (end {b[0]:.4f} {b[1]:.4f}) (layer "Edge.Cuts") '
                    f'(stroke (width 0.1) (type solid)) (uuid "00000000-0000-4000-8000-0000000ed{i:03d}"))\n'
                    for i, (a, b) in enumerate(zip(pts, pts[1:] + pts[:1])))
    notch = os.path.join(td, 'notch.kicad_pcb')
    with open(notch, 'w') as fh:
        fh.write(t[:m.start()] + lines + t[m.end():])
    from copy_board import copy_siblings
    copy_siblings(raw, notch)
    out = os.path.join(td, 'notch_lat.kicad_pcb')
    js = fanout(notch, out, spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('the part took the lattice, every lane out', r.get('path') == 'lattice' and r.get('out') == r.get('lanes'), r)
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = [x for x in run_drc(out, clearance=js.get('min_clearance_used') or spec['clearance'], quiet=True,
                                   max_print=0, print_summary=False) if not x.get('accepted')]
    ok('DRC-clean at the floor it wrote, the board edge too', not rows,
       [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])
    return out, js


def rung_declared(out, js, spec):
    print('12. a kept rung declares a net class of its own on the part\'s lanes')
    ref = spec['ref']
    r = path_of(js, ref)
    ok('the notched part kept a rung', bool(r.get('escalated')), r)
    if not r.get('escalated'):
        return
    with open(out[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
        pj = json.load(fh)
    ns = pj['net_settings']
    cls = {c['name']: c for c in ns['classes']}
    name = f'lattice_rung_{ref}'
    rung = cls.get(name) or {}
    ok('the rung\'s class is declared, named in the summary', rung and name in (js.get('lattice_rung_classes') or {}).get(ref, []),
       (sorted(cls), js.get('lattice_rung_classes')))
    sz = r['escalated']
    ok('...at the rung\'s sizes', rung and all(abs(rung[q] - sz[k]) < 1e-9 for q, k in (
        ('clearance', 'clearance'), ('track_width', 'track_width'), ('via_diameter', 'via_diameter'), ('via_drill', 'via_drill'))),
       (rung, sz))
    others = [c.get('priority') for n, c in cls.items() if n != name and isinstance(c.get('priority'), (int, float))
              and n != 'Default']
    ok('...above every other class in priority', isinstance(rung.get('priority'), int) and all(rung['priority'] < o for o in others),
       (rung.get('priority'), others))
    d0 = cls.get('Default') or {}
    ok('the Default class is left at the step\'s clearance (not lowered to the rung)',
       abs(float(d0.get('clearance', 0)) - spec['clearance']) < 1e-9, d0.get('clearance'))
    pcb = parse(out)
    import qfn_fanout as QF
    nc, _ = QF.resolve_class_clearances(pcb)
    lanes = [n for n in {q.net_name for q in pcb.footprints[ref].pads} if n and n.startswith('S')]
    ids = {n.name: i for i, n in pcb.nets.items()}
    pats = {p_['pattern'] for p_ in ns.get('netclass_patterns') or () if p_.get('netclass') == name}
    took = {n for n in lanes if n in pats}
    ok('the lanes that took the rung are in its class, and no other lane',
       took and len(took) == r['rungs'][0]['nets'] and len(took) < len(lanes), (sorted(took), r.get('rungs'), len(lanes)))
    ok('...which read the rung\'s clearance (this repo\'s reader); every other lane none of its own (the step\'s)',
       all(abs(nc.get(ids[n], -1) - sz['clearance']) < 1e-9 for n in took) and all(ids[n] not in nc for n in lanes if n not in took),
       {n: nc.get(ids[n]) for n in lanes[:6]})
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = [x for x in run_drc(out, quiet=True, max_print=0, print_summary=False) if not x.get('accepted')]
    ok('DRC-clean at the declared classes', not rows, [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])


def long_pad(td, raw, spec):
    print('9. a long pad whose copper reaches the lattice from afar: the lattice reads it')
    ref = spec['ref']
    pcb = parse(raw)
    fp = pcb.footprints[ref]
    cy = sum(q.global_y for q in fp.pads) / len(fp.pads)
    x_w = min(q.global_x - q.size_x / 2 for q in fp.pads)
    layer = next(l_ for q in fp.pads for l_ in q.layers if l_ in pcb.board_info.copper_layers)
    # (a 6 mm finger on the pads' layer, of no net, its inner end 0.7 mm in front of the west pads: its centre stands
    # 3.7 mm out, past the lattice's box and its margin)
    ln, gap = 6.0, 0.7
    x = x_w - gap - ln / 2
    blk = (f'  (footprint "Test:Finger" (layer "{layer}") (uuid "00000000-0000-4000-8000-00000000f190") (at {x:.4f} {cy:.4f})\n'
           f'    (property "Reference" "J90" (at 0 -1 0) (layer "F.SilkS") (uuid "00000000-0000-4000-8000-00000000f191")\n'
           f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
           f'    (pad "1" smd rect (at 0 0) (size {ln} 0.5) (layers "{layer}") (uuid "00000000-0000-4000-8000-00000000f192")))\n')
    with open(raw) as fh:
        t = fh.read()
    fin = os.path.join(td, 'finger.kicad_pcb')
    with open(fin, 'w') as fh:
        fh.write(t[:t.rstrip().rfind(')')] + blk + ')\n')
    from copy_board import copy_siblings
    copy_siblings(raw, fin)
    run_utils.evidence(fin, 'the finger bench')
    out = os.path.join(td, 'finger_lat.kicad_pcb')
    js = fanout(fin, out, spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('the part took the lattice', r.get('path', '').startswith('lattice'), r)
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = [x for x in run_drc(out, clearance=js.get('min_clearance_used') or spec['clearance'], quiet=True,
                                   max_print=0, print_summary=False)
                if not x.get('accepted') and x.get('type') != 'pad-pad']     # (the finger's own place: the fixture's)
    ok('DRC-clean at the floor it wrote, the finger too', not rows,
       [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])


def rungs_hold_the_class():
    print('10. the lattice\'s escalation never takes a lane below its net class')
    from qfn_fanout.lattice_method import _rungs
    sizes = dict(clearance=0.2, track_width=0.2, via_diameter=0.6, via_drill=0.3)
    free = _rungs(4, sizes)
    ok('the policy gives rungs below the step\'s clearance', any(r['clearance'] < 0.2 for r in free), free)
    held = _rungs(4, sizes, clearance_floor=0.2)
    ok('...and none below the class with the floor', held and all(r['clearance'] >= 0.2 - 1e-9 for r in held), held)
    ok('...while the track and via still step down', any(r['track_width'] < 0.2 or r['via_diameter'] < 0.6 for r in held), held)


def with_class(td, raw, tag, net, clearance):
    """`raw` with a net class WIDE of `clearance` (the Default's otherwise) on net `net`"""
    out = os.path.join(td, f'{tag}.kicad_pcb')
    shutil.copyfile(raw, out)
    from copy_board import copy_siblings
    copy_siblings(raw, out)
    pro = out[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro) as fh:
        pj = json.load(fh)
    ns = pj.setdefault('net_settings', {})
    d0 = next(c for c in ns['classes'] if c['name'] == 'Default')
    ns['classes'].append(dict(d0, name='WIDE', clearance=clearance, priority=0))
    ns['netclass_patterns'] = (ns.get('netclass_patterns') or []) + [{'netclass': 'WIDE', 'pattern': net}]
    with open(pro, 'w') as fh:
        json.dump(pj, fh, indent=2)
    return out


def clearance_ladder(td, raw, spec):
    print('11. the clearance ladder: the step\'s clearance, else the part\'s net class, else the stubs')
    ref = spec['ref']
    # (the exposed pad's net: the part's largest pad's)
    supply = max(parse(raw).footprints[ref].pads, key=lambda q: q.size_x * q.size_y).net_name
    lane = sorted(n for n in {q.net_name for q in parse(raw).footprints[ref].pads} if n and n.startswith('S'))[0]
    cases = (('cls_supply', supply, spec['clearance'] + 0.05, 'step'),
             ('cls_lane', lane, spec['clearance'] + 0.05, 'class'),
             ('cls_lane_wide', lane, spec['clearance'] + 0.2, None))
    for tag, net, c, want in cases:
        b = with_class(td, raw, tag, net, c)
        out = os.path.join(td, f'{tag}_lat.kicad_pcb')
        js = fanout(b, out, spec, '--method', 'lattice')
        r = path_of(js, ref)
        if want is None:
            ok(f'{tag}: a {c:g} class on a lane the lattice cannot clear at either rung: the stubs',
               r.get('path') == 'stubs' and r.get('fallback') == 'clearance', r)
            continue
        ok(f'{tag}: a {c:g} class on {net}: laid by the lattice at the {want}\'s clearance',
           r.get('path', '').startswith('lattice') and r.get('clearance') == want, r)
        with contextlib.redirect_stdout(io.StringIO()):
            from check_drc import run_drc
            rows = [x for x in run_drc(out, quiet=True, max_print=0, print_summary=False) if not x.get('accepted')]
        ok(f'{tag}: DRC-clean at the classes', not rows, [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])


def extension_floor(raw, spec):
    print('13. --extension: a floor on how far past the pads the lattice\'s boundary stands')
    import lattice_array as RE
    from qfn_fanout.lattice_method import _lattice_modules
    QL, _ = _lattice_modules()
    pcb = parse(raw)
    ref = spec['ref']
    sz = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])

    def bounds(ext):
        r = QL.lattice_rules(sz, QL.grid_for(pcb, ref), {})
        if ext is not None:
            r['extension'] = ext
        with contextlib.redirect_stdout(io.StringIO()):
            Q = RE.QfnArray(pcb, ref, list(pcb.board_info.copper_layers), r, (0.0, 0.0))
        r0 = Q.geo['r0']
        return {f: Q.bounds[f] - r0.get(f, max(r0.values())) for f in 'NESW'}
    b0, b_small, b_far = bounds(None), bounds(0.05), bounds(4.0)
    ok('the default extension leaves the boundary where it was', b_small == b0, (b0, b_small))
    ok('a 4 mm extension stands the boundary 4 mm past the pads on every face', all(v >= 4.0 - 1e-9 for v in b_far.values()), b_far)
    ok('...which the fan alone did not', any(v < 4.0 - 1e-9 for v in b0.values()), b0)


#: the generated bench's pin put on a net of its own: one a lane is laid in front of (its corridor once opened to it)
LONE_PIN = '20'


def via_in_pad(td, raw, spec):
    print('19. a step that asks for vias at or in the pads: the stub fanout')
    ref = spec['ref']
    for tag, flags in (('both', ('--escape-method', 'underpad', '--allow-via-in-pad')),
                       ('underpad', ('--escape-method', 'underpad')), ('vip', ('--allow-via-in-pad',))):
        js = fanout(raw, os.path.join(td, f'vip_{tag}_lat.kicad_pcb'), spec, '--method', 'lattice', *flags)
        r = path_of(js, ref)
        ok(f'{tag}: path stubs, fallback via-in-pad', r.get('path') == 'stubs' and r.get('fallback') == 'via-in-pad', r)
        ok(f'{tag}: the step says which flag sent it there', all(f in r.get('why', '') for f in flags if f != 'underpad'),
           r.get('why'))
        fanout(raw, os.path.join(td, f'vip_{tag}_stubs.kicad_pcb'), spec, '--method', 'stubs', *flags)
        a = copper(os.path.join(td, f'vip_{tag}_lat.kicad_pcb'))
        b = copper(os.path.join(td, f'vip_{tag}_stubs.kicad_pcb'))
        ok(f'{tag}: ...laying what --method stubs lays with the same flags', a[1:] == b[1:] and a[1],
           (len(a[1]), len(b[1])))
    js = fanout(raw, os.path.join(td, 'vip_none_lat.kicad_pcb'), spec, '--method', 'lattice', '--escape-method', 'stub')
    ok('witness: --escape-method stub alone, the lattice lays the part', path_of(js, ref).get('path') == 'lattice',
       path_of(js, ref))


def lone_net(td, raw, ref, pn):
    """`raw` with part `ref`'s pin `pn` on a net no other part has (a no-connect pin with a net of its own)"""
    import re
    with open(raw) as fh:
        t = fh.read()
    s0, _e = _block(t, ref)
    m = re.compile(r'\(pad "%s" [^\n]*?\(net (\d+) "([^"]*)"\)' % re.escape(pn)).search(t, s0)
    nid = max(int(x) for x in re.findall(r'^  \(net (\d+) "', t, re.M)) + 1
    t = t[:m.start(1)] + str(nid) + t[m.end(1):m.start(2)] + 'LONE' + t[m.end(2):]
    k = t.find('  (net 0 "")')
    t = t[:k] + f'  (net {nid} "LONE")\n' + t[k:]
    out = os.path.join(td, 'lone.kicad_pcb')
    with open(out, 'w') as fh:
        fh.write(t)
    from copy_board import copy_siblings
    copy_siblings(raw, out)
    return out


def lone_pin(td, raw, spec):
    print('14. a pin whose net no other part has: no lane, no corridor, and every lane kept off its pad')
    ref, pn = spec['ref'], LONE_PIN
    b = lone_net(td, raw, ref, pn)
    pcb = parse(b)
    import lattice_array as RE
    from qfn_fanout.lattice_method import _lattice_modules
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    QL, _ = _lattice_modules()
    sz = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.QfnArray(pcb, ref, list(pcb.board_info.copper_layers), QL.lattice_rules(sz, QL.grid_for(pcb, ref), {}), (0.0, 0.0))
    pad = next(q for q in pcb.footprints[ref].pads if q.pad_number == pn)
    ok('the pin on a net no other part has is no lane pin', pn not in R.lane_pins)
    ok('...and has no corridor', not R.corridor.get(pn), sorted(R.corridor.get(pn, ()))[:4])
    bar = spec['track'] / 2 + spec['clearance'] - 1e-6
    near = [n for n in R.free[R.pad_layer] if point_to_pad_distance(*R.xy(n), pad) < bar]
    ok('no point a track may stand on within a track and a clearance of its pad', not near, near[:4])
    out = os.path.join(td, 'lone_lat.kicad_pcb')
    js = fanout(b, out, spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('the part is laid by the lattice (its copper clears the pin)', r.get('path', '').startswith('lattice'), r)
    p2 = parse(out)
    d = min((segment_to_pad_copper_distance(t.start_x, t.start_y, t.end_x, t.end_y, pad) - t.width / 2
             for t in p2.segments if t.net_id != pad.net_id and t.layer in pad.layers), default=9.0)
    ok('a lane is laid past the pin, a clearance off it', spec['clearance'] - 1e-6 <= d < 2 * (spec['track'] + spec['clearance']), d)
    with contextlib.redirect_stdout(io.StringIO()):
        from check_drc import run_drc
        rows = [x for x in run_drc(out, quiet=True, max_print=0, print_summary=False) if not x.get('accepted')]
    ok('DRC-clean', not rows, [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])


def neighbour_class(td, raw, spec):
    print('15. a neighbour\'s pad in a wider class in front of a face: kept off at its class from the first lattice')
    ref = spec['ref']
    pcb = parse(raw)
    fp = pcb.footprints[ref]
    xs = [q.global_x for q in fp.pads]
    y_n = min(q.global_y - q.size_y / 2 for q in fp.pads)
    # (a two-pad part on a net of its own, in a class 0.05 mm wider than the step's, 1 mm in front of the north pads)
    x, y = (min(xs) + max(xs)) / 2, y_n - 1.0
    with open(raw) as fh:
        t = fh.read()
    nid = max(pcb.nets) + 1
    t = t.replace('  (net 0 "")', f'  (net 0 "")\n  (net {nid} "NEAR")', 1)
    pads = ''.join(f'    (pad "{n}" smd rect (at {dx} 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net {nid} "NEAR") '
                   f'(uuid "00000000-0000-4000-8000-00000000e10{n}"))\n' for n, dx in (('1', -0.5), ('2', 0.5)))
    blk = (f'  (footprint "Test:R" (layer "F.Cu") (uuid "00000000-0000-4000-8000-00000000e100") (at {x:.4f} {y:.4f})\n'
           f'    (property "Reference" "R90" (at 0 -1 0) (layer "F.SilkS") (uuid "00000000-0000-4000-8000-00000000e109")\n'
           f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + pads + '  )\n')
    b = os.path.join(td, 'near.kicad_pcb')
    with open(b, 'w') as fh:
        fh.write(t[:t.rstrip().rfind(')')] + blk + ')\n')
    with open(raw[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
        pj = json.load(fh)
    ns = pj.setdefault('net_settings', {})
    d0 = next(c for c in ns['classes'] if c['name'] == 'Default')
    ns['classes'].append(dict(d0, name='WIDE', clearance=spec['clearance'] + 0.05, priority=0))
    ns['netclass_patterns'] = (ns.get('netclass_patterns') or []) + [{'netclass': 'WIDE', 'pattern': 'NEAR'}]
    with open(b[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as fh:
        json.dump(pj, fh, indent=2)
    run_utils.evidence(b, 'the neighbour bench')
    out = os.path.join(td, 'near_lat.kicad_pcb')
    js = fanout(b, out, spec, '--method', 'lattice')
    r = path_of(js, ref)
    ok('laid by the lattice at the step\'s clearance, the neighbour\'s pad kept off at its class from the first',
       r.get('path', '').startswith('lattice') and r.get('clearance') == 'step', r)
    with contextlib.redirect_stdout(io.StringIO()):
        from check_drc import run_drc
        rows = [x for x in run_drc(out, quiet=True, max_print=0, print_summary=False) if not x.get('accepted')]
    ok('DRC-clean at the classes', not rows, [(x.get('type'), x.get('message', '')[:80]) for x in rows[:4]])
    from qfn_fanout.lattice_method import _lattice_modules
    _QL, RE = _lattice_modules()
    was = RE.QfnArray._pad_more
    RE.QfnArray._pad_more = RE.Array._pad_more
    try:
        _pcb, _got, r0 = in_process(b, spec, lambda lay: lay)
    finally:
        RE.QfnArray._pad_more = was
    ok('witness: the pad priced at its own clearance alone, the step\'s lattice is refused and the part laid at the class',
       r0.get('path', '').startswith('lattice') and r0.get('clearance') == 'class', r0)


def recorded(board, spec):
    """the engine in this process on `board` with every lattice it lays recorded: (board parsed, the engine's copper,
    the part's path, [(rules, the pins it was given or None, (report, copper))]) -- with no grid step, so the copper
    shipped is the ladder's as laid (the lanes' ends moved onto a grid are lattice_method._grid_tips', after it)"""
    calls = []

    def patch(lay):
        def rec(b, ref, rules, **kw):
            got = lay(b, ref, rules, **kw)
            calls.append((dict(rules), kw.get('only'), got))
            return got
        return rec
    pcb, got, r = in_process(board, spec, patch, grid_step=0.0)
    return pcb, got, r, calls


def cu_of(tracks, vias, nets, keep):
    """the copper (track and via dicts) of the nets in `nets` (keep) or of every other net (not keep), rounded"""
    return (sorted((round(t_['start'][0], 5), round(t_['start'][1], 5), round(t_['end'][0], 5), round(t_['end'][1], 5),
                    round(t_['width'], 5), t_['layer'], t_['net_id']) for t_ in tracks if (t_['net_id'] in nets) == keep),
            sorted((round(v['x'], 5), round(v['y'], 5), round(v['size'], 5), v['net_id']) for v in vias if (v['net_id'] in nets) == keep))


def local_escalation(notch, spec):
    print('16. local escalation: only the lanes left with no way are laid again at the rungs')
    from qfn_fanout import lattice_method as LM
    ref = spec['ref']
    pcb, (tracks, vias, _failed), r, calls = recorded(notch, spec)
    ok('the part took the lattice and kept a rung', r.get('path', '').startswith('lattice') and r.get('rungs'), r)
    if not calls or not r.get('rungs'):
        return
    rules0, only0, (rep0, cop0) = calls[0]
    ok('the first lattice lays every lane, at the step\'s track', only0 is None and abs(rules0['track'] - spec['track']) < 1e-9,
       (only0, rules0.get('track')))
    left = set(rep0['no_way'])
    pins = {q.net_name: q.pad_number for q in pcb.footprints[ref].pads if q.net_id}
    ok('...and leaves some lanes with no way (the notch), not every one', left and len(left) < rep0['lanes'], (sorted(left), rep0['lanes']))
    ok('the next lattice is given exactly their pins', len(calls) > 1 and calls[1][1] == {pins[k] for k in left},
       [c_[1] for c_ in calls[1:3]])
    ok('...and every later one some of them alone', all(c_[1] and set(c_[1]) <= {pins[k] for k in left} for c_ in calls[1:]),
       [c_[1] for c_ in calls[1:]])
    took = {k for g in LM.LAST_RUNGS.values() for k in g['nets']}
    ok('the lanes that took a rung are among them', took and took <= left, (sorted(took), sorted(left)))
    ids = {n.name: i for i, n in pcb.nets.items()}
    lid = {ids[k] for k in left}
    ok('every other lane\'s copper, and the supply copper, as the first lattice laid it',
       cu_of(tracks, vias, lid, False) == cu_of(cop0['tracks'], cop0['vias'], lid, False),
       [len(x) for x in cu_of(tracks, vias, lid, False) + cu_of(cop0['tracks'], cop0['vias'], lid, False)])
    sz = r['rungs'][0]['sizes']
    tid = {ids[k] for k in took}
    ws = {round(t_['width'], 5) for t_ in tracks if t_['net_id'] in tid}
    ok('...and the lanes out at a rung at its track', ws == {round(sz['track_width'], 5)}, (ws, sz))
    ok('...the rest at the step\'s', {round(t_['width'], 5) for t_ in cop0['tracks'] if t_['net_id'] not in lid}
       == {round(spec['track'], 5)}, {round(t_['width'], 5) for t_ in tracks if t_['net_id'] not in lid})


def local_class(td, spec):
    print('17. the class rung, local: the lanes that break the class clearance laid again at it, the rest held')
    ref = spec['ref']
    b = os.path.join(td, 'cls_lane.kicad_pcb')
    run_utils.evidence(b, 'the bench with a 0.05 mm wider class on a lane (11)')
    pcb, (tracks, vias, _failed), r, calls = recorded(b, spec)
    cl = r.get('class_lanes') or {}
    lanes = [n for n in {q.net_name for q in pcb.footprints[ref].pads} if n and n.startswith('S')]
    with open(b[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
        wide = next(p_['pattern'] for p_ in json.load(fh)['net_settings']['netclass_patterns'] if p_['netclass'] == 'WIDE')
    ok('refused at the step\'s clearance, laid at the class -- the lanes it names alone', r.get('clearance') == 'class'
       and wide in cl and len(cl) < len(lanes), (r.get('clearance'), cl, len(lanes)))
    ok('...each at the class clearance', cl and all(abs(c_ - spec['clearance'] - 0.05) < 1e-9 for c_ in cl.values()), cl)
    if not calls:
        return
    _rules0, only0, (rep0, cop0) = calls[0]
    ok('the first lattice laid every lane at the step\'s clearance', only0 is None and abs(_rules0['clearance'] - spec['clearance']) < 1e-9)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cid = {ids[k] for k in cl}
    ok('every other lane\'s copper, and the supply copper, as the step\'s lattice laid it',
       cu_of(tracks, vias, cid, False) == cu_of(cop0['tracks'], cop0['vias'], cid, False))
    ok('...and the classed lane\'s laid again', cu_of(tracks, vias, {ids[wide]}, True) != cu_of(cop0['tracks'], cop0['vias'], {ids[wide]}, True))


def pair_round(td):
    print('18. a pair a local lattice left not as a pair is laid again as one')
    raw, spec = bench(td, family='q32p5dp')
    pn, nn = spec['pairs'][0]
    calls = []

    def patch(lay):
        def rec(b, ref, rules, **kw):
            rep, cop = lay(b, ref, rules, **kw)
            only = kw.get('only')
            if only is None:
                # (the first lattice: the pair's N leg taken out -- no way)
                nid = next(n.net_id for n in b.nets.values() if n.name == nn)
                rep['exits'].pop(nn, None)
                rep['no_way'] = sorted(set(rep['no_way']) | {nn})
                for v in (rep.get('pairs') or {}).values():
                    if nn in (v.get('nets') or ()):
                        v.update(ok=False, together=False, why='a leg not out (the test took it out)')
                cop = {'tracks': [t_ for t_ in cop['tracks'] if t_['net_id'] != nid],
                       'vias': [v_ for v_ in cop['vias'] if v_['net_id'] != nid]}
            elif len([c_ for c_ in calls if c_]) == 0:
                # (the next: the pair out, but said not as a pair)
                for v in (rep.get('pairs') or {}).values():
                    if nn in (v.get('nets') or ()):
                        v.update(ok=False, why='out on two layers (the test says so)')
            calls.append(set(only) if only else None)
            return rep, cop
        return rec
    pcb, (tracks, vias, failed), r = in_process(raw, spec, patch)
    pins = {q.net_name: q.pad_number for q in pcb.footprints[spec['ref']].pads if q.net_id}
    pair_pins = {pins[pn], pins[nn]}
    later = [c_ for c_ in calls[1:] if c_]
    ok('the next lattice was given the pair\'s two pins (a leg is laid again with its mate)', later and later[0] == pair_pins,
       later[:2])
    ok('...and the pair it left not as a pair laid again as one (another lattice given exactly its two pins)',
       len(later) >= 2 and later[1] == pair_pins, later)
    ok('the part ships it as a pair', f'{pn}/{nn}' not in (r.get('pairs_apart') or ()) and r.get('pairs'),
       (r.get('pairs_apart'), r.get('pairs')))
    ok('every lane out', r.get('out') == r.get('lanes') and not failed, (r.get('out'), r.get('lanes'), failed))


def main():
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        laid, _js = lays_the_part(td, raw, spec)
        on_the_back(td, raw, spec)
        on_the_back(td, raw, spec, 'back_paste')
        unmodelled(td, raw, spec)
        via_in_pad(td, raw, spec)
        no_way_gets_a_stub(raw, spec)
        lattice_raises(raw, spec)
        second_step(td, spec, laid)
        pad_override(raw, spec)
        notch_out, notch_js = notched(td, raw, spec)
        rung_declared(notch_out, notch_js, spec)
        local_escalation(os.path.join(td, 'notch.kicad_pcb'), spec)
        long_pad(td, raw, spec)
        clearance_ladder(td, raw, spec)
        local_class(td, spec)
        lone_pin(td, raw, spec)
        neighbour_class(td, raw, spec)
    rungs_hold_the_class()
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        extension_floor(raw, spec)
    with tempfile.TemporaryDirectory() as td:
        pair_round(td)
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
