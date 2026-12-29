#!/usr/bin/env python3
"""A ground pad whose mask opens by a window alone shuts none of the part's pins in (mask_openings.set_reach, keep).

  python3 tests/test_a_window_in_the_ground_pad.py

A made-up QFN-64, 0.5 mm between its pins, its ground pad's mask margin below 0, and two fiducials in the corners with the margin of KiCad's
library, 0.5 mm. Nothing lies bare beside the window, but KiCad's check names copper as far from the pad as the margin, less the copper's own
width, and looks up to twice the largest margin on the board: so the fiducials decide how far. Held for a track 0.07 mm wide, whatever the run
lays, that ring covered every pin's middle, and not one of 54 lanes came out.

1. a margin of -1.0 mm: every lane comes out, and KiCad finds nothing in the mask;
2. -1.5 mm, where KiCad's own distance covers the pins' middles: every lane comes out all the same. No net stays open for an opening, let alone
   for one that bares nothing;
3. -1.0 mm and tracks 0.1 mm wide, by which KiCad asks 0.9 mm and the pins' middles stand inside of it by 0.025: the last look (pull_straight.py)
   lets each track end as far out in its pin as it takes. KiCad finds nothing in the mask then, every track is in its pin still, and a second
   look moves none. On the other side of the board nothing is asked: a track that ends in a part's pad beneath the ground pad stays in its middle;
4. -1.5 mm, tracks 0.1 mm wide and fiducials with twice the margin, so that KiCad looks as far as it asks: a pin lies in that whole, and its track
   ends in its middle as everywhere;
5. who keeps how much there: a track of a fan-out, which begins in the middle of its pin, less than that middle is off; every other one as much as
   leaves the pin's outer end free; a via, which is bound to no pin, all that KiCad asks;
6. the whole chain (autoroute.py) at -1.5 mm: no net is open and KiCad finds nothing in the mask. The route step's own tracks left the pins by their
   sides, inside of what KiCad asks, while they kept no more than a fan-out's;
7. how far KiCad looks (mask_openings.kicad_looks): twice the largest margin and the web between two openings, or the project's mask-to-copper
   distance or a silk clearance, its own or a rule's, where that is more; and the board's own margin counts though every pad has another. A track
   0.03 mm nearer than `keep` says is named by KiCad, one 0.03 mm farther is not.
"""
import collections
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from check_drc import point_to_pad_distance                             # noqa: E402
from kicad_oracle import find_kicad_cli                                 # noqa: E402
from kicad_parser import parse_kicad_pcb                                # noqa: E402
from mask_openings import keep                                          # noqa: E402
from run_utils import evidence, tool                                    # noqa: E402
from synth import RoutingBoard                                          # noqa: E402

BAD, N = [], [0]
FIDUCIAL = '''  (footprint "t:Fiducial" (layer "F.Cu") (at %s %s) (attr smd) (uuid "00000000-0000-4000-9000-00000000000%s")
    (property "Reference" "FID%s" (at 0 -2 0) (layer "F.SilkS") (uuid "00000000-0000-4000-9000-00000000001%s"))
    (pad "" smd circle (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (solder_mask_margin %s) (clearance 0.5) (uuid "00000000-0000-4000-9000-00000000002%s")))
'''


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def mask_findings(board):
    """KiCad's findings in the mask of BOARD; None without KiCad"""
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', board + '.json', evidence(board)], capture_output=True)
    with open(evidence(board + '.json'), encoding='utf-8') as f:
        return sum(v['type'] == 'solder_mask_bridge' for v in json.load(f)['violations'])


def fanned(td, margin, width=0.2, corners=0.5):
    """(lanes that came out, lanes, KiCad's findings in the mask or None) of the part with that margin on its ground pad, its tracks WIDTH wide; the
    fiducials' margin CORNERS"""
    raw, out = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw, '--family', 'q64p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'],
                   check=True, capture_output=True)
    with open(raw, encoding='utf-8') as f:
        text = f.read()
    text, n = re.subn(r'(\(pad "65" smd rect .*?\(net 57 "GND"\))', lambda m: f'{m[1]} (solder_mask_margin {margin})', text, count=1)
    assert n == 1, 'the ground pad is not where it was'
    text = text.rstrip()[:-1] + ''.join(FIDUCIAL % (x, x, i, i, i, corners, i) for i, x in ((1, 3), (2, 57))) + ')\n'
    with open(raw, 'w', encoding='utf-8') as f:
        f.write(text)
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('qfn_fanout.py'), raw, '--output', out, '--component', 'U1', '--clearance', '0.15', '--width', str(width), '--via-size', '0.5',
                        '--via-drill', '0.2', '--method', 'lattice', '--no-fix-drc-settings'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    assert said, (r.stdout + r.stderr)[-900:]
    path = json.loads(said[1])['fanout_paths']['U1']
    return path.get('out'), path.get('lanes'), mask_findings(out)


def with_a_part_beneath(board):
    """BOARD with a pad of the net of pin 1 on the other side, beneath the ground pad's rim, and a track that comes from outside and ends in its middle"""
    with open(board, encoding='utf-8') as f:
        text = f.read()
    net = re.search(r'\(pad "1" smd .*?(\(net [^)]*\))', text, re.S)[1]
    own = re.search(r'\(segment\b.*?(\(net [^)]*\))', text, re.S)[1]           # (a track names its net as the others of the file do, by its number or its name)
    of_1 = re.sub(r'\(net \d+ ', '(net ', net) if '"' in own else f"(net {re.search('[0-9]+', net)[0]})"
    with open(board, 'w', encoding='utf-8') as f:
        f.write(text.rstrip()[:-1] + f'''  (footprint "t:Part" (layer "B.Cu") (at 30 33.4) (attr smd) (uuid "00000000-0000-4000-9000-000000000031")
    (property "Reference" "C99" (at 0 0 0) (layer "B.Fab") (uuid "00000000-0000-4000-9000-000000000032"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu" "B.Mask") {net} (uuid "00000000-0000-4000-9000-000000000033")))
  (segment (start 30 36.4) (end 30 33.4) (width 0.1) (layer "B.Cu") {of_1} (uuid "00000000-0000-4000-9000-000000000034"))
)
''')


def looked_at(td, name, n):
    """the last look at the board NAME, whose tracks are the run's: the board that comes, the file"""
    out = os.path.join(td, f'look{n}.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), os.path.join(td, name), out, '--given', os.path.join(td, 'in.kicad_pcb')],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    assert not r.returncode and 'Pulled straight' in r.stdout, (r.stdout + r.stderr)[-900:]
    return out


def beside_a_window(td, own=0.0, others=0.0, web=0.0, to_copper=0.0, silk=0.0, rule=0.0, window=-2.0):
    """(what `keep` asks beside a pad with that WINDOW, whether KiCad names a track 0.03 mm nearer, and one 0.03 mm farther; None without KiCad). OWN: the
    board's margin, OTHERS: that of its other pads, every pad having one of its own"""
    path = os.path.join(td, 'beside.kicad_pcb')

    def written(gaps):
        b = RoutingBoard(w=40, h=20)
        for k, gap in enumerate(gaps):
            b.pad(f'U{k}', 10 + 20 * k, 12, f'B{k}', sx=6, sy=6)
            b.pad(f'P{k}', 10 + 20 * k, 17, f'P{k}', sx=1, sy=1)
            b.seg(7 + 20 * k, round(8.9 - gap, 4), 13 + 20 * k, round(8.9 - gap, 4), f'A{k}', w=0.2)
        text = b.text().replace('(pad_to_mask_clearance 0)', f'(pad_to_mask_clearance {own}) (solder_mask_min_width {web})')
        parts = re.split(r'(?=  \(footprint )', text)
        parts = [re.sub(r'(\(pad "1" [^\n]*)\)\n', lambda m: f'{m[1]} (solder_mask_margin {window if chr(34) + "U" in p else others}))\n', p, count=1) for p in parts]
        with open(path, 'w', encoding='utf-8') as f:
            f.write(''.join(parts))
        with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_silk_clearance': silk, 'solder_mask_to_copper_clearance': to_copper}}},
                       'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.02, 'track_width': 0.2}]}, 'meta': {'version': 1}}, f)
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n' + (f'(rule s (constraint silk_clearance (min {rule}mm)))\n' if rule else ''))
    written((1.0, 1.0))
    pcb = tracks(path)[0]
    asked = keep(pcb.footprints['U0'].pads[0], 'F.Cu', 0.2)
    written((max(asked - 0.03, 0.03), asked + 0.03))
    cli = find_kicad_cli(warn=False)
    if not cli:
        return round(asked, 3), None, None
    subprocess.run([cli, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', path + '.json', evidence(path)], capture_output=True)
    with open(evidence(path + '.json'), encoding='utf-8') as f:
        named = ' '.join(i['description'] for v in json.load(f)['violations'] if v['type'] == 'solder_mask_bridge' for i in v['items'])
    return round(asked, 3), '[A0]' in named, '[A1]' in named


def tracks(board):
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(board))
    return pcb, collections.Counter((s.net_id, s.layer, *sorted(((s.start_x, s.start_y), (s.end_x, s.end_y)))) for s in pcb.segments)


def in_pins(board):
    """[how far from the middle of its pin of U1 the nearest end of a track of its net stands, in the pin's copper], a pin with a track in it each"""
    pcb, _its = tracks(board)
    ends = [(s.net_id, e) for s in pcb.segments if s.layer == 'F.Cu' for e in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
    off = [[math.dist(e, (q.global_x, q.global_y)) for i, e in ends if i == q.net_id and point_to_pad_distance(*e, q) <= 0] for q in pcb.footprints['U1'].pads if q.pad_number != '65']
    return [min(o) for o in off if o]


with tempfile.TemporaryDirectory(prefix='window_') as tmp:
    got = fanned(tmp, -1.0)
    check('1. a window 1 mm smaller than the ground pad: every lane comes out', got[0] == got[1] and got[0], got)
    check('1. ...and KiCad finds nothing in the mask' + ('' if got[2] is not None else ' (no kicad-cli here: not asked)'), not got[2], got)
    got = fanned(tmp, -1.5)
    check("2. one that KiCad holds past the pins' middles: every lane comes out all the same", got[0] == got[1] and got[0], got)
    got = fanned(tmp, -1.0, 0.1)
    with_a_part_beneath(os.path.join(tmp, 'out.kicad_pcb'))
    was, once = in_pins(os.path.join(tmp, 'out.kicad_pcb')), looked_at(tmp, 'out.kicad_pcb', 1)
    now, found = in_pins(once), mask_findings(once)
    # (0.026 straight out of the pin, more for one that leaves it aside, less at the ground pad's corners)
    check('3. tracks 0.1 mm wide: they end in their pins, no farther off the middle than it takes', len(now) == len(was) >= got[1] and 0.005 < min(now) and max(now) < 0.05,
          f'{len(was)} -> {len(now)} pins with a track in them, {min(now):.3f} to {max(now):.3f} off')
    check('3. ...and KiCad finds nothing in the mask' + ('' if found is not None else ' (no kicad-cli here: not asked)'), not found, f'{got[2]} -> {found}')
    beneath = [s for s in tracks(once)[0].segments if s.layer == 'B.Cu' and (30, 33.4) in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
    check("3. ...and a track on the other side ends in the middle of its pad beneath the ground pad", len(beneath) == 1, f'{len(beneath)} track(s) end there')
    check('3. ...and a second look moves none', tracks(looked_at(tmp, 'look1.kicad_pcb', 2))[1] == tracks(once)[1])
    fanned(tmp, -1.5, 0.1, 1.0)
    was, now = in_pins(os.path.join(tmp, 'out.kicad_pcb')), in_pins(looked_at(tmp, 'out.kicad_pcb', 3))
    check('4. pins that lie in what KiCad asks whole: their tracks end in the middle', len(now) == len(was) and max(now) < 0.006, f'{len(was)} -> {len(now)}, up to {max(now):.3f} off')
    ground = next(q for q in tracks(os.path.join(tmp, 'in.kicad_pcb'))[0].footprints['U1'].pads if q.pad_number == '65')
    # (its copper ends 0.925 mm from the pins' middles and 1.325 from their outer ends)
    got = [round(k, 3) for k in (keep(ground, 'F.Cu', 0.1, from_pin=True), keep(ground, 'F.Cu', 0.1), keep(ground, None, 0.5), keep(ground, 'F.Cu', 0.1, by_kicad=True))]
    check("5. a fan-out's track, any other, a via, and what KiCad asks of a track", got == [0.825, 1.225, 1.0, 1.4], got)
    fanned(tmp, -1.5, 0.1)
    out = os.path.join(tmp, 'whole.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('autoroute.py'), os.path.join(tmp, 'in.kicad_pcb'), out, '--no-bus-step'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = re.search(r'^AUTOROUTE_OUTPUT: (\{.*\})$', r.stdout, re.M)
    assert said, (r.stdout + r.stderr)[-900:]
    found, open_ = mask_findings(evidence(out)), json.loads(said[1])['open']
    check('6. the whole chain: no net open', open_ == 0, open_)
    check('6. ...and KiCad finds nothing in the mask' + ('' if found is not None else ' (no kicad-cli here: not asked)'), not found, found)
    for what, asks, given in (("the largest margin of a pad, twice", 0.3, dict(others=0.15)), ("the board's own margin, though every pad has another", 0.3, dict(own=0.15)),
                              ('the web between two openings', 0.2, dict(web=0.2)), ("the project's mask-to-copper distance", 0.35, dict(to_copper=0.35, others=0.1)),
                              ("the project's silk clearance", 0.45, dict(silk=0.45, others=0.15)), ('a rule for silk', 0.55, dict(rule=0.55, silk=0.2)),
                              ("no more than the window's own margin, less the track", 0.2, dict(silk=0.45, window=-0.4))):
        got = beside_a_window(tmp, **given)
        check(f'7. {what}: {asks} mm', got[0] == asks and got[1] in (True, None) and not got[2], got)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
