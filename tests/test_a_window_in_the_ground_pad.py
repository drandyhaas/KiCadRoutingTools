#!/usr/bin/env python3
"""A ground pad whose mask opens by a window alone shuts none of the part's pins in (mask_openings.set_reach, keep).

  python3 tests/test_a_window_in_the_ground_pad.py

A made-up QFN-64, 0.5 mm between its pins, its ground pad's mask margin below 0, and two fiducials in the corners with the margin of KiCad's
library, 0.5 mm. Nothing lies bare beside the window, but KiCad's check names copper as far from the pad as the margin, less the copper's own
width, and looks up to twice the largest margin on the board: so the fiducials decide how far. Held for a track 0.07 mm wide, whatever the run
lays, that ring covered every pin's middle, and not one of 54 lanes came out.

1. a margin of -1.0 mm: every lane comes out, and KiCad finds nothing in the mask;
2. -1.5 mm, where KiCad's own distance covers the pins' middles: every lane comes out all the same. No net stays open for an opening, let alone
   for one that bares nothing.
"""
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_oracle import find_kicad_cli                                 # noqa: E402
from run_utils import evidence, tool                                    # noqa: E402

BAD, N = [], [0]
FIDUCIAL = '''  (footprint "t:Fiducial" (layer "F.Cu") (at %s %s) (attr smd) (uuid "00000000-0000-4000-9000-00000000000%s")
    (property "Reference" "FID%s" (at 0 -2 0) (layer "F.SilkS") (uuid "00000000-0000-4000-9000-00000000001%s"))
    (pad "" smd circle (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (solder_mask_margin 0.5) (clearance 0.5) (uuid "00000000-0000-4000-9000-00000000002%s")))
'''


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def fanned(td, margin):
    """(lanes that came out, lanes, KiCad's findings in the mask or None) of the part with that margin on its ground pad"""
    raw, out = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw, '--family', 'q64p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'],
                   check=True, capture_output=True)
    with open(raw, encoding='utf-8') as f:
        text = f.read()
    text, n = re.subn(r'(\(pad "65" smd rect .*?\(net 57 "GND"\))', lambda m: f'{m[1]} (solder_mask_margin {margin})', text, count=1)
    assert n == 1, 'the ground pad is not where it was'
    text = text.rstrip()[:-1] + ''.join(FIDUCIAL % (x, x, i, i, i, i) for i, x in ((1, 3), (2, 57))) + ')\n'
    with open(raw, 'w', encoding='utf-8') as f:
        f.write(text)
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('qfn_fanout.py'), raw, '--output', out, '--component', 'U1', '--clearance', '0.15', '--width', '0.2', '--via-size', '0.5',
                        '--via-drill', '0.2', '--method', 'lattice', '--no-fix-drc-settings'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    assert said, (r.stdout + r.stderr)[-900:]
    path, cli, found = json.loads(said[1])['fanout_paths']['U1'], find_kicad_cli(warn=False), None
    if cli:
        subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', out + '.json', evidence(out)], capture_output=True)
        with open(evidence(out + '.json'), encoding='utf-8') as f:
            found = sum(v['type'] == 'solder_mask_bridge' for v in json.load(f)['violations'])
    return path.get('out'), path.get('lanes'), found


with tempfile.TemporaryDirectory(prefix='window_') as tmp:
    got = fanned(tmp, -1.0)
    check('1. a window 1 mm smaller than the ground pad: every lane comes out', got[0] == got[1] and got[0], got)
    check('1. ...and KiCad finds nothing in the mask' + ('' if got[2] is not None else ' (no kicad-cli here: not asked)'), not got[2], got)
    got = fanned(tmp, -1.5)
    check("2. one that KiCad holds past the pins' middles: every lane comes out all the same", got[0] == got[1] and got[0], got)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
