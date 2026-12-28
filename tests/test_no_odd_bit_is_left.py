#!/usr/bin/env python3
"""No track is left at an odd angle, however short, when the last look at a board is done (pull_straight).

  python3 tests/test_no_odd_bit_is_left.py

The passes after the router let a piece be that is no longer than a grid step: one shifts a corner by some microns off a graze, and the last
bit to a middle off the grid runs as it comes. The last look left them too. It takes a way for one that is shorter, or as long with fewer
corners, and no way at 0, 45 and 90 is as short as the line. A net for each case, on a board of its own:

1. ZIGZAG: a track along a slant in bits, as such shifts leave it on a fine grid, is drawn at 0, 45 and 90, in fewer tracks and no longer
   than such a way has to be; what runs clean already is not touched by that (STRAIGHT). The smoothing within a run, on its grid, lets such
   bits be as before;
2. JOINT: a bit that leads from a joint of two tracks in a pad on to its middle is taken out: the pad has the joint. VIA IN PAD: so is one
   between the middle of a pad and that of the via laid in it;
3. LEAD: one that leads from a joint in a via to its middle stays such a lead, clean, and ends in the very middle; no joint is led there twice;
4. POUR: in its own net's pour nothing is pulled, and the last bit to a pad's middle is drawn clean in its place;
5. WALLS: a slant between two tracks of another net that leave no other way stays, and is counted. GIVEN: one that the board had stays, and
   is not;
6. every net is joined as before, and no track comes nearer to another net than the rules ask.
"""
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
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from geometry_utils import odd_angle_tracks                               # noqa: E402
from run_utils import evidence, tool                                      # noqa: E402
from test_ends_in_the_middle import W, ends_at, tracks_of, write          # noqa: E402
from test_pour_last import BAD, N, check, read                            # noqa: E402

run = lambda n, *pts, layer='F.Cu', w=W: [(n, layer, *a, *b, w) for a, b in zip(pts, pts[1:])]            # noqa: E731


def look(src, dst, *more):
    """(what the step says of itself, the board after it)"""
    r = subprocess.run([sys.executable, tool('pull_straight.py'), src, dst, *more], capture_output=True, text=True, encoding='utf-8', errors='replace')
    said = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    assert r.returncode == 0 and said, 'BROKEN TEST: ' + (r.stdout + r.stderr)[-800:]
    return json.loads(said[1]), read(evidence(dst, 'the board after the last look'))


def odd(pcb):
    """{net: how many tracks at an odd angle, of any length}"""
    out = {}
    for _mm, _off, s in odd_angle_tracks(pcb, 0.0):
        out[pcb.nets[s.net_id].name] = out.get(pcb.nets[s.net_id].name, 0) + 1
    return out


def mm(tracks):
    return sum(math.dist(a, b) for _l, a, b in tracks)


def board(td):
    pads, tracks, vias = [], [], []
    far = lambda n, *at: pads.extend((f'{n}{i}', x, y, n, 'F.Cu', 0.4, 0.4) for i, (x, y) in enumerate(at))   # noqa: E731
    slant = [(8 + 0.025 * i + (0.0103 if i % 2 else 0.0), 6 + 0.05 * i - (0.0054 if i % 2 else 0.0)) for i in range(13)]
    tracks += run('ZIGZAG', (5, 6), *slant, (slant[-1][0], 10)) + run('STRAIGHT', (5, 14), (8, 14), (10, 16))
    far('ZIGZAG', (5, 6), (slant[-1][0], 10)), far('STRAIGHT', (5, 14), (10, 16))
    tracks += run('JOINT', (20, 5), (20, 8), (23, 11)) + run('JOINT', (20, 8), (20.02, 8.055))
    pads.append(('J', 20.02, 8.055, 'JOINT', 'F.Cu', 1.0, 1.2)), far('JOINT', (20, 5), (23, 11))
    tracks += run('INPAD', (30.02, 8.01), (30, 8)) + run('INPAD', (30, 8), (30, 12), layer='B.Cu')
    pads += [('V', 30.02, 8.01, 'INPAD', 'F.Cu', 0.9, 0.9), ('Vz', 30, 12, 'INPAD', 'B.Cu', 0.4, 0.4)]
    vias.append(('INPAD', 30, 8, 0.3))
    tracks += run('LEAD', (40, 5), (40, 8), (43, 11)) + run('LEAD', (40, 8), (40.05, 8.03)) + run('LEAD', (40.05, 8.03), (40.05, 12), layer='B.Cu')
    vias.append(('LEAD', 40.05, 8.03, 0.3)), far('LEAD', (40, 5), (43, 11)), pads.append(('Lz', 40.05, 12, 'LEAD', 'B.Cu', 0.4, 0.4))
    tracks += run('GND', (10, 33), (10, 30.06), (10.03, 30))
    pads += [('G1', 10.03, 30, 'GND', 'F.Cu', 0.8, 0.8), ('G2', 10, 33, 'GND', 'F.Cu', 0.8, 0.8)]
    a, b, off = (30, 30), (36, 33), (W + 0.15 + 0.0005) / math.hypot(3, 6)
    for n, k in (('SLANT', 0), ('WALL1', 1), ('WALL2', -1)):
        p, q = ((x - 3 * off * k, y + 6 * off * k) for x, y in (a, b))
        tracks += run(n, p, q)
        far(n + '', p, q) if not k else None
        pads.extend((f'{n}{i}', *c, n, 'F.Cu', W, W) for i, c in enumerate((p, q)) if k)
    zone = [('GND', 'F.Cu', [(6, 27), (15, 27), (15, 36), (6, 36)])]
    return pads, tracks, vias, zone


def main():
    with tempfile.TemporaryDirectory(prefix='odd_bits_') as td:
        p = lambda n: os.path.join(td, n + '.kicad_pcb')                                                    # noqa: E731
        pads, tracks, vias, zone = board(td)
        src = write(p('board'), pads, tracks, vias, zone)
        was = odd(read(src))
        assert {'ZIGZAG', 'JOINT', 'INPAD', 'LEAD', 'GND', 'SLANT', 'WALL1', 'WALL2'} == set(was) and was['ZIGZAG'] == 12, f'BROKEN TEST: {was}'
        said, pcb = look(src, p('out'))
        now, before, left = tracks_of(pcb), tracks_of(read(src)), odd(pcb)
        z, wall = now['ZIGZAG'], {'SLANT', 'WALL1', 'WALL2'}
        dx, dy = 8.3 - 5, 10 - 6
        check('1. a slant in bits is drawn at 0, 45 and 90', 'ZIGZAG' not in left and len(z) <= 3 and abs(mm(z) - (max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy))) < 1e-3, f'{len(before["ZIGZAG"])} > {len(z)} tracks, {mm(z):.4f} mm')
        check('1. what runs clean stays as it is', now['STRAIGHT'] == before['STRAIGHT'], now['STRAIGHT'])
        from pcb_modification import octolinear_ways
        got = [octolinear_ways([(0, 0), (0.1, 0.05), (0.2, 0.1)], lambda *_a: True, to_the_nm=nm) for nm in (False, True)]
        check('1. ...and the smoothing within a run lets a slant be', got[0] == {} and list(got[1]) == [0] and got[1][0][0] == 2, f'{got}')
        check('2. the bit from a joint in a pad to its middle goes', 'JOINT' not in left and len(now['JOINT']) == 2 and ends_at(now['JOINT'], 20, 8) == 2, now['JOINT'])
        check('2. so does the one from a pad to the via laid in it', now['INPAD'] == [t for t in before['INPAD'] if t[0] == 'B.Cu'], now['INPAD'])
        lead = [t for t in now['LEAD'] if t[0] == 'F.Cu' and math.dist(*t[1:]) < 0.1]
        check("3. the one from a joint to a via's middle is clean, and ends in it", 'LEAD' not in left and len(lead) == 2 and ends_at(lead, 40.05, 8.03) == 1 and ends_at(lead, 40, 8) == 1, lead)
        check("4. so is one in its own net's pour, one piece with the track before it", 'GND' not in left and len(now['GND']) == 2 and ends_at(now['GND'], 10.03, 30, 5e-3) == 1, now['GND'])
        check('5. a slant between two walls stays and is counted', set(left) == wall and said['odd_left'] == 3, f"{left} {said['odd_left']}")
        said, pcb = look(src, p('given'), '--given', src)
        check('5. what the board had stays, and is not counted', tracks_of(pcb) == before and said['odd_left'] == 0, said['odd_left'])
        from check_connected import check_net_connectivity
        from check_drc import run_drc

        def whole(f):
            b = read(f)
            return {b.nets[n].name: len(check_net_connectivity(n, [s for s in b.segments if s.net_id == n], [v for v in b.vias if v.net_id == n], ps, []).get('disconnected_pads') or ()) for n, ps in b.pads_by_net.items() if n}
        with contextlib.redirect_stdout(io.StringIO()):
            bad = [run_drc(f, clearance=0.15, quiet=True) for f in (src, p('out'))]
        check('6. every net is joined as before, and none stands nearer', whole(src) == whole(p('out')) and len(bad[1]) <= len(bad[0]), f'{whole(p("out"))} {len(bad[0])} {len(bad[1])}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
