#!/usr/bin/env python3
"""A track that runs into its net's own FILLED copper art and ends inside it is joined there: the end-of-run cleanup
keeps it whole.

A net-tagged filled shape (a board-level `gr_rect` / `gr_poly` / `gr_circle` with a `(net ...)`) conducts across its
whole interior, in KiCad and in `check_net_connectivity`. The cleanup's dead-end tests (`_point_anchored`) read the
net's art by its strokes only -- the outline -- so the end of a track that crosses the outline and stops inside, away
from every stroke, was a free end. The dangle trim then cut the track back to where it crosses the outline (its gate
passed: the stroke still touches the cut end), and the dead-end sweep proposed removing it, which only its split guard
refused. On a chain the cut end then sat on the outline beside the track's own via, where a later pass's stub snap
folded a connector back onto it, the smoothing collapsed the two into a stub inside the via, the end-of-run strict
collapse removed that stub, and the net shipped open: the art and the parts it carries were cut off. check_weird
reported the uncut track as a dangling end.

KiCad's own rule, measured with kicad-cli 10.0.6 on this board (`TestTrackEndpointDangling`): a connected item
credits at most ONE end of a track, so the fill anchors a track that ENTERS it (one end outside, one inside) and not
one lying wholly inside it -- that one is `track_dangling` unless something else anchors its other end. The cleanup and
check_weird follow that rule.

Rows, on a board written here (two pads joined by a trunk, a leg from the trunk's middle into a pad-less filled
rectangle of the same net):

  1. dangle trim: the leg that crosses the outline and ends inside is not cut back to the outline
  2. dead-end sweep: the same leg is kept (it alone joins the island; the end is anchored, the gate is not asked)
  3. a spur from the leg's end, wholly inside the fill, is swept and the leg is kept
  4. controls, treated as before: no shape there (the leg is swept); the shape is ANOTHER net's (swept); the shape
     is on the other layer (swept); the shape is unfilled, strokes only (the leg is cut back to the outline); the
     leg runs through the shape and out (cut back to the far outline)
  5. check_weird reports no dangling end on the leg (KiCad: none) and still reports the wholly-inside spur
  6. route.py, end to end: the cleanup ships the leg whole

    python3 tests/test_dead_end_cleanup_art_anchor.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

import run_utils                                                  # noqa: E402
from kicad_parser import parse_kicad_pcb                          # noqa: E402
import pcb_modification as pm                                     # noqa: E402

FAILS = []

HEAD = '''(kicad_pcb
\t(version 20260206)
\t(generator "pcbnew")
\t(generator_version "10.0")
\t(general
\t\t(thickness 1.6)
\t\t(legacy_teardrops no)
\t)
\t(paper "A4")
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(1 "F.Mask" user)
\t\t(3 "B.Mask" user)
\t\t(5 "F.SilkS" user "F.Silkscreen")
\t\t(25 "Edge.Cuts" user)
\t)
\t(setup
\t\t(pad_to_mask_clearance 0)
\t)
'''

RECT = (18.5, 13.0, 21.5, 15.0)          # the art: 3 x 2 mm, stroke 0.2
LEG = (20.0, 10.0, 20.0, 14.0)           # from the trunk's middle across the rect's outline (y 13) to its interior
SPUR = (20.0, 14.0, 20.5, 14.2)          # from the leg's end, wholly inside the rect


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  [{detail}]' if detail else ''))


def _fp(ref, x, y, net):
    return ('\t(footprint "Test:P"\n\t\t(layer "F.Cu")\n\t\t(at %g %g)\n'
            '\t\t(property "Reference" "%s"\n\t\t\t(at 0 0 0)\n\t\t\t(layer "F.SilkS")\n'
            '\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1 1)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n'
            '\t\t(pad "1" smd rect\n\t\t\t(at 0 0)\n\t\t\t(size 1 1)\n\t\t\t(layers "F.Cu" "F.Mask")\n'
            '\t\t\t(net "%s")\n\t\t)\n\t)\n' % (x, y, ref, net))


def _rect(net, layer, fill):
    return ('\t(gr_rect\n\t\t(start %g %g)\n\t\t(end %g %g)\n\t\t(stroke\n\t\t\t(width 0.2)\n'
            '\t\t\t(type solid)\n\t\t)\n\t\t(fill %s)\n\t\t(layer "%s")\n\t\t(net "%s")\n\t)\n'
            % (*RECT, 'yes' if fill else 'no', layer, net))


def _seg(x1, y1, x2, y2, net='SIG', layer='F.Cu', w=0.25):
    return ('\t(segment\n\t\t(start %g %g)\n\t\t(end %g %g)\n\t\t(width %g)\n\t\t(layer "%s")\n\t\t(net "%s")\n\t)\n'
            % (x1, y1, x2, y2, w, layer, net))


def _edge(x1, y1, x2, y2):
    return ('\t(gr_line\n\t\t(start %g %g)\n\t\t(end %g %g)\n\t\t(stroke\n\t\t\t(width 0.1)\n'
            '\t\t\t(type default)\n\t\t)\n\t\t(layer "Edge.Cuts")\n\t)\n' % (x1, y1, x2, y2))


def write_board(path, art_net='SIG', art_layer='F.Cu', fill=True, leg=LEG, spur=False):
    """Pads P1/P2 of SIG joined by a trunk with a tee at (20, 10); the leg from the tee into the art; pads P3/P4 of
    OTHER left unrouted (a net the end-to-end run routes, so its cleanup runs)."""
    parts = [HEAD, _fp('P1', 10, 10, 'SIG'), _fp('P2', 30, 10, 'SIG'), _fp('P3', 5, 18, 'OTHER'),
             _fp('P4', 35, 18, 'OTHER'), _seg(10, 10, 20, 10), _seg(20, 10, 30, 10)]
    if art_net:
        parts.append(_rect(art_net, art_layer, fill))
    if leg:
        parts.append(_seg(*leg))
    if spur:
        parts.append(_seg(*SPUR))
    c = [(0, 0), (40, 0), (40, 20), (0, 20)]
    parts += [_edge(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(''.join(parts) + ')\n')
    return run_utils.evidence(path, 'synthetic art board')


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def sig_tracks(pcb):
    sig = next(k for k, n in pcb.nets.items() if n.name == 'SIG')
    return sig, [s for s in pcb.segments if s.net_id == sig and not getattr(s, 'graphic', False)]


def find(tracks, xy):
    """The track with an end at `xy`'s first point, as (start, end) rounded -- or None."""
    for s in tracks:
        ends = {(round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))}
        if (xy[0], xy[1]) in ends:
            return tuple(sorted(ends))
    return None


def leg_now(tracks, leg=LEG):
    """Where the leg (rooted at the tee) ends now: its far end, or None when it is gone."""
    for s in tracks:
        a = (round(s.start_x, 3), round(s.start_y, 3))
        b = (round(s.end_x, 3), round(s.end_y, 3))
        if a == (leg[0], leg[1]) and b[0] == leg[2] and b != (leg[0], leg[1]):
            return b
        if b == (leg[0], leg[1]) and a[0] == leg[2] and a != (leg[0], leg[1]):
            return a
    return None


def run_pass(path, which):
    pcb = parse(path)
    sig, _ = sig_tracks(pcb)
    with contextlib.redirect_stdout(io.StringIO()):
        if which == 'trim':
            n, _strip = pm.trim_dangles_past_body_anchor([], pcb, {sig})
        else:
            n, _nv, _strip = pm.sweep_dead_ends([], pcb, {sig})
    return n, sig_tracks(pcb)[1]


def main():
    whole = (LEG[2], LEG[3])
    with tempfile.TemporaryDirectory() as td:
        b = write_board(os.path.join(td, 'leg.kicad_pcb'))

        print('1. dangle trim: a leg that enters its net\'s filled art and ends inside is not cut')
        n, tr = run_pass(b, 'trim')
        end = leg_now(tr)
        check('the leg still ends inside the fill, whole', n == 0 and end == whole,
              f'{n} cut; the leg ends at {end}' + (' -- cut back to the outline' if end == (20.0, 13.0) else ''))

        print('2. dead-end sweep: the same leg is kept (it alone joins the pad-less island)')
        n, tr = run_pass(b, 'sweep')
        end = leg_now(tr)
        check('the leg is kept', end == whole, f'{n} swept; the leg ends at {end}')

        print('3. a spur wholly inside the fill is swept (KiCad: track_dangling), the leg stays')
        bs = write_board(os.path.join(td, 'spur.kicad_pcb'), spur=True)
        n, tr = run_pass(bs, 'sweep')
        check('the spur goes, the leg stays whole', find(tr, (SPUR[2], SPUR[3])) is None and leg_now(tr) == whole,
              f'{n} swept; spur {"gone" if find(tr, (SPUR[2], SPUR[3])) is None else "kept"}; '
              f'the leg ends at {leg_now(tr)}')

        print('4. controls, treated as before')
        for label, kw in (('no shape there', dict(art_net=None)),
                          ("the shape is another net's", dict(art_net='OTHER')),
                          ('the shape is on the other layer', dict(art_layer='B.Cu'))):
            bc = write_board(os.path.join(td, 'ctl.kicad_pcb'), **kw)
            n, tr = run_pass(bc, 'sweep')
            check(f'{label}: the sweep removes the leg', leg_now(tr) is None, f'{n} swept; the leg ends at {leg_now(tr)}')
        bc = write_board(os.path.join(td, 'unfilled.kicad_pcb'), fill=False)
        n, tr = run_pass(bc, 'trim')
        check('the shape is unfilled (strokes only): the leg is cut back to the outline',
              n == 1 and leg_now(tr) == (20.0, 13.0), f'{n} cut; the leg ends at {leg_now(tr)}')
        bc = write_board(os.path.join(td, 'through.kicad_pcb'), leg=(20.0, 10.0, 20.0, 16.0))
        n, tr = run_pass(bc, 'trim')
        check('the leg runs through the fill and out: cut back to the far outline',
              n == 1 and leg_now(tr, (20.0, 10.0, 20.0, 16.0)) == (20.0, 15.0),
              f'{n} cut; the leg ends at {leg_now(tr, (20.0, 10.0, 20.0, 16.0))}')

        print('5. check_weird agrees with KiCad')
        from check_weird import check_weird
        for label, path, want in (('the leg ending inside the fill: no dangling end', b, set()),
                                  ('the spur wholly inside: dangling, at its free end', bs, {(SPUR[2], SPUR[3])})):
            pcb = parse(path)
            with contextlib.redirect_stdout(io.StringIO()):
                found, _skipped = check_weird(pcb, ['SIG'])
            got = {(round(f['x'], 3), round(f['y'], 3)) for f in found if f['category'] == 'dangling-end'}
            check(label, got == want, f'dangling ends at {sorted(got)}')

        print('6. route.py end to end: the cleanup ships the leg whole')
        out = os.path.join(td, 'out.kicad_pcb')
        run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), b, out,
                         '--nets', '*', '--clearance', '0.2', '--track-width', '0.25'], accept=True)
        _sig, tr = sig_tracks(parse(run_utils.evidence(out, 'routed board')))
        end = leg_now(tr)
        check('the written board carries the leg to its end inside the fill', end == whole,
              f'the leg ends at {end}' + (' -- cut back to the outline' if end == (20.0, 13.0) else ''))

    print('PASS' if not FAILS else f'FAILED: {len(FAILS)}: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
