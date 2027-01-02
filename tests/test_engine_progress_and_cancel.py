#!/usr/bin/env python3
"""What a front-end hears of an engine's run, and how soon the run it cancels ends (progress_stages.a_run), on small boards.

The pour, the pair step, the route step on the board they leave (the plan of all nets, the routes, the cleanup, what the
pour reaches) and the fan-out of a ball array. Of each:

1. every report is one of ONE fraction that never falls, and says something;
2. no stretch of the run is long without one;
3. the copper is that of a run that nobody listens to;
4. cancelled at a tenth, a half and three quarters of its bar (one of a second or two: at its first report) it ends
   soon, whatever pass is at work: by RoutingCancelled, or -- the fan-out's own passes -- by going home early;
5. and the next run in the same process lays the same copper as before.

The limits are shares of the engine's own time (with a floor of seconds), so a loaded machine moves them along. The
window's half: tests/gui_parity/test_progress_and_cancel_gui.py.

    python3 tests/test_engine_progress_and_cancel.py
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from progress_stages import is_fraction  # noqa: E402
from routing_exceptions import RoutingCancelled  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {str(detail)[:300]}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def read(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def key(segments, vias):
    r = lambda *v: tuple(round(x, 4) for x in v)                                          # noqa: E731
    return (sorted((*sorted((r(*s[0]), r(*s[1]))), round(s[2], 4), *s[3:]) for s in segments),
            sorted((r(*v[:4]), v[4]) for v in vias))


def copper(path):
    pcb = read(path)
    return key([((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, s.net_id) for s in pcb.segments],
               [(v.x, v.y, v.size, v.drill, v.net_id) for v in pcb.vias]), len(pcb.zones or ())


def ball_array(n=12, pitch=0.8):
    """a part of N x N balls, each ball's net with a pad on a ring round it"""
    from kicad_parser import BoardInfo, Footprint
    from synth import make_net, make_pad, make_pcb
    pads, ring, nets, by = [], [], {}, {}
    for k in range(n * n):
        x, y, turn = (k % n - (n - 1) / 2) * pitch, (k // n - (n - 1) / 2) * pitch, 2 * math.pi * k / (n * n)
        its = [make_pad(k + 1, 30 + x, 30 + y, ref='U1', num=f'{chr(65 + k // n)}{k % n + 1}', net_name=f'N{k}', size_x=0.4,
                        size_y=0.4, shape='circle', local_x=x, local_y=y),
               make_pad(k + 1, 30 + 20 * math.cos(turn), 30 + 20 * math.sin(turn), ref='J1', num=str(k + 1), net_name=f'N{k}',
                        size_x=0.4, size_y=0.4, local_x=20 * math.cos(turn), local_y=20 * math.sin(turn))]
        pads.append(its[0])
        ring.append(its[1])
        nets[k + 1], by[k + 1] = make_net(k + 1, f'N{k}', pads=its), its
    layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    return make_pcb(nets=nets, pads_by_net=by, zones=[], footprints={
        r: Footprint(reference=r, footprint_name=f'test:{r}', x=30, y=30, rotation=0.0, layer='F.Cu', pads=ps) for r, ps in (('U1', pads), ('J1', ring))},
        board_info=BoardInfo(layers=dict(enumerate(layers)), copper_layers=layers, board_bounds=(0.0, 0.0, 60.0, 60.0)))


def engines(tmp):
    """[(name, call(what a front-end hands an engine) -> the copper it laid)], each on the board the one before it left"""
    pair, board = (os.path.join(ROOT, 'kicad_files', f'{n}.kicad_pcb') for n in ('lvds_converter_dualclk', 'splitflap_driver'))
    poured, paired, routed = (os.path.join(tmp, f'{n}.kicad_pcb') for n in ('poured', 'paired', 'routed'))

    def pour(**front):
        from route_planes import create_plane
        create_plane(board, poured, ['GND'], ['B.Cu'], **front)
        return copper(poured)

    def pairs(**front):
        from route_diff import batch_route_diff_pairs
        batch_route_diff_pairs(pair, paired, ['/CLK+', '/CLK-', '/DATA+', '/DATA-'], **front)
        return copper(paired)

    def route(**front):
        from route import batch_route
        pcb = read(poured)
        batch_route(poured, routed, sorted(n.name for n in pcb.nets.values() if n.name and len(n.pads) > 1), **front)
        return copper(routed)

    def fan(**front):
        from bga_fanout import generate_bga_fanout
        pcb = ball_array()
        got = generate_bga_fanout(pcb.footprints['U1'], pcb, net_filter=['*'], layers=pcb.board_info.copper_layers, track_width=0.1,
                                  clearance=0.1, via_size=0.45, via_drill=0.2, **front)
        return key([(t['start'], t['end'], t['width'], t['layer'], t['net_id']) for t in got[0]],
                   [(v['x'], v['y'], v['size'], v['drill'], v['net_id']) for v in got[1]]), 0
    return [('the pour', pour), ('the pairs', pairs), ('the ball array', fan), ('the route step', route)]


def main():
    tmp = tempfile.mkdtemp()
    for name, engine in engines(tmp):
        print(f'{name}')
        said = []
        with contextlib.redirect_stdout(io.StringIO()):
            alone = engine()             # (first: what is loaded and compiled once is no part of the time a run takes)
            t0 = time.monotonic()
            laid = engine(progress_callback=lambda c, t, label='': said.append((time.monotonic(), c, t, label)), cancel_check=lambda: False)
            whole = time.monotonic() - t0
        at = [t0, *(s[0] for s in said), t0 + whole]
        gap, i = max((b - a, i) for i, (a, b) in enumerate(zip(at, at[1:])))
        bar = [s[1] for s in said]
        check(f'{len(said)} reports of one rising fraction in {whole:.1f} s', bar and all(is_fraction(s[2]) for s in said)
              and all(b >= a for a, b in zip(bar, bar[1:])) and bar[-1] <= 1000, bar)
        check('each says something', all(s[3].strip() for s in said), said[:5])
        check(f'the longest stretch without one: {gap:.1f} s', gap <= max(5.0, 0.3 * whole), (gap, said[i - 1][3] if i else ''))
        check(f'the copper is that of a run nobody listens to: {len(laid[0][0])} tracks, {len(laid[0][1])} vias, {laid[1]} pour(s)',
              laid == alone and (any(laid[0]) or laid[1]))
        # (by what it reports, not by the clock: a run that is quicker than the first was over before the time of its Cancel came.
        # One of a second or two at its first report: its later ones may be over before)
        for part in (0.1, 0.5, 0.75) if whole > 3 else (0.0,):
            due = []

            def hears(c, t, _label=''):
                if not due and c >= part * t:                                                                          # noqa: B023
                    due.append(time.monotonic())                                                                       # noqa: B023
            t0, ended = time.monotonic(), 'to the end'
            with contextlib.redirect_stdout(io.StringIO()):
                try:
                    engine(progress_callback=hears, cancel_check=lambda: bool(due))                                    # noqa: B023
                except RoutingCancelled:
                    ended = 'cancelled'
            t1 = time.monotonic()
            late = t1 - due[0] if due else float('inf')
            check(f'cancelled where its bar had come to {part:g}: it ended {late:.1f} s later', late <= max(4.0, 0.25 * whole)
                  and (ended == 'cancelled' or name == 'the ball array' and t1 - t0 < 0.95 * whole), ended)
        with contextlib.redirect_stdout(io.StringIO()):
            again = engine()
        check('the next run lays the same copper', again == alone)
    shutil.rmtree(tmp, ignore_errors=True)
    print('\n' + (f'FAILED: {len(FAILS)}' if FAILS else 'PASSED'))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
