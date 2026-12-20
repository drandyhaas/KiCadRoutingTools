#!/usr/bin/env python3
"""The live (kipy) build lists a board's copper layers in STACK order, as the
text parser does: F.Cu, In1.Cu .. InN.Cu, B.Cu.

The builder walked the adapter's layer-name map, which lists B.Cu second, so
on a real KiCad a board with inner layers came out F.Cu, B.Cu, In1.Cu, ...
A via span F.Cu-In1.Cu then resolved to F.Cu, B.Cu, In1.Cu -- a 'blind' span
over three layers, so the fan-out and the pair router laid no micro vias at
all -- and every list read in copper order (layer costs, routing layers) was
misaligned. The fake board serves the text parse, so only the api-server lane
against KiCad 11.0.0-rc1 showed it (test_1842_via_span_*_gui: GUI 0 vias,
CLI 12).

On a stand-in board whose server reports an eight-layer stack, the REAL
builder's copper_layers equal the text parse's of the same board file, and
via_span.board_span(F.Cu, In1.Cu) is a micro span of exactly those two.

Needs kipy; exits 77 with SKIP: without it.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
BOARD = os.path.join(ROOT, 'tests', 'fixtures', '1842', 'bga_under.kicad_pcb')
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def main():
    try:
        import kipy  # noqa: F401
        from kipy.proto.board import board_types_pb2 as bt
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with kicad-python")
        return 77
    import kicad_ipc_adapter as A
    import kicad_parser as KP
    import via_span

    text = KP.parse_kicad_pcb(BOARD)
    want = list(text.board_info.copper_layers)
    check('the fixture has inner layers (else this proves nothing)',
          len(want) > 2 and want[0] == 'F.Cu' and want[-1] == 'B.Cu', want)
    enabled = [A.layer_id_for(n) for n in want]

    class Board:
        """A kipy Board's reads, the stack enabled as the server reports it
        (by enum value), nothing else on it."""

        def get_enabled_layers(self):
            return sorted(enabled, key=int)

        def get_nets(self):
            return []

        def __getattr__(self, name):
            if name.startswith('get_'):
                return lambda *a, **k: []
            raise AttributeError(name)

    A.get_board_full_path = lambda *a, **k: BOARD
    with contextlib.redirect_stdout(io.StringIO()):
        live = KP.build_pcb_data_from_board(Board())
    got = list(live.board_info.copper_layers)
    check('copper layers in stack order, as the text parse lists them', got == want,
          f'live {got} text {want}')
    with contextlib.redirect_stdout(io.StringIO()):
        span = via_span.board_span(live, ['F.Cu', 'In1.Cu'], None)
        tspan = via_span.board_span(text, ['F.Cu', 'In1.Cu'], None)
    check('a via span F.Cu-In1.Cu is the same span on both: F.Cu, In1.Cu',
          span == tspan and list(span[0]) == ['F.Cu', 'In1.Cu'], (span, tspan))
    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
