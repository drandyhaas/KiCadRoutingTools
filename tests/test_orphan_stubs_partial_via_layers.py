#!/usr/bin/env python3
"""check_orphan_stubs respects partial-via layer spans via geometry_utils.via_on_layer.

A blind, buried, or micro via only carries copper between its two endpoint
layers in stack order. Previously, find_orphan_stubs ignored via_type/layers
and treated every via on the net as present on all layers, so a dangling trace
on an unspanned layer ending over a partial via was falsely reported connected.

Run: python3 -X utf8 tests/test_orphan_stubs_partial_via_layers.py
"""
import os
import sys
import tempfile

RUN_ALL_FAST_OK = True

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_tools'))

from check_orphan_stubs import find_orphan_stubs  # noqa: E402

BOARD_HEADER = """(kicad_pcb
\t(version 20260206)
\t(generator "pcbnew")
\t(generator_version "10.0")
\t(general (thickness 1.6))
\t(paper "A4")
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(4 "In1.Cu" signal)
\t\t(6 "In2.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(25 "Edge.Cuts" user)
\t)
\t(setup (pad_to_mask_clearance 0))
\t(net 0 "")
\t(net 1 "SIG")
"""

FAILURES = []


def check(name, cond, detail=''):
    if not cond:
        FAILURES.append(name)
    print(f"  {'PASS' if cond else 'FAIL'}  {name}"
          + (f"\n        {detail}" if detail and not cond else ''))


def _pad_fp(i, x, y, layer="F.Cu"):
    return (
        f'\t(footprint "t:P" (layer "{layer}") '
        f'(uuid "aaaaaaaa-0000-0000-0000-0000000{i:05d}")\n'
        f'\t\t(at {x} {y})\n'
        f'\t\t(pad "1" smd rect (at 0 0) (size 1.0 1.0)\n'
        f'\t\t\t(layers "{layer}") (net 1 "SIG")\n'
        f'\t\t\t(uuid "cccccccc-0000-0000-0000-0000000{i:05d}"))\n'
        f'\t)\n'
    )


def _seg(i, x1, y1, x2, y2, layer, w=0.25):
    return (
        f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) '
        f'(layer "{layer}") (net 1) '
        f'(uuid "bbbbbbbb-0000-0000-0000-0000000{i:05d}"))\n'
    )


def _via(i, x, y, via_type, l1, l2, size=0.45, drill=0.2):
    type_tok = f"{via_type} " if via_type else ""
    return (
        f'\t(via {type_tok}(at {x} {y}) (size {size}) (drill {drill}) '
        f'(layers "{l1}" "{l2}") (net 1) '
        f'(uuid "dddddddd-0000-0000-0000-0000000{i:05d}"))\n'
    )


def _write_board(parts):
    fd, path = tempfile.mkstemp(prefix='krt_partial_via_', suffix='.kicad_pcb')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        f.write(BOARD_HEADER + ''.join(parts) + ')\n')
    return path


def test_microvia_does_not_anchor_unspanned_layer():
    """F.Cu<->In1.Cu microvia anchors F.Cu/In1.Cu, not B.Cu."""
    board = _write_board([
        _pad_fp(1, 10.0, 20.0, "F.Cu"),
        _pad_fp(2, 30.0, 20.0, "B.Cu"),
        _seg(1, 10.0, 20.0, 20.0, 20.0, "F.Cu"),
        _seg(2, 20.0, 20.0, 25.0, 20.0, "In1.Cu"),
        _seg(3, 25.0, 20.0, 30.0, 20.0, "In1.Cu"),
        # Dangling B.Cu stub ending right over the F.Cu<->In1.Cu microvia:
        _seg(4, 30.0, 20.0, 20.0, 20.0, "B.Cu"),
        _via(1, 20.0, 20.0, "micro", "F.Cu", "In1.Cu"),
        # Connect In1.Cu end at (30, 20) via a through via to B.Cu pad 2:
        _via(2, 30.0, 20.0, "through", "F.Cu", "B.Cu"),
    ])
    try:
        orphans = find_orphan_stubs(board).get("SIG", {})
        assert (20.0, 20.0) not in orphans.get("F.Cu", set())
        assert (20.0, 20.0) not in orphans.get("In1.Cu", set())
        assert (20.0, 20.0) in orphans.get("B.Cu", set())
    finally:
        os.unlink(board)


def test_buried_via_anchors_inner_span_only():
    """Buried In1.Cu<->In2.Cu via anchors In1.Cu/In2.Cu, not F.Cu or B.Cu."""
    board = _write_board([
        _pad_fp(1, 10.0, 10.0, "F.Cu"),
        _pad_fp(2, 50.0, 10.0, "B.Cu"),
        # Dangling F.Cu stub stopping at the buried via at (30, 10):
        _seg(1, 10.0, 10.0, 30.0, 10.0, "F.Cu"),
        # Buried via spans In1.Cu..In2.Cu:
        _via(1, 30.0, 10.0, "buried", "In1.Cu", "In2.Cu"),
        _seg(2, 30.0, 10.0, 40.0, 10.0, "In1.Cu"),
        _via(2, 40.0, 10.0, "through", "F.Cu", "B.Cu"),
        _seg(3, 30.0, 10.0, 50.0, 10.0, "In2.Cu"),
        _via(3, 50.0, 10.0, "through", "F.Cu", "B.Cu"),
    ])
    try:
        orphans = find_orphan_stubs(board).get("SIG", {})
        assert (30.0, 10.0) in orphans.get("F.Cu", set())
        assert (30.0, 10.0) not in orphans.get("In1.Cu", set())
        assert (30.0, 10.0) not in orphans.get("In2.Cu", set())
    finally:
        os.unlink(board)


def test_untyped_via_remains_through_on_all_layers():
    """An untyped via is a through via per KiCad semantics and anchors B.Cu too."""
    board = _write_board([
        _pad_fp(1, 10.0, 30.0, "F.Cu"),
        _pad_fp(2, 40.0, 30.0, "B.Cu"),
        _seg(1, 10.0, 30.0, 25.0, 30.0, "F.Cu"),
        _via(1, 25.0, 30.0, "", "F.Cu", "In1.Cu"),
        _seg(2, 25.0, 30.0, 40.0, 30.0, "B.Cu"),
    ])
    try:
        orphans = find_orphan_stubs(board).get("SIG", {})
        assert not orphans, f"Expected no orphans for untyped through via, got {orphans}"
    finally:
        os.unlink(board)


def main():
    for fn in (
        test_microvia_does_not_anchor_unspanned_layer,
        test_buried_via_anchors_inner_span_only,
        test_untyped_via_remains_through_on_all_layers,
    ):
        try:
            fn()
            check(fn.__name__, True)
        except AssertionError as exc:
            check(fn.__name__, False, str(exc))
    print(f"\n{len(FAILURES)} failure(s).")
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
