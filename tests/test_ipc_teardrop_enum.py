#!/usr/bin/env python3
"""A live zone reads the same under kicad-python 0.9, which renamed the
teardrop-type enum (`TeardropType` / TDT_* -> `ZoneTeardropType` / ZTDT_*).

The kipy zone read imported `TeardropType` in the same try as everything
else, so under 0.9 the import failed and took the rest with it: every live
zone's clearance and minimum thickness came back None, and the adapter's
pour test -- which imported the enum beside ZoneType -- read rule areas as
pours. The failure was silent.

On the kicad-python this runs under, and on it made to look like the other
release (the enum and its values renamed one way, or gone):

  1. `kicad_parser._kipy_zone_entries` reads a copper zone's clearance and
     minimum thickness, and flags a teardrop zone, under BOTH spellings;
  2. `kicad_ipc_adapter._is_pour` says no to a rule area, a typed teardrop
     and a copper zone carrying teardrop settings, yes to a pour, under both;
  3. with NEITHER spelling the clearance and thickness are still read, the
     rule area is still not a pour, and a WARNING says teardrops cannot be
     told from pours -- once.

Needs kipy; exits 77 with SKIP: without it.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]

FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


class _Enum:
    """A protobuf enum wrapper's Name / Value / keys, under other names."""

    def __init__(self, mapping):
        self._by_name = dict(mapping)
        self._by_value = {v: k for k, v in mapping.items()}

    def Name(self, v):
        return self._by_value[int(v)]

    def Value(self, n):
        return self._by_name[n]

    def keys(self):
        return list(self._by_name)


@contextlib.contextmanager
def release(bt, spelling):
    """board_types_pb2 made to look like a kicad-python release: 'old'
    (TeardropType, TDT_*), 'new' (ZoneTeardropType, ZTDT_*) or 'none'
    (neither) -- whichever this install has, the other faked."""
    real = {n: getattr(bt, n) for n in ('TeardropType', 'ZoneTeardropType')
            if hasattr(bt, n)}
    base = next(iter(real.values()))
    values = {k.split('_', 1)[1]: base.Value(k) for k in base.keys()}
    for n in real:
        delattr(bt, n)
    if spelling == 'old':
        bt.TeardropType = _Enum({'TDT_' + k: v for k, v in values.items()})
    elif spelling == 'new':
        bt.ZoneTeardropType = _Enum({'ZTDT_' + k: v for k, v in values.items()})
    try:
        yield values
    finally:
        for n in ('TeardropType', 'ZoneTeardropType'):
            if hasattr(bt, n):
                delattr(bt, n)
        for n, e in real.items():
            setattr(bt, n, e)


def main():
    try:
        import kipy  # noqa: F401
        from kipy.board_types import Zone
        from kipy.geometry import PolyLine, PolyLineNode, PolygonWithHoles
        from kipy.proto.board import board_types_pb2 as bt
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with "
              "kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    import kicad_parser as KP
    native = 'new' if hasattr(bt, 'ZoneTeardropType') else 'old'
    print(f"kicad-python's own spelling here: {native}")

    def nm(mm):
        return int(round(mm * 1e6))

    def outline(z):
        pl = PolyLine()
        for x, y in ((0, 0), (5, 0), (5, 5), (0, 5)):
            pl.append(PolyLineNode.from_xy(nm(x), nm(y)))
        pwh = PolygonWithHoles()
        pwh.outline = pl
        z.proto.outline.polygons.append(pwh.proto)

    def zones(values):
        pour = Zone()
        pour.type = bt.ZT_COPPER
        pour.layers = [bt.BL_F_Cu]
        outline(pour)
        pour.clearance, pour.min_thickness = nm(0.3), nm(0.2)
        tear = Zone()
        tear.type = bt.ZT_COPPER
        tear.layers = [bt.BL_F_Cu]
        outline(tear)
        tear.clearance, tear.min_thickness = nm(0.1), nm(0.1)
        tear.proto.copper_settings.teardrop.type = values['VIA_PAD']
        typed = Zone()
        typed.type = bt.ZT_TEARDROP
        typed.layers = [bt.BL_F_Cu]
        outline(typed)
        rule = Zone()
        rule.type = bt.ZT_RULE_AREA
        rule.layers = [bt.BL_F_Cu, bt.BL_B_Cu]
        outline(rule)
        return pour, tear, typed, rule

    def resolve(_net):
        return (0, '')

    for spelling in ('old', 'new', 'none'):
        print(f"-- kicad-python spelling: {spelling}"
              + (' (this install\'s own)' if spelling == native else ' (faked)'))
        KP._KIPY_TEARDROP_WARNED.clear()
        out = io.StringIO()
        with release(bt, spelling) as values, contextlib.redirect_stdout(out), \
                contextlib.redirect_stderr(io.StringIO()):
            pour, tear, typed, rule = zones(values)
            ep = KP._kipy_zone_entries(pour, resolve)
            et = KP._kipy_zone_entries(tear, resolve)
            ok_pour = A._is_pour(pour)
            not_rule = A._is_pour(rule)
            not_typed = A._is_pour(typed)
            not_tear = A._is_pour(tear)
            KP._kipy_zone_entries(tear, resolve)
        said = out.getvalue()
        check('the pour\'s clearance and minimum thickness are read',
              len(ep) == 1 and ep[0].clearance == 0.3 and ep[0].min_thickness == 0.2,
              [(z.clearance, z.min_thickness) for z in ep])
        check('a rule area is not a pour', not not_rule)
        check('a typed teardrop is not a pour', not not_typed)
        check('a pour is a pour', ok_pour)
        if spelling == 'none':
            check('no spelling: a WARNING says teardrops cannot be told from pours',
                  'teardrop zones' in said and 'WARNING' in said, said)
            check('... said once, however many zones read',
                  said.count('WARNING') == 1, said.count('WARNING'))
        else:
            check('the teardrop zone is flagged a teardrop',
                  len(et) == 1 and et[0].teardrop, [z.teardrop for z in et])
            check('the copper zone with teardrop settings is not a pour', not not_tear)
            check('nothing warned', 'WARNING' not in said, said)
            check('kipy_teardrop_kind reads VIA_PAD',
                  KP.kipy_teardrop_kind(tear.teardrop) == 'VIA_PAD'
                  if spelling == native else True)

    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
