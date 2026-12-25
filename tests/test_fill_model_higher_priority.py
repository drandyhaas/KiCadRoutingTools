"""ZoneFillModel: a pour gives way to the KEPT fill of every higher-priority
pour of another net on its layer.

KiCad fills the higher-priority pour first, removes its isolated islands, and
the lower one then fills around what that pour keeps, at the pair's
clearance -- its fill, not its outline (measured on pcbnew 10.0.6: a lower
pour fills inside a higher pour's outline wherever that pour keeps no fill,
and never on fill it keeps). A model that ignored the higher pour poured the
lower one straight through it and joined pieces KiCad leaves apart: a pocket
of a board-wide pour fenced by a foreign track and a higher-priority island
read as the plane, the route step skipped its net as complete, and the net
shipped open.

Pours of the SAME priority stay unmodelled (#483 item 6, pinned in
tests/test_fill_model_netclass_483.py).

Also: a higher pour beside the lower one's edge -- its fill just past the
lower pour's grid -- builds, and its gap is kept up to that edge (a split
plane's islands side by side raised in the grow before); a teardrop is given
way to as its outline, with no model of its own; and a long chain of
priorities builds without recursing.

And what the higher pour keeps ends at a row of foreign vias it cannot pass:
the piece beyond hangs on nothing, KiCad takes it away and the lower pour
fills there. Its cells touched those of the piece this side, so both counted
as kept and the lower pour lost all that ground (`via_row`; held against
KiCad's own fill of the same boards where there is a KiCad).
"""
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_tools'))

import plane_fill_model as PFM                                         # noqa: E402
from plane_fill_model import ZoneFillModel, get_zone_model, kept_fill  # noqa: E402

LOW = [(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (0.0, 4.0)]


def zone(net_id, priority, polygon):
    return SimpleNamespace(net_id=net_id, layer='F.Cu', clearance=0.1,
                           min_thickness=0.1, priority=priority,
                           island_removal_mode=0, polygon=list(polygon))


def pad(net_id, x, y):
    return SimpleNamespace(net_id=net_id, global_x=x, global_y=y, size_x=0.4,
                           size_y=0.4, shape='rect', rect_rotation=0.0,
                           layers=['F.Cu'], drill=0, pad_type='smd',
                           local_clearance=0.0, component_ref='U1',
                           pad_number=str(net_id))


def board(zones, pads=(), segments=()):
    by_net = {}
    for p in pads:
        by_net.setdefault(p.net_id, []).append(p)
    return SimpleNamespace(vias=[], segments=list(segments), pads_by_net=by_net,
                           zones=list(zones), board_info=SimpleNamespace(keepouts=[]))


def joined(pcb, z, a, b):
    m = ZoneFillModel(pcb, z)
    assert m.ok
    ca, cb = m.query_component(*a), m.query_component(*b)
    assert ca and cb, f"no fill at {a} or {b}: {ca}, {cb}"
    return ca == cb


#: (pitch of the vias, their y offset, their tilt): at a clearance of 0.2 mm (a net class's where a board has no project) a
#: via keeps the pour 0.425 from its centre: gaps of 0.04-0.09 mm, which KiCad does not pour at a least width of 0.1, and
#: of 0.103 (its ground parts there as it is deflated, and the inflate joins it again) and 0.11-0.16, which it does
ROWS = [(p, o, t) for p in (0.89, 0.91, 0.93, 0.94, 0.953, 0.96, 0.98, 1.01) for o in (0.0, 0.013, 0.37) for t in (0.0, 0.13, 0.7071)]
#: gaps of 0.095-0.099 mm, which KiCad pours or not as the polygons of its knock-outs happen to lie
DOUBTFUL = [(p, o, t) for p in (0.945, 0.947, 0.949) for o in (0.0, 0.37) for t in (0.0, 0.13, 0.26, 0.7071)]


def via_row(pitch, offset, tilt):
    """the vias (0.45, net 3) of a row across LOW and past it, round x = 5: an upper pour over all of LOW is parted by it
    where it cannot pass between two of them"""
    from kicad_parser import Via
    return [Via(x=5.0 + tilt * (k * pitch - 2.0), y=-1.0 + offset + k * pitch * (1 - tilt * tilt) ** 0.5, size=0.45,
                drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=3) for k in range(12)]


def kicad_fills_beyond(rows):
    """[does KiCad fill the LOWER pour at (8, 2)?] of a board a row, or None without a KiCad"""
    import tempfile
    from kicad_exact_fill import find_kicad_python, refill_islands
    from shapely.geometry import Point, Polygon
    if not find_kicad_python():
        return None
    out = []
    with tempfile.TemporaryDirectory(prefix='via_row_') as td:
        for n, row in enumerate(rows):
            f = os.path.join(td, f'{n}.kicad_pcb')
            z = lambda net, pr, pts: (                                                      # noqa: E731
                f'(zone (net "{net}") (layer "F.Cu") (hatch edge 0.5) (priority {pr}) (connect_pads yes (clearance 0.2)) '
                f'(min_thickness 0.1) (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts '
                + ' '.join(f'(xy {x + 20} {y + 20})' for x, y in pts) + ')))')
            p = lambda ref, net, x, y: (                                                    # noqa: E731
                f'(footprint "t:{ref}" (layer "F.Cu") (at {x + 20} {y + 20}) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS")) '
                f'(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net "{net}")))')
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write('(kicad_pcb (version 20260206) (generator "t") (general (thickness 1.6)) (paper "A4") (layers (0 "F.Cu" signal) '
                         '(2 "B.Cu" signal) (25 "Edge.Cuts" user) (5 "F.SilkS" user)) (setup (pad_to_mask_clearance 0)) '
                         + ' '.join(f'(via (at {v.x + 20} {v.y + 20}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net "T"))' for v in row)
                         + p('U1', 'S', 2.0, 2.0) + p('U2', 'G', 9.7, 3.7)
                         + '(gr_rect (start 15 15) (end 40 35) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts")) '
                         + z('G', 0, LOW) + z('S', 1, [(-0.5, -0.5), (9.0, -0.5), (9.0, 4.5), (-0.5, 4.5)]) + ')')
            got = refill_islands(f)
            assert got, f"KiCad gave no fill of {f}"
            out.append(any(Polygon(q).buffer(0).contains(Point(28, 22)) for q in got.get(('G', 'F.Cu'), []) if len(q) > 2))
    return out


def test_via_row():
    low, over = zone(1, 0, LOW), zone(2, 1, [(-0.5, -0.5), (9.0, -0.5), (9.0, 4.5), (-0.5, 4.5)])
    low.clearance = over.clearance = 0.2

    def filled(row):
        pcb = board([low, over], pads=[pad(2, 2.0, 2.0), pad(1, 9.7, 3.7)])
        pcb.vias = via_row(*row)
        return bool(ZoneFillModel(pcb, low).query_component(8.0, 2.0))
    said = [filled(row) for row in ROWS]
    want = [p < 0.95 for p, _o, _t in ROWS]
    assert said == want, "the lower pour beyond a row of vias the upper one cannot pass: " + str(
        [(row, 'filled' if a else 'taken for the upper pour\'s') for row, a, b in zip(ROWS, said, want) if a != b])
    sure = [row for row in DOUBTFUL if filled(row)]
    assert not sure, f"ground the lower pour has only where KiCad's polygons happen to lie so: {sure}"
    some = slice(None, None, 4)
    kicad = kicad_fills_beyond([via_row(*row) for row in ROWS[some]])
    assert kicad is None or kicad == want[some], f"KiCad fills otherwise: {list(zip(ROWS[some], kicad))}"
    print(f"PASS: a piece of a higher pour that hangs on nothing beyond a row of vias gives its ground back ({len(ROWS)} rows"
          + (", KiCad's fill the same)" if kicad else ')'))


def main():
    test_via_row()
    low = zone(1, 0, LOW)
    band = [(4.5, -1.0), (5.5, -1.0), (5.5, 5.0), (4.5, 5.0)]

    # A higher-priority pour across the lower one, with an item of its own net
    # on it: kept, so the lower pour is cut in two.
    hi = zone(2, 1, band)
    pcb = board([low, hi], pads=[pad(2, 5.0, 2.0)])
    assert not joined(pcb, low, (2.0, 2.0), (8.0, 2.0)), \
        "a kept higher-priority pour across this one did not cut it"
    m = ZoneFillModel(pcb, low)
    assert not m.query_component(5.0, 3.0), \
        "this pour filled on a higher-priority pour's kept fill"
    assert not m.query_component(5.55, 3.0), \
        "this pour filled within the clearance of a higher pour's fill"
    assert m.query_component(5.7, 3.0), \
        "over-carved: no fill a clearance and more past the higher pour"

    # The same pour with no item of its net at all: every island of it touches
    # nothing, and KiCad then removes none of them (measured on 10.0.6: one
    # piece, two pieces, on one layer and on two).
    wall = SimpleNamespace(net_id=3, layer='F.Cu', width=0.2, start_x=5.0,
                           start_y=-1.0, end_x=5.0, end_y=5.0)
    broad = [(3.0, -1.0), (7.0, -1.0), (7.0, 5.0), (3.0, 5.0)]
    assert not joined(board([low, zone(2, 1, band)]), low, (2.0, 2.0), (8.0, 2.0)), \
        "a higher pour that touches nothing of its net did not carve this one"
    pcb = board([low, zone(2, 1, broad)], segments=[wall])
    m = ZoneFillModel(pcb, low)
    assert not m.query_component(4.0, 2.0) and not m.query_component(6.3, 2.0), \
        "a piece of a higher pour none of whose pieces touches its net was taken for removed"

    # ...and one that removes no island (island_removal_mode 1) keeps the piece
    # that touches nothing beside one that does.
    hi = zone(2, 1, broad)
    pcb = board([low, hi], pads=[pad(2, 3.6, 2.0)], segments=[wall])
    assert ZoneFillModel(pcb, low).query_component(6.3, 2.0), \
        "a removed island of a higher pour still carved this one"
    hi.island_removal_mode = 1
    pcb = board([low, hi], pads=[pad(2, 3.6, 2.0)], segments=[wall])
    assert not ZoneFillModel(pcb, low).query_component(6.3, 2.0), \
        "a higher pour that keeps every island did not carve this one"

    # Equal priority, or this pour the higher one: no knock-out (#483 item 6
    # is not modelled; a lower pour never carves a higher one).
    for p_hi, p_lo in ((0, 0), (1, 2)):
        lo = zone(1, p_lo, LOW)
        pcb = board([lo, zone(2, p_hi, band)], pads=[pad(2, 5.0, 2.0)])
        assert joined(pcb, lo, (2.0, 2.0), (8.0, 2.0)), \
            f"a pour of priority {p_hi} carved one of priority {p_lo}"

    # FILL, not outline: a higher pour whose outline is wide but whose fill a
    # foreign track wall splits, its own item on one side only. The other
    # side is a removed island, and the lower pour fills it; the kept side
    # still cuts the lower pour in two.
    wide = zone(2, 1, [(3.0, -1.0), (7.0, -1.0), (7.0, 5.0), (3.0, 5.0)])
    wall = SimpleNamespace(net_id=3, layer='F.Cu', width=0.2, start_x=5.0,
                           start_y=-1.0, end_x=5.0, end_y=5.0)
    pcb = board([low, wide], pads=[pad(2, 3.6, 2.0)], segments=[wall])
    k = kept_fill(pcb, wide, get_zone_model(pcb, wide))
    assert k is not None and k.any(), "the higher pour's own side was not kept"
    m = ZoneFillModel(pcb, low)
    assert m.query_component(6.3, 2.0), \
        "the lower pour did not fill a higher pour's removed island"
    assert not m.query_component(4.0, 2.0), \
        "the lower pour filled the higher pour's kept side"
    assert m.query_component(2.0, 2.0) != m.query_component(6.3, 2.0), \
        "the higher pour's kept side did not cut the lower pour"

    # A THREAD of the higher pour across this one, about as wide as its least
    # width, between two walls of a third net: KiCad pours it, so it cuts this
    # pour in two wherever it lies on the grid. The higher pour's own model may
    # miss it (no core sample in it), which is no join of ITS two sides but no
    # way through for this one either. A thread clearly too thin is not poured,
    # and this pour goes through.
    band = zone(2, 1, [(3.0, 1.0), (7.0, 1.0), (7.0, 3.0), (3.0, 3.0)])
    band.clearance = low.clearance
    missed = 0
    for w, cuts in ((0.1, True), (0.11, True), (0.12, True), (0.04, False)):
        for k in range(10):
            y = 2.0 + k * 0.005
            # (the walls stand the clearance, 0.1, off the thread's two edges)
            walls = [SimpleNamespace(net_id=3, layer='F.Cu', width=0.1, start_x=4.0, start_y=y + side * (w / 2 + 0.15),
                                     end_x=6.0, end_y=y + side * (w / 2 + 0.15)) for side in (-1, 1)]
            pcb = board([low, band], pads=[pad(2, 3.4, 2.0), pad(2, 6.6, 2.0)], segments=walls)
            om = get_zone_model(pcb, band)
            cell = lambda mask, m, x, yy: bool(mask[int((x - m.x0) / m.cell), int((yy - m.y0) / m.cell)])
            own = kept_fill(pcb, band, om)
            wide_ = kept_fill(pcb, band, om, widest=True)
            assert (wide_ | own == wide_).all(), "the widest reading lacks fill the plain one has"
            row = lambda mask: any(cell(mask, om, 5.0, y + d) for d in (-0.05, -0.025, 0.0, 0.025, 0.05))
            missed += cuts and not row(own)
            assert row(wide_) == cuts, f"a thread {w} mm wide at y {y:.3f}: {'missed' if cuts else 'counted'} for a pour below"
            m = ZoneFillModel(pcb, low)
            assert not cuts or not m.query_component(5.0, y), f"this pour filled on a thread {w} mm wide at y {y:.3f}"
    assert missed, "no thread the plain reading misses: the case is not in the test"
    band = [(4.5, -1.0), (5.5, -1.0), (5.5, 5.0), (4.5, 5.0)]

    # A conservative model gives way too.
    hi = zone(2, 1, band)
    pcb = board([low, hi], pads=[pad(2, 5.0, 2.0)])
    c = ZoneFillModel(pcb, low, conservative=True, hole_clearance=0.0)
    assert c.ok and c.query_component(2.0, 2.0) != c.query_component(8.0, 2.0), \
        "a conservative model poured through a higher pour's kept fill"

    # A higher pour just past the lower one's edge (a split plane's islands
    # side by side): the model builds, and keeps the pair's gap from that
    # pour's fill right up to its own edge.
    for gap in (0.05, 0.1, 0.15, 0.2, 0.3):
        hi = zone(2, 1, [(0.0, 4.0 + gap), (10.0, 4.0 + gap), (10.0, 8.0), (0.0, 8.0)])
        pcb = board([low, hi], pads=[pad(2, 5.0, 6.0)])
        m = ZoneFillModel(pcb, low)
        assert m.ok, f"no model with a higher pour {gap} mm past the edge"
        assert m.query_component(5.0, 3.85), f"over-carved by a higher pour {gap} mm past the edge"
    # ...the higher pour's fill just past the lower one's grid still keeps
    # its clearance (0.1) from it: no fill at 3.97, 0.08 from that fill
    hi = zone(2, 1, [(0.0, 4.05), (10.0, 4.05), (10.0, 8.0), (0.0, 8.0)])
    m = ZoneFillModel(board([low, hi], pads=[pad(2, 5.0, 6.0)]), low)
    assert not m.query_component(5.0, 3.97), \
        "the lower pour filled within the clearance of a higher pour's fill past its grid"

    # A teardrop of another net, above this pour's priority: given way to as
    # its outline, and no model of its own is built.
    td = zone(2, 30000, [(4.8, 1.8), (5.6, 1.8), (5.6, 2.2), (4.8, 2.2)])
    td.teardrop = True
    pcb = board([low, td], pads=[pad(2, 5.0, 2.0)])
    m = get_zone_model(pcb, low)
    assert m is not None and not m.query_component(5.2, 2.0), \
        "the lower pour filled a teardrop's outline"
    assert m.query_component(5.2, 2.6), "over-carved round a teardrop"
    assert not any(k[2] == id(td) for k in getattr(pcb, PFM._CACHE_ATTR)), \
        "a model was built for a teardrop"

    # A chain of priorities, listed lowest first: no recursion through the
    # chain (each higher pour finds those above it built).
    n = 400
    zs = [zone(i + 1, i, [(0.0, i * 0.01), (10.0, i * 0.01), (10.0, 4.0), (0.0, 4.0)]) for i in range(n)]
    pcb = board(zs, pads=[pad(n, 5.0, 3.9)])
    m = get_zone_model(pcb, zs[0])
    assert m is not None, "a chain of priorities did not build"

    # kept_fill is computed once per copper state.
    hi = zone(2, 1, band)
    pcb = board([low, hi], pads=[pad(2, 5.0, 2.0)])
    om = get_zone_model(pcb, hi)
    assert kept_fill(pcb, hi, om) is kept_fill(pcb, hi, om), "kept_fill recomputed"

    print("PASS: a pour gives way to the kept fill of higher-priority pours")


if __name__ == '__main__':
    main()
