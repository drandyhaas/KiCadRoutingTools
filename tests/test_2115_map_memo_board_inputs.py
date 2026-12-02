"""The oracle's incremental base map and the tap window-map memo depend on
board inputs that are neither copper nor held in the config object: the
copper-to-hole floor (read off the project file or the live design settings),
the mask flag and the keep-out rule areas (set in place on board_info), and
the config's own fields. A change to any of them must build a new map."""
import os
import sys
import tempfile
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

import obstacle_map  # noqa: E402
import plane_pad_tap as ppt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from plane_region_connector import IncrementalBaseMap, base_map_stamp  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BOARD = """(kicad_pcb (version 20240108) (generator test)
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "SIG")
  (gr_line (start 0 0) (end 30 0) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 30 0) (end 30 20) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 30 20) (end 0 20) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 0 20) (end 0 0) (layer "Edge.Cuts") (width 0.1))
  (segment (start 8 10) (end 14 10) (width 0.2) (layer "F.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000001"))
  (via (at 5 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000003"))
  (footprint "test:SMD" (at 20 10) (layer "F.Cu")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "SIG"))
  )
)
"""


def _board():
    with tempfile.NamedTemporaryFile(suffix='.kicad_pcb', mode='w', delete=False) as f:
        f.write(BOARD)
        path = f.name
    try:
        pcb = parse_kicad_pcb(path)
    finally:
        os.unlink(path)
    pcb.board_info.keepouts = [{
        'polygon': [(1., 1.), (4., 1.), (4., 4.)], 'holes': [],
        'layers': {'F.Cu'}, 'tracks_allowed': False, 'vias_allowed': False,
        'name': 'k'}]
    return pcb


def _config():
    return GridRouteConfig(track_width=0.2, clearance=0.2, grid_step=0.1,
                           via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'])


class _Floor:
    """Stands in for the project file's copper-to-hole value."""

    def __init__(self):
        self.value = 0.2

    def patch(self):
        return mock.patch.object(obstacle_map, 'resolve_hole_clearance',
                                 lambda *a, **k: self.value)


def _edits(pcb, cfg, floor):
    """(label, change) for each input a map depends on besides copper."""
    def hole_floor():
        floor.value = 0.35

    def keepout_point():
        pcb.board_info.keepouts[0]['polygon'][0] = (2., 2.)

    def keepout_flag():
        pcb.board_info.keepouts[0]['vias_allowed'] = True

    def mask_flag():
        pcb.board_info.mask_keepouts = False

    return [('hole floor', hole_floor), ('keep-out point', keepout_point),
            ('keep-out flag', keepout_flag), ('mask flag', mask_flag)]


def test_oracle_base_rebuilds_when_a_board_input_changes():
    floor = _Floor()
    with floor.patch():
        _oracle_base(floor)


def _oracle_base(floor):
    pcb, cfg = _board(), _config()
    memo = IncrementalBaseMap()
    builds = []

    def get():
        return memo.get(1, pcb, lambda: builds.append(1) or object(),
                        lambda obs, segs, vias: True,
                        *base_map_stamp(pcb, cfg, ('F.Cu', 'B.Cu'), 0.3, 0.25))

    first = get()
    assert get() is first and len(builds) == 1
    import routing_defaults
    from design_rules import DesignRules
    cfg.rules = DesignRules()
    edits = _edits(pcb, cfg, floor) + [
        ('config field', lambda: setattr(cfg, 'clearance', 0.25)),
        ('rule minimum', lambda: cfg.rules.board_min.__setitem__('min_clearance', 0.8)),
        ('board cutout', lambda: setattr(pcb.board_info, 'board_cutouts',
                                         [[(5., 5.), (7., 5.), (7., 7.)]])),
        ('cutout point', lambda: pcb.board_info.board_cutouts[0].append((5., 7.))),
        ('net keep-out', lambda: setattr(pcb, '_net_keepouts', [{'nets': {'GND'}}])),
        ('sense branches', lambda: setattr(pcb, 'sense_branches', [('SIG', 1)])),
        ('mask default', lambda: setattr(routing_defaults, 'MASK_KEEPOUTS',
                                         not routing_defaults.MASK_KEEPOUTS))]
    with mock.patch.object(routing_defaults, 'MASK_KEEPOUTS', routing_defaults.MASK_KEEPOUTS):
        _run_edits(get, builds, edits)
    # A read-only rule query fills the table's memo: nothing changed.
    get()
    n = len(builds)
    cfg.rules.resolve('clearance', cfg.rules.item_for_net(1))
    get()
    assert len(builds) == n, "a rule query rebuilt the base map"
    # A graded table holds what grading left on it, which does not pickle.
    cfg.rules._grade_courtyards = (None, lambda: None, None)
    get()
    assert len(builds) == n, "grading rebuilt the base map"
    cfg.rules.board_min['min_clearance'] = 0.9
    get()
    assert len(builds) == n + 1, "graded rules: the stale base map was served"


def _run_edits(get, builds, edits):
    for n, (label, change) in enumerate(edits, start=2):
        change()
        got = get()
        assert len(builds) == n, f"{label}: the stale base map was served"
        assert get() is got and len(builds) == n, f"{label}: not reused after"


def test_oracle_base_stamp_follows_the_call_arguments():
    pcb, cfg = _board(), _config()
    a = base_map_stamp(pcb, cfg, ('F.Cu',), 0.3, 0.25)[0]
    assert a == base_map_stamp(pcb, cfg, ('F.Cu',), 0.3, 0.25)[0]
    assert a != base_map_stamp(pcb, cfg, ('F.Cu', 'B.Cu'), 0.3, 0.25)[0]
    assert a != base_map_stamp(pcb, cfg, ('F.Cu',), 0.3, 0.3)[0]


class _Map:
    def clone(self):
        return _Map()


def test_tap_map_memo_rebuilds_when_a_board_input_changes():
    floor = _Floor()
    with floor.patch(), mock.patch.object(ppt, '_TAP_MAP_CACHE_SIZE', 8):
        _tap_map(floor)


def _tap_map(floor):
    pcb, cfg = _board(), _config()
    builds = []

    def builder(local, config, net_id):
        builds.append(1)
        return _Map()

    def get():
        wkey = ppt._tap_window_key(pcb, pcb)
        return ppt._memo_window_build(pcb, builder, wkey, pcb, cfg, 1)

    get()
    get()
    assert len(builds) == 1
    import routing_defaults
    pcb.board_info.board_cutouts = [[(8., 8.), (9., 8.), (9., 9.), (8., 9.)]]
    pcb.sense_branches = [{'net': 'SIG', 'reason': 'unresolved'}]
    pcb.board_info.mask_keepouts = None
    edits = [
        ('cutout point', lambda: pcb.board_info.board_cutouts[0].__setitem__(1, (12., 8.))),
        ('sense branch field', lambda: pcb.sense_branches[0].__setitem__('reason', None)),
        ('mask default', lambda: setattr(routing_defaults, 'MASK_KEEPOUTS',
                                         not routing_defaults.MASK_KEEPOUTS)),
    ] + _edits(pcb, cfg, floor)
    with mock.patch.object(routing_defaults, 'MASK_KEEPOUTS', routing_defaults.MASK_KEEPOUTS):
        _tap_edits(get, builds, edits)


class _Branch:
    """A sense branch as the maps see it: fields, plus a memo a build fills."""

    def __init__(self):
        self.name, self.reason = 'SIG', 'unresolved'


def test_a_branch_memo_filled_by_a_build_keeps_both_keys():
    pcb, cfg = _board(), _config()
    pcb.sense_branches = [_Branch()]
    tap = ppt._tap_window_key(pcb, pcb)[0]
    base = base_map_stamp(pcb, cfg)[0]
    pcb.sense_branches[0]._pieces = {1: [(0., 0., 1., 1.)]}
    assert ppt._tap_window_key(pcb, pcb)[0] == tap
    assert base_map_stamp(pcb, cfg)[0] == base
    pcb.sense_branches[0].reason = None
    assert ppt._tap_window_key(pcb, pcb)[0] != tap
    assert base_map_stamp(pcb, cfg)[0] != base


def _tap_edits(get, builds, edits):
    get()
    assert len(builds) == 2, "the tap map was not reused"
    for n, (label, change) in enumerate(edits, start=3):
        change()
        get()
        assert len(builds) == n, f"{label}: the stale tap map was served"
        get()
        assert len(builds) == n, f"{label}: not reused after"


if __name__ == '__main__':
    for _name, _fn in sorted(globals().items()):
        if _name.startswith('test_') and callable(_fn):
            _fn()
            print(f"PASS: {_name}")
