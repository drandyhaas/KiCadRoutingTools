#!/usr/bin/env python3
"""A kipy Board built by hand from REAL kipy objects, for the tests that grade
the IPC front's builder (`kicad_parser.build_pcb_data_from_board` on this
branch) against the text parser on one small board.

Why by hand: the builder reaches a RUNNING KiCad over a socket, and
`fake_ipc_board` serves its reads by re-parsing the file, which would grade the
text parser against itself. So a test writes its board as text (the oracle)
and builds the same items here as kipy objects (the IPC input), from the same
numbers -- the approach of tests/test_1279_kipy_builder_parity.py. What it
does NOT prove: that a live KiCad serializes each item exactly so.

Coordinates are millimetres in the BOARD frame (KiCad keeps a footprint's
children at absolute positions, and the API serializes them so).

Needs kipy (kicad-python); importing this module without it raises.
"""
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.dirname(os.path.dirname(_HERE))
for _p in (_REPO, os.path.join(_REPO, 'py_router')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from kipy.board_types import (BoardPolygon, BoardSegment,  # noqa: E402
                              FootprintInstance, Net, Pad, Track)
from kipy.geometry import PolygonWithHoles, PolyLine, PolyLineNode, Vector2  # noqa: E402
from kipy.proto.board import board_types_pb2 as bt  # noqa: E402


def nm(mm):
    return int(round(mm * 1e6))


def vec(x, y):
    return Vector2.from_xy(nm(x), nm(y))


def net(name):
    n = Net()
    n.proto.name = name
    return n


class HandBoard:
    """The kipy Board calls the builder (and the dialog's live re-sync) make,
    over the objects a test appends. `enabled`: the board's layers (BL_*)."""

    def __init__(self, net_names=(), enabled=None):
        self.nets = {n: net(n) for n in net_names}
        self.tracks, self.vias, self.zones = [], [], []
        self.shapes, self.fps, self.groups = [], [], []
        self.enabled = list(enabled if enabled is not None else
                            [bt.BL_F_Cu, bt.BL_B_Cu, bt.BL_F_SilkS, bt.BL_F_Mask,
                             bt.BL_B_Mask, bt.BL_Edge_Cuts])

    def get_nets(self):
        return list(self.nets.values())

    def get_tracks(self):
        return list(self.tracks)

    def get_vias(self):
        return list(self.vias)

    def get_zones(self):
        return list(self.zones)

    def get_shapes(self):
        return list(self.shapes)

    def get_footprints(self):
        return list(self.fps)

    def get_groups(self):
        return list(self.groups)

    def get_enabled_layers(self):
        return list(self.enabled)

    def get_stackup(self):
        raise RuntimeError("no stackup in a hand-built board")

    # -- items ------------------------------------------------------------

    def track(self, a, b, width, layer, net_name, uuid):
        t = Track()
        t.start, t.end, t.width, t.layer = vec(*a), vec(*b), nm(width), layer
        if net_name:
            t.net = self.nets[net_name]
        t.proto.id.value = uuid
        self.tracks.append(t)
        return t

    def edge_line(self, a, b, width=0.1):
        s = BoardSegment()
        s.start, s.end, s.layer = vec(*a), vec(*b), bt.BL_Edge_Cuts
        s.attributes.stroke.width = nm(width)
        self.shapes.append(s)
        return s

    def footprint(self, ref, at, layer=bt.BL_F_Cu):
        fp = FootprintInstance()
        fp.position = vec(*at)
        fp.layer = layer
        fp.reference_field.text.value = ref
        self.fps.append(fp)
        return fp


def polygon(points, layer, width, filled, uuid):
    """A filled or outlined polygon shape (a board's gr_poly, a footprint's
    fp_poly) with its uuid, as KiCad serializes one: one outline, no holes."""
    s = BoardPolygon()
    p = PolygonWithHoles()
    pl = PolyLine()
    for x, y in points:
        pl.append(PolyLineNode.from_xy(nm(x), nm(y)))
    p.outline = pl
    s.polygons.append(p)
    s._pack()
    s.layer = layer
    s.attributes.stroke.width = nm(width)
    s.attributes.fill.filled = filled
    s.proto.id.value = uuid
    return s


def smd_pad(number, pos, net_obj, shape, size, uuid=None):
    """An SMD pad on F.Cu (+ F.Mask): `shape` a PadStackShape (PSS_*)."""
    p = Pad()
    p.number = number
    p.position = vec(*pos)
    p.pad_type = bt.PT_SMD
    if net_obj is not None:
        p.net = net_obj
    p.padstack.layers = [bt.BL_F_Cu, bt.BL_F_Mask]
    cl = p.padstack.proto.copper_layers[0]
    cl.layer = bt.BL_F_Cu
    cl.shape = shape
    cl.size.x_nm, cl.size.y_nm = nm(size[0]), nm(size[1])
    if uuid:
        p.proto.id.value = uuid
    return p


def add_items(fp, items):
    """Put pads and shapes into a footprint's definition."""
    d = fp.definition
    for it in items:
        d.add_item(it)
    d._pack()


def build(board, path):
    """The IPC front's PCBData of `board`, with the adapter naming `path` as
    the open document (the builder reads the file there for what kipy does
    not carry: net numbering, groups, the stackup...)."""
    import kicad_ipc_adapter as adapter
    import kicad_parser as kp
    orig = adapter.get_board_full_path
    adapter.get_board_full_path = lambda *a, **k: path
    try:
        return kp.build_pcb_data_from_board(board)
    finally:
        adapter.get_board_full_path = orig
