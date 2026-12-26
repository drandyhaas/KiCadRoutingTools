#!/usr/bin/env python3
"""In-process stand-in for a kipy Board, backed by a .kicad_pcb file.

WHY THIS EXISTS
---------------
The GUI-parity harnesses drive the REAL RoutingDialog headlessly and grade the
board it produces against the CLI chain. Under SWIG that was easy: `pcbnew`
lives in-process, so `headless_plan` could do

    board = pcbnew.LoadBoard(path)
    pcbnew.GetBoard = lambda: board      # the plugin's "live board"

and the whole plugin operated on a file-loaded board with no KiCad running.

The IPC plugin has no in-process board at all -- `kicad_ipc_adapter` reaches a
RUNNING KiCad over a kipy socket. Taken literally that would make every parity
gate require a GUI KiCad with the right document open, which is neither
reproducible nor CI-able, and would mutate whatever the user has open.

This class restores the old property. It satisfies the slice of the kipy Board
API that `kicad_ipc_adapter` actually calls, so the adapter -- and therefore the
dialog, the plan executor and the engines above it -- run UNMODIFIED, while the
"live board" is really a file on disk. Every commit is flushed back to that
file, so after each plan step there is a genuine .kicad_pcb to grade, exactly
like the CLI's file-to-file chain.

WHAT IT DOES AND DOES NOT PROVE
-------------------------------
It exercises everything ABOVE the socket: dialog config assembly, the plan
executor, engine kwargs, and the adapter's own add/remove/update bookkeeping.
It does NOT exercise real kipy wire behaviour -- for that, run against a live
KiCad. The read path (kipy -> PCBData) is deliberately served by re-parsing the
file with parse_kicad_pcb rather than being re-implemented here; that path has
its own parity tooling (validate_pcb_data.py) and re-implementing it would mean
testing this file's guess at kipy semantics instead of the plugin.

Items handed out by get_tracks()/get_vias() are REAL kipy objects (built through
the adapter's own make_track/make_via), so the adapter's attribute reads,
position maths and identity-based removal all behave as they do in production --
which is how the bare `.x_mm` bug (kipy 0.7.1 Vector2 has only integer-nm .x/.y)
was caught. get_text() likewise hands out real kipy BoardText/BoardTextBox
objects read off the file, and an update of one writes its layer back (#2104).
A commit does NOT move board text off copper by itself (the CLI plane writer
the flush goes through would): only the plugin's own text mover does. It still
relocates copper GRAPHICS on every commit, as that writer does, because
get_shapes() is not modelled -- so no gate here can tell whether the plugin's
graphics mover ran.

Needs kipy importable. KiCad's bundled python does not ship it; install with
    <kicad_python> -m pip install --user 'kicad-python>=0.7.0'
"""

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.dirname(os.path.dirname(_HERE))
# The repo root AND py_placer: `_flush_footprint_moves` imports
# `placement.writer`, which lives under py_placer/ since the #522 reorg. The
# path belongs HERE, in the module that has the dependency, rather than in each
# gate that happens to drive a footprint move -- `test_footprint_position_sync`
# set up four paths and not this one, so every run of it died on
# `ModuleNotFoundError: No module named 'placement.writer'` inside push_commit,
# which exits exactly like a failed assertion.
for _p in (_REPO, os.path.join(_REPO, 'py_placer')):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from kicad_parser import (parse_kicad_pcb, KICAD_10_MIN_VERSION,  # noqa: E402
                          kipy_via_protection_live, kipy_via_type,
                          kipy_via_layers)


# id(kipy Zone) -> the arguments make_zone was called with. Module level so a
# board created before install() still resolves zones built after it.
_ZONE_SRC = {}


def _net_obj(name):
    """A real kipy Net carrying `name`.

    kipy items are protobuf-backed: assigning a duck-typed stand-in to
    `track.net` raises `AttributeError: 'X' object has no attribute 'proto'`.
    Net() with no proto and a name set afterwards is constructible offline.
    """
    from kipy.board_types import Net
    n = Net()
    n.name = name or ""
    return n


class _FakeNetMap:
    """Name -> kipy Net, mirroring kicad_ipc_adapter.NetMap.

    Unlike the real one this MINTS nets on demand: the router routinely emits
    copper for a net that carries no copper yet, and a None here would silently
    drop it (the adapter passes net=None straight through).
    """

    def __init__(self, names=()):
        self._by_name = {n: _net_obj(n) for n in names if n}

    def resolve(self, net_name=None, **_ignored):
        if not net_name:
            return None
        if net_name not in self._by_name:
            self._by_name[net_name] = _net_obj(net_name)
        return self._by_name[net_name]


class _FakeFootprint:
    """Minimal movable footprint: reference + position + orientation.

    Also, for the result_apply / Labels appliers (all optional, so a caller
    that passes only the first four arguments gets what it always got):
    `layer` (the side, a BoardLayer, which kipy's footprint carries and a
    flip sets), `locked` (a PROPERTY with a setter, as kicad-python 0.7.1's
    FootprintInstance has -- `set_item_locked` writes only through a class
    property, so a plain attribute would swallow the lock), and
    `reference_field`, a REAL kipy Field (write-through protobuf, as kipy's
    `FootprintInstance.reference_field` hands out) seeded from the file's
    Reference label: world position, the stored angle, size and thickness.
    `push_commit` writes back whichever of side, lock and label changed.
    """

    def __init__(self, reference, x_mm, y_mm, rotation_deg, layer_name=None,
                 locked=False, ref_label=None):
        from kipy.geometry import Vector2
        self.reference = reference
        self.position = Vector2.from_xy_mm(x_mm, y_mm)
        self.orientation = _Deg(rotation_deg or 0.0)
        from kipy.board_types import BoardLayer
        self._back = str(layer_name or 'F.Cu').startswith('B')
        self.layer = BoardLayer.BL_B_Cu if self._back else BoardLayer.BL_F_Cu
        self._locked = bool(locked)
        self._seed_locked = self._locked
        try:
            self.reference_field = _reference_field(x_mm, y_mm, rotation_deg,
                                                    ref_label)
            self._seed_label = self.reference_field.proto.SerializeToString()
        except Exception as e:                                  # noqa: BLE001
            # An older kicad-python shapes Field differently: no label to
            # write, rather than no fake board at all.
            print(f"  FakeIpcBoard: {reference}'s Reference field not "
                  f"modelled on this kipy ({e})")
            self.reference_field = None
            self._seed_label = None

    @property
    def locked(self):
        return self._locked

    @locked.setter
    def locked(self, value):
        self._locked = bool(value)

    def label_changed(self):
        """Did the applier write the Reference field (position, angle, size,
        thickness, alignment)?"""
        if self.reference_field is None:
            return False
        return self.reference_field.proto.SerializeToString() != self._seed_label


def _reference_field(fp_x, fp_y, fp_rot, label):
    """A kipy Field seeded the way KiCad reports a Reference over IPC: the
    text's WORLD position (the file stores it in the footprint frame;
    `local_to_global` is the parser's own transform), its stored angle, its
    size (x = width, y = height) and stroke. No label: an empty field."""
    from kipy.board_types import Field
    from kipy.geometry import Vector2
    f = Field()
    if label is None:
        return f
    from kicad_parser import local_to_global, mm_to_iu
    wx_, wy_ = local_to_global(fp_x, fp_y, fp_rot or 0.0, label.at_x, label.at_y)
    t = f.text
    t.position = Vector2.from_xy(mm_to_iu(wx_), mm_to_iu(wy_))
    a = t.attributes
    a.angle = float(label.rotation or 0.0)
    a.size = Vector2.from_xy(mm_to_iu(label.size_w), mm_to_iu(label.size_h))
    a.stroke_width = mm_to_iu(label.thickness)
    return f


class _FakeZone:
    """Zone stand-in shaped for the adapter's zone reads (_live_pours).

    It reads `.net.name`, `.layers` -- PLURAL, a list of BoardLayer enums it
    puts through layer_name_for() -- `.type` and `.name`. ONE stand-in per
    physical zone with its whole layer set, as kipy reports it: the text
    parser hands a multi-layer pour back as one Zone per layer, and one
    single-layer stand-in each would make a multi-layer pour look replaceable
    (route_planes never deletes one to replace a layer). `.type` is
    ZT_TEARDROP for a teardrop (#1164), so it is no pour. `uuid` is how a
    removal reaches the file.
    """

    def __init__(self, net_name, layer_names, uuid='', teardrop=False,
                 name='', parsed=None):
        from kicad_ipc_adapter import layer_maps
        from kipy.proto.board.board_types_pb2 import ZoneType
        if isinstance(layer_names, str):
            layer_names = [layer_names]
        self.net = _NamedNet(net_name)
        self.layer = layer_names[0] if layer_names else ''
        name_to_bl, _ = layer_maps()
        self.layers = [name_to_bl[n] for n in layer_names if n in name_to_bl]
        self.type = ZoneType.ZT_TEARDROP if teardrop else ZoneType.ZT_COPPER
        self.name = name
        self.uuid = uuid
        # The zone's geometry and fill settings as KiCad reports them over
        # IPC, so a reader of the live pours (`kicad_parser.
        # _kipy_zone_entries`, which result_apply reads them with) sees the
        # pour the file holds. Built from the PARSED zone here, never by the
        # plugin's own zone builder, so the two sides of a comparison are
        # not one function. Without it every live pour read as no pour.
        self._kz = None
        if parsed is not None:
            try:
                self._kz = _kipy_zone_from_parsed(parsed, layer_names, net_name,
                                                  self.type, teardrop)
            except Exception as e:                              # noqa: BLE001
                print(f"  FakeIpcBoard: zone {uuid or '?'} not readable as a "
                      f"kipy zone ({e}); readers see no pour there")

    # kipy Zone reads, served from `_kz` (absent -> AttributeError, as before)

    def _k(self):
        if self._kz is None:
            raise AttributeError('zone built without its parsed geometry')
        return self._kz

    @property
    def proto(self):
        return self._k().proto

    @property
    def outline(self):
        return self._k().outline

    @property
    def priority(self):
        return self._k().priority

    @property
    def clearance(self):
        return self._k().clearance

    @property
    def min_thickness(self):
        return self._k().min_thickness

    @property
    def island_mode(self):
        return self._k().island_mode

    @property
    def min_island_area(self):
        return self._k().min_island_area

    @property
    def teardrop(self):
        return self._k().teardrop

    def is_rule_area(self):
        return self._k().is_rule_area()


#: Zone.pad_connection -> kipy ZoneConnectionStyle, and the parser's island
#: mode -> IslandRemovalMode (KiCad's file values: 0 always, 1 never, 2 area).
_FAKE_CONNECT = {'none': 'ZCS_NONE', 'thermal': 'ZCS_THERMAL',
                 'solid': 'ZCS_FULL', 'thru_hole_only': 'ZCS_PTH_THERMAL'}
_FAKE_ISLAND = {0: 'IRM_ALWAYS', 1: 'IRM_NEVER', 2: 'IRM_AREA'}


def _kipy_zone_from_parsed(z, layer_names, net_name, zone_type, teardrop):
    """A real kipy Zone carrying parsed zone Z's outline, holes, layers, net,
    priority, clearance, minimum thickness, pad connection and spokes, and
    island removal -- what KiCad hands back for the zone over IPC."""
    from kipy.board_types import Zone
    from kipy.geometry import PolyLine, PolyLineNode, PolygonWithHoles
    from kipy.proto.board.board_types_pb2 import (ZoneConnectionStyle,
                                                   IslandRemovalMode)
    from kicad_parser import kipy_teardrop_value
    from kicad_ipc_adapter import layer_id_for
    from kicad_parser import mm_to_iu

    def polyline(points):
        pl = PolyLine()
        for x, y in points or ():
            pl.append(PolyLineNode.from_xy(mm_to_iu(x), mm_to_iu(y)))
        return pl
    kz = Zone()
    kz.type = zone_type
    pwh = PolygonWithHoles()
    pwh.outline = polyline(z.polygon)
    for h in getattr(z, 'holes', None) or ():
        pwh.proto.holes.append(polyline(h).proto)
    kz.proto.outline.polygons.append(pwh.proto)
    kz.layers = [layer_id_for(n) for n in layer_names]
    kz.priority = int(getattr(z, 'priority', 0) or 0)
    cs = kz.proto.copper_settings
    if getattr(z, 'clearance', None) is not None:
        cs.clearance.value_nm = mm_to_iu(z.clearance)
    if getattr(z, 'min_thickness', None) is not None:
        cs.min_thickness.value_nm = mm_to_iu(z.min_thickness)
    pc = getattr(z, 'pad_connection', None)
    if pc in _FAKE_CONNECT:
        cs.connection.zone_connection = ZoneConnectionStyle.Value(_FAKE_CONNECT[pc])
    if getattr(z, 'thermal_gap', None) is not None:
        cs.connection.thermal_spokes.gap.value_nm = mm_to_iu(z.thermal_gap)
    if getattr(z, 'thermal_bridge_width', None) is not None:
        cs.connection.thermal_spokes.width.value_nm = mm_to_iu(z.thermal_bridge_width)
    cs.island_mode = IslandRemovalMode.Value(
        _FAKE_ISLAND.get(int(getattr(z, 'island_removal_mode', 0) or 0), 'IRM_ALWAYS'))
    # The file carries `(island_area_min ...)` for an area-mode pour alone;
    # any other pour reports KiCad's default, which kipy's Zone() holds
    # (10 mm^2), as a live KiCad does.
    if getattr(z, 'island_area_min', None):
        cs.min_island_area = int(round(float(z.island_area_min) * 1e12))
    if teardrop:
        cs.teardrop.type = kipy_teardrop_value('VIA_PAD')
    if net_name:
        kz.net = _net_obj(net_name)
    return kz


def _zone_sexpr_from_kipy(zone, net_id, use_net_name):
    """The `(zone ...)` block KiCad would save for a copper Zone the plugin
    CREATED over IPC (result_apply.make_pour builds it directly, so
    install()'s make_zone recording never sees it). Read back through the
    plugin's own kipy zone reader (`_kipy_zone_entries`, the IPC builder's),
    and written with every field that reader returns: net, every copper
    layer, outline and holes (each further `(polygon ...)` is a hole, as
    KiCad loads it), priority, pad connection and clearance, minimum
    thickness, spokes and island removal. Unfilled: KiCad fills it when the
    plugin asks (`refill_zones`). None when it is not a copper pour."""
    import uuid as _uuid
    from kicad_parser import _kipy_zone_entries
    from kicad_writer import _escape_net_name
    entries = _kipy_zone_entries(
        zone, lambda n: (net_id, (getattr(n, 'name', '') or '') if n is not None else ''))
    if not entries:
        return None
    z = entries[0]
    layers = [e.layer for e in entries]
    name = _escape_net_name(z.net_name or '')
    net = (f'(net "{name}")' if use_net_name
           else f'(net {net_id})\n\t\t(net_name "{name}")')
    lay = (f'(layer "{layers[0]}")' if len(layers) == 1
           else '(layers ' + ' '.join(f'"{n}"' for n in layers) + ')')
    conn = {'solid': ' yes', 'none': ' no', 'thru_hole_only': ' thru_hole_only'}.get(
        z.pad_connection, '')
    clr = z.clearance if z.clearance is not None else 0.2
    fill = []
    if z.thermal_gap is not None:
        fill.append(f'(thermal_gap {z.thermal_gap:g})')
    if z.thermal_bridge_width is not None:
        fill.append(f'(thermal_bridge_width {z.thermal_bridge_width:g})')
    fill.append(f'(island_removal_mode {int(z.island_removal_mode or 0)})')
    if z.island_area_min:
        fill.append(f'(island_area_min {z.island_area_min:g})')

    def poly(points):
        return ('\t\t(polygon\n\t\t\t(pts\n\t\t\t\t'
                + ' '.join(f'(xy {x:.6f} {y:.6f})' for x, y in points)
                + '\n\t\t\t)\n\t\t)')
    body = [f'\t\t{net}', f'\t\t{lay}', f'\t\t(uuid "{_uuid.uuid4()}")',
            '\t\t(hatch edge 0.5)']
    if z.priority:
        body.append(f'\t\t(priority {int(z.priority)})')
    body.append(f'\t\t(connect_pads{conn}\n\t\t\t(clearance {clr:g})\n\t\t)')
    if z.min_thickness is not None:
        body.append(f'\t\t(min_thickness {z.min_thickness:g})')
    if not use_net_name:
        body.append('\t\t(filled_areas_thickness no)')
    body.append('\t\t(fill ' + ' '.join(fill) + ')')
    body.append(poly(z.polygon))
    body.extend(poly(h) for h in (getattr(z, 'holes', None) or ()))
    return '\t(zone\n' + '\n'.join(body) + '\n\t)'


class _NamedNet:
    def __init__(self, name):
        self.name = name or ""


class _Deg:
    """Angle stand-in exposing `.degrees`, the field the adapter reads back.

    apply_footprint_moves ASSIGNS a real kipy Angle; this is only the seed value
    so an un-moved footprint round-trips at its current rotation.
    """

    def __init__(self, degrees):
        self.degrees = degrees


# -- board text (#2104) -------------------------------------------------------
#
# kipy's `Board.get_text()` lists the board-level `gr_text` / `gr_text_box`
# items (KOT_PCB_TEXT, KOT_PCB_TEXTBOX), never a footprint's own text. The
# fake serves them as REAL kipy BoardText / BoardTextBox objects read off the
# file, and an `update_items` of one writes its layer (and a BoardText's
# knockout flag, which the proto carries) back into that text's block, matched
# by uuid. Creating or removing text is not modelled: nothing in the plugin
# does either, and a commit that tries is REPORTED, never silently dropped.


def _iter_children(content, start, end):
    """(start, end) spans of the parenthesised children directly inside the
    block content[start:end] (start at its own '('). Quoted strings are
    skipped, so a text value holding a paren is not read as a child."""
    from kicad_parser import find_matching_paren
    i = start + 1
    while i < end - 1:
        c = content[i]
        if c == '"':
            j = i + 1
            while j < end:
                if content[j] == '\\':
                    j += 2
                    continue
                if content[j] == '"':
                    break
                j += 1
            i = j + 1
        elif c == '(':
            e = find_matching_paren(content, i)
            yield i, e
            i = e
        else:
            i += 1


def _block_tag(content, s):
    j = s + 1
    while j < len(content) and content[j] not in ' \t\r\n()':
        j += 1
    return content[s + 1:j]


def _text_blocks(content):
    """[(start, end, tag)] of the board-level gr_text / gr_text_box blocks."""
    root = content.find('(kicad_pcb')
    if root < 0:
        return []
    from kicad_parser import find_matching_paren
    rend = find_matching_paren(content, root)
    return [(s, e, _block_tag(content, s)) for s, e in _iter_children(content, root, rend)
            if _block_tag(content, s) in ('gr_text', 'gr_text_box')]


def _child(content, s, e, tag):
    """The first direct child of block [s, e) whose tag is `tag`, or None."""
    for cs, ce in _iter_children(content, s, e):
        if _block_tag(content, cs) == tag:
            return cs, ce
    return None


def _layer_enum(name):
    """BoardLayer for a file layer token ('F.Cu', 'Cmts.User', 'In1.Cu')."""
    from kipy.board_types import BoardLayer
    return getattr(BoardLayer, 'BL_' + (name or '').replace('.', '_'),
                   BoardLayer.BL_UNDEFINED)


def _layer_token(bl):
    """The file token for a BoardLayer: 'BL_F_SilkS' -> 'F.SilkS'."""
    from kipy.board_types import BoardLayer
    try:
        n = BoardLayer.Name(bl)
    except ValueError:
        return None
    if not n.startswith('BL_') or n == 'BL_UNDEFINED':
        return None
    return n[3:].replace('_', '.', 1)


def _kipy_text_from_block(block, tag):
    """(kipy item, layer token, knockout) for one gr_text / gr_text_box block,
    or None when it carries no uuid or layer."""
    import re
    from kipy.board_types import BoardText, BoardTextBox
    from kipy.geometry import Vector2
    from kicad_parser import _unescape_kicad_string
    lay = _child(block, 0, len(block), 'layer')
    uid = _child(block, 0, len(block), 'uuid')
    if lay is None or uid is None:
        return None
    lm = re.match(r'\(layer\s+"([^"]*)"(.*)\)\s*$', block[lay[0]:lay[1]], re.S)
    um = re.search(r'"?([0-9a-fA-F-]{8,})"?', block[uid[0]:uid[1]])
    if not lm or not um:
        return None
    layer, knockout = lm.group(1), 'knockout' in lm.group(2).split()
    vm = re.match(r'\(' + tag + r'\s+"((?:[^"\\]|\\.)*)"', block, re.S)
    value = _unescape_kicad_string(vm.group(1)) if vm else ''
    item = BoardText() if tag == 'gr_text' else BoardTextBox()
    item.proto.id.value = um.group(1)
    item.layer = _layer_enum(layer)
    item.value = value

    def _xy(child_tag):
        c = _child(block, 0, len(block), child_tag)
        if c is None:
            return None
        nums = re.findall(r'-?\d+(?:\.\d+)?', block[c[0]:c[1]])
        return Vector2.from_xy_mm(float(nums[0]), float(nums[1])) if len(nums) >= 2 else None
    if tag == 'gr_text':
        item.proto.knockout = knockout
        p = _xy('at')
        if p is not None:
            item.position = p
    else:
        tl, br = _xy('start'), _xy('end')
        if tl is not None:
            item.top_left = tl
        if br is not None:
            item.bottom_right = br
    return item, layer, knockout


def _kipy_tracks(content, net_map, name_of):
    """[(kipy Track or ArcTrack, its block's fields)] of the file's tracks, one
    item a block as KiCad has them: an arc is ONE ArcTrack, though the parser
    reads it as its chords. Each with its uuid, its lock and its exposed
    copper, so a width set by uuid finds it."""
    from kipy.board_types import ArcTrack
    from kicad_ipc_adapter import (_mm_to_nm, layer_id_for, make_track,
                                   set_item_locked, vec_mm)
    from kicad_parser import _track_blocks, _track_from_tokens
    ids = {n: i for i, n in name_of.items() if n}
    out = []
    for kind, _at, block in _track_blocks(content)[0]:
        f, _why = _track_from_tokens(kind, block, ids)
        if f is None:
            continue
        net = name_of.get(f['net_id'])
        exposed, margin = f['mask']
        if kind == 'segment':
            t = make_track(net_map, *f['start'], *f['end'], f['width'], f['layer'],
                           net_name=net, mask_exposed=exposed, mask_margin=margin)
        else:
            t = ArcTrack()
            t.start, t.mid, t.end = vec_mm(*f['start']), vec_mm(*f['mid']), vec_mm(*f['end'])
            t.width, t.layer = _mm_to_nm(f['width']), layer_id_for(f['layer'])
            if net:
                t.net = net_map.resolve(net_name=net)
            if exposed:
                t.solder_mask.expose_copper = True
                t.solder_mask.solder_mask_margin = None if margin is None else _mm_to_nm(margin)
        t.proto.id.value = f['uuid'] or ''
        set_item_locked(t, bool(f['locked']))
        out.append((t, dict(f, kind=kind, net=net or '')))
    return out


def _pad_blocks(content):
    """{footprint key: [(start, end, uuid) of each (pad ...) block, in the file's order]}"""
    import re
    from kicad_parser import _sexpr_blocks, iter_footprint_blocks
    out = {}
    for start, _end, text, _raw, key in iter_footprint_blocks(content):
        mine = out[key] = []
        for a, e in _sexpr_blocks(text, '(pad '):
            u = re.search(r'\((?:uuid|tstamp) "?([-0-9A-Fa-f]+)"?\)', text[a:e])
            mine.append((start + a, start + e, u.group(1) if u else ''))
    return out


class FakeIpcBoard:
    """The kipy Board slice `kicad_ipc_adapter` uses, backed by `path`.

    The file at `path` is mutated in place on every push, so it is always the
    board as the plugin currently sees it.
    """

    def __init__(self, path):
        self.path = os.path.abspath(path)
        self._commit_seq = 0
        self._before_flip = None        # the file before a flip not yet pushed
        self._reseed()

    # -- state -------------------------------------------------------------

    def _reseed(self):
        """Rebuild the kipy-object view from the file on disk.

        Called after every push so a later step's get_tracks() sees the copper
        the previous step wrote -- the property that made the SWIG harness able
        to run multi-step plans.
        """
        from kicad_ipc_adapter import make_via, set_item_locked
        self.pcb_data = parse_kicad_pcb(self.path)
        names = {n.name for n in self.pcb_data.nets.values() if n.name}
        self.net_map = _FakeNetMap(names)
        self._name_of = {nid: n.name for nid, n in self.pcb_data.nets.items()}
        with open(self.path, 'r', encoding='utf-8') as f:
            content = f.read()

        # an item's id -> what the file holds of it, so a removal (KiCad's is
        # by id) or an update can be turned back into something the text writer
        # can strip or change: a via's parsed Via, a track's own fields
        # (`_kipy_tracks`). An item the file gives no uuid has a made-up one.
        self._src = {}
        self._tracks, self._vias = [], []
        for t, fields in _kipy_tracks(content, self.net_map, self._name_of):
            t.proto.id.value = t.proto.id.value or f'no uuid, track {len(self._tracks)}'
            self._src[t.proto.id.value] = fields
            self._tracks.append(t)
        for v in self.pcb_data.vias:
            layers = v.layers or ['F.Cu', 'B.Cu']
            # The file's own protection spec rides on the kipy via, as KiCad
            # reports it over IPC -- so the plugin's live read sees it.
            k = make_via(self.net_map, v.x, v.y, v.size, v.drill,
                         top_layer=layers[0], bottom_layer=layers[-1],
                         net_name=self._name_of.get(v.net_id),
                         tenting_attrs=v.tenting_attrs, via_type=v.via_type,
                         free=v.free)
            k.proto.id.value = v.uuid or f'no uuid, via {len(self._vias)}'
            set_item_locked(k, bool(v.locked))
            self._src[k.proto.id.value] = v
            self._vias.append(k)

        self._footprints = [
            _FakeFootprint(ref, fp.x, fp.y, fp.rotation,
                           layer_name=getattr(fp, 'layer', None),
                           locked=bool(getattr(fp, 'locked', False)),
                           ref_label=getattr(fp, 'ref_label', None))
            for ref, fp in self.pcb_data.footprints.items()
        ]
        # One stand-in per physical zone (see _FakeZone): the parser's
        # per-layer Zones regrouped by uuid. A footprint's own zones are not
        # board zones (kipy's get_zones does not list them either).
        by_zone = {}
        for z in self.pcb_data.zones:
            if getattr(z, 'in_footprint', False):
                continue
            key = getattr(z, 'uuid', '') or ('#', id(z))
            ent = by_zone.setdefault(key, [z, []])
            if z.layer not in ent[1]:
                ent[1].append(z.layer)
        self._zones = [
            _FakeZone(self._name_of.get(z.net_id, ''), layers,
                      uuid=getattr(z, 'uuid', ''),
                      teardrop=bool(getattr(z, 'teardrop', False)),
                      parsed=z)
            for z, layers in by_zone.values()
        ]

        # Board text (#2104): real kipy BoardText / BoardTextBox, and
        # id(item) -> (uuid, layer token, knockout) as read, so a flush writes
        # only what an update CHANGED.
        self._texts, self._text_src = [], {}
        for s, e, tag in _text_blocks(content):
            got = _kipy_text_from_block(content[s:e], tag)
            if got is None:
                continue
            item, layer, knockout = got
            self._texts.append(item)
            self._text_src[id(item)] = (item.proto.id.value, layer, knockout)

        # Pending, flushed on push_commit.
        self._added, self._removed, self._updated = [], [], []
        self._zone_sexprs = []

    # -- reads -------------------------------------------------------------

    # Every call hands out NEW objects, as kipy does: a change to one is
    # nothing until it is sent, and two passes that each asked hold two.

    def get_tracks(self):
        return [type(t)(proto=t.proto) for t in self._tracks]

    def get_vias(self):
        return [type(v)(proto=v.proto) for v in self._vias]

    def _held(self, item):
        """What the file holds of a kipy track, arc or via it was handed out
        as (`_src`); None for any other item."""
        proto = getattr(item, 'proto', None) if type(item).__name__ in (
            'Track', 'ArcTrack', 'Via') else None
        return self._src.get(proto.id.value) if proto is not None else None

    def get_nets(self):
        """The board's nets in a real server's order: KiCad 11 hands them
        back sorted by NAME, not in the file's order (measured on
        11.0.0-rc1). The builder must number them as the file does
        (`kicad_parser.kipy_net_numbering`); `build_pcb_data_like_ipc` serves
        its parse through that same numbering, fed this order."""
        return [self.net_map.resolve(n) for n in sorted(
            {n.name for n in self.pcb_data.nets.values() if n.name})]

    def get_footprints(self):
        """Movable footprint stand-ins (reference / position / orientation).

        Only what apply_footprint_moves touches: it reads the reference through
        kicad_parser._fp_reference (which probes `.reference` first), then SETS
        `.position` / `.orientation` and commit.update()s the object. These are
        plain Python objects on purpose -- nothing is assigned INTO a kipy
        protobuf here, so no `.proto` is required.
        """
        return list(self._footprints)

    # The adapter reads these but nothing it does headlessly depends on their
    # contents; PCBData (from the file) is the real source for geometry.

    def get_pads(self):
        """Every pad as kipy hands it out: its uuid, its number, its place,
        its net. What a net swap reads and changes; the geometry is the
        file's (PCBData)."""
        from kipy.board_types import Net, Pad
        from kicad_ipc_adapter import vec_mm
        with open(self.path, encoding='utf-8') as f:
            blocks = _pad_blocks(f.read())
        out, self._pad_src = [], {}
        for key, fp in self.pcb_data.footprints.items():
            mine = blocks.get(key, [])
            if len(mine) != len(fp.pads):
                raise RuntimeError(f"FakeIpcBoard: {key} has {len(mine)} pad block(s) and {len(fp.pads)} parsed pad(s)")
            for (_a, _e, uuid), q in zip(mine, fp.pads):
                pad = Pad()
                pad.proto.id.value, pad.number = uuid, str(q.pad_number)
                pad.position = vec_mm(q.global_x, q.global_y)
                pad.net = self.net_map.resolve(q.net_name) or Net()
                self._pad_src[uuid] = q.net_name or ''
                out.append(pad)
        return out

    def get_zones(self):
        """Zone stand-ins carrying net + layer.

        existing_zone_keys() reads exactly those two fields to skip duplicate
        zone creation when the plane builder runs twice. Returning [] made every
        re-run look like a fresh board.
        """
        return list(self._zones)

    def get_text(self):
        """The board-level text items, as kipy's `Board.get_text()` lists
        them: BoardText and BoardTextBox, no footprint text."""
        return list(self._texts)

    def get_shapes(self):
        return []

    def get_drawings(self):
        return []

    def get_selection(self):
        return []

    def get_enabled_layers(self):
        from kipy.board_types import BoardLayer
        out = []
        for name in self.pcb_data.board_info.copper_layers:
            bl = getattr(BoardLayer, 'BL_' + name.replace('.', '_'), None)
            if bl is not None:
                out.append(bl)
        return out

    # -- commit ------------------------------------------------------------

    def begin_commit(self):
        self._commit_seq += 1
        self._added, self._removed, self._updated = [], [], []
        return self._commit_seq

    def create_items(self, items):
        self._added.extend(items)

    def remove_items(self, items):
        self._removed.extend(items)

    def update_items(self, items):
        self._updated.extend(items)

    def _flush_nets(self):
        """The net of each updated pad and via into its own block of the file
        (a track's goes with its width, _flush_tracks)."""
        import re
        from kicad_parser import _block_end
        from kicad_writer import _escape_net_name
        name = lambda it: (getattr(it.net, 'name', '') or '') if it.net is not None else ''   # noqa: E731
        pads = {it.id.value: name(it) for it in self._updated if type(it).__name__ == 'Pad'}
        vias = {it.id.value: name(it) for it in self._updated if type(it).__name__ == 'Via'}
        pads = {u: n for u, n in pads.items() if n != self._pad_src.get(u)}
        vias = {u: n for u, n in vias.items() if n != self._name_of.get(self._src[u].net_id, '')}
        if not pads and not vias:
            return
        with open(self.path, encoding='utf-8') as f:
            content = f.read()
        ids = {n: i for i, n in self._name_of.items() if n}
        spans = []
        if pads:
            spans += [(a, e, pads[u]) for mine in _pad_blocks(content).values() for a, e, u in mine if u in pads]
        for m in re.finditer(r'\(via\s', content) if vias else ():
            e = _block_end(content, m.start())
            u = re.search(r'\((?:uuid|tstamp) "?([-0-9A-Fa-f]+)"?\)', content[m.start():e])
            if u and u.group(1) in vias:
                spans.append((m.start(), e, vias[u.group(1)]))
        if len(spans) != len(pads) + len(vias):
            raise RuntimeError(f"FakeIpcBoard: {len(pads)} pad(s) and {len(vias)} via(s) changed their net, {len(spans)} are in the file")
        for a, e, new in sorted(spans, reverse=True):
            quoted = f'"{_escape_net_name(new)}"'

            def net(m):
                if '"' not in m.group(0):
                    return f'(net {ids[new]})'
                return f'(net {ids[new]} {quoted})' if m.group(1) else f'(net {quoted})'
            block, n = re.subn(r'\(net\s+(\d+\s*)?(?:"(?:[^"\\]|\\.)*")?\)', net, content[a:e], count=1)
            if n != 1:
                raise RuntimeError("FakeIpcBoard: an updated pad or via has no net to change in the file")
            content = content[:a] + block + content[e:]
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(content)

    def _flush_footprint_moves(self):
        """Write updated footprint positions back to the file.

        apply_footprint_moves (optimize_caps, #130) mutates footprint objects and
        commit.update()s them. Without this the moves would live only in memory,
        and the next step's PCBData -- re-parsed from the file -- would show the
        caps back at their ORIGINAL positions: the #362 stale-position bug, but
        manufactured by the harness rather than by the plugin.
        """
        from placement.writer import write_placed_output
        placements = []
        locks, unlocks, labelled = [], [], []
        for fp in self._updated:
            ref = getattr(fp, 'reference', None)
            pos = getattr(fp, 'position', None)
            if not ref or pos is None:
                continue
            from kicad_ipc_adapter import _vec_xy_mm
            x, y = _vec_xy_mm(pos)
            rot = 0.0
            ang = getattr(fp, 'orientation', None)
            if ang is not None:
                rot = getattr(ang, 'degrees', None)
                rot = rot if rot is not None else 0.0
            p = {'reference': ref, 'new_x': x, 'new_y': y, 'new_rotation': rot}
            # Side, lock and label: only what the applier CHANGED, so a plain
            # pose update writes exactly the placement it always wrote.
            side_changed = lock_changed = label_changed = False
            if isinstance(fp, _FakeFootprint):
                from kipy.board_types import BoardLayer
                back = fp.layer == BoardLayer.BL_B_Cu
                if back != fp._back:
                    p['new_side'] = 'B' if back else 'F'
                    side_changed = True
                if fp.locked != fp._seed_locked:
                    (locks if fp.locked else unlocks).append(ref)
                    lock_changed = True
                if fp.label_changed():
                    labelled.append((fp, x, y, rot))
                    label_changed = True
            parsed = self.pcb_data.footprints.get(ref)
            pose_same = (parsed is not None and not side_changed
                         and abs(parsed.x - x) < 1e-6 and abs(parsed.y - y) < 1e-6
                         and abs(((parsed.rotation or 0) - rot + 180) % 360 - 180) < 1e-6)
            if not (pose_same and (lock_changed or label_changed)):
                placements.append(p)
        if placements:
            write_placed_output(self.path, self.path, placements)
        if locks or unlocks:
            from placement.seeder import stamp_locked, stamp_unlocked
            if locks:
                stamp_locked(self.path, locks)
            if unlocks:
                stamp_unlocked(self.path, unlocks)
        if labelled:
            self._flush_labels(labelled)
        return len(placements)

    def _flush_labels(self, labelled):
        """Write the Reference fields an applier changed into the file.

        KiCad takes the field's position in BOARD coordinates and stores it in
        the footprint's frame; this inverts it with the parser's own
        transform (`_global_to_local`, against the footprint's pose after this
        commit) and writes it with the CLI's label writer, which writes a
        centred label of one size (height). What it does NOT model: KiCad's
        own handling of the angle, alignment and a B-side mirror over IPC --
        only a live KiCad proves those."""
        from types import SimpleNamespace
        from kicad_parser import _global_to_local
        from placement.writer import write_label_output
        from kicad_ipc_adapter import _vec_xy_mm
        results = []
        for fp, x, y, rot in labelled:
            t = fp.reference_field.text
            a = t.attributes
            wx_, wy_ = _vec_xy_mm(t.position)
            lx, ly = _global_to_local(x, y, rot, wx_, wy_)
            results.append(SimpleNamespace(
                reference=fp.reference, changed=True,
                at_x=round(lx, 6), at_y=round(ly, 6),
                file_rotation=float(a.angle or 0.0),
                size=a.size.y / 1e6, thickness=a.stroke_width / 1e6))
        write_label_output(self.path, self.path, results)

    def refill_zones(self, *_a, **_k):
        """kipy's `Board.refill_zones`: KiCad's own zone filler over every
        zone, as pressing B does. Here pcbnew's ZONE_FILLER on the file, and
        only the fills it makes go into the file: pcbnew's save would write
        the tracks and vias in another order, which no KiCad does to the board
        it holds open, and the next step starts from that order. Raises
        without pcbnew -- a fake that cannot fill must not pass for one that
        did."""
        import pcbnew
        import re
        import tool_records
        from kicad_exact_fill import _balanced_block, repin_netcodes_from_file
        from kicad_parser import _iter_zone_blocks
        self.refill_calls = getattr(self, 'refill_calls', 0) + 1
        b = pcbnew.LoadBoard(self.path)
        zones = list(b.Zones())
        if not zones:
            return
        # (the load gives copper that stands in a stale fill the pour's net)
        repin_netcodes_from_file(b, self.path)
        pcbnew.ZONE_FILLER(b).Fill(zones)
        tmp = self.path[:-len('.kicad_pcb')] + '.filled.kicad_pcb'
        tool_records.save_board(pcbnew.SaveBoard, tmp, b, aSkipSettings=True)

        def read(path):
            """(its text, [(where a zone's block starts, the block, its uuid)])"""
            with open(path, encoding='utf-8') as f:
                text = f.read()
            out, at = [], 0
            for body, _in_fp in _iter_zone_blocks(text):
                at = text.rindex('(zone', 0, text.index(body, at))     # (the body is what follows it)
                body = _balanced_block(text, at)[0]
                u = re.search(r'\((?:uuid|tstamp) "?([-0-9A-Fa-f]+)"?\)', body)
                out.append((at, body, u.group(1).lower() if u else ''))
                at += len(body)
            return text, out

        def fills(body):
            """the block's (filled_polygon ...) parts: [(start, end)]"""
            out, at = [], body.find('(filled_polygon')
            while at >= 0:
                _block, end = _balanced_block(body, at)
                out.append((at, end))
                at = body.find('(filled_polygon', end)
            return out
        made = {u: ''.join(f'\n    {body[a:e]}' for a, e in fills(body)) for _at, body, u in read(tmp)[1]}
        os.remove(tmp)
        text, blocks = read(self.path)
        parts, pos, missed = [], 0, 0
        for at, body, u in blocks:
            if u not in made:
                missed += 1
                continue
            kept, last = [], 0
            for a, e in fills(body):
                kept.append(body[last:a].rstrip())
                last = e
            kept = ''.join(kept) + body[last:]
            k = kept.rindex(')')
            parts += [text[pos:at], kept[:k].rstrip(), made[u], '\n  )', kept[k + 1:]]
            pos = at + len(body)
        if missed:
            raise RuntimeError(f"FakeIpcBoard: {missed} zone(s) of the file are not in KiCad's fill of it")
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(''.join(parts) + text[pos:])
        self._reseed()

    def flip_items(self, items, direction):
        """kipy's `Board.flip_items` for footprints: each block is mirrored in
        the file at once (the placement writer's flip, which test_714 holds
        against pcbnew's) and handed back anew, as KiCad hands it back."""
        from kipy.board import BoardFlipDirection
        from kipy.board_types import BoardLayer
        if direction != BoardFlipDirection.BFD_TOP_BOTTOM:
            raise RuntimeError("FakeIpcBoard: a flip the other way round is not modelled")
        with open(self.path, encoding='utf-8') as f:
            self._before_flip = f.read()
        # (the board's own parts, as KiCad finds them by their ids: what was set
        # on the ones handed in and never sent is not on the board)
        mine = {fp.reference: fp for fp in self._footprints}
        self._updated = [mine[fp.reference] for fp in items]
        for fp in self._updated:
            fp.layer = BoardLayer.BL_F_Cu if fp.layer == BoardLayer.BL_B_Cu else BoardLayer.BL_B_Cu
        self._flush_footprint_moves()
        self._reseed()
        now = {fp.reference: fp for fp in self._footprints}
        return [now[fp.reference] for fp in items]

    def drop_commit(self, _handle):
        self._added, self._removed, self._updated = [], [], []
        if self._before_flip is not None:
            with open(self.path, 'w', encoding='utf-8') as f:
                f.write(self._before_flip)
            self._before_flip = None
            self._reseed()

    def push_commit(self, _handle, _message=""):
        """Flush the batch to the .kicad_pcb, then re-read it."""
        self._before_flip = None
        from plane_io import write_plane_output
        from kicad_writer import generate_zone_sexpr
        from kicad_ipc_adapter import _vec_xy_mm, layer_name_for

        def _name(item):
            net = getattr(item, 'net', None)
            return (getattr(net, 'name', '') or '') if net is not None else ''

        def _nid(name):
            for nid, nm in self._name_of.items():
                if nm == name:
                    return nid
            return 0

        segs, vias, bare = [], [], []
        for it in self._added:
            if type(it).__name__ in ('BoardText', 'BoardTextBox'):
                # Not modelled (see the board-text note above): said, not
                # dropped in silence, and never mistaken for a via below.
                print("  FakeIpcBoard: a created board text was NOT written")
                continue
            if hasattr(it, 'start') and hasattr(it, 'end'):
                sx, sy = _vec_xy_mm(it.start)
                ex, ey = _vec_xy_mm(it.end)
                seg = {'start': (sx, sy), 'end': (ex, ey),
                       'width': getattr(it, 'width', 0) / 1e6,
                       'layer': layer_name_for(getattr(it, 'layer', None)),
                       'net_id': _nid(_name(it))}
                # (the plane writer has no word for a track's exposed copper)
                mask = getattr(it, 'solder_mask', None)
                if getattr(mask, 'expose_copper', False):
                    m = mask.solder_mask_margin
                    bare.append(dict(seg, mask_margin=None if m is None else m / 1e6))
                else:
                    segs.append(seg)
            elif hasattr(it, 'position'):
                x, y = _vec_xy_mm(it.position)
                # The type and span the plugin wrote (#1268): a blind or micro
                # via the plugin re-created used to land in the file THROUGH.
                vtype = kipy_via_type(it)
                vias.append({'x': x, 'y': y,
                             'size': getattr(it, 'diameter', 0) / 1e6,
                             'drill': getattr(it, 'drill_diameter', 0) / 1e6,
                             'layers': list(kipy_via_layers(it, vtype)),
                             'via_type': vtype,
                             'net_id': _nid(_name(it)),
                             'free': bool(getattr(it, 'is_free', False)),
                             # What the plugin wrote onto the padstack, in
                             # the form KiCad saves it (probed on 10.0.0).
                             'tenting_attrs': kipy_via_protection_live(it) or {}})

        # Removals: map the kipy items back to the parsed objects the text
        # writer understands. Items the router ADDED in this same commit and
        # then removed never reached the file, so they just drop out.
        rm_tracks = [f for f in map(self._held, self._removed) if isinstance(f, dict)]
        rm_vias = [v for v in map(self._held, self._removed) if hasattr(v, 'x')]
        self._flush_nets()
        self._flush_tracks(rm_tracks)

        # Zones. A kipy Zone carries none of the fields the text writer needs in
        # a shape we could read back reliably, so install() wraps make_zone and
        # records the SOURCE arguments -- lossless, and it cannot drift from what
        # the plugin actually asked for. Dropping these was worth 257 phantom
        # "gui-only" segments: with no pour on the board, the next step's plane
        # REPAIR reconnected the regions with tracks instead.
        _k10 = self.pcb_data.kicad_version >= KICAD_10_MIN_VERSION
        for it in self._added:
            zd = _ZONE_SRC.get(id(it))
            if zd is None:
                # A zone built without make_zone (result_apply.make_pour):
                # written from the kipy object itself. It used to be dropped
                # here in silence, so an Apply's pours never reached the file.
                if type(it).__name__ == 'Zone':
                    net = getattr(it, 'net', None)
                    sx = _zone_sexpr_from_kipy(
                        it, _nid(getattr(net, 'name', '') if net is not None else ''),
                        _k10)
                    if sx is None:
                        print("  FakeIpcBoard: a created zone that is no copper "
                              "pour was NOT written")
                    else:
                        self._zone_sexprs.append(sx)
                continue
            if zd.get('keepout'):
                from kicad_writer import generate_keepout_zone_sexpr
                self._zone_sexprs.append(generate_keepout_zone_sexpr(
                    zd['layers'], zd['polygon_mm'], zd['name'],
                    use_net_name=_k10))
                continue
            self._zone_sexprs.append(generate_zone_sexpr(
                net_id=_nid(zd['net_name']),
                net_name=zd['net_name'],
                layer=zd['layer'],
                polygon_points=zd['polygon_mm'],
                clearance=zd['clearance_mm'],
                min_thickness=zd['min_thickness_mm'],
                direct_connect=not zd.get('thermal_relief', False),
                priority=int(zd.get('priority', 0) or 0),
                use_net_name=_k10, holes=zd.get('holes') or (),
            ))
        # Zones the plugin REMOVED (a replaced pour, a78cc7d2), by uuid.
        rm_zone_uuids = {getattr(it, 'uuid', '') for it in self._removed
                         if isinstance(it, _FakeZone)} - {''}

        zone_sexpr = '\n'.join(self._zone_sexprs) if self._zone_sexprs else None
        # write_plane_output is the CLI plane WRITER, and that writer moves
        # every board text off copper unconditionally. A commit writes only
        # what was committed: board text moves when the PLUGIN moves it
        # (get_text + update_items, flushed by _flush_text_updates below), or
        # the fake would move it on any commit -- with the "Move copper text"
        # box off too, and with the plugin's own text mover broken (#2104).
        import plane_io
        _real_text_mover = plane_io.move_copper_text_to_silkscreen
        plane_io.move_copper_text_to_silkscreen = lambda content: content
        try:
            ok = write_plane_output(
                self.path, self.path, zone_sexpr, vias, segs,
                net_id_to_name=self._name_of)
        finally:
            plane_io.move_copper_text_to_silkscreen = _real_text_mover
        if not ok:
            raise RuntimeError("FakeIpcBoard: write_plane_output failed")
        if bare:
            from kicad_writer import generate_segment_sexpr
            with open(self.path, 'r', encoding='utf-8') as f:
                content = f.read()
            at = content.rfind(')')
            content = content[:at] + '\n'.join(generate_segment_sexpr(
                g['start'], g['end'], g['width'], g['layer'], g['net_id'],
                net_name=self._name_of.get(g['net_id']) if _k10 else None,
                mask_exposed=True, mask_margin=g['mask_margin'])
                for g in bare) + '\n' + content[at:]
            with open(self.path, 'w', encoding='utf-8') as f:
                f.write(content)

        texts = [it for it in self._updated
                 if type(it).__name__ in ('BoardText', 'BoardTextBox')]
        if texts:
            self._updated = [it for it in self._updated
                             if type(it).__name__ not in ('BoardText', 'BoardTextBox')]
            self._flush_text_updates(texts)
        if any(type(it).__name__ in ('BoardText', 'BoardTextBox')
               for it in self._removed):
            print("  FakeIpcBoard: a removed board text was NOT stripped")

        if rm_vias:
            self._strip_vias(rm_vias)
        if rm_zone_uuids:
            self._strip_zones(rm_zone_uuids)
        if self._updated:
            self._flush_footprint_moves()

        self._zone_sexprs = []
        self._reseed()

    def _flush_tracks(self, removed):
        """The removed tracks and arcs out of the file, and each updated one's
        width, layer and net into its own block, which keeps everything else:
        its uuid, and with it its group, its arc, its lock, its exposed copper.
        Blocks are found by uuid, as KiCad finds its items; one without a uuid
        by its own text. What is not there is REPORTED."""
        from kicad_ipc_adapter import layer_name_for
        from kicad_parser import _track_blocks, _track_from_tokens
        from kicad_writer import _escape_net_name
        import re
        changed = []
        for it in self._updated:
            was = self._held(it)
            if not isinstance(was, dict):
                continue
            net = (getattr(it.net, 'name', '') or '') if it.net is not None else ''
            now = {'width': it.width / 1e6, 'layer': layer_name_for(it.layer), 'net': net}
            changed.append((was, {k: v for k, v in now.items()
                                  if (abs(v - was[k]) > 5e-7 if k == 'width' else v != was[k])}))
        if not removed and not changed:
            return
        with open(self.path, 'r', encoding='utf-8') as f:
            content = f.read()
        ids = {n: i for i, n in self._name_of.items() if n}

        def key(f):
            return f['uuid'] or (f['kind'], f['start'], f['end'], f['width'], f['layer'], f['net_id'])
        gone, new = {}, {}
        for f in removed:
            gone[key(f)] = gone.get(key(f), 0) + 1
        for f, what in changed:
            if what:
                new[key(f)] = what
        out, pos = [], 0
        for kind, at, block in _track_blocks(content)[0]:
            f, _why = _track_from_tokens(kind, block, ids)
            if f is None:
                continue
            k, end = key(dict(f, kind=kind)), at + len(block)
            if gone.get(k):
                gone[k] -= 1
                out.append(content[pos:at].rstrip(' \t'))
                pos = end + (content[end:end + 1] == '\n')
            elif k in new:
                for field, v in new.pop(k).items():
                    if field == 'width':
                        block = re.sub(r'\(width\s+[^()]*\)', f'(width {v:g})', block, count=1)
                    elif field == 'layer':
                        block = re.sub(r'\((layers?\s+)"[^"]*"', rf'(\1"{v}"', block, count=1)
                    else:
                        named = re.search(r'\(net\s+"', block)
                        block = re.sub(r'\(net\s+(?:"(?:[^"\\]|\\.)*"|\d+)\)', lambda _m: (
                            f'(net "{_escape_net_name(v)}")' if named else f'(net {ids.get(v, 0)})'), block, count=1)
                out += [content[pos:at], block]
                pos = end
        left = sum(gone.values()) + len(new)
        if left:
            print(f"  FakeIpcBoard: {left} track(s) the adapter removed or "
                  f"changed could not be matched in the file; the file keeps "
                  f"them as they were")
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(''.join(out) + content[pos:])

    def _flush_text_updates(self, items):
        """Write the layer (and a BoardText's knockout) of each updated board
        text into its block, matched by uuid. Only a CHANGED field is written;
        an item this board did not hand out, or whose uuid is not in the file,
        is REPORTED, as _strip_vias reports its misses."""
        with open(self.path, 'r', encoding='utf-8') as f:
            content = f.read()
        want = {}
        for it in items:
            src = self._text_src.get(id(it))
            if src is None:
                print("  FakeIpcBoard: an updated board text this board did "
                      "not hand out was NOT written")
                continue
            uid, layer, knockout = src
            new_layer = _layer_token(it.layer)
            new_ko = (bool(it.proto.knockout)
                      if type(it).__name__ == 'BoardText' else knockout)
            if new_layer is None:
                print(f"  FakeIpcBoard: text {uid} updated to an unnamed "
                      f"layer {it.layer}; NOT written")
                continue
            if (new_layer, new_ko) != (layer, knockout):
                want[uid] = (new_layer, new_ko)
        if not want:
            return
        import re
        edits = []
        for s, e, _tag in _text_blocks(content):
            uid = _child(content, s, e, 'uuid')
            m = uid and re.search(r'"?([0-9a-fA-F-]{8,})"?', content[uid[0]:uid[1]])
            if not m or m.group(1) not in want:
                continue
            lay = _child(content, s, e, 'layer')
            new_layer, new_ko = want.pop(m.group(1))
            edits.append((lay[0], lay[1], f'(layer "{new_layer}"'
                          + (' knockout' if new_ko else '') + ')'))
        for a, b, rep in sorted(edits, reverse=True):
            content = content[:a] + rep + content[b:]
        if want:
            print(f"  FakeIpcBoard: {len(want)} updated board text(s) could "
                  f"not be matched in the file and were NOT written")
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(content)

    def _strip_vias(self, vias):
        """Delete the file's `(via ...)` blocks for vias the adapter removed.

        `net_id_to_name` is NOT optional here, though the signature allows it.
        `remove_vias_from_content` matches on (position, NET TOKEN), and it
        canonicalises the token through this map: without it every target key
        carries the numeric net id while a KiCad 10 board's via blocks spell
        `(net "NAME")`, so NOTHING matches and the vias stay in the file. The
        sibling call in `push_commit` -- `write_plane_output(...,
        removed_segments=...)` -- has always passed it, which is why this
        harness removed segments correctly and vias not at all.

        That asymmetry made the harness manufacture a product bug. Measured on
        rp2350_fpga_eensy_prePlane: the GUI leg shipped 8 vias the CLI leg does
        not -- including two barrels stacked in one hole -- and 9 DRC
        violations, and `test_gui_livechain_rp2350` reported it as a live-chain
        divergence (#362's own subject) for as long as the gate has been able
        to run. The real IPC plugin never reaches this code: it removes items
        over the socket.

        Unmatched targets are REPORTED rather than dropped, because a silent
        zero-match is precisely what hid this.
        """
        from kicad_writer import remove_vias_from_content
        with open(self.path, 'r', encoding='utf-8') as f:
            content = f.read()
        leftovers = []
        content, _n = remove_vias_from_content(
            content, vias, self._name_of, unmatched_out=leftovers)
        if leftovers:
            print(f"  FakeIpcBoard: {len(leftovers)} via(s) the adapter "
                  f"removed could not be matched in the file and were NOT "
                  f"stripped")
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(content)

    def _strip_zones(self, uuids):
        """Delete the file's top-level `(zone ...)` blocks with these uuids.
        Unmatched uuids are REPORTED, as _strip_vias reports its misses."""
        import re
        with open(self.path, 'r', encoding='utf-8') as f:
            content = f.read()
        out, i, found = [], 0, set()
        for m in re.finditer(r'\(zone[\s\n]', content):
            if m.start() < i:
                continue
            depth, j = 0, m.start()
            while j < len(content):
                c = content[j]
                if c == '(':
                    depth += 1
                elif c == ')':
                    depth -= 1
                    if depth == 0:
                        break
                j += 1
            block = content[m.start():j + 1]
            u = re.search(r'\(uuid\s+"?([0-9a-fA-F-]+)"?\)', block)
            if u and u.group(1) in uuids:
                found.add(u.group(1))
                out.append(content[i:m.start()].rstrip(' \t'))
                i = j + 1
                if content[i:i + 1] == '\n':
                    i += 1
        out.append(content[i:])
        missing = set(uuids) - found
        if missing:
            print(f"  FakeIpcBoard: {len(missing)} removed zone(s) could not be "
                  f"matched in the file and were NOT stripped")
        with open(self.path, 'w', encoding='utf-8') as f:
            f.write(''.join(out))

    # -- misc --------------------------------------------------------------

    def add_zone_sexpr(self, sexpr):
        """Queue a zone s-expression for the next push (planes tab)."""
        self._zone_sexprs.append(sexpr)

    def save_as(self, path, overwrite=True, include_project=True):
        """kipy's `Board.save_as` (SaveCopyOfDocument), on the file.

        `include_project` defaults True, as kipy's does, and then copies the
        board's `.kicad_pro` beside the copy -- what KiCad 10.0.0 writes
        (probed: `.kicad_pcb` + `.kicad_pro`, not the `.kicad_prl`). The
        `.kicad_dru` goes too when there is one: the graders read it, and the
        CLI leg carries it.

        This used to ignore the flag and copy the board alone, so every GUI
        step snapshot was graded with NO project rule at all while the CLI leg
        was graded against the `.kicad_pro` it wrote. On rp2350 that read as
        "GUI create clean, CLI create 10 TRACK-HOLE" for copper the two fronts
        shared -- the #441 trap, in the harness.
        """
        import shutil
        dst = os.path.abspath(path)
        if dst != self.path:
            shutil.copy(self.path, dst)
            if include_project:
                src_stem = os.path.splitext(self.path)[0]
                dst_stem = os.path.splitext(dst)[0]
                for ext in ('.kicad_pro', '.kicad_dru'):
                    if os.path.isfile(src_stem + ext):
                        shutil.copy(src_stem + ext, dst_stem + ext)
        return True


def install(board_path):
    """Point `kicad_ipc_adapter` (and the PCBData builder) at a FakeIpcBoard.

    Returns the board. This is the IPC analogue of the SWIG harness's
    `pcbnew.GetBoard = lambda: board`: the plugin keeps calling
    `get_board()` / `build_pcb_data_from_board()` exactly as in production.

    With `UNSAVED_ENV` set to 1 the board is an UNSAVED document, as in a
    real KiCad: see `_unsaved_live_copy`.
    """
    import kicad_ipc_adapter as adapter
    import kicad_parser

    if os.environ.get(LIVE_ENV):
        return _install_live(board_path, os.environ[LIVE_ENV])

    unsaved = os.environ.get(UNSAVED_ENV) == '1'
    board = FakeIpcBoard(_unsaved_live_copy(board_path) if unsaved else board_path)

    # Record what each kipy Zone was BUILT from. Reading a protobuf-backed Zone
    # back (outline nodes, layer enum, net, clearance) is fiddly and version
    # dependent; capturing the call arguments is exact and cannot drift.
    _real_make_zone = adapter.make_zone

    def _make_zone(net_map, polygon_mm, layer_name, net_name=None,
                   clearance_mm=0.2, min_thickness_mm=0.1, **kw):
        z = _real_make_zone(net_map, polygon_mm, layer_name, net_name=net_name,
                            clearance_mm=clearance_mm,
                            min_thickness_mm=min_thickness_mm, **kw)
        _ZONE_SRC[id(z)] = {
            'polygon_mm': list(polygon_mm), 'layer': layer_name,
            'net_name': net_name or '', 'clearance_mm': clearance_mm,
            'min_thickness_mm': min_thickness_mm,
            'priority': kw.get('priority', 0),
            'thermal_relief': kw.get('thermal_relief', False),
            'holes': [list(h) for h in kw.get('holes') or ()],
        }
        return z

    adapter.make_zone = _make_zone

    _real_make_keepout = adapter.make_keepout_zone

    def _make_keepout_zone(polygon_mm, layer_names, name=''):
        z = _real_make_keepout(polygon_mm, layer_names, name=name)
        _ZONE_SRC[id(z)] = {'keepout': True, 'polygon_mm': list(polygon_mm),
                            'layers': list(layer_names), 'name': name}
        return z

    adapter.make_keepout_zone = _make_keepout_zone

    adapter.get_board = lambda *a, **k: board
    adapter.connect = lambda *a, **k: None
    adapter.get_board_full_path = lambda *a, **k: board.path
    # include_project=False, as the real save_board_snapshot passes it: the
    # oracle's temp copy must carry NO project (it stages the real one through
    # project_from, #490).
    adapter.save_board_snapshot = lambda path, *a, **k: board.save_as(
        path, include_project=False)
    adapter.ping = lambda *a, **k: True
    adapter._wait_until_answered = lambda *a, **k: None     # (its refill is through when it returns)

    # Every plugin call site does a function-local
    # `from kicad_parser import build_pcb_data_from_board`, so rebinding the
    # module attribute reaches all of them. Serving it from the file keeps the
    # harness honest: the board the engines see is the board on disk.
    _real_build = kicad_parser.build_pcb_data_from_board

    def _build(b, *a, **k):
        if isinstance(b, FakeIpcBoard):
            return build_pcb_data_like_ipc(b.path, board=b)
        return _real_build(b, *a, **k)

    kicad_parser.build_pcb_data_from_board = _build

    if unsaved:
        # The document is `board_path`: the adapter's path (every writeback
        # and the plan's end-of-plan write read the board FILE there, which
        # holds the copper from before the run) and PCBData.source_path (the
        # real builder's `_ipc_board_path`). The copper lives in board.path.
        doc = os.path.abspath(board_path)
        board.document_path = doc
        adapter.get_board_full_path = lambda *a, **k: doc

        def _build_unsaved(b, *a, **k):
            pcb = _build(b, *a, **k)
            if isinstance(b, FakeIpcBoard):
                pcb.source_path = doc
            return pcb

        kicad_parser.build_pcb_data_from_board = _build_unsaved
        import atexit
        atexit.register(_save_unsaved_document, board)
    return board


#: Opt-in: `install` makes the board an UNSAVED document.
UNSAVED_ENV = 'KRT_FAKE_IPC_UNSAVED'

#: Opt-in, the api-server lane (tests/gui_parity/run_api_server_lane.py): the
#: path of a kicad-cli that has `api-server` (KiCad 11+). `install` then opens
#: the board in a REAL headless KiCad -- `kicad-cli api-server` on the file --
#: and hands back the live kipy board, so the gate runs the plugin, the real
#: kipy builder and every commit against KiCad itself instead of this file's
#: stand-in. The board is an unsaved document there, as in a GUI KiCad.
LIVE_ENV = 'KRT_IPC_API_SERVER'

#: In the api-server lane, the live document is written to its file after
#: every commit (board only, `LiveBoard.save_as`), as this file's stand-in
#: flushes every commit -- so a gate that reads the board file between steps
#: compares the server with the stand-in, not a stale file with a fresh one.
#: 0 leaves it an unsaved document (what `UNSAVED_ENV` models on the fake).
LIVE_AUTOSAVE_ENV = 'KRT_IPC_LIVE_AUTOSAVE'

#: The api-server this process started (one at a time), stopped at exit.
_LIVE = {}


def _live_autosave(board):
    """kipy's Board.push_commit, then the live document saved to its file
    (board only) when `_LIVE` holds one and autosave is on."""
    lb = _LIVE.get('board')
    if (lb is None or not _LIVE.get('autosave', True)
            or os.environ.get(LIVE_AUTOSAVE_ENV, '1') == '0'):
        return
    try:
        lb.save_as(lb.path)
    except Exception as e:                                      # noqa: BLE001
        print(f"FakeIpcBoard: LIVE autosave failed: {e}", flush=True)


def _patch_push_commit():
    """Wrap kipy's Board.push_commit once per process with `_live_autosave`:
    the plugin asks the adapter for a fresh kipy Board per call, so the class
    is where every commit passes."""
    from kipy.board import Board
    if getattr(Board.push_commit, '_krt_autosave', False):
        return
    real = Board.push_commit

    def push_commit(self, commit, message=''):
        out = real(self, commit, message)
        _live_autosave(self)
        return out
    push_commit._krt_autosave = True
    Board.push_commit = push_commit
    fill = Board.refill_zones

    def refill_zones(self, *a, **k):
        fill(self, *a, **k)
        lb = _LIVE.get('board')
        if lb is not None:              # (the stand-in's own count, and its flush)
            lb.__dict__['refill_calls'] = lb.__dict__.get('refill_calls', 0) + 1
            _live_autosave(self)
    Board.refill_zones = refill_zones


def _own_uuids(path):
    """KiCad finds an item by its uuid, and some hand-made fixtures give two
    parts one: each later part of the file at PATH gets its own."""
    import uuid
    from kicad_parser import iter_footprint_blocks
    with open(path, encoding='utf-8') as f:
        text = f.read()
    seen, out, pos = set(), [], 0
    for start, _end, block, _raw, _key in iter_footprint_blocks(text):
        at = block.find('(uuid "')
        if at < 0:
            continue
        old = block[at + 7:at + 43].lower()
        if old in seen:
            old = str(uuid.uuid5(uuid.NAMESPACE_OID, f'{old}{start}'))
            out += [text[pos:start + at + 7], old]
            pos = start + at + 7 + 36
        seen.add(old)
    if out:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(''.join(out) + text[pos:])


def _patch_load_board(kicad_cli):
    """The gates read boards with KiCad 10's pcbnew, which cannot read what
    KiCad 11 saves (LoadBoard gives None): of such a file it is given KiCad
    11's own copy for the older version (`kicad-cli pcb downgrade`). The file
    itself stays as KiCad 11 wrote it, for the plugin and the engine."""
    import subprocess
    import tempfile
    try:
        import pcbnew
    except ImportError:
        return
    if getattr(pcbnew.LoadBoard, '_krt_downgrade', False):
        return
    real = pcbnew.LoadBoard

    def load_board(path, *a, **k):
        board = real(path, *a, **k)
        if board is not None or not os.path.isfile(path):
            return board
        with tempfile.TemporaryDirectory(prefix='krt_v10_') as d:
            old = os.path.join(d, os.path.basename(path))
            subprocess.run([kicad_cli, 'pcb', 'downgrade', '--force', '--output', old, path],
                           capture_output=True)
            return real(old, *a, **k) if os.path.isfile(old) else None
    load_board._krt_downgrade = True
    pcbnew.LoadBoard = load_board


#: The watchdog `_install_live` starts beside each server: argv OWNER SERVER;
#: once OWNER (the process that started the server) is gone, or the server
#: has ended, it stops the server's process group.
_WATCHDOG = r"""
import os, signal, sys, time
owner, server = int(sys.argv[1]), int(sys.argv[2])
def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False
while alive(owner) and alive(server):
    time.sleep(1)
for sig in (signal.SIGTERM, signal.SIGKILL):
    if not alive(server):
        break
    try:
        os.killpg(server, sig)
    except OSError:
        pass
    time.sleep(5)
"""


class LiveBoard:
    """A live kipy Board from `kicad-cli api-server`, with the two things a
    gate reads off a FakeIpcBoard: `path` (the open document) and a
    `save_as` that, aimed at the document itself, writes the live BOARD over
    the document's .kicad_pcb and nothing else -- what the fake's own
    save_as to its own path leaves. Not kipy's save(): KiCad's save rewrites
    the .kicad_pro from the settings it loaded (probed on 11.0.0-rc1: a rule
    the plugin wrote into the project after the board opened, 0.0777, came
    back 0.2), which would grade every gate against the stock floors.
    Everything else is the kipy board's own."""

    def __init__(self, board, path, server_dir):
        self.__dict__['_board'] = board
        self.__dict__['path'] = os.path.abspath(path)
        self.__dict__['document_path'] = os.path.abspath(path)
        self.__dict__['server_dir'] = server_dir

    def __getattr__(self, name):
        return getattr(self.__dict__['_board'], name)

    def __setattr__(self, name, value):
        setattr(self.__dict__['_board'], name, value)

    def save_as(self, path, overwrite=True, include_project=True):
        from kicad_ipc_adapter import make_way_for_rules
        dst = os.path.abspath(path)
        if dst == self.path:
            tmp = os.path.join(self.server_dir, 'document_save.kicad_pcb')
            make_way_for_rules(tmp)
            self._board.save_as(tmp, overwrite=True, include_project=False)
            os.replace(tmp, dst)
        else:
            make_way_for_rules(dst)
            self._board.save_as(dst, overwrite=overwrite,
                                include_project=include_project)
        return True


def _stop_live():
    """Stop the api-server `_install_live` started, if one runs."""
    import signal
    import subprocess
    _LIVE.pop('board', None)
    proc = _LIVE.pop('proc', None)
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=15)
    except (OSError, subprocess.TimeoutExpired):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            pass


def _install_live(board_path, kicad_cli, timeout_s=120):
    """`install` in the api-server lane: start `kicad-cli api-server` on
    BOARD_PATH (stopping one this process started before), point the adapter
    at its socket and return the live board as a `LiveBoard`. Raises with the
    server's log tail when it does not come up."""
    import atexit
    import subprocess
    import tempfile
    import time
    import kicad_ipc_adapter as adapter
    _stop_live()
    _own_uuids(board_path)
    d = tempfile.mkdtemp(prefix='krt_api_')
    sock = os.path.join(d, 'api.sock')
    log_path = os.path.join(d, 'server.log')
    log = open(log_path, 'w')
    proc = subprocess.Popen([kicad_cli, 'api-server', '--socket', sock,
                             os.path.abspath(board_path)],
                            stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)
    _LIVE['proc'] = proc
    # A watchdog stops the server when this process is gone however it went
    # -- a gate's child that ends in os._exit (a wx app's exit) runs no
    # atexit, and its server outlived it.
    subprocess.Popen([sys.executable, '-c', _WATCHDOG, str(os.getpid()), str(proc.pid)],
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                     stderr=subprocess.DEVNULL, start_new_session=True)
    if not _LIVE.get('atexit'):
        atexit.register(_stop_live)
        _LIVE['atexit'] = True
    os.environ['KICAD_API_SOCKET'] = 'ipc://' + sock
    os.environ['KICAD_API_TOKEN'] = ''          # (a gate's made-up one is no word this server knows)
    adapter._KICAD_SINGLETON = None
    from kipy import KiCad
    deadline = time.time() + timeout_s
    board, last = None, None
    while time.time() < deadline:
        if proc.poll() is not None:
            break
        if os.path.exists(sock):
            try:
                board = KiCad(socket_path='ipc://' + sock, timeout_ms=20000).get_board()
                if board is not None:
                    # from here on the plugin's OWN connection, with its patience
                    board = adapter.connect().get_board()
                    break
            except Exception as e:                              # noqa: BLE001
                last = e
        time.sleep(0.5)
    if board is None:
        log.flush()
        with open(log_path, encoding='utf-8', errors='replace') as fh:
            tail = fh.read()[-800:]
        _stop_live()
        raise RuntimeError(f"kicad-cli api-server did not serve {board_path} "
                           f"(exit {proc.poll()}, last error {last!r}): {tail}")
    ver = adapter.connect().get_version()
    print(f"FakeIpcBoard: LIVE -- {kicad_cli} api-server on "
          f"{os.path.basename(board_path)} ({ver}), socket {sock}", flush=True)
    # The lane's record that this gate opened a live board (its child
    # processes' output may never reach the gate's log).
    mark = os.environ.get('KRT_IPC_LIVE_LOG')
    if mark:
        with open(mark, 'a', encoding='utf-8') as fh:
            fh.write(f"{os.path.abspath(board_path)}\t{ver}\n")
    lb = LiveBoard(board, board_path, d)
    _LIVE['board'] = lb
    # UNSAVED_ENV, as on the stand-in: the commits stay in KiCad and the
    # document's file keeps the copper from before the run until a save (the
    # plan's own end-of-run save, LiveBoard.save_as) -- what a GUI KiCad does.
    _LIVE['autosave'] = os.environ.get(UNSAVED_ENV) != '1'
    if not _LIVE['autosave']:
        print(f"FakeIpcBoard: unsaved document {os.path.basename(board_path)} "
              f"(LIVE: the commits stay in KiCad until the document is saved)",
              flush=True)
    _patch_push_commit()
    _patch_load_board(kicad_cli)
    return lb


def _unsaved_live_copy(board_path):
    """The file a FakeIpcBoard edits when the document is unsaved.

    A real KiCad holds the routed copper in memory and leaves the board FILE
    as it was opened until the user saves, so whatever the plugin reads off
    the file (`fix_project_for_output`'s scan behind each writeback, the
    plan's end-of-plan write) sees the copper from BEFORE the run. The
    default harness flushes every commit to the document itself, so such a
    read sees the step's copper and a writeback that only works on a saved
    file passes here. Opt-in (`UNSAVED_ENV`): the commits go to a copy in a
    `.fake_ipc_live` directory beside the board, whose project siblings are
    symlinks to the document's, so a rule the plugin writes beside the
    document is the one the engines read; the document is overwritten with
    the copy at exit (`_save_unsaved_document`, the user's save)."""
    import shutil
    from copy_board import SIBLING_EXTS
    doc = os.path.abspath(board_path)
    live_dir = os.path.join(os.path.dirname(doc), '.fake_ipc_live')
    os.makedirs(live_dir, exist_ok=True)
    live = os.path.join(live_dir, os.path.basename(doc))
    shutil.copy(doc, live)
    doc_stem, live_stem = os.path.splitext(doc)[0], os.path.splitext(live)[0]
    for ext in SIBLING_EXTS:
        if os.path.lexists(live_stem + ext):
            os.remove(live_stem + ext)
        os.symlink(doc_stem + ext, live_stem + ext)
    print(f"FakeIpcBoard: unsaved document {os.path.basename(doc)}; the "
          f"commits go to {live}")
    return live


def _save_unsaved_document(board):
    """The user's File > Save at the end of an unsaved run: the board file
    only (KiCad's own project save is not modelled)."""
    import shutil
    doc = getattr(board, 'document_path', None)
    if doc and os.path.isfile(board.path):
        shutil.copy(board.path, doc)
        print(f"FakeIpcBoard: saved the unsaved document to {doc}")


def _number_like_live_build(pcb, board=None):
    """Give the parse's nets the ids the REAL kipy builder gives them: its own
    numbering function (`kicad_parser.kipy_net_numbering`), fed the net names
    in a real server's order (`FakeIpcBoard.get_nets`: KiCad 11 sorts them by
    name) and the document's path, as the builder passes them.

    The builder once numbered nets in the server's order while the CLI's parse
    numbers them by the file -- so a real KiCad 11 routed differently from the
    CLI on the same board -- and this harness served the bare parse, so no
    gate could see it. Numbered here through the builder's function, a
    numbering that strays from the file's renumbers every net of the GUI leg
    and the gates' GUI-v-CLI comparisons diverge. With the builder right it is
    the identity, and the parse is returned untouched."""
    from kicad_parser import kipy_net_numbering, _ipc_board_path
    if board is None:
        live = sorted({n.name for n in pcb.nets.values() if n.name})
    else:
        live = [getattr(n, 'name', '') or '' for n in board.get_nets()]
    doc = _ipc_board_path() if board is not None else ''
    want = kipy_net_numbering(live, doc or pcb.source_path or '')
    old_to_new = {nid: want.get(n.name, nid) for nid, n in pcb.nets.items()}
    if all(o == n for o, n in old_to_new.items()):
        return pcb
    seen = set()
    carriers = list(pcb.nets.values())
    carriers += [p for fp in pcb.footprints.values() for p in fp.pads]
    carriers += [p for ps in pcb.pads_by_net.values() for p in ps]
    carriers += [p for n in pcb.nets.values() for p in n.pads]
    carriers += list(pcb.segments) + list(pcb.vias) + list(pcb.zones)
    carriers += list(getattr(pcb, 'sense_branches', None) or [])
    for obj in carriers:
        if id(obj) in seen or not isinstance(getattr(obj, 'net_id', None), int):
            continue
        seen.add(id(obj))
        obj.net_id = old_to_new.get(obj.net_id, obj.net_id)
    pcb.nets = {old_to_new[i]: n for i, n in sorted(
        pcb.nets.items(), key=lambda kv: old_to_new[kv[0]])}
    pcb.pads_by_net = {old_to_new.get(i, i): ps for i, ps in pcb.pads_by_net.items()}
    pcb.net_id_to_name = {old_to_new.get(i, i): nm
                          for i, nm in pcb.net_id_to_name.items()}
    return pcb


def build_pcb_data_like_ipc(path, board=None):
    """parse_kicad_pcb + the extras the REAL kipy builder adds.

    Its nets are numbered as the real builder numbers them
    (`_number_like_live_build`), BOARD's server order fed to the builder's
    own numbering function.

    The kipy builder does not only translate board objects: net-class settings
    are not exposed over IPC at all, so it reads them out of the sibling
    .kicad_pro and lands them in `netclass_params` / `net_to_class`. The text
    parser does not do that, so serving PCBData with a bare parse_kicad_pcb
    silently hands the dialog an EMPTY netclass map -- and the dialog's
    `_effective_*` floors then fall back to their control defaults (0.3 track
    width instead of the board's 0.127).

    That would make the harness invent divergences that do not exist in the real
    GUI, which is precisely the failure mode the previous shim harness had. So
    mirror the builder here.
    """
    pcb = parse_kicad_pcb(path)
    _number_like_live_build(pcb, board)
    try:
        from kicad_parser import (read_netclasses_from_kicad_pro,
                                  _resolve_net_to_class)
        classes_by_name, patterns, explicit = read_netclasses_from_kicad_pro(path)
        pcb.netclass_params = classes_by_name
        pcb.net_to_class = {
            n.name: _resolve_net_to_class(n.name, patterns, explicit)
            for n in pcb.nets.values() if n.name
        }
    except Exception as e:
        print(f"fake_ipc_board: netclass read failed: {e}")
    return pcb
