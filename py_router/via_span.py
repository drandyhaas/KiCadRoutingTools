"""#1842: a route step whose vias span a contiguous range of copper layers.

The router lays one kind of via per step. Without a span that is a through
via, F.Cu to B.Cu, and every copper layer's obstacles block its site. With
`GridRouteConfig.via_span` -- a run of neighbouring copper layers, top to
bottom -- the step routes on those layers only and each via it lays joins
exactly that run: KiCad's micro via (two neighbouring layers, one of them an
outer layer), blind via (reaches one outer layer) or buried via (reaches
neither). On a 1+N+1 stackup each of those is the through via of a sub-stack,
so the search itself is unchanged: it is handed an obstacle map built from
`SpanView`, the board with the copper outside the span hidden.

What still blocks a via of the span: copper on the span's layers, and every
DRILLED pad (its barrel passes through the span, whatever layers its copper
is on). What does not: tracks, pours and undrilled pads on other layers, and
vias that have no copper on the span's layers.
"""
import sys
from contextlib import contextmanager as _contextmanager
from dataclasses import replace
from typing import List, Optional, Sequence, Tuple

VIA_SPAN_TYPES = ('micro', 'blind', 'buried')


def resolve_via_span(copper_layers: Sequence[str], top: str, bottom: str,
                     via_type: Optional[str] = None) -> Tuple[List[str], Optional[str]]:
    """(the span's layers top to bottom, its via type) for the layer pair
    ``top`` / ``bottom`` of a board whose copper layers are ``copper_layers``
    in stack order. The whole stack is no span at all: ([...], None), a
    through via. ``via_type`` overrides the type read off the span ('micro'
    for two neighbouring layers one of which is an outer layer, 'blind' for a
    longer span that reaches one outer layer, 'buried' otherwise).

    A micro via is KiCad's laser-drilled via: it joins an outer layer and the
    layer next to it, and nothing longer (`design_rules.laser_drilled_span`,
    which the fab floor and check_drc read too). A longer span reaching one
    outer layer is a blind via, mechanically drilled, so `micro` is refused
    there rather than drawn at the micro via's size.

    Raises ValueError naming what is wrong: a layer the board does not have,
    one layer given twice, or a type the span cannot be."""
    copper = list(copper_layers)
    for name in (top, bottom):
        if name not in copper:
            raise ValueError(f"{name} is not a copper layer of this board "
                             f"({', '.join(copper)})")
    i, j = sorted((copper.index(top), copper.index(bottom)))
    if i == j:
        raise ValueError(f"a via span needs two different layers, got {top} twice")
    span = copper[i:j + 1]
    outer = (i == 0) + (j == len(copper) - 1)
    if outer == 2:
        if via_type not in (None, 'through'):
            raise ValueError(f"{span[0]}-{span[-1]} is the whole stack: its via is a "
                             f"through via, not {via_type}")
        return span, None
    natural = ('micro' if outer == 1 and len(span) == 2
               else 'blind' if outer == 1 else 'buried')
    if via_type in (None, natural):
        return span, natural
    if via_type not in VIA_SPAN_TYPES:
        raise ValueError(f"via type {via_type!r} is not one of {', '.join(VIA_SPAN_TYPES)}")
    if (via_type == 'buried') != (outer == 0):
        raise ValueError(f"a {via_type} via cannot span {span[0]}-{span[-1]}: a buried "
                         f"via reaches no outer layer, a blind or micro via reaches one")
    if via_type == 'micro' and len(span) != 2:
        raise ValueError(f"a micro via cannot span {span[0]}-{span[-1]} ({len(span)} "
                         f"layers): a micro via is laser drilled from an outer layer to "
                         f"the layer next to it; a longer span is a blind via")
    return span, via_type


def laser_drilled(copper_layers: Sequence[str], via_span: Optional[Sequence[str]],
                  via_type: Optional[str] = None) -> bool:
    """Is a via of the step's ``via_span`` (its two end layers, or None) a
    laser-drilled micro via on a board whose copper layers are
    ``copper_layers``? Then the fab floor's via sizes, which are a mechanical
    drill's, do not pin it (`design_rules.laser_drilled_span`). The ONE
    reading both fronts take of an asked span: route.py's main and the GUI's
    via size and drill controls. False for no span and for a span the board
    does not have (the engine refuses that by name)."""
    if not via_span or len(via_span) < 2:
        return False
    from design_rules import laser_drilled_span
    copper = list(copper_layers or ())
    try:
        span, kind = resolve_via_span(copper, via_span[0], via_span[-1], via_type)
    except ValueError:
        return False
    return laser_drilled_span(kind, span, copper)


def file_via_type(via_type: Optional[str], kicad_version: int) -> Optional[str]:
    """The type word a via of ``via_type`` is written with in a board file of
    format ``kicad_version`` (its `(version ...)`, 0 when unknown). KiCad 10
    split KiCad 9's one BLIND_BURIED type into `blind` and `buried`; a 9.x
    file names both `blind` (its layer pair says which), and KiCad 9's parser
    has no `buried` keyword. So `buried` becomes `blind` in a file older than
    KiCad 10's format. A live board has no version: there it is KiCad 9's
    where the running pcbnew has that one type (a copy of the live board is
    written to for KiCad's own checks), else left as asked."""
    from kicad_parser import KICAD_10_MIN_VERSION
    version = int(kicad_version or 0)
    if via_type == 'buried' and (
            0 < version < KICAD_10_MIN_VERSION
            or not version and hasattr(sys.modules.get('pcbnew'), 'VIATYPE_BLIND_BURIED')):
        return 'blind'
    return via_type


#: per-build obstacle records `build_base_obstacle_map` binds on the board
#: it is handed, and `routing_context.prepare_obstacles_inplace` (and the
#: other lift sites) read off the REAL board. A view writes them through.
LIFT_RECORDS = ('_net_tie_lift', '_graphic_own_pad_lift', '_graphic_own_pad_via_lift')


class SpanView:
    """`base` (a PCBData) with the copper outside ``span`` hidden, for the
    obstacle builders of a via-span step: tracks and pours on other layers,
    vias with no copper on the span's layers, and undrilled pads with none.
    Drilled pads stay whole. Everything else is the base board's.

    Each filtered list is read off the base when first asked for, so a view
    built for one net's cache costs only what that build reads. A view is a
    snapshot: build a new one after the board changes.

    The per-build lift records (`LIFT_RECORDS`) are written THROUGH to the
    base: the map built from the view is the one the router lifts them off,
    and every lift site reads them from the run's own board (#977: the
    record a map is read with must be that map's own). A shallow COPY of a
    view (the pad-tap search builds its window map on one) keeps its own
    records, as a copy of the board does: its map is not the run's."""

    _FILTERED = ('segments', 'vias', 'zones', 'footprints', 'pads_by_net')

    def __init__(self, base, span: Sequence[str]):
        object.__setattr__(self, '_base', base)
        object.__setattr__(self, '_span', tuple(span))

    def __setattr__(self, name, value):
        if name in LIFT_RECORDS and not self.__dict__.get('_detached'):
            setattr(self._base, name, value)
        else:
            object.__setattr__(self, name, value)

    def __copy__(self):
        new = object.__new__(SpanView)
        new.__dict__.update(self.__dict__)
        new.__dict__['_detached'] = True
        return new

    def _filtered(self, name):
        from geometry_utils import via_copper_layers
        from check_drc import pad_copper_layers
        base, keep = self._base, set(self._span)
        copper = list(base.board_info.copper_layers)

        def shown(pad):
            return ((getattr(pad, 'drill', 0) or 0) > 0
                    or bool(keep & set(pad_copper_layers(pad, copper))))
        if name == 'segments':
            return [s for s in base.segments if s.layer in keep]
        if name == 'vias':
            return [v for v in base.vias if keep & set(via_copper_layers(v, copper))]
        if name == 'zones':
            return [z for z in (getattr(base, 'zones', None) or []) if z.layer in keep]
        if name == 'footprints':
            return {ref: replace(fp, pads=[p for p in fp.pads if shown(p)])
                    for ref, fp in base.footprints.items()}
        return {nid: [p for p in pads if shown(p)]
                for nid, pads in base.pads_by_net.items()}

    def __getattr__(self, name):
        # a copy of the view is built attribute by attribute, before `_base`
        # is there to ask
        if name in ('_base', '_span') or name.startswith('__'):
            raise AttributeError(name)
        if name in SpanView._FILTERED:
            value = self._filtered(name)
            object.__setattr__(self, name, value)
            return value
        return getattr(self._base, name)


def obstacle_board(pcb_data, config):
    """The board the obstacle builders of this step read: ``pcb_data``, or
    its `SpanView` when the step lays vias of a span. A view of the step's
    span is returned as it is, so builders that call each other apply it
    once."""
    span = getattr(config, 'via_span', None)
    if not span or (isinstance(pcb_data, SpanView)
                    and pcb_data._span == tuple(span)):
        return pcb_data
    return SpanView(pcb_data, span)


def via_span_summary(config, pcb_data=None) -> Optional[dict]:
    """JSON_SUMMARY['via_span'] of a via-span step, None without a span: its
    end layers, the via type it writes, `plane_finalize` -- 'run' once the
    step's plane finalize has run on a pour of the span (its taps and joins
    are vias of the span; route.py marks it, `PLANE_FINALIZE_ATTR`), else
    'not run' (no finalize, or no pour on the span's layers) -- the board's
    zone count, and how many of those zones lie on a layer outside the span
    (`zones_off_span`), which this step does not tap and the plane step
    connects. The JSON_SUMMARY line route.py prints predates the finalize,
    so it reads 'not run'; `--json-out` and the returned summary carry the
    final state."""
    span = getattr(config, 'via_span', None)
    if not span:
        return None
    zones = list(getattr(pcb_data, 'zones', None) or ())
    return {'layers': via_layer_pair(config),
            'type': getattr(config, 'via_span_type', None),
            'plane_finalize': getattr(config, PLANE_FINALIZE_ATTR, None) or 'not run',
            'zones': len(zones),
            'zones_off_span': sum(1 for z in zones
                                  if getattr(z, 'layer', None) not in span)}


#: config attribute route.py sets to 'run' when a via-span step's plane
#: finalize runs (`via_span_summary`)
PLANE_FINALIZE_ATTR = '_via_span_plane_finalize'


def via_layer_pair(config) -> List[str]:
    """The two end layers a via this step lays is written with."""
    span = getattr(config, 'via_span', None)
    return [span[0], span[-1]] if span else ['F.Cu', 'B.Cu']


def via_kind(config) -> str:
    """`Via.via_type` of a via this step lays."""
    return (getattr(config, 'via_span_type', None) or 'through'
            if getattr(config, 'via_span', None) else 'through')


def file_copper_layers(pcb_path: str) -> List[str]:
    """The board file's copper layers in stack order (F.Cu first, B.Cu
    last), read from its layer table without parsing the board. [] on any
    read error."""
    import re
    try:
        with open(pcb_path, encoding='utf-8') as fh:
            head = fh.read(200000)
    except (OSError, TypeError, ValueError):
        return []
    names = list(dict.fromkeys(re.findall(r'\(\d+\s+"([^"]*\.Cu)"', head)))
    inner = [n for n in names if n not in ('F.Cu', 'B.Cu')]
    return ([n for n in names if n == 'F.Cu'] + inner
            + [n for n in names if n == 'B.Cu'])


def default_micro_via(pcb_path: str) -> Tuple[Optional[float], Optional[float]]:
    """(diameter, drill) of the board's Default net-class micro via, from
    the sibling .kicad_pro; None for a value the project does not set."""
    import json
    import os
    try:
        with open(os.path.splitext(pcb_path)[0] + '.kicad_pro', encoding='utf-8') as fh:
            classes = (json.load(fh).get('net_settings') or {}).get('classes') or []
    except (OSError, TypeError, ValueError):
        return None, None
    for c in classes:
        if isinstance(c, dict) and c.get('name', 'Default') == 'Default':
            dia, drill = c.get('microvia_diameter'), c.get('microvia_drill')
            return (float(dia) if isinstance(dia, (int, float)) and dia > 0 else None,
                    float(drill) if isinstance(drill, (int, float)) and drill > 0 else None)
    return None, None


def board_span(pcb_data, via_span, via_span_type):
    """``(span, type)`` of a step's ``via_span`` on this board, or
    ``(None, None)`` for no span and for one that is the whole stack (through
    vias). ``type`` is the word the step's vias are written with in this
    board's file (`file_via_type`: `buried` is KiCad 9's `blind` in a file
    older than KiCad 10's format), said when it differs. Raises ValueError
    as `resolve_via_span` does."""
    if not via_span:
        return None, None
    span, kind = resolve_via_span(
        list(getattr(pcb_data.board_info, 'copper_layers', None) or []),
        via_span[0], via_span[-1], via_span_type)
    if kind is None:
        return None, None                         # the whole stack: through vias
    word = file_via_type(kind, getattr(pcb_data, 'kicad_version', 0) or 0)
    if word != kind:
        print(f"Via span (#1842): this board's file format "
              f"({pcb_data.kicad_version or 'that of the running KiCad'}) predates "
              f"KiCad 10 and has no '{kind}' via; its vias are written '{word}' "
              f"(KiCad 9's blind/buried type), on the same layer pair")
    return span, word


def step_span(pcb_data, layers, layer_costs, via_span, via_span_type):
    """A step's routing layers under a via span: ``(span, type, layers,
    layer_costs)``, the layers cut down to the span (the span's own where
    none of the asked layers is in it) and the costs with them. ``span`` and
    ``type`` are `board_span`'s. The ONE reading every via-span step takes
    of its span (route.py, route_diff.py, the fan-out wrappers)."""
    span, kind = board_span(pcb_data, via_span, via_span_type)
    if not span:
        return None, None, layers, layer_costs
    inside = [l for l in layers if l in span]
    if layer_costs and len(layer_costs) == len(layers):
        layer_costs = [c for l, c in zip(layers, layer_costs) if l in span]
        if not inside:
            layer_costs = None
    layers = inside or list(span)
    print(f"Via span (#1842): {kind} vias {span[0]}-{span[-1]}; routing on "
          f"{', '.join(layers)} only, and only copper on {', '.join(span)} "
          f"(and drilled pads) blocks a via site")
    return span, kind, layers, layer_costs


class SpanError(ValueError):
    """A via span a step cannot work on (the part is on neither end of it)."""


#: Every memo on a PCBData that a set-aside must drop on the way in and on the
#: way out: the ones derived from its copper, and the pad- and pour-derived ones
#: keyed on less than their content (a pad count, the dict's identity, or nothing
#: at all). Most of the first kind see for themselves that the copper lists were
#: replaced, but not all: the protection map is not keyed (KiCad locks and
#: `sense:` holds decide it), the array of foreign vias is keyed on the count and
#: the last via, and the forced pad windows hold the very pieces they lift.
_SET_ASIDE_MEMOS = (
    '_protection_map_memo', '_locked_net_ids_memo',
    '_foreign_seg_arr_cache', '_foreign_seg_arr_trust', '_foreign_seg_arr_fixed',
    '_foreign_seg_arr_pin',
    '_foreign_via_arr_cache', '_gopn_cache', '_net_graph_cache',
    '_pourable_anchor_cache', '_tap_spatial_index_cache', '_attach_pts_memo',
    '_blockid_geom_memo', '_via_place_fail_memo', '_rescue_base_cache',
    '_foreign_art_cols_cache', '_forced_pad_windows', '_own_copper_shut',
    '_foreign_pad_arr_cache', '_foreign_pad_type_cache', '_foreign_hole_cap_cache',
    '_neck_exact_pad_cache', '_neck_exact_standoff_cache', '_npth_holes_cache_390',
    '_pour_launch_memo', '_net_cost_cache', '_ground_domains', '_rescue_map_cache')


def _forget_copper(pcb_data):
    """The copper just changed under every memo: drop them and bump the
    copper epoch the epoch-keyed ones read."""
    from pcb_modification import bump_copper_epoch
    for attr in _SET_ASIDE_MEMOS:
        vars(pcb_data).pop(attr, None)
    bump_copper_epoch(pcb_data)


def _merge_back(lst, before, held_ids):
    """Put ``lst`` (a copper list as the call left it) back in full, in
    place: the items of ``before`` (the list on entry) that were set aside or
    are still there, in their original order, then the ones the call added,
    in the order it added them. An item the call removed stays removed."""
    now = {id(x) for x in lst}
    was = {id(x) for x in before}
    lst[:] = ([x for x in before if id(x) in held_ids or id(x) in now]
              + [x for x in lst if id(x) not in was])


#: `pcb_data` attribute naming what `only_span_copper` holds set aside
SET_ASIDE_ATTR = '_span_set_aside'


def set_aside(pcb_data) -> dict:
    """What `only_span_copper` has set aside on ``pcb_data``: ``{'span':
    [...], 'type': the span's via type, 'segments': [...], 'vias': [...]}``,
    or {} outside one. A reader
    that judges a NET by all its copper -- is any of it KiCad-locked or held
    (`protected_nets.locked_net_names` / `held_net_reasons`,
    `stub_layer_switching._locked_net_ids`) -- reads these too, so a net
    whose locked copper is all off the span stays protected inside the
    call."""
    return vars(pcb_data).get(SET_ASIDE_ATTR) or {}


@_contextmanager
def only_span_copper(pcb_data, span, via_type: Optional[str] = None):
    """For a step that measures its own via sites off the board (the fan-out
    and plane-repair engines): the board with the copper outside ``span``
    set aside for the duration -- tracks and pours on other layers, vias
    with no copper on the span's layers, undrilled pads with none -- and put
    back on exit, whatever happens inside, every list in its original order
    with what the step added after it (`_merge_back`). Drilled pads stay.
    This is `SpanView` for an engine that adds and removes copper on the
    board as it works, where a snapshot would go stale. ``via_type`` is the
    type the step's vias are written with (`set_aside` gives it back).

    The board is the same object throughout, so every memo derived from its
    copper is dropped and the copper epoch bumped on the way in and on the
    way out (`_forget_copper`): a memo built on one side must not answer on
    the other. Net-level protection is judged on ALL the copper: the set-
    aside tracks and vias stay readable through `set_aside`, which the lock
    and hold readers include, so KiCad-locked copper off the span keeps its
    net unrippable inside the call."""
    from geometry_utils import via_copper_layers
    from check_drc import pad_copper_layers
    keep = set(span)
    copper = list(pcb_data.board_info.copper_layers)

    def shown(pad):
        return ((getattr(pad, 'drill', 0) or 0) > 0
                or bool(keep & set(pad_copper_layers(pad, copper))))
    zones = getattr(pcb_data, 'zones', None)
    before = {'segments': list(pcb_data.segments), 'vias': list(pcb_data.vias),
              'zones': list(zones or [])}
    held = {'segments': [s for s in before['segments'] if s.layer not in keep],
            'vias': [v for v in before['vias']
                     if not keep & set(via_copper_layers(v, copper))],
            'zones': [z for z in before['zones'] if z.layer not in keep]}
    fp_pads = {ref: list(fp.pads) for ref, fp in pcb_data.footprints.items()}
    net_pads = {nid: list(pads) for nid, pads in pcb_data.pads_by_net.items()}
    held_pads = {id(p) for pads in fp_pads.values() for p in pads if not shown(p)}
    held_pads |= {id(p) for pads in net_pads.values() for p in pads if not shown(p)}
    lists = {'segments': pcb_data.segments, 'vias': pcb_data.vias, 'zones': zones}
    held_ids = {k: {id(x) for x in v} for k, v in held.items()}
    try:
        vars(pcb_data)[SET_ASIDE_ATTR] = {'span': list(span), 'type': via_type,
                                          'segments': held['segments'],
                                          'vias': held['vias']}
        for k, lst in lists.items():
            if lst is not None:
                lst[:] = [x for x in lst if id(x) not in held_ids[k]]
        for ref, fp in pcb_data.footprints.items():
            fp.pads[:] = [p for p in fp_pads[ref] if id(p) not in held_pads]
        for nid, pads in pcb_data.pads_by_net.items():
            pads[:] = [p for p in net_pads[nid] if id(p) not in held_pads]
        _forget_copper(pcb_data)
        yield
    finally:
        for k, lst in lists.items():
            if lst is not None:
                _merge_back(lst, before[k], held_ids[k])
        for ref, fp in pcb_data.footprints.items():
            if ref in fp_pads:
                _merge_back(fp.pads, fp_pads[ref], held_pads)
        for nid, pads in pcb_data.pads_by_net.items():
            if nid in net_pads:
                _merge_back(pads, net_pads[nid], held_pads)
        vars(pcb_data).pop(SET_ASIDE_ATTR, None)
        _forget_copper(pcb_data)


def add_cli_flags(parser, what: str) -> None:
    """`--via-span` / `--via-span-type` for a step's CLI (``what``: what the
    step lays on the span)."""
    parser.add_argument("--via-span", nargs=2, default=None, metavar=("TOP", "BOTTOM"),
                        help=f"{what} on this run of neighbouring copper layers only, "
                             "with vias that join exactly it (e.g. F.Cu In1.Cu: micro "
                             "vias), as route.py's --via-span does. Default: through "
                             "vias (#1842)")
    parser.add_argument("--via-span-type", choices=("micro", "blind", "buried"),
                        default=None,
                        help="The via type written for --via-span (default: from where "
                             "the span sits in the stack)")


def resolve_cli(parser, args, pcb_path: str, argv=None):
    """A step's `--via-span` checked against the board's own stack:
    ``(span layers, type, micro)``, all falsy without a span or for one that
    is the whole stack; ``micro`` is `laser_drilled`. With no `--layers` the
    step works on the span's layers, and a micro span with no via size draws
    the Default class's micro via."""
    import sys
    if not getattr(args, 'via_span', None):
        return None, None, False
    copper = file_copper_layers(pcb_path)
    try:
        layers, kind = resolve_via_span(copper, args.via_span[0],
                                        args.via_span[1], getattr(args, 'via_span_type', None))
    except ValueError as e:
        parser.error(f"--via-span: {e}")
    if kind is None:
        return None, None, False
    given = sys.argv[1:] if argv is None else argv
    if hasattr(args, 'layers') and not any(a in ('--layers', '-l') for a in given):
        args.layers = list(layers)
    micro = laser_drilled(copper, args.via_span, getattr(args, 'via_span_type', None))
    if micro:
        dia, drill = default_micro_via(pcb_path)
        for name, val in (('via_size', dia), ('via_drill', drill)):
            if getattr(args, name, None) is None and val:
                setattr(args, name, val)
                print(f"--{name.replace('_', '-')} not given; using the board Default "
                      f"net-class micro via {val}mm (--via-span).")
    return list(layers), kind, micro


def micro_via_for_span(pcb_data, via_span, via_span_type, pcb_path: str = ''):
    """``(diameter, drill)`` of the Default class's micro via when ``via_span``
    is a laser-drilled micro span on this board (`laser_drilled`), else None
    -- for a front that sizes the via itself (no size asked for) and must
    draw a micro via, not the class's through via."""
    if not laser_drilled(getattr(pcb_data.board_info, 'copper_layers', None),
                         via_span, via_span_type):
        return None
    dia, drill = default_micro_via(pcb_path or getattr(pcb_data, 'source_path', '') or '')
    return (dia, drill) if dia and drill else None


def apply_span(vias, config) -> int:
    """Give every via of ``vias`` (the vias a via-span step laid, objects or
    dicts) the step's layer pair and type. A site of the step that builds its
    via the through-via way is brought in line here: the obstacle map it was
    placed on was the span's. Returns how many were changed."""
    if not getattr(config, 'via_span', None):
        return 0
    pair, kind, changed = via_layer_pair(config), via_kind(config), 0
    for v in vias or ():
        if isinstance(v, dict):
            if list(v.get('layers') or []) != pair or v.get('via_type') != kind:
                v['layers'], v['via_type'] = list(pair), kind
                changed += 1
        elif list(v.layers) != pair or getattr(v, 'via_type', 'through') != kind:
            v.layers, v.via_type = list(pair), kind
            changed += 1
    return changed


#: how far from its pad an escape via may be placed, mm
ESCAPE_RADIUS_MM = 1.5
#: an escape via stands BESIDE its pad, at least this far from the pad's
#: copper, joined by a short track.
ESCAPE_PAD_GAP_MM = 0.05


def escape_pads(pcb_data, config, net_ids, all_swap_vias, all_swap_segments,
                verbose: bool = False) -> dict:
    """Lay an ESCAPE at each surface pad of ``net_ids`` (a list of (name,
    id)) for a via-span step: a via of the span beside the pad
    (`ESCAPE_PAD_GAP_MM`) and the short track that joins them, so the pad has
    a landing on the span's other layers. That landing is what a later step
    on the next sub-stack routes from.

    A pad is escaped when its copper is on one of the span's END layers and
    nowhere else in the span, it is not drilled, and its net has no copper on
    the span's other layers within reach of it already. The site is found by
    `plane_pad_tap.tap_pad_with_escalation` on the board read through
    `SpanView`, each escape seeing the ones laid before it.

    The copper is appended to ``pcb_data`` (every later map sees it) and to
    ``all_swap_vias`` / ``all_swap_segments`` (the writer reads those).

    Returns {'placed', 'declined': [(net, pad ref)], 'served', 'drilled'}."""
    span = list(getattr(config, 'via_span', None) or ())
    out = {'placed': 0, 'declined': [], 'served': 0, 'drilled': 0}
    if not span:
        return out
    from check_drc import pad_copper_layers
    from kicad_parser import Segment, Via
    from plane_pad_tap import tap_pad_with_escalation
    copper = list(pcb_data.board_info.copper_layers)
    ends, inner = {span[0], span[-1]}, set(span)
    pair, kind = via_layer_pair(config), via_kind(config)
    snpc = max(float(getattr(config, 'same_net_pad_clearance', -1.0) or 0.0),
               ESCAPE_PAD_GAP_MM)
    laid_vias, laid_segs = [], []

    def has_landing(nid, pad, pad_layer):
        other = inner - {pad_layer}
        for s in pcb_data.segments:
            if s.net_id == nid and s.layer in other and min(
                    abs(s.start_x - pad.global_x) + abs(s.start_y - pad.global_y),
                    abs(s.end_x - pad.global_x) + abs(s.end_y - pad.global_y)) < ESCAPE_RADIUS_MM:
                return True
        for v in pcb_data.vias:
            if (v.net_id == nid and abs(v.x - pad.global_x) < ESCAPE_RADIUS_MM
                    and abs(v.y - pad.global_y) < ESCAPE_RADIUS_MM):
                from geometry_utils import via_copper_layers
                if other & set(via_copper_layers(v, copper)):
                    return True
        return False

    for name, nid in net_ids:
        for pad in list((getattr(pcb_data, 'pads_by_net', None) or {}).get(nid) or ()):
            if getattr(pad, 'pad_type', '') == 'np_thru_hole':
                continue
            on = set(pad_copper_layers(pad, copper)) & inner
            if (getattr(pad, 'drill', 0) or 0) > 0:
                out['drilled'] += 1          # its barrel already joins the span
                continue
            if len(on) != 1 or not (on & ends):
                continue
            pad_layer = next(iter(on))
            if has_landing(nid, pad, pad_layer):
                out['served'] += 1
                continue
            res = tap_pad_with_escalation(
                pad, pad_layer, nid, SpanView(pcb_data, span), config,
                max_search_radius=ESCAPE_RADIUS_MM,
                via_size=config.via_size, via_drill=config.via_drill,
                same_net_pad_clearance=snpc,
                extra_vias=laid_vias, extra_segments=laid_segs,
                verbose=verbose, fine_for_all=True, disable_reuse=True)
            ref = f"{pad.component_ref}.{pad.pad_number}"
            if not res.success or res.via is None:
                out['declined'].append((name, ref))
                continue
            v = res.via
            via_obj = Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'],
                          layers=list(pair), net_id=nid, via_type=kind)
            pcb_data.vias.append(via_obj)
            all_swap_vias.append(via_obj)
            laid_vias.append(dict(v, net_id=nid))
            for s in res.segments:
                seg_obj = Segment(start_x=s['start'][0], start_y=s['start'][1],
                                  end_x=s['end'][0], end_y=s['end'][1],
                                  width=s['width'], layer=s['layer'], net_id=nid)
                pcb_data.segments.append(seg_obj)
                all_swap_segments.append(seg_obj)
                laid_segs.append(dict(s, net_id=nid))
            out['placed'] += 1
    print(f"Via span escapes (#1842): {out['placed']} {kind} via(s) {pair[0]}-{pair[1]} "
          f"placed at surface pads, {len(out['declined'])} declined, {out['served']} "
          f"pad(s) already had a landing, {out['drilled']} drilled pad(s)")
    for name, ref in out['declined'][:12]:
        print(f"  no escape found for {ref} ({name})")
    if len(out['declined']) > 12:
        print(f"  ... {len(out['declined']) - 12} more")
    return out


#: `held_by` of copper a via-span step holds in place (`hold_outside_copper`)
HELD_OUTSIDE_SPAN = 'via-span: copper outside the span'


def hold_outside_copper(pcb_data, span) -> int:
    """Mark the board's copper that lies wholly or partly OUTSIDE ``span`` as
    held for this step (`held_by`, so `kicad_parser.is_immutable_copper` is
    true of it): tracks on other layers, and vias with copper on a layer the
    span does not have. A via-span step lays copper on the span only, so it
    could not lay such copper again -- an escape's stub and micro via, ripped
    to let another net by, left its own net with no way back to its pad. The
    hold is in memory, for the step; nothing is written to the board.
    Copper already locked or held is left as it is. Returns how many items
    were marked."""
    from geometry_utils import via_copper_layers
    keep = set(span)
    copper = list(pcb_data.board_info.copper_layers)
    n = 0
    for s in pcb_data.segments:
        if (s.layer in copper and s.layer not in keep
                and not getattr(s, 'graphic', False)
                and not getattr(s, 'locked', False) and not getattr(s, 'held_by', '')):
            s.held_by = HELD_OUTSIDE_SPAN
            n += 1
    for v in pcb_data.vias:
        if (set(via_copper_layers(v, copper)) - keep
                and not getattr(v, 'locked', False) and not getattr(v, 'held_by', '')):
            v.held_by = HELD_OUTSIDE_SPAN
            n += 1
    return n
