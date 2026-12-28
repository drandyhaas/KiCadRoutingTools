"""What a differential pair is built at, and what it is routed on (#435, #1936).

A call of the pair step has one width and one gap. A pair may have its own,
its net class's (#435), and a width and a gap for each layer, where the class
names a KiCad 10 tuning profile or a `.kicad_dru` rule sizes it by layer
(#1936). `PairGeometry` holds that, `layer_geometry` reads it off the board's
rules, `pair_config` gives the call's settings as that pair's, and
`pair_frame` hands any pass of the run the settings and the maps the pair is
routed on, so that a pair taken up again comes back at the geometry it was
first built at.
"""
from dataclasses import replace
from typing import Callable, Dict, List, NamedTuple, Optional, Sequence, Tuple


class PairGeometry(NamedTuple):
    #: mm, the members' width and the gap between them; of a pair with layers
    #: of its own those of the layer its pads are on, which set the setback
    #: and the turns of its ends
    width: float
    gap: float
    #: (layer, width, gap) of every layer, where the pair has its own there
    layers: Tuple[Tuple[str, float, float], ...] = ()

    def widest(self) -> Tuple[float, float]:
        """(width, gap), each the widest on any layer: what the pair's copper
        is measured with, whatever layer it lies on."""
        return (max([self.width] + [w for _l, w, _g in self.layers]),
                max([self.gap] + [g for _l, _w, g in self.layers]))


    def at_least(self, width: float, gap: float) -> 'PairGeometry':
        """This geometry with no width under `width` and no gap under `gap`."""
        if self.width >= width and self.gap >= gap and all(
                w >= width and g >= gap for _l, w, g in self.layers):
            return self
        return PairGeometry(max(self.width, width), max(self.gap, gap),
                            tuple((l, max(w, width), max(g, gap)) for l, w, g in self.layers))


def pair_fields(geom: PairGeometry) -> dict:
    """The settings of a pair of this geometry, by name. The legs off the
    coupled run of a pair with layers of its own are drawn at their layer's
    width; every other pair's at the call's (`diff_pair_routing._leg_width`)."""
    out = dict(track_width=geom.width, diff_pair_gap=geom.gap)
    if geom.layers:
        out.update(layer_widths={l: w for l, w, _g in geom.layers},
                   pair_layer_gaps={l: g for l, _w, g in geom.layers},
                   legs_at_layer_width=True)
    return out


def pair_config(config, geom: Optional[PairGeometry]):
    """The settings of a call, `config`, as those of a pair of geometry `geom`
    (None: the call's own). Where its tracks are not the call's width they
    name the call's (`run_config`): the maps the whole run shares are stamped
    for that width, whoever's copper goes onto them."""
    if geom is None:
        return config
    fields = pair_fields(geom)
    if geom.layers or abs(geom.width - config.track_width) > 1e-9:
        fields['run_config'] = config.run_config or config
    return replace(config, **fields)


class PairFrame(NamedTuple):
    config: object            # the pair's settings
    centreline_map: object    # the base map its centreline is searched on
    extra_clearance: object   # what that map holds beyond a track's own
    base_map: object          # the base map its legs are searched on


def pair_frame(state, pair, again: bool = False) -> PairFrame:
    """What `pair` is routed on in this run: its own geometry's settings and
    maps (`RoutingState.pair_diff_geom`), the call's where it has none.
    `again`: the pair was ripped and is taken up again; its settings then hold
    what the run keeps on its own beside their fields, above all the history
    of contested ground (#590)."""
    geom = (getattr(state, 'pair_diff_geom', None) or {}).get(pair.p_net_id)
    if geom is None:
        return PairFrame(state.config, state.diff_pair_base_obstacles,
                         state.diff_pair_extra_clearance, state.base_obstacles)
    from diff_pair_routing import centreline_extra_clearance
    config = pair_config(state.config, geom)
    for name, value in vars(state.config).items() if again else ():
        if name not in vars(config):
            setattr(config, name, value)
    own = (getattr(state, 'diff_pair_base_obstacles_by_geom', None) or {}).get(geom)
    legs = (getattr(state, 'pair_base_obstacles_by_geom', None) or {}).get(geom)
    return PairFrame(config, state.diff_pair_base_obstacles if own is None else own,
                     centreline_extra_clearance(config),
                     state.base_obstacles if legs is None else legs)


def layer_geometry(rules, name: str, pair, layers: Sequence[str], routable: Sequence[str],
                   ends: Sequence[str], width: float, width_from_class: bool,
                   gap_on: Callable[[str, Optional[float]], float]
                   ) -> Tuple[Optional[PairGeometry], Optional[str]]:
    """(the geometry of a pair the board sizes layer by layer, the name of the
    tuning profile that does or None for a rule); (None, None) for a pair with
    one width and one gap on every layer it may use.

    `rules`: the board's `DesignRules`. On a layer the tuning profile of both
    nets' class gives the pair a width and a gap, those (`profile_geometry`),
    as KiCad ranks them: a custom rule over them, the board's minimums under
    them (`draw_size`). On another layer the width the class or a rule draws
    there, or the call's explicit `width` inside the rule's window. `gap_on(layer,
    the profile's gap or None)` gives the gap the pair can be built at there.
    `ends`: the layers its pads and stubs are on."""
    ids = (pair.p_net_id, pair.n_net_id)
    own, sized, profile = {}, False, None
    if width_from_class:
        plain = max(rules.draw_size('track_width', n, default=width, diff_pair=name) for n in ids)
    else:
        plain = width
    for layer in layers:
        of = [rules.profile_geometry(rules.item_for_net(n, 'track', layer, diff_pair=name), layer)
              for n in ids]
        asked = None
        if of[0][2] and of[0] == of[1]:
            profile = of[0][0]
            asked = rules.draw_size('diff_pair_gap', ids[0], layer, diff_pair=name)
        if asked or width_from_class:
            w = max(rules.draw_size('track_width', n, layer, default=width, diff_pair=name)
                    for n in ids)
        else:
            w = max(rules.clamp_track_width(n, layer, width, diff_pair=name) for n in ids)
        own[layer] = (round(w, 6), round(gap_on(layer, asked), 6))
        if layer in routable and (asked or abs(w - plain) > 1e-9):
            sized = True
    if not sized and len({own[l][1] for l in layers if l in routable}) < 2:
        return None, None
    at = [own[l] for l in ends if l in own and l in routable] or [own[l] for l in routable]
    return PairGeometry(*max(at, key=sum), tuple((l, *own[l]) for l in layers)), profile


def end_layers(pcb_data, pairs, routable: Sequence[str]) -> Dict[int, set]:
    """{P net id: the layers of `routable` that a pad or a stub of the pair is
    on} for each of `pairs`."""
    from net_queries import expand_pad_layers
    of = {n: p.p_net_id for p in pairs for n in (p.p_net_id, p.n_net_id)}
    out = {p: set() for p in of.values()}
    for nid, p in of.items():
        for pad in pcb_data.pads_by_net.get(nid, []):
            out[p].update(expand_pad_layers(list(getattr(pad, 'layers', None) or []), routable))
    for s in pcb_data.segments:
        if s.net_id in of:
            out[of[s.net_id]].add(s.layer)
    return {p: {l for l in ls if l in routable} for p, ls in out.items()}


def geometry_lines(rules, built: Dict[str, Tuple[object, PairGeometry, Optional[str]]],
                   routable: Sequence[str]) -> List[str]:
    """What the pair step says of the pairs it builds layer by layer, `built`
    ({pair name: (the pair, its geometry, its tuning profile's name)}): each
    geometry with its pairs, then every layer of a profile that is drawn at
    another width or gap than the project stores, and why."""
    out, by = [], {}
    for name, (_pair, geom, profile) in sorted(built.items()):
        by.setdefault((profile or '', geom.layers), []).append(name)
    for (profile, own), names in sorted(by.items()):
        out.append((f"Tuning-profile pair geometry: {len(names)} pair(s) of profile '{profile}'"
                    if profile else f"Design-rule layer widths of {len(names)} pair(s)")
                   + f" ({', '.join(names[:6])}{', ...' if len(names) > 6 else ''}): "
                   + ', '.join(f"{l}={w:g}mm/gap {g:g}mm" for l, w, g in own if l in routable))
        if not profile:
            continue
        said = []
        for name in names:
            pair, _geom, _profile = built[name]
            for l, _w, g in own:
                if l not in routable:
                    continue
                rows = [rules.profile_departure(k, pair.p_net_id, l, diff_pair=name)
                        for k in ('track_width', 'diff_pair_gap')]
                if rules.profile_geometry(rules.item_for_net(
                        pair.p_net_id, 'track', l, diff_pair=name), l)[2]:
                    want = rules.draw_size('diff_pair_gap', pair.p_net_id, l, diff_pair=name)
                    if g > want + 1e-6:
                        rows.append(f"gap {want:g} mm is below the clearance KiCad grades P "
                                    f"against N at, built at {g:g} mm"
                                    + ('' if rules.walks_clearance_rules() else
                                       " (it takes a profile's gap for that clearance where "
                                       "the net class's own pair gap is below its clearance)"))
                said += [f"  profile '{profile}' {l}: {r}" for r in rows if r]
        out += list(dict.fromkeys(said))
    return out
