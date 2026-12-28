"""Copper nearer to the board's edge than Board Setup asks, for a net that has no other way.

A neck of the board narrower than twice its edge distance and a track has room for no track at all. KiCad's stock project
asks 0.5 mm, a fab 0.2 (fab_tiers `board_edge`): the one track of an antenna on a bridge 1 mm wide stayed open for it, where
0.2 mm of track has 0.4 mm on either side. So a net that no order of routing joins as far from the edge as that (`walled_in`)
is asked once more nearer to it, after everything else (net_rescue.rescue_by_the_edge), as every other minimum of Board Setup
may give way under `--escalation fab`: no nearer than the fab makes, never a net that a `.kicad_dru` rule of the board's own
holds at a distance from it (`ruled`), and as far off as such a way is found.

It is the way of ONE net, so it is written down as one: a rule of its own in the `.kicad_dru` (`write_rules`), for that net's
tracks and vias. The project's min_copper_edge_clearance stays as it came, and with it every pour, which KiCad fills by it,
and every other net, in this step and in those after it: they read such a rule net by net (design_rules.EdgeFloors).
"""
import math
import os
import re
from contextlib import contextmanager
from typing import Dict, Optional

#: the kind of its rows in the run's ledger (fab_tiers.note_narrowing)
KIND = 'board_edge'
#: what each rule's name begins with; the net's follows
RULE = 'kicad_routing_tools edge of '
#: the open nets of this run that no nearer distance helps, by name: pads and edges wall a net in, and no lap of a run moves those, so none asks again
FREE = set()


def nameable(net_name) -> bool:
    """Can a rule bind this net alone? One with a quote in its name ends the string it is written in, and KiCad reads * and ? in
    one as any others"""
    return bool(net_name) and not set(net_name) & set('"\'\\*?')


def least(config, pcb_data) -> Optional[float]:
    """The distance from the edge (mm) a gap may be asked at last, or None where the run may not go below the board's: only under
    `--escalation fab` with the project written back, where the fab makes less than the run holds"""
    from fab_tiers import escalation_rungs, get_escalation_policy, project_writeback
    if get_escalation_policy()[0] != 'fab' or not project_writeback():
        return None
    floors = [r['board_edge'] for r in escalation_rungs(len(pcb_data.board_info.copper_layers) or 2) if r.get('board_edge')]
    return min(floors) if floors and min(floors) < config.board_edge_clearance - 1e-9 else None


def ruled(pcb_data, config, nets) -> set:
    """Of these nets, those that a rule of the board's own holds at a distance from the edge, by their tracks or their vias; one it
    cannot tell of (design_rules.PadEdgeRules) is one"""
    from design_rules import PadEdgeRules
    rules, base = PadEdgeRules(pcb_data, getattr(getattr(config, 'rules', None), 'source', None)), config.board_edge_clearance
    held = lambda lo, hi, name: lo != hi or name and not name.startswith(RULE)                     # noqa: E731
    return {n for n in nets if rules.active and (held(*rules.for_copper(n, 'via', base))
                                                 or any(held(*rules.for_copper(n, 'track', base, layer)) for layer in config.layers))}


@contextmanager
def bands_lifted(pcb_data):
    """The bands off the board that hold each net to its own distance, where a rule of an earlier step's has them there: who asks
    here asks at a distance it names itself"""
    from net_keepouts import attach
    kept = getattr(pcb_data, '_net_keepouts', None) or []
    rest = [k for k in kept if not k.get('edge_band')]
    if len(rest) < len(kept):
        attach(pcb_data, rest)
    try:
        yield
    finally:
        if len(rest) < len(kept):
            attach(pcb_data, kept)


def walled_in(pcb_data, config, nets, nearest) -> set:
    """Of these nets, those that no order of routing joins while copper stands as far from the edge as the run holds it, and some
    does `nearest` to it: past what no pass moves (ways_on), so that no net comes near the edge for another's track"""
    from dataclasses import replace
    from mask_openings import lifted
    from ways_on import WaysOn
    if not nets:
        return set()

    def shut(cfg, those):
        with lifted(pcb_data):
            ways = WaysOn(pcb_data, cfg)
            return {ways.net(n) for n in ways.nets if ways.net(n) in those and any(ways.good.last_word(n))}
    now = shut(config, set(nets))
    if not now:
        return now
    with bands_lifted(pcb_data):
        return now - shut(replace(config, board_edge_clearance=nearest), now)


def _rings(pcb_data):
    from check_drc import board_edge_geometry
    return board_edge_geometry(pcb_data.board_info, rect_ring=True)[0]


def in_reach(pcb_data, box, reach) -> bool:
    """Does the board's edge pass within `reach` of the box (x0, y0, x1, y1)? Where it does not, no search in the box is walled
    by it"""
    x0, y0, x1, y1 = box[0] - reach, box[1] - reach, box[2] + reach, box[3] + reach
    for ring in _rings(pcb_data):
        for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
            if max(ax, bx) >= x0 and min(ax, bx) <= x1 and max(ay, by) >= y0 and min(ay, by) <= y1:
                return True
    return False


def nearest_place(pcb_data, segments, vias):
    """(how far this copper stands from the board's edge (mm, to the micron below), x, y, layer) at its nearest; None for none"""
    from check_drc import _point_to_rings_distance, _segment_to_rings_distance
    rings, best = _rings(pcb_data), None
    for o, a, b, half, layer in ([(s, (s.start_x, s.start_y), (s.end_x, s.end_y), s.width / 2.0, s.layer) for s in segments]
                                 + [(v, (v.x, v.y), (v.x, v.y), v.size / 2.0, 'a via') for v in vias]):
        far = _segment_to_rings_distance(*a, *b, rings) - half
        if best is None or far < best[0]:
            best = far, a, b, layer
    if best is None:
        return None
    far, a, b, layer = best
    x, y = min(((a[0] + (b[0] - a[0]) * k / 20.0, a[1] + (b[1] - a[1]) * k / 20.0) for k in range(21)),
               key=lambda p: _point_to_rings_distance(*p, rings))
    return math.floor(far * 1000 + 1e-6) / 1000, x, y, layer


def note(pcb_data, net_id, asked, segments, vias) -> None:
    """Book a net's copper in the run's ledger where it stands nearer to the edge than `asked`, with the place and the rule the
    writeback keeps for it"""
    from fab_tiers import annotate_narrowing, note_narrowing
    at = nearest_place(pcb_data, segments, vias)
    if at is None or at[0] >= asked - 1e-3:
        return
    name = getattr(pcb_data.nets.get(net_id), 'name', None)
    note_narrowing(net_id, KIND, asked, at[0], f'net rescue at ({at[1]:.2f}, {at[2]:.2f}), {at[3]}', net_name=name)
    annotate_narrowing(rule=RULE + str(name))


def laid() -> Dict[str, float]:
    """{net name: the least distance from the edge (mm) this run laid it at}, for the nets that came nearer than the board asks"""
    from fab_tiers import escalation_summary
    out = {}
    for r in escalation_summary()['narrowed']:
        if r['kind'] == KIND and r['net_name']:
            out[r['net_name']] = min(r['delivered'], out.get(r['net_name'], r['delivered']))
    return out


def rules_in(text) -> Dict[str, float]:
    """{net name: mm} of the rules of this module in the text of a `.kicad_dru`"""
    from fix_kicad_drc_settings import _rule_block
    out = {}
    for name in re.findall(r'\(rule\s+"' + re.escape(RULE) + r'([^"]*)"', text):
        a, b = _rule_block(text, RULE + name)
        mm = re.search(r'\(constraint\s+edge_clearance\s+\(min\s+([0-9.]+)\s*mm\s*\)', text[a:b])
        if mm:
            out[name] = float(mm.group(1))
    return out


def rules_beside(pcb_path) -> Dict[str, float]:
    """`rules_in` the rules file of a board; {} where it has none"""
    try:
        with open(os.path.splitext(pcb_path)[0] + '.kicad_dru', encoding='utf-8') as f:
            return rules_in(f.read())
    except (OSError, TypeError):
        return {}


def _put(pcb_path, name, mm) -> None:
    """The rule of the net `name` at `mm`, or none for None"""
    from fix_kicad_drc_settings import put_rule
    put_rule(pcb_path, RULE + name, None if mm is None else
             f"(condition \"A.NetName == '{name}' && (A.Type == 'Track' || A.Type == 'Via')\")", {'edge_clearance': mm})


def carry_rules(src, dst) -> list:
    """The rules of this module beside the board `src` into the file beside `dst`, for the plugin, which takes a finished run's
    result over: [(net name, mm or None)] of those that changed"""
    there, here = rules_beside(src), rules_beside(dst)
    if not dst:
        return []
    moved = [(n, there.get(n)) for n in sorted({*there, *here}) if there.get(n) != here.get(n)]
    for n, mm in moved:
        _put(dst, n, mm)
    return moved


def write_rules(pcb, pcb_path, board_edge, verbose=True) -> Dict[str, Optional[float]]:
    """BRING THE RULES OF THIS MODULE in the `.kicad_dru` beside the board in step with the board as this step leaves it (`pcb`: the
    parsed output, or the plugin's with the step's copper): one for each net this run laid nearer to the edge than `board_edge`,
    the project's own minimum, at what all its tracks and vias keep now, though no nearer than a run laid it (what the board came
    with nearer than that is KiCad's to name); and none any more for a net that keeps `board_edge`. The board's own rules are left
    as they are. -> {net name: mm, or None where its rule was taken out}, of the rules that changed. The ONE writer of both
    fronts"""
    have, want, changed = rules_beside(pcb_path), laid(), {}
    ids = {n.name: i for i, n in pcb.nets.items()}
    for name in sorted({*have, *want}):
        mm = min(v for v in (have.get(name), want.get(name)) if v is not None)
        net = ids.get(name)
        at = nearest_place(pcb, [s for s in pcb.segments if s.net_id == net and not s.graphic], [v for v in pcb.vias if v.net_id == net])
        mm = None if at is None or at[0] >= board_edge - 1e-3 else max(mm, at[0])
        if mm == have.get(name):
            continue
        _put(pcb_path, name, mm)
        changed[name] = mm
        if verbose:
            print(f"  Edge rule: {name} keeps the {board_edge:g} mm the board asks from its edge again; its rule is taken out" if mm is None else
                  f"  Edge rule: {name} has no way as far from the board's edge as the {board_edge:g} mm it asks and stands {at[0]:g} mm from it at "
                  f"({at[1]:.2f}, {at[2]:.2f}), {at[3]}: '{RULE + name}' in {os.path.basename(os.path.splitext(pcb_path)[0])}.kicad_dru "
                  f"holds its tracks and vias to {mm:g} mm, all else keeps the {board_edge:g}")
    return changed
