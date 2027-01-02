#!/usr/bin/env python3
"""route_bus.py -- the bus step: an array pair's bus routed on the board as it is.

    python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb [--bus SRC:DEST ...] [--k K] [--inproc] [--pack]
                         [--clearance C] [--clearance-ceiling C] [--track-width W] [--fanout-track-width W]
                         [--via-size D] [--via-drill D] [--hole-to-hole-clearance H] [--json-out FILE]
                         [--escalation fab|board|off]
    python3 route_bus.py BOARD.kicad_pcb --find [--json-out FOUND.json] [sizes]
    python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb --src SRC --dest DEST [...]     (that one bus, as --bus SRC:DEST)

Needs OR-Tools (python3 -m pip install -r requirements.txt). What it is for and how to use it: docs/bus-routing.md.

THE BUSES (route_buses): those bus_plan finds at the chain's sizes, or those --bus names. A bus is the nets between a
ball array (is_array) and another part that the whole route admits -- another ball array sharing MIN_BUS_NETS nets or
more, a ROW PART no track passes between the pads of (row_gap), or a ROW OF SMALL PARTS on one line (small_rows), each
a bus of its own; and where several ball arrays stand on the same lines (shared_lines: two memories on one controller),
the way from the one chip on to the next (chip_hops). (--bus SRC:U4+U3 makes one bus to several parts, taken as one
destination: whole_frame.Group.) --find prints the buses, in order, and the parts left
to the router, each with why, then whether the full-route ways run the step where nobody asks for it (routing_defaults.BUS_STEP:
they do not), then the --bus line that names them, and stops. EACH SOURCE'S BUSES ARE ONE GROUP
(negotiated_buses.route_grouped): each bus read by itself (its capture), every bus's ends found by one search with
the arrays' fanout (group_ends.py), and every bus routed on that field at the same time, their solves coupled; the
groups in turn, each on the board the one before handed on. The lanes run on every copper layer (all_layers). A group
that leaves the board short of clean is routed again a rung down the fab ladder (--escalation, route.py's flag and
default: _escalated, escalation_ladder) -- the buses that left nets open alone, where the others are clean, their
copper kept -- and OUT's project floor is lowered to the copper it ships (shipped_rules).
BEFORE THE FIRST GROUP the differential pairs of these arrays that no bus has are led out of them side by side, for the
chain's pair step to go on from, and the buses are laid round them (served_pairs.led_first); one that did not get out so
gets its tooth after the last (served_pairs.lay_teeth).

route_bus() takes a board as the chain hands it on and writes it back with the bus laid, in the board's own frame,
at the chain's sizes (resolve_rules: the routing CLIs' flags, an omitted one resolved as route.py resolves it):

1. The bus: every net between SRC and DEST the ladder admits (make_bench.pair_nets) -- and every one OTHER PADS
   alone keep out (pulled_nets: a pull, a termination, a test point, another part's pin; no rail), laid as a lane,
   its stub pads off its net for the step and back on it in OUT, the stub the rest of the chain's to connect.
   A net SEVERAL BUSES OFF THE SOURCE would lay -- a pad on each one's part -- is one bus's lane (lane_owners: the
   bus nearest to all that arrives together) and no net of the others; its pad on their parts is a stub of
   that lane, the rest of the chain's to connect as every stub is -- or the ball its line goes on to by a bus from
   chip to chip, whose lane it is as well (line_buses).
   Refused: a pair leg whose partner is refused or is no lane between the arrays (half_pairs: a pair is laid whole or
   not at all). A pair through a termination part between the arrays is laid as every termination is (waypoint_pairs). The
   bus's copper, if any, is stripped: the step lays both ends of every lane. The whole route names a net by its name's
   last path part, or in full where another net's name ends in that part too (coherent_nets.net_keys).
2. Its ends are the group's: on the group's field (GROUP_ENDS) the bus's copper is its teeth and its berths, nothing is
   stripped, nothing fanned out and no end chosen again; the ladder is the group's order of its nets.
3. The board is turned into the flow frame (flow_frame.py): the quarter turn that points the pair's source-to-
   destination direction along +x, about a point on the 0.1 mm lattice, so the turn is exact both ways.
4. The whole route (whole_route.chain) on the ladder's first K nets, the whole ladder by default.
5. The routed board -- the whole route's, which never ends with nothing while it had a plan to lay -- is
   turned back into the board's own frame. A bus net the run did not route, or left open, leaves as it came: none
   of the step's copper, its own put back.
6. It is graded there: the nets handed on connected (check_connected) and in no violation; a net that fails goes back
   as it came, and a violation more on the board on no bus net is named (check_drc, each board at its own project's floor; the rows of the board's .kicad_dru
   length and skew rules are named, not counted -- the bus is laid untuned, #1363). The arrays' other balls the step
   WALLED IN -- reachable on the board as it came, and from nowhere past the locked lanes at the finest
   a later step draws -- are named on the board the group's buses make together (board_grade: walled_grade), not on each
   bus's own; each such net ships open.
7. Handed on only clean: OUT is the routed board, its routed nets protected in its project (#521: route.py's rip
   candidacy and the plane finalize leave them alone, as do the nets the board came with protected -- an earlier
   bus's), the open ones left to the chain's A* -- else OUT is the board as it came, and A* routes the whole bus.
   Either way the summary (--json-out, default <OUT>.bus/summary.json) names the nets routed and refused, and why.

A board with inner copper layers is taken as it is: the lanes run on the ROUTING LAYERS (route_layers:
ROUTE_LAYERS, every copper layer of the board unless the environment names them), and every via is a through via. A routing layer
that carries a POUR (a plane: zynq's In1 GND and In2 VCC_1V8) is crossed by the lanes: the pour's nets are graded on
the board as it came and as routed, each refilled (kicad_exact_fill), and a split the bus made is named. The caches are off. Everything the step writes goes in OUT's work directory,
<OUT stem>.bus/, beside OUT; once every bus is routed its logs, events and summaries stay and the rest goes (tidy; --keep-work keeps it).

PROGRESS (bus_events.py): the step appends one JSON event a line to <OUT stem>.bus/events.jsonl (or to the file the
BUS_EVENTS setting names) as it goes -- the buses found, each capture, the search of the group's ends as it runs,
each bus's ends handed on, solve, coupled solve, loop and lay, each bus's grade, the step's end -- written by every process of
the step, so a reader (the GUI's Bus tab) follows it while it runs. --find --json-out writes the buses found as JSON.

Exits 0 whenever it writes OUT (#1738) -- the bus handed on routed, or OUT the board as it came (a bus of them left
as it came, or none found): either way the chain carries on from OUT, and the summary and the console name the nets
routed and refused, and why. Exits 2 on a usage error (a part the board does not have, a bus spec the step cannot
run), and non-zero whenever it wrote no OUT. The summary's `exit` keeps the step's own status: 0 routed, 1 handed
on as it came, 2 refused.
"""

KRT_TOOL = {'scope': [], 'kind': 'actor'}   # #937: a research tool (awx), catalogued, shown at no door
import argparse
import collections
import contextlib
import copy
import dataclasses
import functools
import io
import json
import math
import os
import re
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
if __name__ == '__main__':
    # (the step's processes never load KiCad's pcbnew, which OR-Tools cannot share a process with:
    # swig_compat.keep_pcbnew_out, before anything here can import it)
    import swig_compat  # noqa: E402
    swig_compat.keep_pcbnew_out()
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from coherent_nets import block_net_name  # noqa: E402
import bus_events  # noqa: E402
import rules_said  # noqa: E402
from lattice_capture import file_name  # noqa: E402

# the caches are a harness's (awx-caches-off-by-default): the step runs every stage without them
STEP_SETTINGS = {'TAUT_MEMO': '0', 'STAGE_CACHE': '0'}

# the sizes route_bus takes, as the routing CLIs spell them (route.py's, and the escapes' own track)
SIZE_ARGS = ('clearance', 'clearance_ceiling', 'track_width', 'fanout_track_width', 'via_size', 'via_drill',
             'hole_to_hole_clearance', 'board_edge_clearance')

# the step's --escalation and its --clearance-ceiling, settings every bus's process reads (route_buses runs a group's
# buses each in its own)
ESCALATION_SETTING, CEILING_SETTING = 'BUS_ESCALATION', 'BUS_CLEARANCE_CEILING'
# ...and the grids the chain's route step will route the board on, 'FIRST LATER' (chain_grids), which the step reads off the board itself
GRIDS_SETTING = 'BUS_ROUTE_GRIDS'


def keeps_board_rules(policy=None):
    """Does the step keep the board's own rules (fab_tiers.own_rules_asked, route.py's reading of the two flags)?"""
    import awx_settings
    import fab_tiers as ft
    return ft.own_rules_asked(policy or awx_settings.get(ESCALATION_SETTING), awx_settings.get(CEILING_SETTING))


def install_escalation(board, run_rules, policy=None):
    """THE STEP'S ESCALATION POLICY -- POLICY, else --escalation (ESCALATION_SETTING), else routing_defaults.ESCALATION
    -- installed in this process as route.py installs its own (fab_tiers.set_policy_from_args): the board's own
    declared floors read off its project, capped at the run's sizes as the request. Returns the policy's name"""
    import types
    import awx_settings
    import fab_tiers as ft
    policy = policy or awx_settings.get(ESCALATION_SETTING) or ft.DEFAULT_ESCALATION
    with contextlib.redirect_stdout(io.StringIO()):
        ft.set_policy_from_args(types.SimpleNamespace(
            escalation=policy, clearance=run_rules.clearance, clearance_ceiling=awx_settings.get(CEILING_SETTING),
            track_width=run_rules.track, via_size=run_rules.via_size, via_drill=run_rules.via_drill,
            hole_to_hole_clearance=run_rules.hole_to_hole, board_edge_clearance=run_rules.edge_clearance), board)
    return policy


def escalation_ladder(run_rules, board):
    """THE BUS'S RUNGS BELOW ITS SIZES: the fab escalation route.py walks for a net that would ship open
    (net_rescue._size_escalation_ladder), for a bus's open lanes or the whole bus. Two or three rungs on which the
    lanes' track, the escapes' track and the via step down TOGETHER from the run's sizes to the installed policy's
    floor -- the fab ladder's last rung under --escalation fab, the board's own declared floors under board, no rung
    under off (fab_tiers.escalation_rungs). The clearance is never reduced: it is the DRC floor's. Nor does a rung's
    track go below the rules' `track_floor` -- the track-width minimum the board's rules file sets the bus
    (region_sizes) -- nor its via below the rules' via minimums (`via_floor`, `drill_floor`, `ring_floor`: every rung
    raised to them, rules.rung_floors); with none, the rungs as they are. [Rules], the narrowest last"""
    import dataclasses
    import fab_tiers as ft
    import rules as _rules
    ladder = ft.escalation_rungs(ft.count_copper_layers_in_file(board),
                                 extra_floors=_rules.rung_floors(run_rules) or None)
    if not ladder:
        return []
    w_floor = min(f['track_width'] for f in ladder)
    held = ()
    if run_rules.track_floor > w_floor:
        w_floor = run_rules.track_floor
        held = (f'no track below {w_floor:g}, the track_width minimum the board\'s rules set the bus',)
    track_held = bool(held)
    if _rules.rung_floors(run_rules):
        held += (f'no via below {run_rules.via_floor:g}/{run_rules.drill_floor:g}, the via minimums the board\'s '
                 f'rules set the bus',)
    w0, f0 = run_rules.track, run_rules.fan_track
    vias = [(f['via_diameter'], min(f['via_drill'], run_rules.via_drill)) for f in ladder
            if f['via_diameter'] < run_rules.via_size - 1e-9]
    travel = max(w0, f0) - w_floor > 1e-9
    if not travel and not vias:
        return []
    m = len(vias)
    n = 3 if (travel and m) else (2 if travel else m)
    out, seen = [], set()
    for k in range(1, n + 1):
        w = round(w0 + (w_floor - w0) * k / n, 4) if w0 > w_floor else w0
        fw = round(f0 + (w_floor - f0) * k / n, 4) if f0 > w_floor else f0
        if track_held:
            # (...the rounding never under the rules' minimum)
            w, fw = max(w, min(w0, w_floor)), max(fw, min(f0, w_floor))
        v, dr = vias[min(m - 1, (k * m - 1) // n)] if m else (run_rules.via_size, run_rules.via_drill)
        if (w, fw, v, dr) in seen:
            continue
        seen.add((w, fw, v, dr))
        # (a via past the standard tier's floor -- the advanced tier's, more costly to fab, or under board the board's
        # own declared minimum -- said when the rung is tried, rung_line)
        past = ('past the standard fab floor: ' + ('the board\'s own declared minimums'
                                                   if ft.escalation_target() == 'board_floors'
                                                   else 'the advanced tier\'s, more costly to fab'),) \
            if m and ft.ladder_escalates(ladder, v, dr) else ()
        # (the rung's pitches its own sizes', as the run's are its own: rules.pitches)
        lp, ep_ = _rules.pitches(w, run_rules.clearance)
        out.append(dataclasses.replace(run_rules, track=w, fan_track=fw, via_size=v, via_drill=dr, lane_pitch=lp,
                                       exit_pitch=ep_, run_track=run_rules.run_track or w0, source=f'the fab escalation, rung {len(out) + 1}',
                                       notes=past + held))
    return out


def rung_line(r):
    """a rung's sizes, as the log says them"""
    return (f'track {r.track:g}, escapes {r.fan_track:g}, via {r.via_size:g}/{r.via_drill:g}, the lanes\' pitch '
            f'{r.lane_pitch:g} (clearance {r.clearance:g})' + ''.join(f' -- {n}' for n in r.notes))


def own_project(out, board):
    """OUT's project made BOARD's as it came, its rules and its net classes, with the records the step's tools keep in
    it (tool_records: the nets protected)"""
    import tool_records
    from fix_kicad_drc_settings import find_project
    src, dst = find_project(board), find_project(out)
    if not os.path.isfile(src):
        return
    with open(src, encoding='utf-8') as f:
        proj = json.load(f)
    records = tool_records.effective_namespace(out)
    if records:
        proj[tool_records.NAMESPACE] = records
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=2)


def shipped_rules(out, board, names, run_rules, log=print):
    """THE FLOOR THE BUS SHIPS, as route.py ships its own: OUT's project stamped at the run's sizes and lowered to the
    copper OUT carries (fix_project_for_output, which reads the board's own minima) -- so KiCad grades an escalated
    lane at the width it was laid --, or, where the step keeps the board's own rules, BOARD's project as it came
    (own_project: the stages between stamped theirs); and the design rules' ledger (fab_tiers.note_narrowing) of what
    the step LAID: of
    every track and via of OUT that BOARD, the board it came in with, does not have, ON WHATEVER NET -- a bus's
    (`names`, full or the whole route's), a ball's or a pad's of another net the field fanned out beside them, a supply
    load's tie, a pad joined where it stood --, each net whose smallest stands below what the run asked: a track below
    the escapes' width or, on a bus's net, one between it and the lanes'; a via, or its drill, below the run's. The
    buses' nets alone were asked: on 18 of 25 boards the line said nothing, or less than it had to, of 397 finer vias,
    all of them on other nets. The ledger's summary, its one line said (fab_tiers.escalation_report_line)"""
    import fab_tiers as ft
    from fix_kicad_drc_settings import fix_project_for_output
    from improvement_gate import copper_item_key
    with contextlib.redirect_stdout(io.StringIO()):
        if ft.keeps_board_rules():
            own_project(out, board)
        else:
            fix_project_for_output(out, board, clearance=run_rules.clearance, track_width=run_rules.fan_track,
                                   via_diameter=run_rules.via_size, via_drill=run_rules.via_drill, verbose=False)
    from coherent_nets import namer
    pcb, was = parse_kicad_pcb_quiet(out), parse_kicad_pcb_quiet(board)
    sn = namer(pcb)
    lanes = {n.name for n in pcb.nets.values() if n.name and (n.name in set(names) or sn(n.name) in set(names))}
    of = lambda b_, o: b_.nets[o.net_id].name if o.net_id in b_.nets else None       # noqa: E731
    came = collections.Counter((of(was, o), copper_item_key(o)) for o in was.segments + was.vias)
    tracks, vias = collections.defaultdict(list), collections.defaultdict(list)
    for laid, items in ((tracks, pcb.segments), (vias, pcb.vias)):
        for o in items:
            key = (of(pcb, o), copper_item_key(o))
            if key[0] and not came[key]:
                laid[o.net_id].append(o)
            came[key] -= came[key] > 0
    eps = 1e-6
    ft.reset_ledger()
    for nid in sorted(set(tracks) | set(vias)):
        name, ws = pcb.nets[nid].name, [s.width for s in tracks[nid]]
        lane = name in lanes
        for kind, asked, got in (
                ('track_width', run_rules.fan_track, ws),
                ('track_width', run_rules.track, [w for w in ws if lane and w > run_rules.fan_track + eps]),
                ('via_diameter', run_rules.via_size, [v.size for v in vias[nid]]),
                ('hole_size', run_rules.via_drill, [v.drill for v in vias[nid]])):
            less = [x_ for x_ in got if x_ < asked - eps]
            if less:
                ft.note_narrowing(nid, kind, asked, min(less), 'bus step', count=len(less), net_name=name)
    line = ft.escalation_report_line()
    if line:
        log(f'  {line}')
    return ft.escalation_summary()


@contextlib.contextmanager
def insides():
    """The block's stages -- a cap pass, a fanout, a route.py, a bus's own process -- are the step's insides, no steps
    of their own. They record nothing in the board's redo manifest (#132): a replay runs them by running the step,
    which records itself (main), and a self-recording tool among them added its own line beside the step's. And none
    of them ends on a rule of the board it does not hold (KICAD_RULES_STRICT=1, #2291): the step names what it cannot
    hold itself and is refused by that (refuse_unheld), where a stage that refused left its lanes unlaid, and the step
    went on with every net open. Every setting but those two given"""
    import awx_settings
    given = {k: v for k, v in awx_settings.environ().items() if k not in ('REDO_MANIFEST', 'KICAD_RULES_STRICT')}
    with rules_said.spoken_for(), awx_settings.given(given):
        yield


def step_policy(run_rules=None, settings=None):
    """The settings the step's awx modules are imported and run under: the chain's stage policy (whole_route.stage_env
    -- the braid's paging), the caches off, and the run's rules when given. A module reads its policy when it is FIRST
    imported in a process (awx_settings), and the chain's in-process stages run on the modules the step imported
    before them -- so the step imports them under this policy, never under the shell's environment.
    `settings`: the step's own, over the environment (route_buses: a bus's ROUTE_LAYERS, a shared array's)"""
    import awx_settings
    import whole_route as wr
    env = awx_settings.environ()
    env.update(settings or {})
    env.update(STEP_SETTINGS)
    wr.stage_env(env)
    if run_rules is not None:
        import rules as _rules
        env[_rules.SETTING] = _rules.as_setting(run_rules)
    return awx_settings.given(env)


def hole_ring(board, clearance):
    """THE RING A VIA NEEDS where the step keeps the board's own rules: every lane, via and pad keeps the one `clearance`
    from a via's copper, and KiCad measures Board Setup's copper-to-hole distance from its hole, so the ring makes up what
    the clearance lacks of it (fab_tiers.hole_ring_of). 0 where the project ignores that check"""
    import fab_tiers as ft
    return ft.hole_ring_of(clearance, pcb_file=board)


def resolve_rules(board, clearance=None, clearance_ceiling=None, track_width=None, fanout_track_width=None,
                  via_size=None, via_drill=None, hole_to_hole_clearance=None, board_edge_clearance=None, log=print):
    """The run's rules: the chain's sizes, resolved as route.py resolves its own, through Rules.from_router_config
    (rules.py's one seam; rules.py itself never reads a board).

    A size given is taken. One omitted is the board's Default net class's, else routing_defaults'. The clearance is
    capped at `clearance_ceiling` (min of the two, route.py's reading). The hole-to-hole and edge floors are the
    board's own when not given (list_nets.resolve_cli_floor). Every size is pinned up to the fab floor for the
    board's copper layer count, and in a step that keeps the board's own rules to them (fab_tiers.enforce_fab_floors).
    The escapes' track is `fanout_track_width`, else the lanes' -- the chain lays its fanout narrower than its routes,
    and a router config has one track."""
    import dataclasses
    import types
    import awx_settings
    import routing_defaults as defaults
    import rules as _rules
    from list_nets import board_default_netclass_param, resolve_cli_floor
    from fab_tiers import enforce_fab_floors, count_copper_layers_in_file, own_rule_floor, policy_floors_from_args
    got = {}
    for name, key, given, fallback in (('track_width', 'track_width', track_width, defaults.TRACK_WIDTH),
                                       ('via_size', 'via_diameter', via_size, defaults.VIA_SIZE),
                                       ('via_drill', 'via_drill', via_drill, defaults.VIA_DRILL),
                                       ('clearance', 'clearance', clearance, defaults.CLEARANCE)):
        if given is None:
            v = board_default_netclass_param(board, key)
            given = v if v is not None else fallback
            log(f'  --{name.replace("_", "-")} not given: {given} mm, '
                f'{"the board Default net class" if v is not None else "the fallback"}')
        got[name] = float(given)
    if clearance_ceiling is not None and clearance_ceiling < got['clearance']:
        log(f'  --clearance-ceiling {clearance_ceiling}: the clearance {got["clearance"]} capped at it')
        got['clearance'] = float(clearance_ceiling)
    got['hole_to_hole_clearance'] = resolve_cli_floor(board, 'hole_to_hole', hole_to_hole_clearance,
                                                      defaults.HOLE_TO_HOLE_CLEARANCE, '--hole-to-hole-clearance')
    got['board_edge_clearance'] = resolve_cli_floor(board, 'board_edge_clearance', board_edge_clearance,
                                                    defaults.BOARD_EDGE_CLEARANCE, '--board-edge-clearance')
    n_cu = count_copper_layers_in_file(board)
    own = policy_floors_from_args(types.SimpleNamespace(escalation='board'), board, announce=False) \
        if clearance_ceiling is None and keeps_board_rules() else None
    got.update(enforce_fab_floors(n_cu, own=own, **got))
    fan = float(fanout_track_width) if fanout_track_width is not None else got['track_width']
    fan = enforce_fab_floors(n_cu, own=own, track_width=fan).get('track_width', fan)
    r = _rules.Rules.from_router_config(types.SimpleNamespace(**got), fan_track=fan)
    if own:
        # (the board's minimums as those of a rules file: no rung, no via in a pad and no neck of a lane goes below them, held_rules)
        ring = hole_ring(board, r.clearance)
        wide = round(max(r.via_size, r.via_drill + 2 * ring), 4)
        if wide > r.via_size + 1e-9:
            log(f'route_bus: vias of {wide:g} instead of {r.via_size:g} mm, so that a lane {r.clearance:g} mm from their copper keeps the '
                f'{r.clearance + ring:g} mm Board Setup asks between copper and a hole')
        least = {k: own_rule_floor(k, own) or 0.0 for k in ('track_width', 'via_size', 'via_drill', 'annular')}
        r = dataclasses.replace(r, via_size=wide, track_floor=least['track_width'], via_floor=least['via_size'], drill_floor=least['via_drill'],
                                ring_floor=max(ring, least['annular']))
    return dataclasses.replace(r, openings=float(awx_settings.get(MASK_OPENINGS, '1') != '0'),
                               source='the chain\'s sizes, resolved as route.py resolves its own')


#: The setting ('0') under which a rung of the escalation lays its lanes without keeping out of the pads' solder-mask
#: openings (rules.openings, _ladder): given by _installed to every process started from the rung
MASK_OPENINGS = 'BUS_MASK_OPENINGS'


#: A GROUP'S OWN KEY AMONG ITS SIZES (region_sizes): {'track_width': the track-width minimum the board's rules set
#: the group, which no rung of its escalation goes below (None where none sets one); 'via': {via_diameter, via_drill,
#: annular} the via minimums they set, held the same way (None where none); 'asked': the step's sizes as it was given
#: them; 'rules': what was raised, by which rule, and what is not obeyed; 'not_obeyed': [{rule, kind, why}] the rules
#: the group's sizes cannot hold (net_rules)}. The step's own, from the board's rules file alone: it has no flag, and
#: a bus's process is given the sizes themselves (step_sizes)
REGION = 'rule_region'


def step_sizes(sizes):
    """`sizes` as resolve_rules and a bus's process take them: SIZE_ARGS alone -- a group's without its REGION"""
    return {n: v for n, v in sizes.items() if n in SIZE_ARGS}


def asked_sizes(sizes):
    """the step's sizes as it was given them: a group's (region_sizes) without what its rule regions raised"""
    return (sizes.get(REGION) or {}).get('asked', sizes)


def region_sizes(board, pcb, refs, sizes, log=print):
    """THE SIZES A GROUP OF BUSES IS ROUTED AT UNDER THE BOARD'S RULES FILE -- its sibling `.kicad_dru`, read by
    py_router's own readers, as the route step reads it. The step lays a group at ONE lane track, ONE escape track,
    ONE clearance and ONE via (rules.py), so it takes the rules that bind the group as a fan-out takes a region:
    tighten only, the whole group at the largest value a rule asks of it. `sizes` (the step's) with, for the parts
    `refs` of the group (its source first, then its destinations, on `pcb`, BOARD parsed):
    - the lanes' and the escapes' tracks raised to the largest track_width minimum a rule sets -- a RULE REGION where
      a part's pads stand (a rule scoped by a rule area or by a part's courtyard, which the route step holds by
      position: area_clearance.part_region_floors), or a rule that binds the group's BUS nets wherever they stand
      (net_rules) -- and that minimum held by every rung of the group's escalation (escalation_ladder): a rung below
      it drew every track under the rule;
    - the clearance raised to the largest a region sets there, or a rule sets between two of the bus nets, over a
      --clearance-ceiling too: a rule outranks the ceiling (#498);
    - the via and its drill raised to what a rule asks of a via of a net on the group's parts
      (DesignRules.via_meeting_rules), and those minimums held by every rung (rules.rung_floors); the edge clearance
      and the hole-to-hole spacing raised to a rule's where it asks more.
    Every stage of the group resolves the sizes it is given, so its ends, its field, its lanes, its router buses and
    its ties are drawn and spaced at them; each track the field draws for another net -- a supply ball's stub, a
    strap -- is drawn at the width that binds ITS net (rule_widths). A rule the group's sizes cannot hold is named
    (net_rules' `not_obeyed`, the group's REGION and the step's summary). A relaxing rule changes nothing. `sizes`
    itself where no rule binds the group and none is to be named -- and a board with no rules file is not read at
    all: the group as it was. `pcb` None: BOARD is parsed here. The bus nets whose class names a tuning profile are
    said too (profile_lanes)"""
    for ln in profile_lanes(board, pcb, refs, sizes):
        log(f'route_bus: {ln}')
    if not os.path.isfile(os.path.splitext(board)[0] + '.kicad_dru'):
        return sizes
    from area_clearance import part_region_floors, part_rule_width_minimum
    from design_rules import rule_label
    if pcb is None:
        pcb = parse_kicad_pcb_quiet(board)
    run_rules, _pol, rungs = _ladder(board, sizes)
    narrow = min(run_rules.track, run_rules.fan_track)
    # (...and the narrowest track any rung of the group would draw: a rule's minimum between a rung and the sizes
    # asked for raises nothing, and is one the escalation would go below -- the minimum as the rules file says it,
    # which the fab floor does not raise for a rung that is itself the fab's)
    low = min([narrow] + [w_ for rr in rungs for w_ in (rr.track, rr.fan_track)])
    c, w, floor, said = run_rules.clearance, narrow, None, []
    for ref in dict.fromkeys(refs):
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        c_, w_, lines = part_region_floors(pcb, fp, None, run_rules.clearance, narrow, what='bus')
        c, w = max(c, c_), max(w, w_)
        said += [ln for ln in lines if ln not in said]
        m_ = part_rule_width_minimum(pcb, fp, None, run_rules.clearance, low)
        if m_ is not None and (floor is None or m_ > floor):
            floor = m_
    # (THE RULES THAT ASK TWO KINDS OF NETS APART: held pair by pair, a table of the kinds' clearances -- pair_rules --
    # and not by the group's one clearance, which a lane of one kind next to a lane of the other alone needs)
    import pair_rules
    pt = pair_rules.table(board, pcb, c)
    # (THE RULES THAT BIND THE GROUP'S NETS wherever they stand: the same sizes raised to them, net_rules)
    nr = net_rules(board, pcb, refs, run_rules, c, pairs=pt)
    raised = {}
    if nr['track'][0] > w + 1e-9:
        said.append(f".kicad_dru rule '{nr['track'][1]}': the bus's lanes and escapes are drawn at its track_width "
                    f"minimum, {w:g} -> {nr['track'][0]:g} mm")
        w = nr['track'][0]
    if nr['track'][0] > low + 1e-9 and (floor is None or nr['track'][0] > floor):
        floor = nr['track'][0]
    for by, ns in nr['no_via'].items():
        said.append(f".kicad_dru rule '{by}' allows no via: {len(ns)} net(s) of the group's parts are no lanes of a bus, "
                    f"the route step's to lay: {', '.join(ns[:8])}" + (' ...' if len(ns) > 8 else ''))
    if nr['clearance'][0] > c + 1e-9:
        said.append(f".kicad_dru rule '{nr['clearance'][1]}': the bus is spaced at its clearance, {c:g} -> "
                    f"{nr['clearance'][0]:g} mm")
        c = nr['clearance'][0]
    vs_, vd_ = nr['via']
    if vs_ > run_rules.via_size + 1e-9 or vd_ > run_rules.via_drill + 1e-9:
        said.append(f".kicad_dru rule '{nr['via_rule']}': the bus's via meets its minimums, "
                    f"{run_rules.via_size:g}/{run_rules.via_drill:g} -> {vs_:g}/{vd_:g} mm")
        raised.update(via_size=max(vs_, run_rules.via_size), via_drill=max(vd_, run_rules.via_drill))
    for key_, cur_, what_ in (('board_edge_clearance', run_rules.edge_clearance, 'held off the board\'s edge'),
                              ('hole_to_hole_clearance', run_rules.hole_to_hole, 'its holes spaced')):
        v_, r_ = nr['edge' if key_ == 'board_edge_clearance' else 'hole_to_hole']
        if v_ > (cur_ or 0.0) + 1e-9:
            said.append(f".kicad_dru rule '{r_}': the bus's copper is {what_} at it, {cur_ or 0.0:g} -> {v_:g} mm")
            raised[key_] = v_
    via_floor = nr['via_floor']
    pairs_path = None
    if pt is not None:
        pt = pair_rules.table(board, pcb, c)            # (at the group's clearance, as raised)
    if pt is not None:
        pairs_path = pair_rules.save(pt)
        for ln in pt.describe():
            said.append(f'.kicad_dru: two kinds of nets spaced pair by pair -- {ln}')
        nr['not_obeyed'] += pair_rules.field_unheld(board, pcb, refs, pt, run_rules)
    for ln in nr['not_obeyed']:
        said.append(f"{rule_label(ln['rule'])}: NOT obeyed by the bus step -- {ln['why']}")
    # (a track raised stands at the rule's minimum, the fab floor's where that is the higher)
    if w > narrow + 1e-9:
        floor = max(floor or 0.0, w)
    if floor is None and c <= run_rules.clearance + 1e-9 and not raised and not via_floor and not nr['not_obeyed'] \
            and pairs_path is None:
        for ln in said:             # (a region that could not be read: said, the sizes as they came)
            log(f'route_bus: {ln}')
        return sizes
    out = dict(sizes, **raised)
    if w > run_rules.track + 1e-9:
        out['track_width'] = w
    if w > run_rules.fan_track + 1e-9:
        out['fanout_track_width'] = w
    if c > run_rules.clearance + 1e-9:
        out['clearance'] = c
        if sizes.get('clearance_ceiling') is not None and sizes['clearance_ceiling'] < c:
            out['clearance_ceiling'] = c
    out[REGION] = dict(track_width=floor, asked=dict(sizes), rules=said, via=via_floor or None,
                       not_obeyed=nr['not_obeyed'], **({'pairs': pairs_path} if pairs_path else {}))
    for ln in said:
        log(f'route_bus: {ln}')
    if step_sizes(out) != step_sizes(sizes) or floor is not None or via_floor:
        got = resolve_rules(board, log=lambda *a_, **k_: None, **step_sizes(out))
        log(f'route_bus: the buses off {next(iter(dict.fromkeys(refs)))} at track {got.track:g}, escapes '
            f'{got.fan_track:g}, clearance {got.clearance:g}, via {got.via_size:g}/{got.via_drill:g} -- the board\'s '
            f'rules\'' + (f'; no rung of the fab escalation below track {floor:g}' if floor is not None else '')
            + (f', nor below via {via_floor.get("via_diameter", 0):g}/{via_floor.get("via_drill", 0):g}'
               if via_floor else ''))
    return out


def bus_net_names(pcb, parts):
    """the names of a group's BUS nets, those its lanes carry: every destination's make_bench.pair_nets off its
    source, `parts` the group's parts, the source first"""
    with step_policy():
        import make_bench as mb
    return {n for d_ in parts[1:] for n in mb.pair_nets(pcb, parts[0], d_)}


def profile_lanes(board, pcb, refs, sizes):
    """[what to say of a group's bus nets whose net class names a KiCad 10 tuning profile (#1936)], a line a profile:
    the profile asks a track width for each layer (a pair, a gap too), and the step lays a lane at one track on all of
    them. The route step draws such a net at its profile's widths, so a lane is off them where they differ from the
    bus's track. [] for a board whose classes name none (nothing is parsed)"""
    from tuning_profiles import names_a_profile
    if not names_a_profile(board):
        return []
    from design_rules import DesignRules
    if pcb is None:
        pcb = parse_kicad_pcb_quiet(board)
    with rules_said.quietly():
        dr = DesignRules.from_project(pcb, board)
    parts, by = [r_ for r_ in dict.fromkeys(refs) if r_ in pcb.footprints], {}
    names = bus_net_names(pcb, parts) if parts else set()
    track = resolve_rules(board, log=lambda *a_, **k_: None, **step_sizes(sizes)).track
    for i, n in sorted(pcb.nets.items()):
        asks = dr.profile_widths(i, pcb.board_info.copper_layers) if n.name in names else {}
        if any(abs(w_ - track) > 1e-9 for w_ in asks.values()):
            by.setdefault((dr.tuning_profile(i).name, tuple(asks.items())), []).append(n.name)
    return [f"tuning profile '{p_}' asks {', '.join(f'{L} {w_:g}' for L, w_ in asks)} mm of {len(its)} net(s) of the "
            f"bus ({', '.join(its[:4])}{', ...' if len(its) > 4 else ''}): their lanes are laid at the bus's one "
            f"track, {track:g} mm" for (p_, asks), its in sorted(by.items())]


def refuse_unheld(sizes):
    """The strict check of the board's rules (KICAD_RULES_STRICT=1, design_rules.refuse_strictly), by the step's own account
    of what the group's `sizes` cannot hold (region_sizes): the step's reads of the rules for a question of their own refuse
    nothing (rules_said.quietly)"""
    from design_rules import refuse_strictly, rule_label
    refuse_strictly([f"{rule_label(x_['rule'])}: {x_['why']}" for x_ in (sizes.get(REGION) or {}).get('not_obeyed') or ()])


#: the kinds of a `.kicad_dru` rule the bus step holds through a group's sizes (region_sizes): a track's width, the
#: clearance, a via's diameter, drill and ring, the edge clearance and the holes' spacing
HELD_KINDS = frozenset({'track_width', 'clearance', 'via_diameter', 'hole_size', 'annular_width', 'edge_clearance',
                        'hole_to_hole'})
#: ...the kinds that bind no track or via -- a zone's, a part's, the art's
NOT_COPPER_KINDS = frozenset({'courtyard_clearance', 'silk_clearance', 'text_height', 'text_thickness',
                              'zone_connection', 'thermal_relief_gap', 'thermal_spoke_width', 'min_resolved_spokes',
                              'connection_width'})
#: ...and what a `disallow` forbids that the step lays: a track and a through via (it lays no other via)
LAID = frozenset({'track', 'via', 'through_via'})
#: why the step holds no rule of a kind (net_rules' `not_obeyed`), where the kind says it
UNHELD_WHY = {
    'via_count': 'the step lays a lane with the vias its route needs, counted against no rule',
    'track_angle': 'the step bends its lanes and stubs by its own geometry, measured against no rule',
    'length': 'the step lays its lanes with no length target',
    'skew': 'the step lays its lanes with no length target',
    'diff_pair_uncoupled': 'the step lays its lanes with no length target',
    'hole_clearance': 'the step keeps copper off a via\'s copper at its one clearance, not off a hole by a rule',
    'physical_hole_clearance': 'the step keeps copper off a via\'s copper at its one clearance, not off a hole by '
                               'a rule',
    'physical_clearance': 'the step spaces its copper at its one clearance',
    'diff_pair_gap': 'the step spaces a pair\'s two lanes at its own pair gap',
}


def _sig_nets(dr, net_ids, names):
    """{signature: [up to two net ids]} of `net_ids`: nets no rule of `dr` can tell apart share one -- their classes,
    the literals of the rules' conditions their names match (a wildcard too), and whether a pair suffix ends them.
    Two of each, so a rule that asks A.Net != B.Net is read on two nets of one signature too"""
    import re
    from design_rules import match_dp_suffix, netname_matches
    lits = sorted({m_ for r_ in dr.rules for m_ in re.findall(r"'([^']*)'", r_.condition_src or '')})
    out = collections.OrderedDict()
    for n in net_ids:
        nm = names.get(n, '')
        k = (dr.class_constituents(n), frozenset(l_ for l_ in lits if netname_matches(nm, l_)),
             bool(match_dp_suffix(nm)[0]))
        got = out.setdefault(k, [])
        if len(got) < 2:
            got.append(n)
    return out


def net_rules(board, pcb, refs, run_rules, clearance=0.0, pairs=None):
    """THE BOARD'S RULES FILE READ FOR A GROUP whose parts are `refs` (its source first) -- the rules that bind its
    nets wherever they stand, as py_router's resolver reads them (design_rules.DesignRules: KiCad's precedence, the
    last rule that matches the winner, an explicit custom rule below the board's minimum winning over it). Only a
    CUSTOM rule's value counts: a net class and a Board Setup minimum are the chain's sizes' to say
    (resolve_rules, the ceiling). {
    'track': (the largest track_width minimum a rule sets the group's BUS nets -- the nets its lanes carry, every
              destination's make_bench.pair_nets -- on any copper layer, its rule), else (0, None);
    'clearance': (the largest clearance a rule sets between two bus nets, tracks and vias, its rule);
    'hole_to_hole': (the largest hole spacing a rule sets two bus nets' vias or, whatever its net, a via and another
                    hole (hole_spacings), its rule);
    'edge': (the largest edge clearance a rule sets a track or via of a net on the group's parts, its rule);
    'via': (diameter, drill) the run's via raised to every rule a via of a net on the parts meets
           (DesignRules.via_meeting_rules), 'via_rule' the rule that raised it;
    'via_floor': {via_diameter, via_drill, annular} the largest minimums those rules set (via_floors), held by every
                 rung;
    'no_via': {rule: [net names]} -- the nets on the group's parts a rule allows no via (coherent_nets.no_via_nets),
              which the group lays no lane for; a rail is not among them, whose balls the group takes down by vias;
    'not_obeyed': [{rule, kind, why}] -- each rule that binds, or may bind, copper the group lays and that its sizes
                  cannot hold: a clearance asked between some of its copper and other copper above the group's one
                  clearance (the largest of the run's, the bus nets' rule's and `clearance`, a rule region's); a
                  kind the step does not hold (HELD_KINDS) -- a via count, a track angle, a length; a `disallow` of
                  a track or a through via; a condition the resolver cannot read and no rule region holds}.
    `pairs` (pair_rules.PairTable): the rules that ask two KINDS of nets apart are its, held pair by pair -- the
    group's one clearance is the largest a rule sets between two bus nets of ONE kind, and such a rule is not named
    for what the one clearance cannot hold.
    The nets on the parts are read by signature (_sig_nets: nets no rule tells apart, two of each)"""
    import itertools
    from design_rules import DesignRules, rule_may_match
    none = dict(track=(0.0, None), clearance=(0.0, None), hole_to_hole=(0.0, None), edge=(0.0, None),
                via=(run_rules.via_size, run_rules.via_drill), via_rule=None, via_floor={}, no_via={}, not_obeyed=[])
    with rules_said.quietly():
        dr = DesignRules.from_project(pcb, board)
    custom = {r_.name for r_ in dr.rules}
    parts = [r_ for r_ in dict.fromkeys(refs) if r_ in pcb.footprints]
    if not custom or not parts:
        return none
    layers = list(pcb.board_info.copper_layers or ())
    names = {i: n.name for i, n in pcb.nets.items()}
    on = sorted({p.net_id for r_ in parts for p in pcb.footprints[r_].pads if p.net_id})
    # (the nets a rule allows no via, but for the rails: no copper of theirs is the group's)
    from coherent_nets import no_via_nets
    rails = {z.net_id for z in (pcb.zones or []) if z.net_id} \
        | {i for i, n in pcb.nets.items() if len({p.component_ref for p in n.pads}) > LEFT_PARTS}
    shut, no_via = {n: by for n, by in no_via_nets(pcb).items() if n not in rails}, {}
    for n in sorted(set(on) & set(shut), key=lambda n: names.get(n, '')):
        no_via.setdefault(shut[n], []).append(names.get(n, str(n)))
    on = [n for n in on if n not in shut]
    bus_names = bus_net_names(pcb, parts)
    bus = [n for n in on if names.get(n) in bus_names]
    sig_on, sig_bus = _sig_nets(dr, on, names), _sig_nets(dr, bus, names)

    def layered(kind):
        """the layers a rule of `kind` is read on: each copper layer where a rule of it names one, else none"""
        return layers if any(kind in r_.constraints and (r_.layer_clause or 'ayer' in (r_.condition_src or ''))
                             for r_ in dr.rules) else [None]

    def ruled(c):
        return c.min is not None and c.min_rule in custom

    out = dict(none, no_via=no_via, not_obeyed=[])
    # (the lanes' and escapes' track: every bus net's minimum, every layer)
    lo, tops = (0.0, None), []
    for ns in sig_bus.values():
        for L in layered('track_width'):
            c_ = dr.resolve_for_copper('track_width', dr.item_for_net(ns[0], 'track', L), None, L)
            if ruled(c_) and c_.min > lo[0]:
                lo = (float(c_.min), c_.min_rule)
            if c_.max is not None and c_.max < max(run_rules.track, run_rules.fan_track, lo[0]) - 1e-9:
                tops.append((c_.source.replace('rule ', '').strip('"'), float(c_.max), names.get(ns[0])))
    out['track'] = lo
    for rn_, mx_, nm_ in tops:
        if rn_ not in {x_['rule'] for x_ in out['not_obeyed']}:
            out['not_obeyed'].append(dict(rule=rn_, kind='track_width',
                                          why=f'a track_width maximum {mx_:g} mm on {nm_}, below the bus\'s one track'))
    # (the clearance and the holes' spacing between two bus nets: the lanes laid side by side)
    pair_items = (('track', 'track'), ('track', 'via'), ('via', 'via'))
    c_best, h_best = (0.0, None), (0.0, None)
    reps = [n for ns in sig_bus.values() for n in ns]
    for a, b in itertools.combinations(reps, 2):
        if pairs is not None and pairs.kind(names.get(a)) != pairs.kind(names.get(b)):
            continue        # (two kinds: the pair table's, pair_rules)
        for L in layered('clearance'):
            for ta, tb in pair_items:
                c_ = dr.resolve_for_copper('clearance', dr.item_for_net(a, ta, L), dr.item_for_net(b, tb, L), L)
                if ruled(c_) and c_.min > c_best[0]:
                    c_best = (float(c_.min), c_.min_rule)
        h_ = dr.resolve_for_copper('hole_to_hole', dr.item_for_net(a, 'via'), dr.item_for_net(b, 'via'))
        if ruled(h_) and h_.min > h_best[0]:
            h_best = (float(h_.min), h_.min_rule)
    # (...and what the rules ask of any via, a pad's hole beside it included: one number for the board, as every step has it)
    most, _own, said = dr.hole_spacings(pcb)
    if most > h_best[0]:
        h_best = (most, next(r_.name for r_ in said if r_.constraints['hole_to_hole']['min'] >= most - 1e-9))
    out['clearance'], out['hole_to_hole'] = c_best, h_best
    C = max(run_rules.clearance, c_best[0], clearance)
    # (the edge, a via: every net on the parts, by signature)
    e_best, vf, vs_, vd_, vr_ = (0.0, None), {}, run_rules.via_size, run_rules.via_drill, None
    for ns in sig_on.values():
        n = ns[0]
        for t_ in ('track', 'via'):
            for L in layered('edge_clearance'):
                c_ = dr.resolve_for_copper('edge_clearance', dr.item_for_net(n, t_, L), None, L)
                if ruled(c_) and c_.min > e_best[0]:
                    e_best = (float(c_.min), c_.min_rule)
        for k_, v_ in dr.via_floors(n).items():
            vf[k_] = max(vf.get(k_, 0.0), float(v_))
        s2, d2 = dr.via_meeting_rules(vs_, vd_, n)
        if (s2, d2) != (vs_, vd_):
            vs_, vd_ = s2, d2
            vr_ = "', '".join(dict.fromkeys(
                c_.min_rule for k_ in ('via_diameter', 'hole_size', 'annular_width')
                for c_ in [dr.resolve_for_copper(k_, dr.item_for_net(n, 'via'), None, None)] if ruled(c_)))
    out.update(edge=e_best, via=(round(vs_, 6), round(vd_, 6)), via_rule=vr_, via_floor=vf)
    # (WHAT THE SIZES CANNOT HOLD, each rule named once: read on the group's items -- a track and a via of each
    # signature of the nets on its parts -- and, where the rule reads two items, against every other item it may meet:
    # a track and a via of each signature of the board's nets, a pad of each kind on each part)
    every = _sig_nets(dr, sorted(i for i in names if i), names)
    kinds_of_pad = {}
    for key_, fp in pcb.footprints.items():
        for q in fp.pads:
            if getattr(q, 'pad_type', '') != 'np_thru_hole':
                kinds_of_pad.setdefault((key_, q.pad_type, tuple(q.layers or ())), q)

    def on_layers(r_):
        return layers if (r_.layer_clause or 'ayer' in (r_.condition_src or '')) else [None]

    def mine(r_):
        return [dr.item_for_net(ns[0], t_, L) for ns in sig_on.values() for t_ in ('track', 'via')
                for L in on_layers(r_)]

    def theirs(r_):
        return [dr.item_for_net(n, t_, L) for ns in every.values() for n in ns for t_ in ('track', 'via')
                for L in on_layers(r_)] + [dr.item_for_pad(q) for q in kinds_of_pad.values()]

    def pair_of(r_, confirm=None):
        """a pair (the group's item, another's) rule `r_` may bind -- `confirm`(a, b, layer): the resolver's
        answer must agree -- or None"""
        for a in mine(r_):
            L = next(iter(a.layers), None)
            for b in theirs(r_):
                if rule_may_match(r_, r_.condition, a, b, L, layers) is False:
                    continue
                if confirm is None or confirm(a, b, L):
                    return a, b
        return None

    def note(r_, kind, why):
        if r_.name not in {x_['rule'] for x_ in out['not_obeyed']}:
            out['not_obeyed'].append(dict(rule=r_.name, kind=kind, why=why))
    for r_ in dr.rules:
        kinds = set(r_.constraints) - NOT_COPPER_KINDS
        if not kinds or r_.board_setup and keeps_board_rules():     # (Board Setup's hole distance: the vias' rings hold it, hole_ring)
            continue
        dis = sorted(set((r_.constraints.get('disallow') or {}).get('disallow') or ()) & LAID)
        unheld = sorted(kinds - HELD_KINDS - {'disallow'})
        if r_.unsupported:
            # (a region's rule -- a courtyard's or a rule area's clearance or track width -- is the region reading's;
            # any other condition the resolver cannot read is named: it may bind)
            if (r_.courtyard_condition is not None or r_.area_scoped_condition is not None) \
                    and kinds <= {'clearance', 'track_width'}:
                continue
            if (kinds - {'disallow'}) or dis:
                note(r_, ','.join(sorted(kinds)), f'its condition is not read ({r_.unsupported})')
            continue
        if unheld or dis:
            two = bool(set(unheld) & {'hole_clearance', 'physical_clearance', 'physical_hole_clearance',
                                      'creepage', 'diff_pair_gap'})
            hit = pair_of(r_) if two else next(
                (a for a in mine(r_) if rule_may_match(r_, r_.condition, a, None, next(iter(a.layers), None),
                                                       layers) is not False), None)
            if hit:
                note(r_, ','.join(unheld + (['disallow'] if dis else [])),
                     '; '.join([f'{k_}: {UNHELD_WHY.get(k_, "not among what the step holds")}' for k_ in unheld]
                               + ([f'disallow {"/".join(dis)}: the step lays them'] if dis else [])))
            continue
        cmin = (r_.constraints.get('clearance') or {}).get('min')
        held_ = pairs is not None and any(r_.name == rn_ for t_ in pairs.rules.values() for row_ in t_
                                          for rn_ in row_)
        if cmin is not None and float(cmin) > C + 1e-9 and not held_:
            # (a clearance above the group's one: named where it binds the group's copper against another's, the
            # resolver agreeing that it is the rule that wins there)
            hit = pair_of(r_, lambda a, b, L: (lambda c_: c_.min_rule == r_.name and c_.min > C + 1e-9)(
                dr.resolve_for_copper('clearance', a, b, L)))
            if hit:
                note(r_, 'clearance', f'clearance {float(cmin):g} mm between some of the group\'s copper and other '
                                      f'copper (a {hit[0].type} of {hit[0].net_name or "no net"} and a '
                                      f'{hit[1].type} of {hit[1].net_name or "no net"}): the step spaces all its '
                                      f'copper at one clearance, {C:g} mm')
    return out


def rule_widths(pcb, tracks):
    """THE TRACKS AS THE BOARD'S RULES FILE BINDS THEIR NETS: `tracks` [{'width', 'layer', 'net_id', ...}] each at
    its width clamped into the track_width window a `.kicad_dru` rule sets its net on its layer
    (design_rules.DesignRules.clamp_track_width, #2014, the route step's own reading of an explicit width: up to a
    custom rule's minimum, down to its maximum) -- a supply ball's stub, a strap, a tie at the width that binds
    THEIR net, whatever the group's escape track. `pcb`: the board the tracks go on, parsed (its source_path names
    its rules file). The very list where the board has no rules file, or where no width changes"""
    path = getattr(pcb, 'source_path', '') or ''
    if not tracks or not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return tracks
    dr = pcb.__dict__.get('_rule_widths_dr')
    if dr is None:
        from design_rules import DesignRules
        with rules_said.quietly():
            dr = pcb.__dict__['_rule_widths_dr'] = DesignRules.from_project(pcb, path)
    if not dr.rules:
        return tracks
    memo, out, changed = {}, [], False
    for t in tracks:
        k = (t['net_id'], t['layer'], round(float(t['width']), 6))
        if k not in memo:
            memo[k] = dr.clamp_track_width(t['net_id'], t['layer'], float(t['width'])) if t['net_id'] else t['width']
        w_ = memo[k]
        if abs(w_ - t['width']) > 1e-9:
            changed = True
            t = dict(t, width=round(w_, 6))
        out.append(t)
    return out if changed else tracks


def net_rule_width(pcb, net_id, width):
    """THE WIDTH ONE NET'S COPPER IS PLANNED AT by a stage that searches its own way for it -- a tie, a dog-bone, a
    way out of a pocket: `width` raised to the widest the board's rules file binds the net to on any copper layer
    (rule_widths' reading, layer by layer). Such a stage makes room for that width and draws at it, so that what is
    drawn is what was planned; where no way holds at it, the pad is left unserved and named, as any pad the stage
    finds no way for. `width` itself where the board has no rules file, or no rule asks more of the net"""
    if not net_id:
        return width
    got = rule_widths(pcb, [{'start': (0.0, 0.0), 'end': (0.0, 0.0), 'width': width, 'layer': L, 'net_id': net_id}
                            for L in pcb.board_info.copper_layers or ()])
    return max([float(t['width']) for t in got] + [width])


def route_bus(board, out, src, dest, k=None, inproc=False, log=print, json_out=None, settings=None, pack=False, **sizes):
    """Route the bus between `src` and `dest` on `board`, writing `out`, at the chain's sizes (`sizes`: SIZE_ARGS,
    resolve_rules). Returns (exit code, grade line). The run's rules are installed for the step and supplied to
    every stage (rules.SETTING); the process's own are put back after. `settings` {name: value}: awx settings for
    this step alone, over the environment, in the step and in every stage it runs. `pack` (--pack): the setting
    BUS_PACK among them -- the whole route packs each round's laid lanes (whole_route.chain's pack_lay)"""
    import rules as _rules
    import awx_settings
    bad = sorted(set(sizes) - set(SIZE_ARGS))
    if bad:
        raise TypeError(f'route_bus: no size {bad}')
    # (the lanes on every copper layer, unless the caller or the environment names them: all_layers)
    if not (settings or {}).get('ROUTE_LAYERS') and not awx_settings.get('ROUTE_LAYERS'):
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(sys.stderr):
            settings = dict(settings or {}, ROUTE_LAYERS=all_layers(parse_kicad_pcb(board)))
    # (this process routes SRC:DEST: its progress events, and its stages', say so -- bus_events)
    settings = dict(settings or {}, **bus_events.for_bus(src, dest), **({'BUS_PACK': '1'} if pack else {}))
    # (A BUS BY ITSELF IS HELD TO THE BOARD'S RULES AS A GROUP IS, region_sizes: its sizes raised to them. A group's
    # bus's process is given its group's sizes, and nothing is raised again. Read under the step's policy and this
    # step's settings: a module the reading imports -- the bus's nets', make_bench -- reads them as it is first
    # imported, as it would under the stages below)
    with step_policy(None, settings):
        own_ = region_sizes(board, None, [src] + str(dest).split('+'), sizes, log=lambda *a_, **k_: None)
    refuse_unheld(own_)
    at_ = step_sizes(own_)
    if at_ != sizes:
        log('route_bus: the bus\'s sizes raised to the board\'s rules: '
            + ', '.join(f'--{n.replace("_", "-")} {v:g}' for n, v in sorted(at_.items()) if sizes.get(n) != v))
        sizes = at_
    run_rules = resolve_rules(board, log=log, **sizes)
    # (...and the minimums the board's rules hold the bus to the rules' own: no stage of the bus narrows a track or
    # steps a via below them)
    run_rules = held_rules(run_rules, own_)
    # (...and its pairs as far apart as their net class says)
    import pairs as _pairs_d
    if _pairs_d.DECLARED not in awx_settings.environ() and _pairs_d.DECLARED not in (settings or {}):
        settings = dict(settings or {}, **{_pairs_d.DECLARED: class_pairs_setting(board, log)})
    with awx_settings.given({**awx_settings.environ(), **(settings or {})}):
        run_rules = class_spaced(run_rules, board, src, dest)
    if run_rules.pair_space:
        log(f'route_bus: the bus\'s pairs {run_rules.pair_space:g} mm apart, centre to centre: their net class\'s')
    install_escalation(board, run_rules)
    prev = _rules.active()
    _rules.install(run_rules)
    try:
        with insides(), bus_events.run(bus_events.work_dir(out)), step_policy(run_rules, settings):
            got = _route(board, out, src, dest, k, inproc, log, run_rules, json_out, settings)
    finally:
        _rules.install(prev)
    # (OUT as it ships: its project's floor lowered to its copper, and the design rules' ledger of what it carries, as
    # route.py's main writes its own -- shipped_rules -- in its summary)
    sj_ = json_out or os.path.join(bus_events.work_dir(out), 'summary.json')
    try:
        s_ = json.load(open(sj_, encoding='utf-8'))
    except (OSError, ValueError):
        return got
    if (own_.get(REGION) or {}).get('not_obeyed'):
        # (the board's rules the bus's sizes cannot hold, each named: net_rules)
        s_['rules_not_obeyed'] = own_[REGION]['not_obeyed']
        with open(sj_, 'w', encoding='utf-8') as f:
            json.dump(s_, f, indent=1)
    if os.path.isfile(out) and s_.get('routed'):
        # (OUT's package escapes in the group its board's rules lift a clearance for, counted: escape_stamp)
        esc_ = escape_stamp(out, log=lambda t_: log('route_bus: ' + t_))
        if esc_:
            s_['escape_group'] = esc_
            with open(sj_, 'w', encoding='utf-8') as f:
                json.dump(s_, f, indent=1)
    if os.path.isfile(out) and s_.get('routed'):
        # (...where a net was routed: a bus handed on as it came leaves its board's project as it came)
        try:
            s_['design_rules'] = shipped_rules(out, board, list(s_.get('routed') or [])
                                               + list(s_.get('refused') or {}), run_rules, log)
        except Exception as e:      # noqa: BLE001
            log(f'route_bus: OUT\'s project floor NOT written ({type(e).__name__}: {e})')
            return got
        with open(sj_, 'w', encoding='utf-8') as f:
            json.dump(s_, f, indent=1)
    return got


#: the OUT boards this process wrote (absolute paths): a step that hands on -- routed, or the board as it came --
#: adds its OUT here, and the CLI exits 0 for it (cli_exit, #1738)
HANDED_ON = set()


def cli_exit(status, out):
    """The process exit for a run whose step returned `status` (route_bus / route_buses) with `out` its OUT: 0
    whenever the run WROTE OUT -- the bus routed or the board as it came, the chain carrying on from it either way and
    the summary naming what was refused -- else the step's status (2 a usage error), and 1 for a run that wrote
    nothing usable with no status of its own (#1738). A plan file runs under `set -e` (route_plan_check R01), and
    the old exit 1 for a board handed on as it came stopped it at the bus step"""
    out = os.path.abspath(out)
    if not out.endswith('.kicad_pcb'):
        out += '.kicad_pcb'
    if out in HANDED_ON:
        return 0
    return status or 1


def bus_usage_errors(board, buses):
    """What the CLI refuses before a run (#1738), `buses` as [(src, dest)] (parse_bus): a part the board does not
    have, and a bus that shares an array with another group's (bus_groups) -- each source's buses are one group, planned
    whole on its arrays (route_buses), so no array may be two groups' -- made for every named bus up front, so a bus
    named wrong is a usage error (exit 2) rather than one skipped while the run goes on to write OUT"""
    from kicad_parser import parse_kicad_pcb
    import flow_frame as ff
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    bad = []
    for s, d in buses:
        bad += [f'{s} -> {d}: no footprint {r} on the board' for r in [s] + ff.dest_refs(d) if r not in pcb.footprints]
    owner = {}
    for of, s, d in [(of, s, d) for of, its in bus_groups(buses).items() for s, d in its]:
        for r in [s] + [r_ for r_ in ff.dest_refs(d) if r_ in pcb.footprints and is_array(pcb.footprints[r_])]:
            if owner.setdefault(r, of) != of:
                bad.append(f'{s} -> {d}: the array {r} is in the buses off {owner[r]} too -- one group of buses an '
                           f'array')
    return bad


def bus_groups(buses):
    """{a group's source: its buses, its source's own first} of `buses` [(src, dest)], in their order. EACH SOURCE'S BUSES ARE ONE GROUP, and with them those FROM CHIP TO
    CHIP: a bus both of whose parts are ends of the group's source's own (chip_hops)"""
    import flow_frame as ff
    ends = collections.defaultdict(set)         # a source: the parts its buses end at
    for s, d in buses:
        ends[s].update(ff.dest_refs(d))
    out = collections.OrderedDict()
    for s, d in buses:
        of = next((r for r, its in ends.items() if {s, *ff.dest_refs(d)} <= its and not any(r in o for o in ends.values())), s)
        out.setdefault(of, []).append((s, d))
    return collections.OrderedDict((of, sorted(its, key=lambda b: b[0] != of)) for of, its in out.items())


def bus_name(bus, of):
    """what the bus `bus` (src, dest) is called in its group off the source `of`: by its destination, of which the source has one bus each -- and one from chip to chip, which
    ends where such a bus does, by both its parts. Its folder and its files bear that name (lattice_capture.file_name)"""
    return file_name(bus[1] if bus[0] == of else f'{bus[0]}-{bus[1]}', '_.-+~')


def name_here(src, dest):
    """bus_name of this process's bus, in the group it is routed in (group_buses); by itself its destination's"""
    its = group_buses()
    return bus_name((src, dest), its[0][0] if its else src)


def parse_bus(spec):
    """--bus SRC:DEST -> (src, dest): DEST a part, or several (U4+U3: a group bus, one source and several ends). A
    ValueError names what is wrong"""
    parts = spec.split(':')
    if len(parts) != 2 or not parts[0] or not parts[1]:
        raise ValueError(f'--bus {spec!r}: SRC:DEST (no fanout mode and no layers: every bus\'s ends come from its '
                         f'group\'s model, on every copper layer)')
    return parts[0], parts[1]


def all_layers(pcb):
    """ROUTE_LAYERS for a bus on `pcb`: every copper layer, F.Cu and B.Cu first (route_layers)"""
    cu = list(pcb.board_info.copper_layers)
    return ','.join(['F.Cu', 'B.Cu'] + [L for L in cu if L not in ('F.Cu', 'B.Cu')])


def row_gap(fp):
    """(pitch, gap) of a ROW PART (escape_moves.row_part): the pitch along its rows, and the copper-free width between
    two neighbouring pads there (the pitch less the median pad's width across the row); None for no row part"""
    import escape_moves as em
    rp = em._row_pads(fp)
    if rp is None:
        return None
    rows, pitch = rp
    w = sorted(min(p.size_x, p.size_y) for p in rows)[len(rows) // 2]
    return pitch, pitch - w


def two_sided(fp):
    """a ROW PART whose row pads stand on both outer faces (an edge connector's fingers, F.Cu and B.Cu): its escapes
    leave each face's row the same way, which the row model (escape_moves.grid_of: one face a row) does not take --
    unless the bus arrives at one face alone (bus_face)"""
    import escape_moves as em
    rp = em._row_pads(fp)
    if rp is None:
        return False
    faces = {L for p in rp[0] for L in (getattr(p, 'layers', None) or []) if L in ('F.Cu', 'B.Cu')}
    return len(faces) > 1 and all((p.drill or 0) == 0 for p in rp[0])


def bus_face(pcb, names, ref):
    """the one outer face ('F.Cu' or 'B.Cu') every pad of `ref` on the bus's nets `names` (full names) stands on,
    else None. A TWO-SIDED row part's fingers (two_sided) stand on each other, one on each face, and a bus that
    arrives at ONE face's fingers is that face's row: its lanes leave it as a one-face row's do, away from the board's
    edge, and the other face's fingers are other copper -- a card edge's receive pairs on one face and its ground and
    transmit fingers (from their coupling caps, no bus's) on the other"""
    names = set(names)
    faces = set()
    for p in pcb.footprints[ref].pads:
        if p.net_name in names:
            on = {L for L in (getattr(p, 'layers', None) or []) if L in ('F.Cu', 'B.Cu', '*.Cu')}
            if len(on) != 1 or '*.Cu' in on:
                return None
            faces |= on
    return next(iter(faces)) if len(faces) == 1 else None


def small_rows(pcb, src, min_nets=None):
    """THE ROWS OF SMALL PARTS off ball array `src`: [{refs, pads: {ref: its pad on the bus net}, names, layer, line,
    out}] -- SERIES PARTS (two copper pads, surface: an AC coupling capacitor, a series resistor) each with one pad on
    a net whose only other pad is a ball of `src`, those pads standing on ONE line on one outer layer, every part's
    other pad on the same side of it, `min_nets` (MIN_BUS_NETS) of them or more. Such a row is a row part's pins made
    of several parts: the lanes arrive at the line in their order along it, from the side away from the parts' other
    pads (`out`, escape_moves.DIRS' name), as a one-row part's leave away from its body -- a card's transmit pairs to
    their coupling caps behind its fingers, the pairs whole"""
    min_nets = MIN_BUS_NETS if min_nets is None else min_nets
    foot = pcb.footprints.get(src)
    if foot is None:
        return []
    balls = {id(p) for p in foot.pads}
    rows = collections.defaultdict(list)
    for ref, f in pcb.footprints.items():
        if ref == src:
            continue
        cu = [p for p in f.pads if p.pad_type != 'np_thru_hole' and not (p.drill or 0)
              and any(L.endswith('.Cu') for L in (p.layers or ()))]
        if len(cu) != 2 or cu[0].net_id == cu[1].net_id:
            continue
        for a, b in (cu, cu[::-1]):
            net = pcb.nets.get(a.net_id)
            if not a.net_id or net is None or len(net.pads) != 2 or not any(id(o) in balls for o in net.pads):
                continue
            L = next((L_ for L_ in ('F.Cu', 'B.Cu') if L_ in (a.layers or ())), None)
            if L is None:
                continue
            # (a series part on the way to ANOTHER BALL ARRAY -- a memory's address line through its termination
            # resistor -- is a lane of that array's bus with the part in it, not the end of a bus of its own: taken
            # here, the step routed the array's half and left the long half to the chain)
            far_ = pcb.nets.get(b.net_id)
            if far_ is not None and any(o.component_ref != ref and o.component_ref in pcb.footprints
                                        and is_array(pcb.footprints[o.component_ref]) for o in far_.pads):
                continue
            for ax in (0, 1):               # 0: a line of one y (a row along x), 1: of one x
                line = round((a.global_y, a.global_x)[ax], 2)
                side = (b.global_y, b.global_x)[ax] - (a.global_y, a.global_x)[ax]
                if abs(side) > 1e-3:
                    rows[(L, ax, line, side > 0)].append((ref, a))
    out = []
    used = set()
    for (L, ax, line, far), got in sorted(rows.items(), key=lambda kv: -len(kv[1])):
        got = [(r, p) for r, p in got if r not in used]
        if len(got) < min_nets:
            continue
        used.update(r for r, _p in got)
        got.sort(key=lambda t: ((t[1].global_x, t[1].global_y)[ax], t[0]))     # (along the line)
        out.append(dict(refs=[r for r, _p in got], pads={r: p.pad_number for r, p in got},
                        names=sorted(p.net_name for _r, p in got), layer=L, line=line,
                        out=(('up', 'down'), ('left', 'right'))[ax][1 if not far else 0]))
    return out


def side_of(src_fp, fp):
    """the face of `src_fp`'s pad box that `fp` stands off, 'N' 'E' 'S' or 'W': the side its pads' box centre's
    direction crosses, each axis scaled by the box's half size"""
    def box(f):
        xs = [p.global_x for p in f.pads]
        ys = [p.global_y for p in f.pads]
        return min(xs), min(ys), max(xs), max(ys)
    x0, y0, x1, y1 = box(src_fp)
    a, b, c, e = box(fp)
    dx, dy = (a + c - x0 - x1) / 2, (b + e - y0 - y1) / 2
    hw, hh = max((x1 - x0) / 2, 1e-3), max((y1 - y0) / 2, 1e-3)
    if abs(dx) / hw >= abs(dy) / hh:
        return 'E' if dx > 0 else 'W'
    return 'S' if dy > 0 else 'N'


FACE_NAMES = {'N': 'north', 'E': 'east', 'S': 'south', 'W': 'west'}


def memory_bus(pcb, names):
    """`names` (full net names) read as a DRAM interface: half of them or more in a byte lane or the command/address
    group of length_matching.classify_ddr_nets, the board's whole net list the context that proves a prefix DRAM"""
    from length_matching import classify_ddr_nets
    got = classify_ddr_nets(sorted(names), [n.name for n in pcb.nets.values() if n.name])['groups']
    return 2 * sum(len(v) for v in got.values()) >= len(names)


def finest_rules(rules, board, escalation=None):
    """`rules` at the narrowest sizes the step may come down to on BOARD, under the policy it will run with
    (install_escalation). The process's own policy is left as it was: the one who only asks may be another program"""
    import fab_tiers as ft
    was, writeback = ft.get_escalation_policy(), ft.project_writeback()
    try:
        install_escalation(board, rules, escalation)
        return ([rules] + escalation_ladder(rules, board))[-1]
    finally:
        ft.set_escalation_policy(*was, writeback=writeback)


#: mm: a part whose pads stand nearer than this to the balls they belong to (as_near) has no lanes to it: what an array's ways out and a row's
#: berths take is about as much, and a pair's two lines may run apart that far anyway
NEAR_PART = 3.0


def as_near(pcb, src, refs, names):
    """how far the pads of the parts REFS stand from SRC's balls of the same nets, of those NAMES: the middle one, in mm"""
    import statistics
    names, its = set(names), []
    for n in pcb.nets.values():
        a, b = ([p for p in n.pads if p.component_ref in r] for r in ({src}, set(refs)))
        if n.name in names and a and b:
            its.append(min(math.hypot(p.global_x - q.global_x, p.global_y - q.global_y) for p in a for q in b))
    return statistics.median(its) if its else math.inf


def bus_plan(pcb, rules, escalation=None):
    """THE BUSES THE STEP ROUTES on `pcb` at the chain's sizes `rules` (resolve_rules), and in what order:
    {'buses': [{src, dest, nets, why}], 'router': [router_buses' entries, each with its why], 'left': [{src, dest,
    nets, why}]} -- a part left that is a ROUTER BUS of a group (router_buses) is named there, not in `left`.

    A bus is the nets between a ball array (is_array) and another part that the whole route admits
    (make_bench.pair_nets, find_buses):
    - to another BALL ARRAY, MIN_BUS_NETS nets or more -- the larger array the source;
    - to a ROW PART no track passes between the pads of at the chain's sizes (row_gap: the gap between two
      neighbouring pads less than a track and a clearance either side), so its lanes must arrive in its pins' order
      -- each row part A BUS OF ITS OWN, the largest first: off one FACE of the source (side_of) those of MIN_GROUP_NETS
      nets or more, when one of them has MIN_BUS_NETS or more. (Joined into one bus with one outline round all of its
      parts, no lane could pass between two of them to a third: beside a row of 16 series resistors, 160 pairs of
      lanes out of order that the search of the ends had in order.)
    None to a part right beside the balls (NEAR_PART): capacitors a card's lanes come by, 2.4 mm from their balls, were given lanes 0.3 mm long and
    vias on one another, and the group of 136 lines they were in was laid three times for one pair.
    A LINE A SOURCE SHARES WITH SEVERAL ARRAYS (shared_lines) is of the bus to each of them, and of a bus FROM CHIP TO CHIP between two of them (chip_hops): the
    controller's to the first, straight on from there to the next, as a hand lays a controller and two memories.
    Each source's buses are ONE GROUP, its ends chosen in one model (route_buses): its array buses first, a memory
    bus (memory_bus) first of those, then the larger; then those from chip to chip; then its row buses, the larger first. The groups go largest bus
    first, and no array is two groups': a bus that would share an array with an earlier group is left, named."""
    import collections as _c
    need = rules.track + 2 * rules.clearance
    found = find_buses(pcb, min_nets=MIN_GROUP_NETS)
    with step_policy():
        import make_bench as mb
        from lattice_array import too_tight
    arr = {}

    def isa(r):
        if r not in arr:
            arr[r] = is_array(pcb.footprints[r])
        return arr[r]

    # (asked at the narrowest sizes the step may come down to: a finer via leaves a track room where this one does not)
    finest = _rules_dict(finest_rules(rules, pcb.source_path, escalation) if pcb.source_path else rules)
    tight = {}

    def why_tight(r):
        if r not in tight:
            tight[r] = too_tight(pcb.footprints[r], finest, len(pcb.board_info.copper_layers or ()) > 1) if isa(r) else None
        return tight[r] and (f'{r}\'s rows of balls stand {tight[r]:.3f} mm apart, where no track passes a via at these sizes or '
                             f'any finer (an array turned by 45 degrees stands so)')
    left, arrays, faces, lines = [], [], _c.defaultdict(list), shared_lines(pcb)
    for d in found:
        s, t, n = d['src'], d['dest'], len(d['nets'])
        if why_tight(s) or why_tight(t):
            left.append(dict(src=s, dest=t, nets=n, why=why_tight(s) or why_tight(t)))
            continue
        if isa(s) and isa(t):
            if n < MIN_BUS_NETS:
                left.append(dict(src=s, dest=t, nets=n, why=f'fewer than {MIN_BUS_NETS} nets'))
                continue
            names = {*mb.pair_nets(pcb, s, t), *lines_between(lines, s, t)}
            arrays.append(dict(src=s, dest=t, nets=n, mem=memory_bus(pcb, names)))
            continue
        rg = row_gap(pcb.footprints[t])
        if rg is None:
            left.append(dict(src=s, dest=t, nets=n, why=f'{t} is neither a ball array nor a row part'))
            continue
        if two_sided(pcb.footprints[t]) and bus_face(pcb, mb.pair_nets(pcb, s, t), t) is None:
            left.append(dict(src=s, dest=t, nets=n, why=f'{t}\'s rows stand on both faces (an edge connector\'s '
                                                         f'fingers) and the bus arrives at both, which the row model '
                                                         f'does not take: the router\'s'))
            continue
        if rg[1] >= need - 1e-9:
            left.append(dict(src=s, dest=t, nets=n, why=f'a track passes between {t}\'s pads ({rg[1]:.3f} mm, a '
                                                         f'track and its clearances {need:.3f}): the router\'s'))
            continue
        with step_policy():
            import lattice_group as lg_
        its = set(mb.pair_nets(pcb, s, t))
        if not lg_.takes(pcb, t, [p for p in pcb.footprints[t].pads if p.net_name in its]):
            left.append(dict(src=s, dest=t, nets=n, why=f'{t}\'s pads stand in no rows the search of the ends reads: the router\'s'))
            continue
        off = as_near(pcb, s, [t], its)
        if off < NEAR_PART:
            left.append(dict(src=s, dest=t, nets=n, why=f'{t} stands beside its balls ({off:.1f} mm from pad to pad), no lanes\' length away: the router\'s'))
            continue
        faces[(s, side_of(pcb.footprints[s], pcb.footprints[t]))].append(dict(dest=t, nets=n, gap=rg[1]))
    # (...and EACH ARRAY'S ROWS OF SMALL PARTS (small_rows): a row of series parts is one row part's pins, a bus as a
    # row part is. No track's room between its pads is asked: its parts stand apart, and it is taken so its lanes are
    # chosen with the face's other buses' -- a card's transmit pairs to their coupling caps leave the array among its
    # receive pairs to the card's fingers)
    for s in sorted({d['src'] for d in found} | {r for r, f in pcb.footprints.items() if isa(r)}):
        if not isa(s) or why_tight(s):
            continue
        for row in small_rows(pcb, s):
            off = as_near(pcb, s, row['refs'], row['names'])
            if off < NEAR_PART:
                left.append(dict(src=s, dest='+'.join(row['refs']), nets=len(row['refs']),
                                 why=f'small parts beside their balls ({off:.1f} mm from pad to pad), no lanes\' length away: the router\'s'))
                continue
            fps = [pcb.footprints[r] for r in row['refs']]
            box = type('Row', (), {'pads': [p for f in fps for p in f.pads if p.pad_number == row['pads'][f.reference]]})
            # (its middle part first: a bus's first destination part is its frame's)
            mid = len(row['refs']) // 2
            faces[(s, side_of(pcb.footprints[s], box))].append(dict(
                dest='+'.join(row['refs'][mid:mid + 1] + row['refs'][:mid] + row['refs'][mid + 1:]),
                nets=len(row['refs']), gap=None, small=row))
    # (each source's group: its array buses, memory first, then by size; no array two groups')
    groups, owner = _c.OrderedDict(), {}
    for b in sorted(arrays, key=lambda b: (not b['mem'], -b['nets'], b['src'], b['dest'])):
        s, t = b['src'], b['dest']
        if owner.get(s, s) != s or owner.get(t, s) != s:
            other = owner.get(s) if owner.get(s, s) != s else owner[t]
            left.append(dict(src=s, dest=t, nets=b['nets'], why=f'an array of it is in the buses off {other}: one '
                                                                f'group of buses an array'))
            continue
        owner[s] = owner[t] = s
        groups.setdefault(s, []).append(dict(src=s, dest=t, nets=b['nets'], why='between two ball arrays'
                                             + ('; a memory bus (its nets read as DRAM): first' if b['mem'] else '')))
    # (THE LINES SEVERAL OF THEM SHARE, from chip to chip: the way between two of a group's arrays a bus of the group as well)
    for s, its in groups.items():
        taken, on = {b['dest'] for b in its}, _c.Counter()
        for (s_, chips), ns in lines.items():
            on.update({h: len(ns) for h in (chip_hops(pcb, taken.intersection(chips)) if s_ == s else ())})
        its += [dict(src=a, dest=b, nets=n, why=f'from chip to chip, the lines both share with {s}') for (a, b), n in on.items()]
    rows = []
    for (s, f), ms in faces.items():
        # (a row part ahead of a row of small parts: the group's first part is its frame's -- its pivot, its trunk)
        ms.sort(key=lambda m: (bool(m.get('small')), -m['nets'], m['dest']))
        head = any(m['nets'] >= MIN_BUS_NETS for m in ms)
        take = [m for m in ms if head and m['nets'] >= MIN_GROUP_NETS]
        for m in ms:
            if m not in take:
                left.append(dict(src=s, dest=m['dest'], nets=m['nets'],
                                 why=(f'off {s}\'s {FACE_NAMES[f]} face with fewer than {MIN_GROUP_NETS} nets'
                                      if head else f'off {s}\'s {FACE_NAMES[f]} face, where no row part has '
                                                   f'{MIN_BUS_NETS} nets or more')))
        if not take:
            continue
        if owner.get(s, s) != s:
            for m in take:
                left.append(dict(src=s, dest=m['dest'], nets=m['nets'],
                                 why=f'{s} is in the buses off {owner[s]}: one group of buses an array'))
            continue
        for m in take:
            why = (f"a row of {m['nets']} small parts ({m['small']['refs'][0]}..{m['small']['refs'][-1]}) on {m['small']['layer']}, off {s}'s {FACE_NAMES[f]} face" if m.get('small') else
                   f"a row part off {s}'s {FACE_NAMES[f]} face no track passes between the pads of ({m['gap']:.3f} mm between them, a track and its clearances {need:.3f})")
            rows.append(dict(src=s, dest=m['dest'], nets=m['nets'], why=why))
    for b in sorted(rows, key=lambda b: (-b['nets'], b['src'], b['dest'])):
        owner.setdefault(b['src'], b['src'])
        groups.setdefault(b['src'], []).append(b)
    order = sorted(groups, key=lambda s: (-max(b['nets'] for b in groups[s]), s))
    buses = [b for s in order for b in groups[s]]
    # (THE ROUTER BUSES, where asked for -- _router_on: a part left that shares MIN_ROUTER_NETS admitted nets or more
    # with an array of a group the step routes -- its nets route.py's, from their escapes, after the group's lay:
    # router_buses, _router_step)
    router = router_buses(pcb, [(b['src'], b['dest']) for b in buses]) if _router_on() else []
    why_left = {(b['src'], b['dest']): b['why'] for b in left}
    for r in router:
        r['why'] = (f"no bus: {why_left[(r['src'], r['dest'])]}" if (r['src'], r['dest']) in why_left else
                    f"no bus: fewer than {MIN_GROUP_NETS} nets") + \
            f" -- a router bus: route.py routes its nets from their escapes after the group's lay" + \
            (f"; the pair legs {', '.join(r['legs'])} left to the chain's pair step" if r['legs'] else '')
    taken = {(r['src'], r['dest']) for r in router}
    return dict(buses=buses, router=router,
                left=sorted((b for b in left if (b['src'], b['dest']) not in taken),
                            key=lambda b: (-b['nets'], b['src'], b['dest'])))


def plan_lines(plan):
    """bus_plan's plan as the lines --find prints and route_buses logs"""
    return ([f"bus {b['src']} -> {b['dest']}, {b['nets']} nets -- {b['why']}" for b in plan['buses']]
            + [f"router bus {b['src']} -> {b['dest']}, {b['nets']} nets ({', '.join(b['names'])}) -- {b['why']}"
               for b in plan.get('router') or ()]
            + [f"not taken {b['src']} -> {b['dest']}, {b['nets']} nets -- {b['why']}" for b in plan['left']])


#: The most a group's lay may leave -- nets open, violations and pads walled in, together -- for the step's remedies to be asked (the lanes in the way moved, the router before the rungs, the
#: next start of the ends, the group laid again with its lesson or from another start). Of some 610 lays of 45 boards one left more and came out whole, by a finer size. Nor is a group that leaves
#: more at its last size handed on: its lanes stand locked, and every pad they wall in ships open (_lay_group). The boards that left 17 to 71 so were at their hour's end with the remedies.
#: LAST_ASKED: the most for which the router is asked first, where all that is left is the router's (cheap_first: ten lanes of two buses joined in a minute, where three finer sizes took twenty and left one),
#: and for which a group is asked once more before it is given up, for all it left together with the lanes in their way: nothing finer follows, and every lane of it hangs on the answer. Of ten
#: pads walled in by 92 lanes nine came free so, of six nets open and four pads walled in all but two; 20 and more were never brought down to what the other remedies mend
HOPELESS, LAST_ASKED = 8, 16


def hopeless(sj, most=HOPELESS):
    """whether the lay of summary SJ, one with a grade, leaves more than the step's remedies mend (`most`)"""
    return most < sum(_group_key(sj)) < math.inf


def _lay_once(cur, step_out, step_json, s, grp, sizes, router, k, inproc, log, after=None):
    """ONE LAY OF THE GROUP `s`'s BUSES `grp` on the board `cur`, into STEP_OUT, and the cheap repairs of what it leaves: its ends and lanes (route_grouped), the router and the supply cuts
    first. `after`: the board of a lay before it of the same: this one is laid from the best start of the ends' search that that one did not lay. Returns (the board, its summary's path, the
    group's exit, its summary, whether a repair left it clean, the router's record or None)"""
    import negotiated_buses
    rules0_, _pol0, rungs0_ = _ladder(cur, sizes)
    with _installed(rules0_):
        code, _g = negotiated_buses.route_grouped(cur, step_out, grp, k, inproc, log, step_json,
                                                  rungs_below=_below(rungs0_), after=after, **sizes)
    try:
        sj_ = json.load(open(step_json))
    except (OSError, ValueError):
        sj_ = {}
    # THE CHEAP REPAIRS FIRST, IN TURN (cheap_first): a group whose lay failed only on loads its lanes cut off a
    # supply island and on nets that are the router's -- those it left open (bus_leftovers -- a short route round the
    # lanes laid into a small part's pads, a single net between two ball arrays) and those of the pads it walled in
    # (walled_nets) -- on either or both, no violation -- has the cut loads TIED where they stand, at its own sizes and
    # then at finer ones for those ties alone (_cut_ties: kept where the board then grades clean but for the router's
    # nets), and then those nets ROUTED by route.py on the board the ties leave, at the sizes asked for (_router_step,
    # its rounds but none that lays the group again), BEFORE the fab escalation. Left clean, the board stands and no
    # rung is tried; else what the two laid is thrown away and the escalation goes on from the lay, as before. A
    # four-bus board's lay left two leftover nets open on every run: three rungs at finer sizes laid the failed buses
    # again for nothing (each no better), and the router step after them joined both in 25 s. A pocket the router's
    # routes fill is walled in its grade (_router_step): two leftovers routed whole round a fine-pitch part on its
    # pads' layer graded clean, and the chain shipped seven of that part's nets open. A PAD THE ROUTER'S ROUTES WALL IN
    # IS ANSWERED THERE TOO, its way out kept for the round after: a route that joined the one net a lay left open and
    # closed a capacitor in was thrown away for it, three rungs were laid for nothing, and the router after them, its
    # rounds going on, left the board clean in 15 s
    rb_ = [r_ for r_ in router if r_['group'] == s]
    pre_ = cut_ = None
    first_ = cheap_first(step_out, sj_, s) if os.path.isfile(step_out) and not hopeless(sj_, LAST_ASKED) else None
    # (...NOT WHERE ITS LANES LEFT A POCKET THAT SHUTS A PAD IN, which none of the repairs answers: the escalation at once)
    shut_ = pocket_shut(cur, step_out, sj_, sizes) if first_ else []
    if shut_:
        log(f'route_bus: pockets: {", ".join(shut_)} -- in a pocket the lanes left with fewer ways out than pads, and '
            f'left apart by route.py as the board stands: no quick repair leaves the group clean')
        first_ = None
    if first_:
        cut0_, lo0_ = first_
        on_ = (step_out, step_json, sj_)
        in_ = lambda lo: sorted(k_ for r_ in lo or () for k_ in r_.get('walled') or ())        # noqa: E731
        said_ = lambda g_, lo: ' and '.join(x_ for x_ in (        # noqa: E731
            f'{len(g_["open"])} net(s) open' if g_['open'] else '',
            f'{len(in_(lo))} pad(s) walled in ({", ".join(in_(lo))})' if in_(lo) else '') if x_)
        if cut0_:
            log(f'route_bus: {len(cut0_)} supply load(s) cut off their island and '
                + (f'{said_(sj_["grade"], lo0_)}, each the router\'s -- tied where they stand, the router '
                   f'after them, before the fab escalation' if lo0_ else
                   'nothing else -- tied where they stand, before the fab escalation'))
            cut_ = on_ = _cut_ties(cur, step_out, step_json, sj_, grp, log, sizes,
                                   open_ok=sj_['grade']['open'] if lo0_ else (), walled_ok=in_(lo0_))
        # (the router's nets read again on the board the ties leave -- router_first)
        lo_ = lo0_ if not cut0_ else router_first(on_[0], on_[2], s) if on_ is not None else None
        if lo_:
            log(f'route_bus: {said_(on_[2]["grade"], lo_)}, each the router\'s, no violation -- the router first, at '
                f'the sizes asked for, before the fab escalation')
            with _installed(_standing_sizes(cur, on_[2], sizes)[0]):
                pre_ = _router_step(cur, on_[0], on_[1], code, on_[2], grp, rb_ + lo_, k, inproc, log,
                                    sizes, lay_again=False)
            if _group_key(pre_[3]) == (0, 0, 0):
                log('route_bus: the router left the group clean -- no fab escalation')
            else:
                log(f'route_bus: the router left the group {_group_key(pre_[3])} -- thrown away'
                    + (', the ties before it with it' if cut_ else '') + ', the fab escalation as before')
                pre_ = cut_ = None
        elif cut_ is not None and not _clean_grade(cut_[2]['grade'], before=sj_['grade']):
            cut_ = None
    if pre_ is not None:
        return (*pre_[:4], True, pre_[4])
    if cut_ is not None:
        return cut_[0], cut_[1], code, cut_[2], True, None
    # (...AND THE LANES IN THE WAY OF WHAT STAYS OPEN, moved: _lanes_aside)
    clean = False
    if os.path.isfile(step_out) and sj_.get('grade'):
        with _installed(_standing_sizes(cur, sj_, sizes)[0]):
            sj_, clean = _lanes_aside(cur, step_out, step_json, sj_, log, sizes)
    return step_out, step_json, 0 if clean else code, sj_, clean, None


def _next_start(cur, step_out, step_json, code, sj, s, grp, sizes, router, k, inproc, log):
    """THE NEXT BEST START, AT THE SIZES ASKED FOR: what _lay_once returned of the group's first lay, which left something that no cheap repair answers, or what it returns of a second one, laid
    from the best start of the ends' search that the first did not lay (lattice_group.starts_left): the better of the two, as the rungs are judged.
    The ends are searched from several orders of the lanes, and one of those fields is laid. They are worth nearly the same, the second best five vias behind the best of some 160 in the middle of
    55 fields, and about every third of them leaves the lanes' route something it cannot lay, which the search does not see. A finer size answered that, dearer to make, its ends searched
    from the start. The other fields are there: laying one costs the lanes' time alone. EVERY BUS OF IT, the clean ones too: a start's field is one for all of them, and none of its ends
    is where another field has it"""
    import shutil

    import lattice_group
    import negotiated_buses
    key = _group_key(sj)
    if key == (0, 0, 0) or key[0] == math.inf or hopeless(sj) or not lattice_group.starts_left(negotiated_buses.ends_of(step_out)):
        return step_out, step_json, code, sj, False, None
    out, js = step_out[:-len('.kicad_pcb')] + '.next.kicad_pcb', step_json[:-len('.summary.json')] + '.next.summary.json'
    say = lambda k_: 'no result' if k_[0] == math.inf else f'{k_[0]} open, {k_[1]} violation(s), {k_[2]} walled'          # noqa: E731
    log(f'route_bus: === the next best start of the group\'s ends: {say(key)} on the board that stands -- laid again whole from it, at the sizes asked for')
    _fresh(out, js)
    shutil.rmtree(out[:-len('.kicad_pcb')] + '.bus', ignore_errors=True)
    two = _lay_once(cur, out, js, s, grp, sizes, router, k, inproc, log, after=step_out)
    key2 = _group_key(two[3])
    # (two alike: the one that leaves fewer buses to route again, then the first)
    stands = os.path.isfile(two[0]) and (key2, _buses_left(two[3], grp)) < (key, _buses_left(sj, grp))
    log(f'route_bus: the next best start: {say(key2)} -- ' + ('it stands' if stands else 'no better, the first stands'))
    got = two if stands else (step_out, step_json, code, sj, False, None)
    got[3]['next_start'] = dict(first=list(key), next=None if key2[0] == math.inf else list(key2), stands=stands)
    with open(got[1], 'w', encoding='utf-8') as f:
        json.dump(got[3], f, indent=1)
    return got


def _lay_group(work, tag, s, grp, cur, sizes, router, board, groups, k, inproc, log, first=(), after=None):
    """THE GROUP `s`'s BUSES `grp` LAID on the board `cur`, every stage of it -- its ends and lanes (route_grouped), the
    router and the supply cuts first, the fab escalation, its router buses (`router`: the step's), its supply ties and
    its pockets -- at the group's `sizes`, into WORK/TAG.kicad_pcb and the boards its stages write beside it; `board`
    the board the step came in with and `groups` its every group (the chain's own fanouts are asked of both). `first`: the
    group's parts, where it may be laid again (_lay_taught): one that fails in nothing but balls of theirs that its lanes
    shut in is not escalated (shut_in_alone). `after`: the board of a lay of it before: this one is laid from the best
    start of the ends' search that none was laid from, and no start after it nor a finer size is tried (_other_starts).
    Returns (the board that stands, its summary's path, the group's exit, its summary, its buses' records, the router
    records it made)"""
    import negotiated_buses
    recs = []
    step_out = os.path.join(work, f'{tag}.kicad_pcb')
    step_json = os.path.join(work, f'{tag}.summary.json')
    _fresh(step_out, step_json)
    bus_events.emit('group', 'start', group=s, buses=[f'{s_}:{d_}' for s_, d_ in grp],
                    work=bus_events.work_dir(step_out))
    step_out, step_json, code, sj_, mended, rec_ = _lay_once(cur, step_out, step_json, s, grp, sizes, router, k, inproc, log, after=after)
    again_ = not mended and bool(first) and not hopeless(sj_) and shut_in_alone(step_out, sj_, first)
    if again_:
        log(f'route_bus: {_group_key(sj_)[2]} pad(s) walled in and nothing else, all of nets with a ball let out on its own layer that the lanes shut in: a via of its own in a second lay '
            f'comes before a finer size')
    elif not mended and not after:
        step_out, step_json, code, sj_, mended, rec_ = _next_start(cur, step_out, step_json, code, sj_, s, grp, sizes, router, k, inproc, log)
    # THE GROUP ESCALATED (--escalation, route.py's fab escalation for a whole group of buses): a group whose
    # buses left nets open (or broke the board's rules, or walled a ball in) routed again WHOLE -- its ends
    # model, the arrays' fanout and every bus's lanes -- a rung down the fab ladder, the lanes' track, the
    # escapes' and the vias together (escalation_ladder), rung after rung to the policy's floor until one
    # leaves the board clean. The fewest open, then violations, then walled balls stands; of two alike the
    # one with fewer buses left to route again, then the earlier. The clearance is never reduced
    if not mended and not again_ and not after:
        step_out, step_json, code, sj_ = _escalated(cur, step_out, step_json, code, sj_, grp, k,
                                                    inproc, log, negotiated_buses, sizes)
    if rec_ is not None:
        recs.append(rec_)
    got, neg_g = sj_.get('buses'), sj_.get('grade')
    # (a grade whose check_drc gave no verdict -- a crash -- said so)
    log('route_bus: the group\'s ends left '
        + ('no grade' if not neg_g else
           f'{len(neg_g["open"])} open, '
           + (f'drc {neg_g["drc"]["n"]}' if neg_g['drc']['n'] is not None
              else 'NO DRC VERDICT (check_drc gave none)')
           + f', {len(neg_g["walled"]["walled"])} walled'
           + (f', {len((neg_g.get("plane_balls") or {}).get("off") or [])} plane ball(s) on no pour'
              if (neg_g.get('plane_balls') or {}).get('off') else '')) + ' on the board'
        + (f' -- NOT clean: {", ".join(neg_g["dead"])} wrote no board, its nets graded where nothing of its '
           f'lanes is laid' if neg_g and neg_g.get('dead') else ''))
    bus_events.emit('group', 'end', group=s, exit=code, open=len(neg_g['open']) if neg_g else None,
                    drc=neg_g['drc']['n'] if neg_g else None,
                    walled=len(neg_g['walled']['walled']) if neg_g else None, summary=step_json)
    # A GROUP THAT LEAVES MORE THAN ANY REMEDY MENDS IS GIVEN UP (HOPELESS): the board goes on as it came to it, its buses with every other net's. (Asked once more before that: LAST_ASKED)
    if os.path.isfile(step_out) and hopeless(sj_) and not hopeless(sj_, LAST_ASKED):
        with _installed(_standing_sizes(cur, sj_, sizes)[0]):
            sj_, _clean = _lanes_aside(cur, step_out, step_json, sj_, log, sizes, most=LAST_ASKED)
        neg_g = sj_.get('grade')
    if os.path.isfile(step_out) and hopeless(sj_):
        sj_['given_up'] = list(_group_key(sj_))
        log(f'route_bus: {sum(_group_key(sj_))} left at the last size the step may use, more than its remedies mend ({HOPELESS}): the group is GIVEN UP, its buses are routed with the other nets')
        os.replace(step_out, step_out[:-len('.kicad_pcb')] + '.given_up.kicad_pcb')
        with open(step_json, 'w', encoding='utf-8') as f:
            json.dump(sj_, f, indent=1)
        return step_out, step_json, 1, sj_, None, recs
    # THE GROUP'S ROUTER BUSES (router_buses; none unless asked for, _router_on): their nets routed by route.py
    # on the board the group hands on, from the escapes its field gave them, a net left open reserved first
    # in a round after (_router_step) -- routed already where the router went first. On no graded board -- the
    # group handed on nothing -- they are the chain's, as every left part's
    # (...and THE GROUP'S OWN NETS ITS LAY LEFT OPEN AT A SMALL PART, bus_leftovers: routed with them. AND THOSE OF THE PADS
    # ITS LANES WALLED IN that no rung freed, where they are the router's (router_first): kept on the field, the group laid
    # again round them, as for a net left open. On a board with no rung left such a net was handed on, and shipped open)
    rb_ = [r_ for r_ in router if r_['group'] == s]
    if rec_ is not None:
        rb_ = []
    elif os.path.isfile(step_out) and neg_g and not neg_g.get('dead'):
        rb_ = rb_ + (not again_ and router_first(step_out, sj_, s) or bus_leftovers(parse_kicad_pcb_quiet(step_out), sj_, s))
    if rb_ and os.path.isfile(step_out) and neg_g and not neg_g.get('dead'):
        # (graded, and a way put on the field, at the sizes of the run that stands: _standing_sizes)
        with _installed(_standing_sizes(cur, sj_, sizes)[0]):
            step_out, step_json, code, sj_, rec_ = _router_step(cur, step_out, step_json, code, sj_, grp, rb_,
                                                               k, inproc, log, sizes)
        recs.append(rec_)
        got = sj_.get('buses')
    elif rb_:
        log(f'route_bus: the router buses off {s} ({", ".join(r_["dest"] for r_ in rb_)}) not routed: the group '
            f'handed on no graded board -- their nets are the chain\'s')
        recs.append(dict(group=s, buses=[dict(src=r_['src'], dest=r_['dest'], nets=r_['names'])
                                            for r_ in rb_], skipped='the group handed on no graded board'))
    # THE SUPPLY PADS BENEATH THE GROUP'S PARTS, tied by copper now that its lanes stand (_supply_ties)
    if os.path.isfile(step_out) and sj_.get('grade') and not sj_['grade'].get('dead'):
        with _installed(_standing_sizes(cur, sj_, sizes)[0]):
            step_out, step_json, sj_ = _supply_ties(
                cur, step_out, step_json, sj_, grp, log,
                chain=dict(pre=board, buses=[b_ for g_ in groups.values() for b_ in g_], sizes=sizes))
        # ...AND THE POCKETS THE LANES LEAVE WITH FEWER WAYS OUT THAN NETS, their poured pads tied inside
        # them (_pocket_ties): the walls tests ask each pad alone, and a way out serves one net
        step_out, step_json, sj_ = _pocket_ties(cur, step_out, step_json, sj_, grp, log, sizes)
        if (sj_.get('pocket_ties') or {}).get('first'):
            # (one still over-full: first the lanes in its way moved, in seconds, before the group is laid again for it: _lay_taught)
            with _installed(_standing_sizes(cur, sj_, sizes)[0]):
                sj_, _clean = _lanes_aside(cur, step_out, step_json, sj_, log, sizes)
    return step_out, step_json, code, sj_, got, recs


def let_out_flat(routed, walled, refs, names=()):
    """['REF.PAD'] of the pads `walled` in on the group's board ROUTED: the balls and pins of the group's parts `refs`, of a net with no pour, whose own copper comes to no
    via: let out on the layer they stand on. (The field was open where they left; the lanes went on past them on either side.) WITH THEM, where there is one (`names`: the buses' nets, full),
    THOSE THAT HANG BY A SPOT: let out flat too, and left no way at the fab's standard via, the one the chain plans with. The finest is its last retry's, when all else is laid: a third
    ball of such a group had one place for it, 0.04 by 0.08 mm, a later step's track went over it, and its net shipped open with the other two freed. AND THOSE LET OUT FLAT BY THE SAME SIDE
    of their part: the lanes run past that side, wherever just they come to lie in the next lay. The one shut in freed alone, its neighbour was shut in there"""
    from kicad_parser import parse_kicad_pcb
    its = [k.split('.', 1) for k in walled if k.split('.', 1)[0] in refs]
    if not its:
        return []
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
    poured = {z.net_id for z in pcb.zones or () if z.net_id}
    pads = [(f'{r}.{n}', next((p for p in pcb.footprints[r].pads if p.pad_number == n), None)) for r, n in its if r in pcb.footprints]
    flat = lambda p: p.net_id not in poured and not (p.drill or 0) and not _via_on_copper(pcb, p)        # noqa: E731
    got = [k for k, p in pads if p is not None and flat(p)]
    if got and names:
        import fab_tiers as ft
        rung = _cage_rung(pcb)
        its = {r: [p.pad_number for p in ps if flat(p)] for r, ps in _cage_balls(pcb, sorted(refs), set(names)).items()}
        wide = (rung[0], max(rung[1], ft.fab_floors(len(pcb.board_info.copper_layers))['via_diameter']), rung[2])
        by = {(r, _leaves_by(pcb, p)) for r, n in (k.split('.', 1) for k in got) for p in pcb.footprints[r].pads if p.pad_number == n} - {(r, None) for r in its}
        got += [k for k in _caged_on(pcb, its, _fixed_nets(pcb, routed, names), wide, reach=_cage_reach(pcb, names), sites=_array_sites(pcb, refs)) if k not in got]
        got += [f'{r}.{p.pad_number}' for r, ns in its.items() for p in pcb.footprints[r].pads if p.pad_number in ns and (r, _leaves_by(pcb, p)) in by and f'{r}.{p.pad_number}' not in got]
    return got


def shut_in_alone(routed, sj, refs):
    """whether the group's board ROUTED (its summary SJ) fails in nothing but the balls of its parts `refs` that were let out on their own layer and that its lanes then shut in, and in the
    other pads of their nets. A via of their own frees them at the sizes asked for (_lay_taught); a finer size lays the whole group again, up to three times, for a fault in one place"""
    n, drc, walled = _group_key(sj)
    if n or drc or not walled or walled == math.inf:
        return False
    its = sj['grade']['walled']['walled']
    flat = let_out_flat(routed, its, set(refs))
    if not flat:
        return False
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
    net = {f'{r}.{p.pad_number}': p.net_id for r in {k.split('.', 1)[0] for k in its} if r in pcb.footprints for p in pcb.footprints[r].pads}
    return {net.get(k) for k in its} <= {net[k] for k in flat}


def _nets_of(sj, routed):
    """the full names of the nets the buses of a group's summary SJ routed, on the group's board ROUTED"""
    from coherent_nets import net_keys
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
        its = {n for r in sj.get('buses') or () for n in _bus_nets(r) or ()}
        keys = net_keys(pcb)
    return {n.name for n in pcb.nets.values() if n.name and keys.get(n.name, n.name) in its}


#: The most lanes of a group that is laid whole a second time for what its first lay taught (_lay_taught): of 31 laid again so the groups of up to 64 took six to ten minutes each time, one of 89
#: twenty-five, with its remedies, and the rest of its board did not come within the hour
LAID_AGAIN = 64


def _lay_taught(lay, work, name, env, log, refs=()):
    """A GROUP LAID (`lay(tag, first)`: _lay_group's of one group, into WORK/TAG.kicad_pcb) AND, WHERE ITS LAY TEACHES IT,
    LAID AGAIN WITH THE LESSON: a pocket the lanes left with fewer ways out than pads, whose poured nets' pads had no
    tie inside it at any rung (_pocket_ties' `first`), has those pads tied BEFORE the lanes -- a via beside each, on
    the board the group's ends and lanes are read on (the setting TIES_FIRST, added to the run's `env`: group_ends,
    field_ties.lay_rails) -- and the group is laid again, whole, at the same sizes, round them. Named walled in and
    handed on, the pocket's nets met in the chain with one way between them: the route step gave it to whichever it
    asked first, and another shipped open. AND A BALL OF THE GROUP'S PARTS THAT THE LANES SHUT IN AND NO REMEDY OF THE LAY FREED (no rung is tried before where nothing else failed: shut_in_alone), where it had been let
    out on its own layer (let_out_flat; `refs` the parts): it gets a via of its own in the next field (the setting OWN_VIA: lattice_group.solve's `own`). The field sees no fault in
    such a ball, the lanes that close its corridor are not laid yet: two supply balls left side by side between two lanes, four more beneath them, and both nets
    shipped open on a board with no rung left. The lay made again stands where it grades better (nets open, violations,
    pads walled in: _group_key), else the one before as it was. ONCE MORE only where that lay is better and teaches something
    new: taught to tie the pads of two pockets first, one left a third pocket elsewhere, and its net shipped open; every lay
    has to be better than the last, so they end. NO GROUP OF MORE THAN LAID_AGAIN LANES is. Returns the lay that stands, its summary with `ties_first` / `own_via` {pads,
    first, again: the keys of the lay that taught it and of the last one made, kept: does that one stand} where the group was laid again"""
    import awx_settings
    num = lambda key: [None if v == math.inf else v for v in key]       # noqa: E731
    got, lessons, record, n = lay(name, refs), {}, {}, 0
    while os.path.isfile(got[0]) and _group_key(got[3]) != (0, 0, 0):            # (none is better than that)
        first = [p for p in (got[3].get('pocket_ties') or {}).get('first') or () if p not in lessons.get('ties_first', ())]
        flat = let_out_flat(got[0], ((got[3].get('grade') or {}).get('walled') or {}).get('walled') or (), set(refs))
        flat = [p for p in flat and let_out_flat(got[0], flat, set(refs), _nets_of(got[3], got[0])) if p not in lessons.get('own_via', ())]
        if not first and not flat:
            break
        lanes = sum(len(_bus_nets(r) or ()) for r in got[3].get('buses') or ())
        if lanes > LAID_AGAIN:
            log(f'route_bus: {len(first) + len(flat)} pad(s) left that a second lay may free ({", ".join([*first, *flat][:6])}{" .." if len(first) + len(flat) > 6 else ""}) -- not laid again, a group of {lanes} lanes')
            break
        if first:
            log(f'route_bus: pockets: {len(first)} pad(s) of poured nets in a pocket the lanes left over-full, no tie inside '
                f'it at any rung ({", ".join(first)}) -- tied before the lanes, and the group laid again at the same sizes')
        if flat:
            log(f'route_bus: {len(flat)} ball(s) let out on their own layer and shut in by the lanes, freed by no remedy ({", ".join(flat)}) -- '
                f'{"a via of its own" if len(flat) == 1 else "a via of their own each"}, and the group laid again')
        for k, its in (('ties_first', first), ('own_via', flat)):
            if its:
                lessons[k] = lessons.get(k, []) + its
        n += 1
        tag = name + '.again' + (str(n) if n > 1 else '')
        files = {k: os.path.join(work, f'{tag}.{k}.json') for k in lessons}
        for k, its in lessons.items():
            with open(files[k], 'w', encoding='utf-8') as f:
                json.dump(its, f)
        t0 = time.time()
        with awx_settings.given(dict(env, **{k.upper(): p for k, p in files.items()})):
            again = lay(tag)
        key0, key1 = _group_key(got[3]), _group_key(again[3])
        stands = os.path.isfile(again[0]) and key1 < key0
        log(f'route_bus: {"pockets: " if first else ""}the group laid again grades {key1} (nets open, violations, walled) against {key0} -- '
            + ('it stands' if stands else 'not kept, the lay before stands') + f' ({int(time.time() - t0)} s)')
        record = {k: dict(pads=list(its), first=record.get(k, {}).get('first', num(key0)), again=num(key1), kept=stands) for k, its in lessons.items()}
        if not stands:
            break
        got = again
    if not record:
        return got
    sj = dict(got[3], **record)
    with open(got[1], 'w', encoding='utf-8') as f:
        json.dump(sj, f, indent=1)
    return got[:3] + (sj,) + tuple(got[4:])


def left_out(sj):
    """What the last look at a group's copper named and could not join (_shut_out): the nets and the supply pads that have no way in the route step's plan, each once; on a board without inner
    layers what that plan, of all nets together, leaves out (`plan_leaves`)"""
    return list(sj['plan_leaves']) if 'plan_leaves' in sj else sorted({n for q in ('shut_out', 'cut_off', 'parted', 'islands') for n in (sj.get(q) or {}).get('left') or ()})


#: So often a group is laid again from another start of its ends where its lanes leave a net or a pad no way (_other_starts)
OTHER_STARTS = 3


def _other_starts(its, lay, look, work, name, log, most=OTHER_STARTS):
    """THE GROUP LAID AGAIN FROM ANOTHER START OF ITS ENDS, WHERE ITS LANES LEAVE A PAD NO WAY AND NONE OF THEM CAN STEP ASIDE FOR IT. `its`: what _lay_group returned of the group NAME, looked at
    (`look`: _other_pads, _shut_out). Every bus is whole there, no rule broken and no pad walled in, and the board ships with a net open all the same, for no later step moves a lane. Seldom: of 44
    boards' steps none left such a net or pad. On one board of two layers, its chip in several places a few hundredths of a millimetre apart, seven lays did and four did not: the seven shipped
    with a net open, the four whole. The ends are searched
    from several orders of the lanes; the best one not laid yet is laid (`lay(tag, after=)`: no finer size is tried for it), OTHER_STARTS times at the most, and no more after one that is given up:
    they come the best first. MOST 0, on a board of many nets (autoroute.MANY_NETS): none. What a lay costs grows with the nets and balls of the board, there it is a third to half of the hour, and of
    six such lays none was better. Returns the lay that leaves the
    least, as the rungs are judged and then by what it leaves no way, with `other_starts` in its summary: [what each left no way].

    SUPPLY PADS ALONE ARE NO REASON ON A BOARD WITH INNER LAYERS: the steps after this one join such a pad to its plane, and the one group laid again for some, a quarter of an hour each time, came
    out worse both times"""
    import lattice_group
    import negotiated_buses
    key = lambda got: (*_group_key(got[3]), len(left_out(got[3])))         # noqa: E731
    asks = lambda sj: left_out(sj) if 'plan_leaves' in sj or any((sj.get(q) or {}).get('left') for q in ('shut_out', 'parted')) else []         # noqa: E731
    left, told, board = asks(its[3]), [], os.path.join(work, f'{name}.kicad_pcb')
    while left and len(told) <= most:
        told.append(left)
        if len(told) > most or not lattice_group.starts_left(negotiated_buses.ends_of(board)):
            break
        log(f'route_bus: === {", ".join(left)}: left no way by the lanes, and none of them can step aside -- the group laid again from the next best start of its ends')
        t0, two = time.time(), look(lay(f'{name}.other{len(told)}', after=board))
        stands = os.path.isfile(two[0]) and key(two) < key(its)
        log(f'route_bus: from that start: {key(two)} against {key(its)} (nets open, violations, walled, left no way) -- ' + ('it stands' if stands else 'not kept, the lay before stands')
            + f' ({int(time.time() - t0)} s)')
        if stands:
            its, left = two, asks(two[3])
        elif two[3].get('given_up'):
            break
    if told:
        its[3]['other_starts'] = told
        with open(its[1], 'w', encoding='utf-8') as f:
            json.dump(its[3], f, indent=1)
    return its


def route_buses(board, out, buses=None, k=None, inproc=False, log=print, json_out=None,
                pack=False, keep_work=False, **sizes):
    """Every bus on `board` routed, `out` the board handed on: `buses` [(src, dest)] (parse_bus), else bus_plan's.
    Returns (status, grade lines): 0 when every bus was handed on routed, 1 when one or more left as it came (or none
    was found), 2 on a usage error -- the step's status, which the summary keeps; the process exits 0 whenever OUT is
    written (cli_exit, #1738). The summary (--json-out, default <OUT>.bus/summary.json) holds each bus's own, and the
    plan: the buses taken and not, and why.

    EACH SOURCE'S BUSES ARE ONE GROUP (negotiated_buses.route_grouped): every bus read by itself (its capture),
    every bus's ends found by ONE search with the arrays' fanout (group_ends.py), every bus routed on that field at the
    same time -- a bus alone on its array a group of one. The groups in turn, each on the board the one before handed
    on; the lanes on every copper layer (all_layers). The step's progress goes to its events file (bus_events:
    BUS_EVENTS, else <OUT stem>.bus/events.jsonl), which every stage's process writes to as well. `pack` (--pack):
    every bus's whole route packs its laid lanes -- the setting BUS_PACK, given to every bus's process.
    A step that routed every bus leaves ONE board, OUT; of its work directory the records stay (tidy). `keep_work` (--keep-work), or a step that did not:
    everything stays, for whoever looks into it."""
    board, out = os.path.abspath(board), os.path.abspath(out)
    if not out.endswith('.kicad_pcb'):
        out += '.kicad_pcb'
    work = out[:-len('.kicad_pcb')] + '.bus'
    os.makedirs(work, exist_ok=True)
    import shutil
    import awx_settings
    import kicad_parser
    import pairs as _pairs_d
    # (A BOARD'S TEXT IS PARSED ONCE IN THE STEP, whichever of its processes comes to it first: the captures and the lanes of every bus begin with
    # one board, and each board they write is read again by the checks they start)
    parses = os.path.join(work, 'parses')
    try:
        with kicad_parser.shared_parses(parses), insides(), bus_events.run(work), \
                awx_settings.given({**awx_settings.environ(), kicad_parser.PARSE_STORE: parses, _pairs_d.DECLARED: class_pairs_setting(board, log)}):
            got = _route_buses(board, out, work, buses, k, inproc, log, json_out, pack, **sizes)
    finally:
        shutil.rmtree(parses, ignore_errors=True)
    if got[0] == 0 and not keep_work:
        tidy(work)
    return got


KEPT = ('.log', '.jsonl', 'summary.json')          # (what of the work directory is read once the step has ended, by the names' ends)


def tidy(work):
    """the step's work directory `work` with its records alone: each stage's log, the events, the summaries, the step's and each bus's (autoroute and
    chain_after_bus read them). The boards the stages handed one another are none of them, nor are the models and captures: gigabytes on a large
    board, and a reader who looks for the result found a hundred boards beside it"""
    for d, dirs, files in os.walk(work, topdown=False):
        for f in files:
            if not f.endswith(KEPT):
                os.remove(os.path.join(d, f))
        for s in dirs:
            p = os.path.join(d, s)
            if os.path.islink(p):
                os.remove(p)
            elif not os.listdir(p):
                os.rmdir(p)


def class_pairs_setting(board, log=None):
    """WHICH NETS OF BOARD ARE PAIRS, where the ends of their names do not say it (board_pairs), and the sizes that a net class gives its pairs
    (net_queries.board_class_pairs), as the setting pairs.DECLARED: each named by its P net without the
    polarity, no other net's name, its nets by the whole route's name and by their full ones, and how far apart the class puts the two legs, centre
    to centre, and how wide it draws them; and the couples that are no pair for all their names. '' where there is nothing to say"""
    from board_pairs import board_pairs
    from kicad_parser import parse_kicad_pcb
    from net_queries import board_class_pairs
    from coherent_nets import net_keys
    from pairs import pair_names
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    names = [n.name for n in pcb.nets.values() if n.name and n.pads]
    its = board_pairs(pcb)
    none = {frozenset((q.p, q.n)) for q in its.none}
    got = [g for g in board_class_pairs(board, names) if frozenset((g['p'], g['n'])) not in none]
    legs = {n for g in got for n in (g['p'], g['n'])}
    ends = {frozenset(pr) for pr in pair_names(names).values()}
    said = [q for q in its.pairs if q.p not in legs and q.n not in legs and frozenset((q.p, q.n)) not in ends]
    if said and log is not None:
        log('route_bus: pairs that the ends of their names do not tell: ' + '; '.join(f'{q.p} / {q.n} ({q.why})' for q in said))
    got += [{'p': q.p, 'n': q.n, 'class': None, 'width': None, 'gap': None} for q in said]
    if not got and not none:
        return ''
    keys, out, by = net_keys(pcb), [], collections.Counter()
    for q in its.none:
        out += [[None, p, n, None, None] for p, n in dict.fromkeys(((keys.get(q.p, q.p), keys.get(q.n, q.n)), (q.p, q.n)))]
    taken = set(names) | set(keys.values())
    for g in got:
        if g['class'] is not None:
            by[g['class'] + (' (by their names)' if g.get('named') else ''), g['width'], g['gap']] += 1
        space = round(g['width'] + g['gap'], 6) if g['width'] and g['gap'] else None
        for p, n in dict.fromkeys(((keys.get(g['p'], g['p']), keys.get(g['n'], g['n'])), (g['p'], g['n']))):
            i = None if g['class'] is None else next((i for i in range(len(p)) if p[i] in 'Pp+' and p[:i] == n[:i] and p[i] != n[i:i + 1]), None)
            base = (p[:i].rstrip('_-.') + p[i + 1:]) if i else p + '~'
            while not base or base in taken:
                base += '~'
            taken.add(base)
            out.append([base, p, n, space, g['width'] and round(g['width'], 6)])
    if by and log is not None:
        log('route_bus: pairs the project declares by net class: ' + '; '.join(
            f'{n_} of {c_} (width {w_}, gap {g_})' for (c_, w_, g_), n_ in sorted(by.items(), key=str)))
    return json.dumps(out)


def class_spaced(run_rules, board, src, dest):
    """`run_rules` with how far apart the net class of the pairs between `src` and `dest` puts a pair's legs (rules.pair_space), the widest of them;
    itself where no class of theirs asks more than the run's own gap"""
    import dataclasses
    import pairs as _pairs_d
    if not _pairs_d.declared():
        return run_rules
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    ends = set(str(dest).split('+'))
    names = {n.name for n in pcb.nets.values() if n.name and src in (at := {p.component_ref for p in n.pads}) and at & ends}
    space = _pairs_d.space_of(names)
    return dataclasses.replace(run_rules, pair_space=space) if space and space > run_rules.track + run_rules.pair_gap else run_rules


def _route_buses(board, out, work, buses, k, inproc, log, json_out, pack=False, **sizes):
    from kicad_parser import parse_kicad_pcb
    from copy_board import copy_board
    import awx_settings
    import negotiated_buses
    told = lambda buses: dict(groups={of: [f'{s}:{d}' for s, d in its] for of, its in bus_groups(buses).items()})      # noqa: E731
    bus_events.emit('step', 'start', board=board, out=out, k=k,
                    buses=None if buses is None else [f'{s}:{d}' for s, d in buses], sizes=sizes, **(told(buses) if buses else {}))
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    plan = None
    if buses is None:
        plan = bus_plan(pcb, resolve_rules(board, log=lambda *a_, **k_: None, **sizes))
        for ln in plan_lines(plan):
            log('route_bus: ' + ln)
        buses = [(b['src'], b['dest']) for b in plan['buses']]
        bus_events.emit('step', 'plan', buses=plan['buses'], left=plan['left'], router=plan['router'], **told(buses))
        router = plan['router']
    else:
        # (the buses named: their groups' router buses all the same, where asked for -- router_buses, _router_on)
        router = router_buses(pcb, buses) if _router_on() else []
        for r_ in router:
            log(f"route_bus: router bus {r_['src']} -> {r_['dest']}, {r_['nets']} nets ({', '.join(r_['names'])})")
    import autoroute as ar
    groups, large = bus_groups(buses), sum(1 for n_ in pcb.nets.values() if n_.name and len(n_.pads) >= 2) > ar.MANY_NETS
    cur, runs, codes, routers, unheld = board, [], [], [], []
    run_sizes = sizes
    # THE PAIRS NO BUS HAS GO FIRST: led out of the arrays while their balls are bare (served_pairs.led_first)
    import served_pairs
    its_arrays, board_rules_ = [r_ for s_, d_ in buses for r_ in [s_] + d_.split('+')], awx_settings.get(ESCALATION_SETTING) == 'board'
    if buses:
        bus_events.doing('the pairs no bus routes led out of their arrays, before the buses')
    first, led = served_pairs.led_first(board, work, buses, sizes, board_rules_, log)
    cur = first

    # (every bus's lanes on every copper layer: the setting each bus's process takes, unless the caller named them)
    env_ = awx_settings.environ()
    env_.setdefault('ROUTE_LAYERS', all_layers(pcb))
    if pack:
        # (--pack: BUS_PACK, the setting every bus's whole route reads after its round's lay -- a bus's process takes
        # the run's settings as its environment, negotiated_buses._env0; a harness sets it there with no flag)
        env_['BUS_PACK'] = '1'
    with awx_settings.given(env_):
        for s, grp in groups.items():
            name = file_name(f'{s}-{"_".join(bus_name(g_, s) for g_ in grp)}', '_.-+~')
            parts = list(dict.fromkeys([s] + [r_ for _s, d_ in grp for r_ in d_.split('+')]))
            # THE GROUP'S SIZES, the step's raised to the rule regions its parts stand in (region_sizes) -- `sizes`
            # for every stage of the group below: its ends, its lanes, its rungs, its router buses, its ties
            sizes = region_sizes(board, pcb, parts, run_sizes, log)
            # (...and the rules those sizes cannot hold, each named in the summary: net_rules)
            unheld += [dict(x_, group=s) for x_ in (sizes.get(REGION) or {}).get('not_obeyed') or ()]
            refuse_unheld(sizes)

            def lay(tag, first=(), after=None):
                return _lay_group(work, tag, s, grp, cur, sizes, router, board, groups, k, inproc, log, first, after)

            def look(its):
                """what _lay_group returned, with the other pads its lanes lead to joined, and the nets they left no way"""
                step_out, step_json, code, sj_, *more = its
                if os.path.isfile(step_out) and sj_.get('grade') and not sj_['grade'].get('dead'):
                    with _installed(_standing_sizes(cur, sj_, sizes)[0]):
                        step_out, step_json, sj_ = _other_pads(cur, step_out, step_json, sj_, grp, log, sizes)
                        step_out, step_json, sj_ = _shut_out(cur, step_out, step_json, sj_, grp, log, sizes)
                return (step_out, step_json, code, sj_, *more)
            # ...AND LAID AGAIN WITH WHAT ITS LAY TEACHES, where it teaches anything (_lay_taught), AND FROM ANOTHER START
            # where its lanes leave a net or a pad no way all the same (_other_starts)
            step_out, step_json, code, sj_, got, recs = _other_starts(look(_lay_taught(lay, work, name, env_, log, parts)), lay, look, work, name, log, 0 if large else OTHER_STARTS)
            routers += recs
            codes.append(code)
            for r_ in got or [dict(src=g_[0], dest=g_[1], exit=None, grade=None, summary=None) for g_ in grp]:
                runs.append(dict(src=r_['src'], dest=r_['dest'], exit=1 if r_['exit'] is None else r_['exit'],
                                 grade=r_['grade'], summary=r_['summary'], group=step_json))
            if os.path.isfile(step_out):
                cur = step_out
    sizes = run_sizes       # (the step's own again: a group's sizes were its group's)
    # THE TEETH of the served arrays' differential pairs (served_pairs), laid last, on the board every group, router
    # round and supply tie has finished: a pair no bus routes leaves its array as a pair, where it fits, and the chain's
    # pair step goes on from it -- the chain's re-fan leaves such a pair alone (autoroute.bus_handoff reads the record)
    teeth = None
    if led:
        cur = served_pairs.given_back(cur, os.path.join(work, 'given_back.kicad_pcb'), board, first, led, its_arrays)
    if runs:
        bus_events.doing('the other pairs no bus routes led out of their arrays')
        t_out = os.path.join(work, 'teeth.kicad_pcb')
        _fresh(t_out)
        teeth = served_pairs.lay_teeth(cur, t_out, before=board, arrays=its_arrays, sizes=sizes, board_rules=board_rules_, log=log)
        if teeth.get('board'):
            cur = teeth['board']
    if runs:
        # (THE PAIRS' LEGS as wide as their net class draws them, once all stands: pair_legs.widened)
        import board_rules
        import pair_legs
        bus_events.doing("the pairs' legs as wide as their class draws them")
        w_out, sizes_ = os.path.join(work, 'legs.kicad_pcb'), resolve_rules(board, log=lambda *a_, **k_: None, **sizes)
        _fresh(w_out)
        if pair_legs.widened(cur, w_out, sizes_.clearance, board_rules.edge_clear(pcb) or sizes_.clearance, board, log):
            cur = w_out
        bus_events.doing('the board handed on: its rules, and the pours the lanes cut')
    with contextlib.redirect_stdout(sys.stderr):
        copy_board(cur, out)
    HANDED_ON.add(out)
    # (OUT's package escapes in the group its board's rules lift a clearance for, counted: pair_rules)
    escaped = escape_stamp(out, log=lambda s_: log('route_bus: ' + s_)) if runs else None
    code = 1 if not runs else max(codes)
    # (OUT as it ships, as route.py's main ships its own: its project's floor lowered to the copper it carries -- an
    # escalated group's narrower tracks and vias graded at their sizes -- and the design rules' ledger of what it
    # carries below the sizes asked for, whatever net it laid it on, said in one line: shipped_rules)
    nets_, routed_ = set(), False
    for r_ in runs:
        try:
            s_ = json.load(open(r_['summary'])) if r_.get('summary') else {}
        except (OSError, ValueError):
            s_ = {}
        nets_ |= set(s_.get('routed') or []) | set(s_.get('refused') or {})
        routed_ = routed_ or bool(s_.get('routed'))
    # (...and the teeth' nets: their tracks stand at the pair step's width)
    nets_ |= {n_ for t_ in (teeth or {}).get('teeth') or () for n_ in t_['legs']}
    # (...and the router buses' nets route.py connected: copper the step ships as well)
    for rec_ in routers:
        got_ = {n_ for b_ in rec_.get('buses') or () for n_ in b_['nets']} - set(rec_.get('open') or ())
        if not rec_.get('skipped'):
            nets_ |= got_
            routed_ = routed_ or bool(got_)
    rules_ = resolve_rules(board, log=lambda *a_, **k_: None, **sizes)
    install_escalation(board, rules_)
    # (...where a net was routed: a step that hands the board on as it came leaves its project as it came too --
    # stamped all the same, a board no bus had touched shipped with its floors lowered to the sizes asked for. And a
    # project that cannot be written is said, as route.py's main says it: OUT stands)
    design = None
    if routed_:
        try:
            design = shipped_rules(out, board, sorted(nets_), rules_, log)
        except Exception as e:      # noqa: BLE001
            log(f'route_bus: OUT\'s project floor NOT written ({type(e).__name__}: {e})')
    # (THE POURS THE STEP CUT, their cost said once, on the board it hands on: pours.cut_pours. No part of any grade:
    # the later steps join the pieces, and a verdict here would send a board that ends whole to a rung)
    cuts, no_cuts = None, None
    if runs:
        import pours
        try:
            cuts, no_cuts = pours.cut_pours(out, board)
        except Exception as e:      # noqa: BLE001
            no_cuts = f'{type(e).__name__}: {e}'
        log('route_bus: pours cut by the step: '
            + (f'not counted ({no_cuts})' if cuts is None else '; '.join(pours.said(c_) for c_ in cuts) or 'none')
            + (' -- a cost, no part of the verdict' if cuts else ''))
    slants = slanted(out, board, log) if runs else []
    lengths = lengths_said(out, nets_, log) if runs else []
    import one_layer
    bytes_ = one_layer.on_board(out, [r_.get('group') for r_ in runs], log)
    with open(json_out or os.path.join(work, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(board=board, out=out, buses=runs, plan=plan, exit=code, design_rules=design, router=routers, odd_angle_tracks=len(slants),
                       pours_cut=cuts if cuts is not None else dict(skipped=no_cuts),
                       pairs_first={r_: [list(p_) for p_ in ps_] for r_, ps_ in led.items()},
                       pair_teeth=(teeth or {}).get('teeth') or [], pair_teeth_left=(teeth or {}).get('left') or [],
                       **({'rules_not_obeyed': unheld} if unheld else {}),
                       **({'length_groups': lengths} if lengths else {}),
                       **({'bytes': bytes_} if bytes_ else {}),
                       **({'escape_group': escaped} if escaped else {})),
                  f, indent=1)
    if not runs:
        log('route_bus: no bus found -- OUT is the board as it came')
    bus_events.emit('step', 'end', status=code, out=out, summary=json_out or os.path.join(work, 'summary.json'))
    return code, [r['grade'] for r in runs]


def slanted(out, board, log):
    """THE STEP'S TRACKS AT NO MULTIPLE OF 45 DEGREES, longer than a step of the route grid, on the board OUT it hands on, whatever laid them; those of BOARD,
    the board it was given, are their author's (geometry_utils.odd_angle_tracks). Said with the net, the layer and the length of each: the chain counts them
    on the board that ships, and a run that ends with the bus step ended with two that nobody had counted"""
    from geometry_utils import odd_angle_tracks
    pcb = parse_kicad_pcb_quiet(out)
    got = [(pcb.nets[s.net_id].name if s.net_id in pcb.nets else '', s.layer, round(mm, 3))
           for mm, _off, s in odd_angle_tracks(pcb, _route_grid(pcb), before=parse_kicad_pcb_quiet(board))]
    log(f'route_bus: tracks at no multiple of 45 degrees: {len(got) or "none"}'
        + (' -- ' + ', '.join(f'{n} {L} {mm:g} mm' for n, L, mm in got[:12]) + (', ...' if len(got) > 12 else '') if got else ''))
    return got


def lengths_said(out, names, log):
    """THE LENGTHS THE BOARD'S OWN RULES ASK OF THE BUSES' NETS, group by group, on the board OUT the step hands on (check_drc.length_groups, the grade's
    own reading): every group of a length or a skew rule with one of NAMES in it (full, or as the whole route says them) -- how long its nets are, where the
    rule wants them, and what each lacks or has too much. The lanes are laid with no length target (net_rules names the rules, `rules_not_obeyed`), and a grade
    has one row a net: neither says how much meander a group needs, nor which one net keeps all others waiting. No part of any verdict"""
    if not os.path.isfile(os.path.splitext(out)[0] + '.kicad_dru'):
        return []
    from check_drc import length_groups
    from coherent_nets import namer
    pcb = parse_kicad_pcb_quiet(out)
    sn = namer(pcb)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = length_groups(pcb, out, {i for i, n in pcb.nets.items() if n.name and (n.name in names or sn(n.name) in names)})
    except Exception as e:      # noqa: BLE001 -- (said, and no reason to hold the board back)
        log(f'route_bus: the lengths the board\'s rules ask: not read ({type(e).__name__}: {e})')
        return []
    for g in got:
        u, v = g['unit'], sorted(g['lengths'].values())
        ask = (f'{g["min"] or 0:g} to {g["max"]:g} {u}' if g['max'] is not None else f'{g["min"]:g} {u} or more') if g['kind'] == 'length' else \
            f'no shorter than the longest by {"more than " + format(g["max"], "g") if g["max"] is not None else "less than " + format(g["min"], "g")} {u}'
        n_ = len(v) + len(g['unmeasured'])
        if g['kind'] == 'skew' and g['unmeasured']:
            log(f"route_bus: lengths, rule '{g['rule']}' ({ask}): {len(g['unmeasured'])} of its {n_} nets not joined by tracks yet, so none is graded")
            continue
        most = 16
        said = '; '.join(f'{len(g[k])} {w}: ' + ', '.join(f'{sn(n)} {d:.2f}' for n, d in sorted(g[k].items(), key=lambda t: (-t[1], t[0]))[:most])
                         + (f' and {len(g[k]) - most} more' if len(g[k]) > most else '') for k, w in (('lacks', 'too short by'), ('over', 'too long by')) if g[k])
        log(f"route_bus: lengths, rule '{g['rule']}' ({ask}): " + (f'{n_} nets of {v[0]:.2f} to {v[-1]:.2f} {u}' if v else f'{n_} nets')
            + (f', {len(g["unmeasured"])} not joined yet' if g['unmeasured'] else '') + (f' -- {said}' if said else ' -- all as asked' if v else ''))
    return got


def _fresh(*paths):
    """an earlier run's outputs at these paths removed (a board with its siblings): a step that writes none must not
    leave them to be read as its own -- the next step's board, its summary's nets"""
    from copy_board import SIBLING_EXTS
    for p_ in paths:
        for q_ in [p_] + ([p_[:-len('.kicad_pcb')] + e_ for e_ in SIBLING_EXTS] if p_.endswith('.kicad_pcb') else []):
            if os.path.isfile(q_):
                os.remove(q_)


@contextlib.contextmanager
def _installed(run_rules):
    """THE RUN'S SIZES THIS PROCESS'S, while a group is routed from it -- as each bus's own process has them
    (route_bus). The driver lays no lane, but it merges the buses' boards and stamps the merged project's floor at
    the chain's sizes (negotiated_buses.merge, fanout_from_plan.copy_pro) and grades the merged board: under the
    chain's own defaults that stamp was 0.1 clearance, a 0.1 track, a 0.25 / 0.15 via whatever the run's sizes --
    lower-only, so a board routed at 0.2 handed on a project that said 0.1, graded there and read there by the
    next step"""
    import awx_settings
    import rules as _rules
    prev = _rules.active()
    _rules.install(run_rules)
    # (a rung without the mask openings is one for every process started from it, each of which resolves its own rules)
    try:
        with contextlib.nullcontext() if run_rules.openings else awx_settings.given({**awx_settings.environ(), MASK_OPENINGS: '0'}):
            yield
    finally:
        _rules.install(prev)


def held_rules(run_rules, sizes):
    """`run_rules` with the minimums a group's rules file holds its copper to (`sizes`' REGION, region_sizes): the
    track-width minimum (track_floor) and the via's (via_floor, drill_floor, ring_floor), which no rung and no stage
    steps below. `run_rules` itself where it holds none"""
    import dataclasses
    reg = sizes.get(REGION) or {}
    held = {}
    if reg.get('track_width'):
        held['track_floor'] = max(float(reg['track_width']), run_rules.track_floor)
    for k_, f_ in (('via_diameter', 'via_floor'), ('via_drill', 'drill_floor'), ('annular', 'ring_floor')):
        if (reg.get('via') or {}).get(k_):
            held[f_] = max(float(reg['via'][k_]), getattr(run_rules, f_))
    if reg.get('pairs'):
        # (the kinds of nets the board's rules space apart, pair by pair: pair_rules, rules.pair_view)
        held['pairs'] = reg['pairs']
    return dataclasses.replace(run_rules, **held) if held else run_rules


@functools.lru_cache(maxsize=8)
def _pads_that_open(board, _written, clearance):
    """how many pads of BOARD ask more than `clearance` by their mask openings, and more than their own clearance"""
    pcb = parse_kicad_pcb_quiet(board)
    return sum(1 for ps in pcb.pads_by_net.values() for p in ps
               if p.mask_reach > max(clearance, p.local_clearance or 0.0) + 1e-6)


def _ladder(board, sizes):
    """(the run's rules, its escalation policy's name, the rungs below the sizes asked for) of BOARD at `sizes`.
    THE MASK GOES FIRST: where pads of the board ask the lanes for more room than the clearance by their solder-mask
    openings (py_router/mask_openings), the first rung is the run's own sizes without them. An opening is no copper, no
    net stays open for one and none is laid finer for one: a lay that kept off them by 0.002 mm walled one net in, and
    three rungs of finer tracks did no better, where the same sizes without them were clean"""
    run_rules = resolve_rules(board, log=lambda *a_, **k_: None, **step_sizes(sizes))
    # (a group's rules file holds its tracks and its vias, the run's and every rung's: region_sizes)
    # (the group as it was asked for, on whatever rung it is asked: the rungs are told by their number)
    run_rules = dataclasses.replace(held_rules(run_rules, sizes), openings=1.0)
    policy = install_escalation(board, run_rules)
    # (a few such pads -- fiducials, a connector's shield -- shut no bus in)
    asks = _pads_that_open(board, os.path.getmtime(board), run_rules.clearance) >= MIN_BUS_NETS
    first = [dataclasses.replace(run_rules, openings=0.0, source='the run\'s sizes, the mask openings not kept',
                                 notes=("not kept out of the pads' mask openings",))] if asks else []
    return run_rules, policy, first + escalation_ladder(run_rules, board)


def _below(rungs):
    """`rungs` as a group's ends take the rungs below its own sizes: [(the lanes' track, the via)]"""
    return [(r.track, r.via_size) for r in rungs if r.openings]


def _no_room(sj):
    """whether a group's summary SJ is of a run whose ends found a bus no room at its sizes, and room on a rung
    below (negotiated_buses.ENDS_NO_ROOM): nothing routed, and the rungs' to answer"""
    import negotiated_buses as nb_
    return (sj.get('ends') or {}).get('exit') == nb_.ENDS_NO_ROOM


def _group_key(sj):
    """a group's result as its escalation compares them: (nets open, violations, balls walled in), the fewest best --
    a group with no grade, one whose check gave no verdict, or one a bus of which wrote no board (its nets are in no
    grade: `dead`), the worst"""
    g = sj.get('grade')
    if not g or g.get('dead') or g['drc']['n'] is None:
        return (math.inf, math.inf, math.inf)
    return (len(g['open']), g['drc']['n'], len(g['walled']['walled']))


def _bus_nets(r):
    """the nets (the whole route's names) of a bus by its entry `r` in a group's summary -- those it routed and those
    it put back as they came -- or None where its step wrote no summary"""
    try:
        s_ = json.load(open(r['summary']))
    except (OSError, ValueError, TypeError, KeyError):
        return None
    return set(s_.get('routed') or []) | set(s_.get('refused') or {})


def _by_bus(sj):
    """{(source, destination): its entry} of the buses in a group's summary"""
    return {(r_.get('src'), r_.get('dest')): r_ for r_ in sj.get('buses') or []}


def _failed_buses(sj, grp):
    """the buses of group GRP [(src, dest)] whose nets the group's summary SJ has open, and with each those that lay a net of its as well (line_buses: routed again without the
    other, the one lane of a line had its end laid anew beside the other's) -- or None where its result
    is not open nets of its buses alone: no grade, a violation, a ball walled in, a bus that wrote no summary, an
    open net no bus has. Those are the whole group's to answer"""
    g = sj.get('grade')
    if not g or g.get('dead') or g['drc']['n'] is None or g['drc']['n'] or g['walled']['walled'] or not g['open']:
        return None
    by_bus = _by_bus(sj)
    # (the grade names a net by its FULL name (open_on), a bus's summary by the whole route's (net_keys): read by the
    # one name only, a board whose nets carry a sheet path never had a bus fail alone, and every rung laid its whole
    # group again)
    from coherent_nets import net_keys
    with contextlib.redirect_stdout(sys.stderr):
        keys = net_keys(parse_kicad_pcb_quiet(sj['board']))
    nets = {b: _bus_nets(by_bus.get(tuple(b))) for b in grp}
    if None in nets.values():
        return None
    left = {keys.get(n_, n_) for n_ in g['open']}
    if left - set().union(*nets.values()):
        return None
    again = set(left)
    while True:
        failed = [b for b in grp if nets[b] & again]
        more = set().union(*(nets[b] for b in failed)) if failed else set()
        if more <= again:
            return failed or None
        again |= more


def _kept(board, out, sj, failed, path):
    """PATH: the group's board OUT (its summary SJ) with the buses FAILED's nets as BOARD, the board the group came in
    with, has them -- their lanes and their escapes taken off, the copper they came with put back (put_back) -- and
    no longer protected: the board those buses are routed on again, every other bus's copper as it stands. Returns
    the nets put back (full names)"""
    import negotiated_buses as nb_
    from copy_board import copy_board
    from protected_nets import pro_path_for_board, read_protected_nets
    by_bus = _by_bus(sj)
    short = set().union(*(_bus_nets(by_bus[tuple(b)]) for b in failed))
    with contextlib.redirect_stdout(sys.stderr):
        copy_board(out, path)
        pcb = parse_kicad_pcb_quiet(board)
    back = others_full(pcb, short)
    put_back(path, board, pcb, back)
    pro = pro_path_for_board(path)
    if os.path.isfile(pro):
        nb_._set_protected(pro, {n_: v_ for n_, v_ in read_protected_nets(pro).items() if n_ not in back})
    return back


def _bare_arrays(board, kept, failed, path):
    """PATH: the board KEPT without the copper it holds INSIDE the buses FAILED's ball arrays that BOARD, the board
    the group came in with, has not -- the other buses' escapes there, the field's: the board those buses' ends
    models are CAPTURED on. A bus's own run fans its array out for its capture among whatever copper stands there,
    and a ball it finds no way out for is no lane of the bus: on the kept board seven of one bus's 54 nets were lost
    so, before any model saw them. The group's model leaves that fanout out and measures every ball's menu on the
    kept board itself (group_ends.load_bus, BARE; served_balls), so the capture is made as on the board the group
    came in with, the kept buses' lanes beyond the arrays in its view. Returns the pieces taken off"""
    import group_ends as ge
    import make_bench as mb
    from copy_board import copy_board
    with contextlib.redirect_stdout(sys.stderr):
        copy_board(kept, path)
        pi = parse_kicad_pcb_quiet(board)
    boxes = []
    for r_ in sorted({s_ for s_, _d in failed} | {r_ for _s, d_ in failed for r_ in d_.split('+')}):
        fp = pi.footprints.get(r_)
        if fp is None or not is_array(fp):
            continue
        xs, ys = [p_.global_x for p_ in fp.pads], [p_.global_y for p_ in fp.pads]
        boxes.append((min(xs) - ge.BARE, min(ys) - ge.BARE, max(xs) + ge.BARE, max(ys) + ge.BARE))
    inb = lambda q: any(b_[0] <= q[0] <= b_[2] and b_[1] <= q[1] <= b_[3] for b_ in boxes)     # noqa: E731
    r3 = lambda q: (round(q[0], 3), round(q[1], 3))        # noqa: E731
    came = {frozenset((r3((s_.start_x, s_.start_y)), r3((s_.end_x, s_.end_y)))) | {s_.layer} for s_ in pi.segments}
    came |= {frozenset({r3((v_.x, v_.y)), 'via'}) for v_ in pi.vias}
    gone = [0]

    def off(token):
        def f(block):
            a_, b_, L_ = mb.block_geom(block, token)
            if not inb(a_) or (token == 'segment' and not inb(b_)):
                return False
            if (frozenset((r3(a_), r3(b_))) | {L_} if token == 'segment' else frozenset({r3(a_), 'via'})) in came:
                return False
            gone[0] += 1
            return True
        return f
    txt = open(path, encoding='utf-8').read()
    txt = mb.walk_blocks(txt, 'segment', off('segment'))
    txt = mb.walk_blocks(txt, 'via', off('via'))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(txt)
    return gone[0]


def _buses_left(sj, grp):
    """how many of the group's buses a result leaves to route again: those with a net open, or every one where it is not open nets of its buses alone (_failed_buses)"""
    failed = _failed_buses(sj, grp)
    return len(failed) if failed is not None else len(grp)


def _bus_rung(board, prev, failed, grp, out_i, json_i, k, inproc, log, nb, below, sizes_i):
    """ONE RUNG FOR THE BUSES THAT FAILED, the others kept: `prev` (the group's board that stands, its summary) with
    the buses FAILED's nets as they came (_kept: <OUT_I stem>.bus/kept.kicad_pcb), and those buses routed on it as a
    group of their own at `sizes_i` (negotiated_buses.route_grouped: their ends, their balls' fanout, their
    lanes -- every other bus's copper the board's, as any earlier step's; their captures on that board with their
    arrays bare, _bare_arrays: kept.bare.kicad_pcb). OUT_I is the whole group's board again;
    its summary JSON_I the whole group's: every bus of GRP, the kept ones as `prev` has them, and the grade of all of
    them on OUT_I against BOARD (board_grade). Returns (status, summary) -- the failed buses' own where they routed
    nothing (no room, no state: no board)"""
    prev_out, prev_sj = prev
    work_i = out_i[:-len('.kicad_pcb')] + '.bus'
    os.makedirs(work_i, exist_ok=True)
    kept = os.path.join(work_i, 'kept.kicad_pcb')
    _kept(board, prev_out, prev_sj, failed, kept)
    bare = os.path.join(work_i, 'kept.bare.kicad_pcb')
    _bare_arrays(board, kept, failed, bare)
    code_f, _g = nb.route_grouped(kept, out_i, failed, k, inproc, log, json_i,
                                  rungs_below=below, capture_board=bare, whole=grp, **sizes_i)
    try:
        sj_f = json.load(open(json_i))
    except (OSError, ValueError):
        sj_f = {}
    if not sj_f.get('grade') or not os.path.isfile(out_i):
        return code_f, sj_f
    new, old, gone, name = _by_bus(sj_f), _by_bus(prev_sj), {tuple(b) for b in failed}, lambda r_: bus_name((r_['src'], r_['dest']), grp[0][0])          # noqa: E731
    buses = [new[b] if b in gone and b in new else
             dict(src=b[0], dest=b[1], exit=None, routed=0, grade=None, summary=None) if b in gone else old[b]
             for b in map(tuple, grp)]
    dead = sorted(name(r_) for r_ in buses if not r_.get('summary'))
    # (the pads beside the arrays graded against the field the failed buses' lanes were laid on, as their own grade is)
    field_i = sj_f.get('field') if sj_f.get('field') and os.path.isfile(sj_f['field']) else None
    import negotiated_buses as nb_

    def nets_of(r_):
        # (a bus that wrote no board: its nets as the rung's group had them, else as the run before it had
        # them -- graded open where nothing of its lanes is laid, never left out of the grade)
        got_, b = _bus_nets(r_), (r_['src'], r_['dest'])
        if got_ is None and b in gone and field_i:
            got_ = nb_.dead_bus_nets(os.path.dirname(field_i), name(r_))
        if got_ is None and b in old:
            got_ = _bus_nets(old[b])
        return sorted(got_ or ())
    grade = board_grade(board, out_i, [(r_['src'], r_['dest'].split('+'), nets_of(r_)) for r_ in buses],
                        work_i, log=log, tag='group', **({'field': field_i} if field_i else {}))
    if dead:
        grade['dead'], grade['ok'] = dead, False
    code_i = max(code_f, nb_.group_status(buses))
    sj_i = dict(sj_f, board=board, buses=buses, grade=grade, exit=code_i,
                held=dict(board=prev_out, buses=[name(r_) for b, r_ in old.items() if b not in gone]), own=dict(
                    board=kept, buses=[bus_name(b, grp[0][0]) for b in failed], grade=sj_f.get('grade'), exit=code_f))
    with open(json_i, 'w', encoding='utf-8') as f:
        json.dump(sj_i, f, indent=1)
    return code_i, sj_i


def _escalated(board, step_out, step_json, code, sj, grp, k, inproc, log, nb, sizes):
    """(OUT, its summary's path, status, summary) of the group BOARD -> STEP_OUT as it stands, or escalated (route_buses:
    THE GROUP ESCALATED), each rung its own OUT and summary beside the group's, the escalation's record in the one
    that stands"""
    key0 = _group_key(sj)
    if key0 == (0, 0, 0):
        return step_out, step_json, code, sj
    if key0[0] == math.inf and not _no_room(sj):
        # (NO GRADE -- nothing routed (no capture, a search that ended with no field), or a check with no verdict: the
        # step's own result, named where it happened. The rungs answer nets a routed group left open; a run with no
        # result routed again at three more sizes was that run four times. BUT a group whose ends found a bus
        # NO ROOM at these sizes, and room on a rung below: that is the rungs' to answer, and it ended for them)
        return step_out, step_json, code, sj
    run_rules, policy, rungs = _ladder(board, sizes)
    say = lambda key_, sj_=None: ('no room at its sizes' if _no_room(sj_ or {}) else 'no result') \
        if key_[0] == math.inf else f'{key_[0]} open, {key_[1]} violation(s), {key_[2]} walled'  # noqa: E731
    if not rungs:
        log(f'route_bus: the fab escalation ({policy}): no rung below the sizes asked for -- the group stands '
            f'({say(key0)})')
        return step_out, step_json, code, sj
    best = (key0, 0, step_out, step_json, code, sj)
    res = lambda key_: None if key_[0] == math.inf else list(key_)  # noqa: E731

    tried = [dict(rung=0, **_rules_dict(run_rules), result=res(key0))]
    named = lambda its: [bus_name(b, grp[0][0]) for b in its]            # noqa: E731
    whole = frozenset(named(grp))
    for i, rr in enumerate(rungs, 1):
        # (THE BUSES THAT FAILED ALONE, where the board that stands has nets open by some of its buses and nothing
        # else amiss: the other buses' copper kept as it stands -- _bus_rung. Routed again whole, a rung laid every
        # bus anew at the finer sizes, and a bus that was clean a rung up came back with a net open: a three-bus
        # group had each bus clean at some rung and never all three at one. Else THE WHOLE GROUP: nothing stands yet
        # (no room at the sizes asked for), every bus failed, or a violation or a walled ball no one bus answers for)
        failed = _failed_buses(best[5], grp) if os.path.isfile(best[2]) else None
        if failed is not None and len(failed) == len(grp):
            failed = None
        who = frozenset(named(failed)) if failed else whole
        log(f'route_bus: === the fab escalation ({policy}), rung {i} of {len(rungs)}: {say(best[0], best[5])} on the board that stands -- '
            + (f'{", ".join(named(failed))} routed again alone, the other bus{"" if len(grp) - len(failed) == 1 else "es"} kept, '
               f'at {rung_line(rr)}' if failed else f'routed again whole at {rung_line(rr)}'))
        sizes_i = dict(sizes, track_width=rr.track, fanout_track_width=rr.fan_track, via_size=rr.via_size,
                       via_drill=rr.via_drill)
        out_i = step_out[:-len('.kicad_pcb')] + f'.rung{i}.kicad_pcb'
        json_i = step_json[:-len('.summary.json')] + f'.rung{i}.summary.json'
        # (the rung's outputs its own: a rung that writes none -- no capture, a model that ended with no answer --
        # left an earlier run's board and summary into the same OUT to be read as this rung's result)
        import shutil
        _fresh(out_i, json_i)
        shutil.rmtree(out_i[:-len('.kicad_pcb')] + '.bus', ignore_errors=True)
        with _installed(rr):
            if failed:
                code_i, sj_i = _bus_rung(board, (best[2], best[5]), failed, grp, out_i, json_i, k, inproc, log,
                                         nb, _below(rungs[i:]), sizes_i)
            else:
                code_i, _g = nb.route_grouped(board, out_i, grp, k, inproc, log, json_i,
                                              rungs_below=_below(rungs[i:]), **sizes_i)
                try:
                    sj_i = json.load(open(json_i))
                except (OSError, ValueError):
                    sj_i = {}
        key_i = _group_key(sj_i)
        tried.append(dict(rung=i, **_rules_dict(rr), result=res(key_i),
                          **(dict(buses=sorted(who)) if failed else {})))
        log(f'route_bus: rung {i}: {say(key_i, sj_i)}')
        # (THE BOARD THAT STANDS: the fewest nets open, then violations, then balls walled in -- and of two alike,
        # the one with FEWER BUSES LEFT TO ROUTE AGAIN, then the earlier. The earlier of two alike stood whatever
        # their buses: a group came in with a net open by each of two buses, a rung left two nets open by one of
        # them and the other clean, and the rung after it routed both again from the board the group came in with
        # -- the bus that rung had made clean came back with a net open, and the group shipped it)
        if (key_i, _buses_left(sj_i, grp), i) < (best[0], _buses_left(best[5], grp), best[1]) and os.path.isfile(out_i):
            best = (key_i, i, out_i, json_i, code_i, sj_i)
        if key_i == (0, 0, 0):
            break
    key_b, i_b, out_b, json_b, code_b, sj_b = best
    sj_b['escalation'] = dict(policy=policy, kept=i_b, rungs=tried)
    with open(json_b, 'w', encoding='utf-8') as f:
        json.dump(sj_b, f, indent=1)
    log('route_bus: the fab escalation: ' + (f'rung {i_b} stands ({say(key_b)}; {rung_line(rungs[i_b - 1])})' if i_b
                                             else f'no rung did better -- the sizes asked for stand ({say(key0)})'))
    return out_b, json_b, code_b, sj_b


# (mm: two tracks of one net nearer than this meet, pad_join)
EPS_JOIN = 1e-3
# the protection a router bus's net carries once route.py has connected it (#521): no later step's rip takes it, and
# the chain's fanouts leave its pads alone (autoroute.bus_handoff reads every net the step protected)
ROUTER_PROTECT = 'router bus'
# (route.py's setting of its improvement gate: '0' keeps a run whatever its copper cut)
ROUTE_GATE = 'KICAD_IMPROVEMENT_GATE'
PLAN_WHOLE = 'KICAD_PLAN_WHOLE'       # (route.py: the run counts only whole, the file that names the nets with no way: env_knobs)
# the step's sizes route.py is given for the router buses' nets: the ones the chain's route passes give it
ROUTER_SIZES = ('clearance', 'clearance_ceiling', 'track_width', 'via_size', 'via_drill')
# the hold a ball's kept way carries while route.py routes round it (_router_step): no rip takes it; lifted after
WAY_HOLD = 'router way'
# ...and the one the legs of the board's pairs carry while it routes a net of none of them
PAIR_HOLD = 'router pair'


def _route_costs(pcb):
    """(the copper layers of `pcb`, what a track on each costs route.py: router_args)"""
    import autoroute as ar
    from kicad_parser import pour_zones
    layers = list(pcb.board_info.copper_layers)
    solid = {z.layer for z in pour_zones(pcb.zones or []) if not z.in_footprint and z.net_name} - {layers[0], layers[-1]}
    return layers, [1.0, 1.5] if len(layers) == 2 else [ar.PLANE_FALLBACK_COST if L in solid else 1.0 for L in layers]


def router_args(pcb, sizes):
    """ROUTE.PY'S ARGUMENTS for the router buses' nets, as the chain's FIRST route pass gives them (autoroute.
    route_passes; the bus step routes them before any pass of the chain): the step's sizes the chain gives route.py
    (ROUTER_SIZES: the clearance, the track, the via -- the hole and edge floors route.py resolves from the board, as
    in the chain: given its --hole-to-hole-clearance, route.py stamped that floor in the project, and two of the
    field's plane drops, laid closer, read as a violation the board did not have), every copper layer -- an inner one
    that carries a pour at the price the chain's steps give a plane after a bus step (autoroute's
    PLANE_FALLBACK_COST, costs_after_bus: a plane carries only what could not route without it), two layers at 1 and
    1.5 --, autoroute's grid (0.05 mm where a part it fans out has a pitch of GRID_FINE_PITCH or less, else 0.1), and
    no BGA exclusion zone: the nets leave from escapes inside an array.
    A POUR STAYS JOINED TO ITS LOADS BY ROUTE.PY'S OWN GUARD (#1260): its plane nets are no nets of the call, so an
    island the call could only cut is an obstacle to it (its pour barriers), and a pour its copper cut nonetheless --
    an island it was let across, a routed net's escape inside it -- is named by its audit of the board it ships
    (`pour_cuts`) and judged by the step's grade, as a pour the lanes cut is (_router_step). Kept off the
    inner pours instead, on a board whose two inner layers are both poured the router left one of a row part's three
    leftover nets open on the surfaces and the group was laid again a rung down at the advanced tier's sizes; across
    the planes route.py joined all three, the group clean at the sizes asked for"""
    layers, costs = _route_costs(pcb)
    out = ['--no-bga-zones', '--layers', *layers, '--layer-costs', *(f'{c:g}' for c in costs),
           '--grid-step', f'{_route_grid(pcb):g}']
    for n in ROUTER_SIZES:
        if sizes.get(n) is not None:
            out += ['--' + n.replace('_', '-'), f'{sizes[n]:g}']
    return out + step_escalation()


def step_escalation():
    """THE STEP'S OWN POLICY AS ROUTE.PY TAKES IT, for every route step it runs: under the board's own rules such a one goes no finer than the board allows and lowers nothing in the project. Left to
    route.py's default one set three 0.25 mm vias on a board that allows 0.45 and lowered the project's hole distance, by which the step then graded its board clean: the chain refused it, and
    half an hour's lanes with it"""
    import awx_settings
    policy = awx_settings.get(ESCALATION_SETTING)
    return ['--escalation', policy] if policy else []


def _standing_sizes(board, sj, sizes):
    """(rules, sizes) of the run whose board stands for a group (its summary SJ, from BOARD): the rung its fab
    escalation kept (_escalated), else the sizes asked for"""
    run_rules, _pol, rungs = _ladder(board, sizes)
    i = int((sj.get('escalation') or {}).get('kept') or 0)
    if 0 < i <= len(rungs):
        rr = rungs[i - 1]
        return rr, dict(sizes, track_width=rr.track, fanout_track_width=rr.fan_track, via_size=rr.via_size,
                        via_drill=rr.via_drill)
    return run_rules, dict(sizes)


def _transplant(path, src, pcb, names):
    """`path` with the copper of the nets `names` (full names) exactly as the board `src` (parsed: `pcb`) has it --
    theirs on `path` taken off, every track and via of theirs on `src` put on, as written. For copper a router laid on
    that same board, legal there: put_back's own clearance test reads a round pad as its box, and dropped the last
    piece of a route into a pin header beside the next pin, the net open"""
    import braid as te
    ids = {i for i, n in pcb.nets.items() if n.name in set(names)}
    txt = open(path, encoding='utf-8').read()
    for tok in ('segment', 'via'):
        txt = te.strip_net_items(txt, tok, ids, names)
    s_txt = open(src, encoding='utf-8').read()
    blocks = [b for tok in ('segment', 'via') for b in net_blocks(s_txt, tok, ids, names)]
    end = txt.rstrip().rfind(')')
    txt = txt[:end].rstrip() + '\n' + ''.join(f'  {b}\n' for b in blocks) + txt[end:]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(txt)
    return len(blocks)


#: a tie step's ties are graded again this many times at most, what they still cut or wall answered each time
#: (_tie_gate)
TIE_LAPS = 3
SHUT_IN_LAPS = 2     # how often a net laid whole is asked for again, each time with the nets whose pads its ways shut in (let_out)


#: the step's side processes at once, at most (beside): with the process that starts them, a job's share of a
#: machine -- four
SIDE_PROCS = 3
_SIDE = threading.BoundedSemaphore(SIDE_PROCS)
_ALONE = threading.Lock()       # (one plan of the route step after another, where the machine has no memory for two: plan_boxed_start)


def beside(fn):
    """FN() STARTED on a thread of its own, at most SIDE_PROCS of them running at once; returns the call that waits
    for it and gives what it returned (and raises what it raised). For a piece of the step's work that waits on a
    PROCESS of its own -- a checker, route.py's plan asked of a board -- while the step does other work that reads
    nothing of it: a group's supply ties asked the route step's plan of two boards and graded one of them, each
    waiting for the one before, the plan 100 s a board on a three-bus board with the other cores idle. FN runs its
    process and reads that process's files, no more: the step's settings (awx_settings.given), its rules and a
    redirected stdout are this whole process's, not a thread's -- whatever FN needs of them is read before it is
    started"""
    got = {}

    def run():
        with _SIDE:
            try:
                got['value'] = fn()
            except BaseException as e:      # noqa: BLE001  (raised again where the answer is asked for)
                got['error'] = e
    t = threading.Thread(target=run)
    t.start()

    def wait():
        t.join()
        if 'error' in got:
            raise got['error']
        return got['value']
    return wait


def plan_boxed(path):
    """THE NETS THE ROUTE STEP'S PLAN FINDS NO WAY FOR on the board `path` {net name}: the chain's route step plans
    its nets together before it routes any (plan_together), and a net with no way at all in that plan -- on its
    grid, at its sizes, the planes priced as the chain prices them after a bus step -- is walled in for it, whatever
    a finer measure says. route.py's own first round of that plan, ended before it routes (KICAD_PLAN_ONLY). None
    where the check did not run"""
    return plan_boxed_start(path)()


def plan_net(name, ids):
    """the net id (of `ids` {net name: id}) a name of the plan's answer stands for: a net's own name, or a supply
    pad's ('NET at REF.PAD', plan_boxed) -- its net's"""
    return ids[name] if name in ids else ids.get(name.rsplit(' at ', 1)[0])


def plan_boxed_start(path, pads=False, verdict=False, lay=(), parted=False, joint=False):
    """plan_boxed's check of the board `path` STARTED, its route.py running beside the caller (beside); returns the
    call that waits for it and gives plan_boxed's answer. The board is read and the run's rules and settings taken
    here, by the caller; the process and its report are all that runs beside it. What reading the board prints (the
    parser's warning of a board's net-tagged art) is printed by that call, before its answer -- where plan_boxed
    printed it: a run's lines keep the order they had with one check after another.

    With `pads`, THE SUPPLY PADS THAT PLAN FINDS NO PLACE FOR A VIA are asked with the nets, 'NET at REF.PAD' (the
    answer's `pads()`, once the answer is in): the chain's route step gives the supply pads their vias in that same
    plan (plan_together), and the plan asked
    without them read a board as fine on which a rail's tie ran through the one gap two capacitor pads of another
    rail had for a via -- the route step's plan then had no via for either, the plane step no strap, and the net
    shipped open. What the route step will ask of the board, the step that lays the rails' ties asks.

    `verdict`: THE NETS WITH NO WAY ALONE (KICAD_PLAN_BOXED_ONLY) -- the same answer, the plan's other findings (its
    ways, its supply pads) not asked: a net has no way where its first leg has none, which no other net's route
    decides, so each leg is searched once and no route is priced or kept. For a caller that reads nothing else.

    `parted`: THE NETS WHOSE PIECES HAVE NO WAY TO ONE ANOTHER as well (the answer's `parted()`, once the answer is in): a rail of ten pads reads as one with a way
    as soon as two of them meet, and a lane between the others left them in two rooms.

    `joint`: WHAT THE WHOLE PLAN LEAVES OUT, all its rounds, at the finest sizes the chain's last passes draw (the answer's `left()`, once the answer is in): every net and every supply
    pad that has no whole way there beside all the others'. Each of two may have one by itself and the two of them not.

    `lay` [net name]: THE COPPER OF THESE NETS IN THE WHOLE PLAN, all its rounds (KICAD_PLAN_COPPER; the answer's
    `copper()` {net name: {'tracks', 'vias'}}, for those of them with a whole route): for a step that lays them alone,
    where the plan of the chain's route step would have them, the others finding their ways beside them"""
    import shutil
    import subprocess
    import autoroute as ar
    import awx_settings
    import field_ties
    import rules as _rules
    from freed_memory import side_by_side
    from kicad_parser import pour_zones
    from list_nets import escalation_rungs
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        pcb = parse_kicad_pcb_quiet(path)
    R = _rules.active()
    track, via, clear = _cage_rung(pcb) if joint else (R.track, R.via_size, R.clearance)
    drill = min([R.via_drill, *(r_['via_drill'] for r_ in escalation_rungs(len(pcb.board_info.copper_layers), extra_floors=_rules.rung_floors() or None)[-1:])]) if joint else R.via_drill
    layers = list(pcb.board_info.copper_layers)
    solid = {z.layer for z in pour_zones(pcb.zones or []) if not z.in_footprint and z.net_name} - {layers[0], layers[-1]}
    costs = [1.0, 1.5] if len(layers) == 2 else [ar.PLANE_FALLBACK_COST if L in solid else 1.0 for L in layers]
    tmp = tempfile.mkdtemp(prefix='plan_boxed.', dir=os.path.dirname(os.path.abspath(path)))
    rep = os.path.join(tmp, 'plan.json')
    argv = [sys.executable, '-X', 'utf8', os.path.join(field_ties.PYR, 'route.py'), path, '--output',
            os.path.join(tmp, 'out.kicad_pcb'), '--nets', '*', '--no-bga-zones', '--layers', *layers,
            '--layer-costs', *(f'{c:g}' for c in costs), '--grid-step', f'{_route_grid(pcb, first=True):g}',
            '--clearance' if keeps_board_rules() else '--clearance-ceiling', f'{clear:g}', '--track-width', f'{track:g}',
            '--via-size', f'{via:g}', '--via-drill', f'{drill:g}', *step_escalation()]
    env = dict(awx_settings.environ(), KICAD_PLAN_TOGETHER='1', KICAD_PLAN_ONLY=rep, **({} if joint else {'KICAD_PLAN_ROUNDS': '1'}))
    if not pads and not joint:
        env['KICAD_PLAN_TAPS'] = '0'
    if verdict:
        env['KICAD_PLAN_BOXED_ONLY'] = '1'
    if parted:
        env['KICAD_PLAN_PARTED'] = '1'
    if lay:
        del env['KICAD_PLAN_ROUNDS']
        # (its longer rounds are for the last nets that find no place in it: on a board of 400 nets they were half of the three minutes each such question took)
        env.update(KICAD_PLAN_COPPER=json.dumps(sorted(lay)), KICAD_PLAN_LEAVES='1')

    found, no_via, copper, apart, left = {}, set(), {}, set(), set()
    g_, box = _route_grid(pcb, first=True), getattr(pcb.board_info, 'board_bounds', None) or (0.0,) * 4
    # (what the plan's process comes to hold: half a gigabyte, and some twenty-four bytes a cell of its grid on every layer -- on a large board gigabytes)
    holds = (1 << 29) + 24 * len(layers) * (box[2] - box[0]) * (box[3] - box[1]) / g_ ** 2

    def run():
        try:
            with contextlib.nullcontext() if side_by_side(2, holds) > 1 else _ALONE:
                subprocess.run(argv, env=env, capture_output=True, text=True)
            try:
                with open(rep, encoding='utf-8') as f:
                    doc = json.load(f)
                found.update(doc.get('ways') or {})
                no_via.update(doc.get('taps_boxed') or ())
                apart.update(doc.get('parted') or ())
                left.update(n for k_ in ('boxed', 'shared', 'close', 'keepout', 'part', 'taps_boxed') for n in doc.get(k_) or ())
                copper.update(doc.get('copper') or {})
                return set(doc.get('boxed') or ())
            except (OSError, ValueError):
                return None
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    wait = beside(run)
    sizes_ = dict(half=R.track / 2.0, via=R.via_size, clearance=R.clearance, slack=0.0)

    def answer():
        sys.stdout.write(said.getvalue())
        return wait()

    def ways():
        """{net name: THE WAY THE PLAN FOUND FOR IT on this board, as field_ties.on_way reads one} -- its track's
        centre a grid step at a time on each layer, the places it changes layer; asked once the answer is in"""
        out = {}
        for nm, legs in found.items():
            runs, places = [], []
            for leg in legs:
                for (x1, y1, l1), (x2, y2, l2) in zip(leg, leg[1:]):
                    if l1 != l2:
                        places.append((x1, y1))
                        continue
                    n_ = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / g_)))
                    runs.append((l1, [(x1 + (x2 - x1) * k_ / n_, y1 + (y2 - y1) * k_ / n_) for k_ in range(n_ + 1)]))
            out[nm] = dict(sizes_, runs=runs, places=places)
        return out
    answer.ways = ways
    answer.pads = lambda: set(no_via)
    answer.parted = lambda: set(apart)
    answer.left = lambda: set(left)
    answer.copper = lambda: dict(copper)
    return answer


def _fan_facts(sizes=None):
    """what a fanout ask reads of the step's own state, read on the caller's thread (an ask may run on another:
    beside): (the four sizes the chain is run with -- the step's own as it was given them, the active rules' for one
    it was not --, the environment its process is given, the rules' clearance and grid)"""
    import awx_settings
    import rules as _rules
    # (the chain's own sizes: a group's are the step's raised to its rule regions, which the chain's fanouts read
    # for themselves -- asked_sizes)
    R, sz = _rules.active(), asked_sizes(sizes or {})
    four = [sz.get('clearance_ceiling') or sz.get('clearance') or R.clearance, sz.get('track_width') or R.track,
            sz.get('via_size') or R.via_size, sz.get('via_drill') or R.via_drill]
    return four, dict(awx_settings.environ()), R.clearance, R.grid


def fanout_ask(pre, path, buses, facts, escapes=True, only=(), others=None):
    """THE CHAIN'S OWN FANOUTS ASKED OF THE BOARD `path`, and waited for: chain_fanouts.py -- chain_after_bus's own
    main, autoroute's plan of the board and each part's fanout ladder run on a copy of it, stopped at its first step
    that is no fanout. `pre`: the board the bus step came in with (the hand-off is read off the two); `buses`
    [(source, destinations)]: every bus of the step -- their parts are the step's own, laid yet or not; `facts`:
    _fan_facts'. -> (chain_fanouts' "parts" {part: {rung, escaped, failed, runs, escapes}}, None where it did not
    run; its seconds; None, or WHY it did not run -- the driver's exit and the last line it wrote: a caller says so,
    never reads a fanout that was not asked as one that lost nothing). `escapes` False: the copper each rung laid is not read back (an ask that is compared with
    another's needs none). `only`: these parts alone, round the escapes the parts before them have in `others`, the
    answer of an ask before. It reads no state of this process but its arguments, and prints nothing: a caller may
    run it beside its own work (beside)"""
    import shutil
    import subprocess
    from copy_board import SIBLING_EXTS
    four, env = facts[0], facts[1]
    tmp = tempfile.mkdtemp(prefix='fan_ask.', dir=os.path.dirname(os.path.abspath(path)))
    try:
        bus_b, rep_ = os.path.join(tmp, 'bus.kicad_pcb'), os.path.join(tmp, 'fanouts.json')
        stem = path[:-len('.kicad_pcb')]
        shutil.copyfile(path, bus_b)
        for ext in SIBLING_EXTS:
            if ext != '.kicad_pcb' and os.path.isfile(stem + ext):
                shutil.copyfile(stem + ext, bus_b[:-len('.kicad_pcb')] + ext)
        os.makedirs(os.path.join(tmp, 'bus.bus'))
        with open(os.path.join(tmp, 'bus.bus', 'summary.json'), 'w', encoding='utf-8') as f:
            json.dump({'buses': [dict(src=s_, dest=d_) for s_, d_ in buses]}, f)
        arrays = sorted({r_ for s_, d_ in buses for r_ in [s_] + str(d_).split('+')})
        argv = [sys.executable, '-X', 'utf8', os.path.join(HERE, 'chain_fanouts.py'), os.path.abspath(pre), bus_b,
                rep_, '--sizes', ','.join(f'{v:g}' for v in four), *([] if escapes else ['--no-escapes']),
                '--served', *arrays]
        if only:
            had = os.path.join(tmp, 'others.json')
            with open(had, 'w', encoding='utf-8') as f:
                json.dump({'parts': others}, f)
            argv += ['--only', *only, '--others', had]
        r_ = subprocess.run(argv, env=env, capture_output=True, text=True)
        try:
            with open(rep_, encoding='utf-8') as f:
                doc = json.load(f)
            return doc.get('parts') or {}, float(doc.get('secs') or 0.0), None
        except (OSError, ValueError):
            last = ((r_.stderr or '').strip().splitlines() or (r_.stdout or '').strip().splitlines() or ['no output'])
            return None, 0.0, f"chain_fanouts.py wrote no report (exit {r_.returncode}: {last[-1][:240]})"
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _escape_ways(fans, ids, clearance, grid):
    """the escapes of the chain's fanouts `fans` (fanout_ask's parts) as field_ties.on_way reads a way: {(part, net
    name): THE GROUND ONE ESCAPE TAKES -- its tracks a `grid` step at a time on their layers, its vias the places,
    its own width and via, the rules' `clearance`; 'net' its net's id of `ids` {name: id}}"""
    out = {}
    for ref, f in (fans or {}).items():
        for nm, e in (f.get('escapes') or {}).items():
            runs = []
            for x1, y1, x2, y2, _w, layer in e.get('tracks') or ():
                n_ = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / grid)))
                runs.append((layer, [(x1 + (x2 - x1) * k_ / n_, y1 + (y2 - y1) * k_ / n_) for k_ in range(n_ + 1)]))
            vias = e.get('vias') or ()
            out[ref, nm] = dict(runs=runs, places=[tuple(v_[:2]) for v_ in vias],
                                half=max((t_[4] for t_ in e.get('tracks') or ()), default=0.0) / 2.0,
                                via=max((v_[2] for v_ in vias), default=0.0), clearance=clearance, slack=0.0,
                                net=ids.get(nm))
    return out


def _fanouts_lost(chain, tied_b, fans0, ways, tracks, vs, facts, seen=None):
    """WHAT A TIE STEP'S TIES COST THE CHAIN'S FANOUTS: ([(part, [the nets whose escapes it loses])], the seconds
    the ask took). `fans0`: the chain's fanouts asked of the board without the ties, `ways` their escapes
    (_escape_ways); `tracks`, `vs` the ties. ONLY A PART WHOSE ESCAPES' GROUND A TIE STANDS ON IS ASKED AGAIN --
    the fanout's own reach, measured (field_ties.on_way) -- and it alone is fanned out on TIED_B, round the escapes of
    the parts before it. A part is worse off where the ladder keeps a later rung than it kept without the ties, or escapes
    fewer pads; the nets are those the rung kept without them leaves unescaped now and escaped then -- or, where
    that rung names none (a graze, a rung not run), every escape of the part. `seen` (a set, kept by the caller
    from call to call): the ties that stood on a part's escapes at an ask that found the part no worse off -- while
    no other tie stands there the part is not asked again (a tie taken away costs a fanout nothing). A third value:
    None, or why the ask of TIED_B did not run (fanout_ask's)"""
    import field_ties
    key = lambda o: (o['net_id'], o.get('layer', ''), o.get('start', (o.get('x'), o.get('y'))), o.get('end'))  # noqa: E731
    on = collections.defaultdict(set)
    for (ref, _nm), w in ways.items():
        on[ref] |= {key(o) for o in field_ties.on_way(tracks, vs, w, own=w['net'])}
    touched = sorted(ref for ref, ks in on.items() if ks and not (seen is not None and ks <= seen))
    if not touched:
        return [], 0.0, None
    fans1, secs, why = fanout_ask(chain['pre'], tied_b, chain['buses'], facts, escapes=False, only=touched, others=fans0)
    if fans1 is None:
        return [], secs, why
    lost = []
    for ref in touched:
        a, b = fans0.get(ref) or {}, fans1.get(ref) or {}
        ra, rb = a.get('rung'), b.get('rung')
        if ra is None or not (rb is None or rb > ra or (b.get('escaped') or 0) < (a.get('escaped') or 0)):
            if seen is not None:
                seen |= on[ref]
            continue
        ua = next((set(r_['unescaped']) for r_ in a.get('runs') or () if r_['rung'] == ra), set())
        ub = next((set(r_['unescaped']) for r_ in b.get('runs') or () if r_['rung'] == ra), None)
        nets = sorted(ub - ua) if ub is not None and ub - ua else sorted(nm for r_, nm in ways if r_ == ref)
        lost.append((ref, nets))
    return lost, secs, None


def _packs(path, sj, parts):
    """THE PACKS of a group (its summary SJ, its own parts `parts`) on the board `path`: the other parts a net of one
    of its buses has a pad on -- a termination pack, a pull-up at a lane's end -- and those nets' names on the board.
    Their rail pads and their own stubs are laid with the supply pads beneath the group's parts
    (field_ties.lay_after)"""
    from coherent_nets import net_keys
    pcb = parse_kicad_pcb_quiet(path)
    keys = net_keys(pcb)
    mine = {n for r_ in sj.get('buses') or () for n in (_bus_nets(r_) or ())}
    on = [p for fp in pcb.footprints.values() for p in fp.pads if p.net_name and keys.get(p.net_name, p.net_name) in mine]
    return sorted({p.component_ref for p in on} - set(parts)), sorted({p.net_name for p in on})


def _on_pad(pcb):
    """field_ties.pieces_of's `cut` on `pcb`: whether a point is on a pad of the net named, ON THE LAYER named (a
    track's end; None for a via's, whose barrel meets a pad on any layer). A joint of two inner-layer tracks beneath a
    pad on an outer layer is no contact with it: read as one, a tie's piece split there, and its take-out left the
    other half standing"""
    from net_queries import pad_on_layer
    on_ = collections.defaultdict(list)
    for fp_ in pcb.footprints.values():
        for q in fp_.pads:
            on_[q.net_id].append(q)
    return lambda nid_, x_, y_, layer_=None: any(
        abs(x_ - q.global_x) <= q.size_x / 2 + 1e-6 and abs(y_ - q.global_y) <= q.size_y / 2 + 1e-6
        and (layer_ is None or pad_on_layer(q, layer_)) for q in on_.get(nid_, ()))


def _cage_ties(pcb, path, keys, pieces, names, no_site=(), pocket=()):
    """THE TIE PIECES THAT WALL A BALL OR A PAD IN: for each of `keys` ('REF.PAD', walled on the board `pcb` at `path`
    and not without the ties), of `pieces` (field_ties.pieces_of) the one nearest it whose copper taken away alone
    frees it, else the fewest nearest first -- asked by the cage's own question as a remedy selects by it (_caged_on,
    `grid` False; for one of `no_site`, a via site of its own: _site_free; for one of `pocket`, out of its pocket:
    _pocketed). The pieces asked are those with copper in
    the cage's own view of the pad (CAGE_VIEW): copper past it is in no raster the question reads. `names`: the bus
    nets, full. Returns the pieces' copper (the tracks and vias as given), [] for a key nothing frees"""
    import field_ties
    fixed, rung, reach = _fixed_nets(pcb, path, names), _cage_rung(pcb), _cage_reach(pcb, names)
    sk = lambda s_: (s_.net_id, s_.layer, round(s_.start_x, 3), round(s_.start_y, 3), round(s_.end_x, 3),  # noqa: E731
                     round(s_.end_y, 3))
    by_s = {sk(s_): s_ for s_ in pcb.segments if not getattr(s_, 'graphic', False)}
    by_v = {(v_.net_id, round(v_.x, 3), round(v_.y, 3)): v_ for v_ in pcb.vias}

    def ids(pc):
        got = [by_v.get((o['net_id'], round(o['x'], 3), round(o['y'], 3))) if 'x' in o else
               by_s.get((o['net_id'], o['layer'], round(o['start'][0], 3), round(o['start'][1], 3),
                         round(o['end'][0], 3), round(o['end'][1], 3))) for o in pc]
        return {id(o) for o in got if o is not None}
    out = []
    for k in keys:
        r, n = k.split('.', 1)
        foot = pcb.footprints.get(r)
        pad = next((q for q in foot.pads if str(q.pad_number) == n), None) if foot is not None else None
        if pad is None:
            continue
        crop = _cropped(pcb, foot)
        off = lambda pc: min(field_ties._off(o, pad.global_x, pad.global_y) for o in pc)        # noqa: E731
        cand = sorted((pc for pc in pieces if pc[0]['net_id'] != pad.net_id and off(pc) <= CAGE_VIEW), key=off)

        def frees(pcs):
            gone = set().union(*(ids(pc) for pc in pcs))
            if k in no_site:
                c_ = copy.copy(crop)
                c_.segments = [s_ for s_ in c_.segments if id(s_) not in gone]
                c_.vias = [v_ for v_ in c_.vias if id(v_) not in gone]
                return _site_free(c_, pad, fixed, rung)
            if k in pocket:
                return not _pocketed(pcb, {r: [n]}, fixed, rung, drop=gone)
            return not _caged_on(pcb, {r: [n]}, fixed, rung, {r: crop}, reach=reach, drop=gone, grid=False)
        who = next(([pc] for pc in cand if frees([pc])), None)
        if who is None:
            who = next((cand[:j] for j in range(2, len(cand) + 1) if frees(cand[:j])), [])
        out += [o for pc in who for o in pc]
    return out


def _nearest_piece(pcb, name, pieces, own, gone=()):
    """the tie piece (of `pieces`, field_ties.pieces_of) with copper of a net other than `own` nearest the supply pad
    `name` ('NET at REF.PAD'), as its copper -- [] where the pad is not on the board or no such piece is left
    (`gone`: the ids of copper already going). 'NET at REF.PAD piece' is a PIECE OF THE NET'S POUR cut from its main
    body, named by a pad over it (plan_together): what cut it stands in a pour of the net, on the pour's layer -- a
    via, or a track there --, however far from the pad: of the ties, those alone"""
    import field_ties
    from check_connected import point_in_polygon
    cut = name.endswith(' piece')
    ref, _dot, num = name.removesuffix(' piece').rsplit(' at ', 1)[-1].rpartition('.')
    pours = [z for z in pcb.zones or () if z.net_id == own]

    def in_pour(o):
        if 'x' in o:
            on = [(o['x'], o['y'])]
        else:
            # (by any point of a track: one ran right through a pour, both its ends outside)
            (x0, y0), (x1, y1) = o['start'], o['end']
            n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.1))
            on = [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]
        return any(('x' in o or o['layer'] == z.layer) and any(point_in_polygon(x, y, z.polygon) for x, y in on) for z in pours)
    fp = pcb.footprints.get(ref)
    pad = next((q for q in (fp.pads if fp is not None else ()) if q.pad_number == num), None)
    if pad is None:
        return []
    best = None
    for pc in pieces:
        if any(id(o) in gone for o in pc) or all(o['net_id'] == own for o in pc):
            continue
        if cut and not any(in_pour(o) for o in pc if o['net_id'] != own):
            continue
        d = min(field_ties._off(o, pad.global_x, pad.global_y) - (o['size'] if 'x' in o else o['width']) / 2.0
                for o in pc if o['net_id'] != own)
        if best is None or d < best[0]:
            best = (d, pc)
    return list(best[1]) if best else []


def _tie_gate(board, base_b, tied_b, tracks, vs, g, g0, names, boxed=(), ways0=None, stubs=(), bare_nets=None):
    """WHAT A TIE STEP'S OWN TIES CUT OFF OR WALLED IN, ANSWERED -- one gate for the supply ties (_supply_ties) and for
    the ties of the loads the lanes cut (_cut_ties). BASE_B: the board the step's ties were laid on; TIED_B: that board
    with them (`tracks`, `vs` as field_ties._pass returns them), graded `g` where BASE_B graded `g0`; BOARD the board
    the group came in with; `names` the bus nets, full; `boxed` the nets the route step's plan finds no way for on
    TIED_B and had one for on BASE_B, `ways0` the ways it found there (plan_boxed_start's `ways`).

    A tie is copper of one rail laid where another rail's pad had its way: a capacitor's tie to its ball's via ran
    across the one channel the capacitor beside it had to its own island, on the one layer both stand on. The step's
    grade names that pad, and the step threw every tie away for it -- or took out whatever tie had copper within a
    millimetre of the pad, which the ties in its way did not. Each thing named is answered by the measure that named
    it, with no distance but the copper's own:
      * A SUPPLY LOAD CUT OFF ITS ISLAND (supply_cuts) IS TIED TOO, by its own way with every tie standing
        (field_ties.ways, the box and the fill the grade hands on) -- what the supply cuts' own step does for a load
        the lanes cut. Joining a load to its rail is right whoever cut it.
      * ...and one with no such way has THE STEP'S TIES STANDING ON THE WAY THE GRADE COUNTED ON taken out: the way
        the grade finds for it on BASE_B (supply_way: _pour_reach's own rooms and via places), each tie measured
        against it (field_ties.on_way). The load is then as it stood before the step, a later step's to join.
      * A BALL OR A PAD WALLED IN (the cage, a via site) has the nearest tie piece whose copper taken away frees it
        taken out, else the fewest nearest first, by the cage's own question (_cage_ties).
      * A NET LEFT NO WAY IN THE ROUTE STEP'S PLAN, OR A SUPPLY PAD LEFT NO PLACE FOR ITS VIA THERE, has the ties
        standing on the way the plan found for it on BASE_B taken out (`ways0`; a pad's own rail's ties stand). A
        pad the plan asked no via on BASE_B (its pour joined it) has no such way: the tie piece of another rail
        nearest it goes, one a call, and the plan asked again says whether it was the one (_nearest_piece); of a
        PIECE OF A POUR a tie parted from the pour's main body, the nearest that stands in that pour.
      * AN ESCAPE THE CHAIN'S FANOUT OF A PART LOSES (`stubs` [(part, net name, the ground that escape takes on
        BASE_B -- _escape_ways)]: the chain's own fanouts asked of both boards, _fanouts_lost) has the ties
        standing on that ground taken out; a tie of the escape's own net stands.
    A tie goes by the PIECE (field_ties.pieces_of: a rail's run pad to pad is a piece a span), and what that leaves
    of the copper it met, joined to nothing, goes with it (field_ties.left_joining_nothing, the board read as the
    pass that laid the ties read it: `bare_nets` as field_ties._tie_view takes them, None for the board as it stands).

    Returns (tracks, vs, told): the step's ties as they now stand, laid on TIED_B in place (a way laid for a load is
    one of them), and what was done, a phrase each -- [] where nothing named could be answered: the caller's verdict
    on `g` stands. The caller grades again."""
    import field_ties
    from copy_board import copy_board
    new = sorted(set(g['walled']['walled']) - set((g0 or {}).get('walled', {}).get('walled') or ()))
    cut = {c.split(' ', 1)[0]: c for c in g['walled'].get('supply_cut') or ()}
    at, to = g['walled'].get('supply_cut_at') or {}, g['walled'].get('supply_cut_to') or {}
    tracks, vs, told, drop = list(tracks), list(vs), [], []
    loads = [(k, at[cut[k]], to.get(cut[k]) or []) for k in new if k in cut and cut[k] in at]
    laid = {}
    if loads:
        w = field_ties.ways(tied_b, loads)
        laid = dict(w.get('laid') or {})
        tracks, vs = tracks + list(w.get('tracks') or ()), vs + list(w.get('vs') or ())
        told += [f'{k} tied too, by its own way into its island ({mm} mm)' for k, mm in sorted(laid.items())]
    for k in new:
        if k in cut and k not in laid:
            way = supply_way(base_b, board, k)
            hit = field_ties.on_way(tracks, vs, way, own=way['net']) if way else []
            if hit:
                drop += hit
                told.append(f'the ties on the way {k} had into its island taken out')
    rest = [k for k in new if k not in cut]
    pcb = pieces = None
    if rest or boxed or drop or stubs:
        pcb = parse_kicad_pcb_quiet(tied_b)
        pieces = field_ties.pieces_of(tracks, vs, _on_pad(pcb))
    if rest:
        hit = _cage_ties(pcb, tied_b, rest, pieces, names, no_site=set(g['walled'].get('no_site') or ()),
                         pocket=set(g['walled'].get('pocket') or ()))
        if hit:
            drop += hit
            told.append(f'the ties that walled {", ".join(rest)} in taken out')
    if boxed:
        ids = {n_.name: i for i, n_ in pcb.nets.items() if n_.name}
        got, near = [], []
        for n in boxed:
            way = (ways0 or {}).get(n)
            hit = field_ties.on_way(tracks, vs, way, own=plan_net(n, ids)) if way else []
            if hit:
                drop += hit
                got.append(n.split('/')[-1])
            elif way is None and n not in ids:
                # (A PAD THE PLAN ASKED NO VIA ON BASE_B -- its pour joined it there, and a tie parted the two: there
                # is no way of the plan's to measure the ties against. The tie piece of another rail NEAREST THE PAD
                # goes, one a lap, and the caller asks the plan again: the plan's own answer says when it is enough)
                hit = _nearest_piece(pcb, n, pieces, plan_net(n, ids), {id(o) for o in drop})
                if hit:
                    drop += hit
                    near.append(n.split('/')[-1])
        if got:
            told.append(f'the ties on the way the route step\'s plan had for {", ".join(got)} taken out')
        if near:
            told.append(f'the tie nearest {", ".join(near)} taken out (its pour joined it before the ties, and the '
                        f'plan has no place for its via with them; of a pour\'s piece: the nearest in that pour)')
    if stubs:
        got = collections.OrderedDict()
        for ref, nm, way in stubs:
            hit = field_ties.on_way(tracks, vs, way, own=way.get('net'))
            if hit:
                drop += hit
                got.setdefault(ref, []).append(nm.split('/')[-1])
        if got:
            told.append('the ties on the ground of the escapes the chain\'s fanout of '
                        + '; '.join(f'{ref} lost ({", ".join(ns)})' for ref, ns in got.items()) + ' taken out')
    if drop:
        gone = {id(o) for o in drop}
        gone = {id(o) for pc in pieces if any(id(o) in gone for o in pc) for o in pc}
        t0_, v0_ = tracks, vs
        tracks, vs = [t for t in tracks if id(t) not in gone], [v for v in vs if id(v) not in gone]
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(base_b, tied_b)
        field_ties.relay(tied_b, tracks, vs)
        # (...AND WHAT THE TAKE-OUT LEFT OF A PIECE JOINED TO NOTHING, taken out with it (field_ties.left_joining_nothing,
        # the board read as the pass that laid the ties read it: `bare_nets`): a take-out goes by the span between pads,
        # and of a stub to a test point it took the run from the lane and left a via and two runs on the pad)
        dead = {id(o) for o in field_ties.left_joining_nothing(tied_b, t0_, v0_, gone, bare_nets)}
        if dead:
            n_t, n_v = sum(1 for t in tracks if id(t) in dead), sum(1 for v in vs if id(v) in dead)
            tracks, vs = [t for t in tracks if id(t) not in dead], [v for v in vs if id(v) not in dead]
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(base_b, tied_b)
            field_ties.relay(tied_b, tracks, vs)
            told.append(f'what that left joined to nothing taken out too ({n_t} track(s), {n_v} via(s))')
    return tracks, vs, told


def _supply_ties(board, step_out, step_json, sj, grp, log, chain=None):
    """THE SUPPLY PADS BENEATH A GROUP'S PARTS TIED BY COPPER after its lay (route_buses): on a copy of the group's
    board STEP_OUT (its summary SJ; BOARD the board the group came in with), every pad of another part on a poured
    net beneath one of the group's parts that only a pour of its own layer joins is given a track and a via of its
    net (field_ties.lay_after: route.py on those nets, the board read without its outer layers' pours, every other
    net protected -- the lanes stand as laid). Such a pour is cut by every via and lane beneath an array and by what
    the chain lays after: handed on so, one such pad shipped its net open.

    KEPT when the board grades no worse for it (board_grade: no more nets open, no more violations, no more balls
    or pads walled in); else the board stands as it was and the run says why. Returns (OUT, its summary's path, its
    summary): the tied board's, its summary the group's with the new `grade` and `supply_ties` {pads, tied, left,
    tracks, vias, secs}; STEP_OUT's own where nothing was tied or the ties were not kept.

    `chain` {'pre': the board the bus step came in with, 'buses': [(source, destinations)] every bus of the step,
    'sizes': the step's own}: THE CHAIN'S OWN FANOUTS ARE ASKED TOO (fanout_ask, _fanouts_lost) -- of the board as it
    stood and, where a tie stands on an escape's ground, of the tied board, both beside the first grade: an escape
    the ties cost a part is a thing the gate answers, and a pass that still costs one is not kept"""
    import field_ties
    from copy_board import copy_board
    t0 = time.time()
    stem = step_out[:-len('.kicad_pcb')]
    tied_b, js_new = stem + '.ties.kicad_pcb', stem + '.ties.summary.json'
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(step_out, tied_b)
    parts = sorted({grp[0][0]} | {d_ for _s, dest_ in grp for d_ in str(dest_).split('+')})
    packs_, lanes_ = _packs(tied_b, sj, parts)
    facts = _fan_facts(chain.get('sizes')) if chain else None
    bus_events.doing('supply pads beneath the parts tied to their pours')
    got = field_ties.lay_after(tied_b, parts, log, packs=packs_, lanes=lanes_)
    if got is None or not (got['segments'] or got['vias']):
        log('route_bus: supply ties: ' + ('no pad beneath the group\'s parts that a pour alone joins' if got is None
                                          else f'none of {len(got["pads"])} pad(s) tied'))
        return step_out, step_json, sj
    g0 = sj.get('grade')
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    rank = lambda g_: (len(g_['open']) + len((g_.get('router') or {}).get('open') or ()),       # noqa: E731
                       math.inf if g_['drc']['n'] is None else g_['drc']['n'], len(g_['walled']['walled']))
    # THE ROUTE STEP'S OWN MEASURE beside the grade's (plan_boxed): the nets its plan finds no way for. The grade's walled check passed a board on which that plan began with eight nets walled in, six
    # of them by the ties. AND THE SUPPLY PADS THAT PLAN FINDS NO PLACE FOR A VIA, asked with the nets (plan_boxed_start's `pads`): the route step gives those vias in the same plan, and a tie through
    # the one gap another rail's pads had for theirs left that rail open at the end of the chain on a board every measure here passed. Asked of the board WITH the ties while it is graded; of the one
    # without them only where that names somebody, who may have had no way before: minutes on a large board, for nothing on most
    before = None

    def stood():
        """(the nets with no way, every other's way, the supply pads with no place for a via) of the route step's plan on the board as it stood; False where it gives no verdict"""
        ask0 = plan_boxed_start(step_out, pads=True)
        boxed0, pads0 = ask0(), ask0.pads()
        if boxed0:
            log(f"route_bus: the route step's plan finds no way for {len(boxed0)} net(s) on the group's board as "
                f"it stands: {', '.join(sorted(n.split('/')[-1] for n in boxed0))}")
        if boxed0 is not None and pads0:
            log(f"route_bus: the route step's plan finds no place for the via of {len(pads0)} supply pad(s) on "
                f"the group's board as it stands: {', '.join(sorted(pads0))}")
        return False if boxed0 is None else (boxed0, ask0.ways(), pads0)
    # (...AND THE CHAIN'S OWN FANOUTS, asked of the board as it stood beside the grade: a tie across the ground
    # a small part's stub escapes take cost that part its rung, the board its routing grid and a rail its way)
    fan0, fans0, fan_ways, fan_secs, fan_seen, fan_why = None, None, {}, 0.0, set(), None
    if chain:
        ids_f = {n_.name: i_ for i_, n_ in parse_kicad_pcb_quiet(step_out).nets.items() if n_.name}
        tr0, vs0 = list(got['tracks']), list(got['vs'])
        fan_asked = beside(lambda: fanout_ask(chain['pre'], step_out, chain['buses'], facts))

        def fan0():
            # (the ask of the board as it stood, then -- only where a tie touches an escape -- of the tied board)
            f0, s0, why0 = fan_asked()
            w0 = _escape_ways(f0 or {}, ids_f, facts[2], facts[3])
            lost, s1, why1 = _fanouts_lost(chain, tied_b, f0 or {}, w0, tr0, vs0, facts, fan_seen)
            return f0 or {}, w0, lost, s0 + s1, why0 or why1
    names_ = sorted({n_ for _s, _d, ns_ in bus for n_ in ns_})
    told, lap, new_w, new_b, new_p, new_f = [], 0, [], [], [], []
    while True:
        ask = plan_boxed_start(tied_b, pads=True) if before is not False else None
        g = board_grade(board, tied_b, bus, os.path.join(os.path.dirname(step_out), 'ties'),
                        log=lambda *a_: None, tag=f'ties{lap or ""}', field=sj.get('field'), router=router)
        # (THE CHAIN'S FANOUTS ASKED OF THE TIED BOARD WHILE ITS PLAN RUNS: the two read nothing of each other, and
        # asked after it they added their time to every lap's -- 75 s of a 250 s lap on an 8-layer board)
        new_f = []
        why_ = None
        if fan0:
            (fans0, fan_ways, new_f, secs_, why_), fan0 = fan0(), None
            fan_secs += secs_
        elif fans0:
            new_f, secs_, why_ = _fanouts_lost(chain, tied_b, fans0, fan_ways, got['tracks'], got['vs'], facts,
                                               fan_seen)
            fan_secs += secs_
        boxed = ask() if ask else None
        new_b, new_p = boxed or set(), ask.pads() if boxed is not None else set()
        if before is None and (new_b or new_p):
            before = stood()
        # (no verdict on the board as it stood: the tied board's is read against nothing)
        new_b, new_p = (sorted(new_b - before[0]), sorted(new_p - before[2])) if before else ([], [])
        if new_p:
            # (A SUPPLY PAD THE TIES JOIN TO ITS NET NEEDS NO VIA OF ITS OWN: the plan asks a via of a pad its net's
            # copper joins to nothing, and it read a capacitor's tie whose end stood 19 um off its via's centre as
            # joining nothing -- the graders' test (field_ties.tied_by_copper) has that pad tied. The gate could not
            # answer the pad, and the whole pass, 132 pads tied, was thrown away for it on every run of the board)
            by_key = {f'{p_.component_ref}.{p_.pad_number}': p_ for p_ in got['pads']}
            asked = [by_key[n_.rsplit(' at ', 1)[-1]] for n_ in new_p if n_.rsplit(' at ', 1)[-1] in by_key]
            tied_ = field_ties.tied_by_copper(tied_b, asked, got.get('bare_nets') or ()) if asked else set()
            new_p = [n_ for n_ in new_p if tuple(n_.rsplit(' at ', 1)[-1].rsplit('.', 1)) not in tied_]
        new_w = sorted(set(g['walled']['walled']) - set(g0['walled']['walled'])) if g0 is not None else []
        if why_ and not fan_why:
            # (an ask that did not run is said, never read as a fanout that lost nothing)
            fan_why = why_
            log(f"route_bus: WARNING: the chain's own fanouts were not asked: {why_}; the ties are graded without "
                f"that check")
        if g0 is None or not (new_w or new_b or new_p or new_f) or rank(g)[:2] > rank(g0)[:2] or lap >= TIE_LAPS:
            break
        # WHAT THE TIES CUT OFF, WALLED IN OR LEFT NO WAY, ANSWERED BY THE MEASURE THAT NAMED IT (_tie_gate), and the
        # rest graded again: one tie of dozens closed the last way of a pad beside it, and the whole pass was thrown
        # away for it -- the rail pads of every pack with it
        tr2, vs2, did = _tie_gate(board, step_out, tied_b, got['tracks'], got['vs'], g, g0, names_,
                                  boxed=new_b + new_p, ways0=before[1] if before else None,
                                  stubs=[(ref, nm, fan_ways[ref, nm]) for ref, nets in new_f for nm in nets
                                         if (ref, nm) in fan_ways], bare_nets=list(got.get('bare_nets') or ()))
        if not did:
            break
        got = dict(got, tracks=tr2, vs=vs2, segments=len(tr2), vias=len(vs2))
        told += did
        lap += 1
    # THE PADS TIED, counted on the board as it ends: those the ties standing join to their net, read as the pass read
    # the board (field_ties.tied_by_copper) -- not those some copper of their net touches (a take-out of a tie's middle
    # left its end on a test point, and the pad was counted tied), nor only those a piece of the pass ended on (a pad a
    # via's barrel overlaps off its centre is joined, and route.py laid nothing for it)
    now = field_ties.tied_by_copper(tied_b, got['pads'], got.get('bare_nets') or ())
    got = dict(got, tied=[(p_.component_ref, p_.pad_number) for p_ in got['pads']
                          if (p_.component_ref, p_.pad_number) in now])
    left = sorted({f'{p_.component_ref}.{p_.pad_number}' for p_ in got['pads']} - {f'{r_}.{n_}' for r_, n_ in got['tied']})
    said = (f'{len(got["tied"])} of {len(got["pads"])} pad(s) beneath {", ".join(parts)} and at its packs that a pour '
            f'alone joined, or no copper, tied by copper -- {got["segments"]} tracks, {got["vias"]} vias'
            + (f'; {"; ".join(told)}' if told else '')
            + (f'; left: {", ".join(left)}' if left else ''))
    if g0 is None or rank(g) > rank(g0) or new_b or new_p or new_f or not (got['segments'] or got['vias']):
        log(f'route_bus: supply ties: {said} -- NOT KEPT: the board graded {rank(g)} with them (nets open, violations, '
            f'walled) against {rank(g0) if g0 else "no grade"} without'
            + (f"; the route step's plan with no way for {', '.join(n_.split('/')[-1] for n_ in new_b)}" if new_b else '')
            + (f"; the route step's plan with no place for the via of {', '.join(new_p)}" if new_p else '')
            + ("; the chain's fanout of " + '; '.join(f'{ref} with {len(ns)} escape(s) lost' for ref, ns in new_f)
               if new_f else ''))
        return step_out, step_json, sj
    sj_new = dict(sj, grade=g, supply_ties=dict(pads=len(got['pads']), tied=[f'{r_}.{n_}' for r_, n_ in got['tied']],
                                                left=left, tracks=got['segments'], vias=got['vias'],
                                                secs=int(time.time() - t0),
                                                **({'fanout_ask_secs': round(fan_secs, 1),
                                                    'fanout_ask_parts': sorted(fans0 or ()),
                                                    **({'fanout_ask_failed': fan_why} if fan_why else {})}
                                                   if chain else {})))
    with open(js_new, 'w', encoding='utf-8') as f:
        json.dump(sj_new, f, indent=1)
    log(f'route_bus: supply ties: {said}; the board grades {rank(g)} (nets open, violations, walled), kept '
        f'({int(time.time() - t0)} s'
        + (f"; the chain's own fanouts asked of {len(fans0 or ())} part(s), {fan_secs:.0f} s of its processes"
           if chain and not fan_why else '')
        + (f"; the chain's own fanouts NOT asked ({fan_why})" if fan_why else '') + ')')
    return tied_b, js_new, sj_new


def cuts_first(sj, open_ok=(), walled_ok=()):
    """THE SUPPLY CUTS BEFORE THE FAB ESCALATION: the loads (supply_cuts' 'REF.PAD (net)') of a group whose grade (its
    summary SJ) fails on nothing else -- no net open but those of `open_ok` (the router's, routed after the ties:
    cheap_first), the router buses' none, no violation, every ball walled in one of those
    loads or of `walled_ok` (the router's too: walled_nets); else None (the escalation's, as before). A ball whose via
    stands on no pour of its net is nothing the escalation answers (_group_key): its way on is the field's or a later
    step's, and two of them sent three cut loads up three rungs, the whole group laid again on each"""
    g = sj.get('grade')
    if not g or g.get('dead') or g['drc']['n'] != 0 or set(g['open']) - set(open_ok) \
            or (g.get('router') or {}).get('open'):
        return None
    cut = g['walled'].get('supply_cut') or []
    if not cut or set(g['walled']['walled']) - {c.split(' ', 1)[0] for c in cut} - set(walled_ok):
        return None
    return cut


def walled_nets(pcb, sj, group):
    """THE NETS OF THE PADS A GROUP'S LANES WALLED IN, THE ROUTER'S: of each ball and pad the group's grade (its summary
    SJ) has walled in, but the loads cut off a supply island (_cut_ties'), its net, for route.py to route whole on the
    board `pcb` the group hands on, the lanes held -- what the route step does with that net later, asked now, while
    the pad can still be answered where it stands. Left to the ladder, a pin and the resistor beneath it with every
    via site of theirs under one bus's lanes, beside four nets the router takes, had a four-bus group -- its ends, its
    fanout, every lane -- laid again whole a rung down, past the hour; route.py joined the five nets in 10 s.
    A PAD THE FIELD WALLED IN BEFORE ANY LANE (walled_grade's `by_field`) IS NOT: what rings it is the escapes and the
    drops of its neighbours, laid at the sizes every ball's was, and the routes of the whole chain leave through the
    same rings. route.py joined such a ball's net, moving one via, and the group graded clean at its own sizes; the
    chain's plan then found a way for 177 of the board's 210 open nets, against 208 of 213 on the group laid a rung
    down, and five were open after two passes. Its place is the field's to find, at those sizes or a rung's.
    A PAD OF A NET THE BOARD POURS, OR OF A GROUND (list_nets.board_grounds), is no such route's: its pour's to join, and the ties'. (Not every supply's: one
    without a pour, a part's own regulator's, has nothing but a route to join it. Read as a supply by its capacitors it kept the router from a group with one pad
    walled in, and the group was the ladder's.) NOR A PAIR'S LEG: route.py lays a net, not a coupled pair (bus_leftovers) -- but where
    a bus of the group has LAID it: what is left of it is the way from a small part's pad to that lane, one track. For one resistor's pad on a pair's leg the router
    was not asked for seven nets left open beside it, which it joins in half a minute, and the group went two rungs down.
    Entries as bus_leftovers gives them, `walled` the pads each answers [{src, dest: every other part with a pad of
    it, group, nets, names, legs, walled}]; None where one of the pads is neither (the escalation's, as before)"""
    from coherent_nets import net_keys
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    w = (sj.get('grade') or {}).get('walled') or {}
    cut = {c.split(' ', 1)[0] for c in w.get('supply_cut') or ()}
    pads = [k_ for k_ in w.get('walled') or () if k_ not in cut]
    if not pads:
        return []
    if set(pads) & set(w.get('by_field') or ()):
        return None
    keys = net_keys(pcb)
    grounds, legs = board_grounds(pcb), pair_legs(set(keys.values()))
    poured = {z.net_id for z in pour_zones(pcb.zones or ()) if z.net_id and not z.in_footprint}
    laid = set().union(*((_bus_nets(r) or set()) for r in sj.get('buses') or ())) - {keys.get(n, n) for n in sj['grade'].get('open') or ()}
    out = collections.OrderedDict()
    for k_ in pads:
        ref, _dot, num = k_.partition('.')
        pad = next((p for p in pcb.footprints[ref].pads if str(p.pad_number) == num), None) \
            if ref in pcb.footprints else None
        name = keys.get(pad.net_name, pad.net_name) if pad is not None and pad.net_id else None
        if name is None or pad.net_id in poured or pad.net_name in grounds or name in legs - laid:
            return None
        if name in out:
            out[name]['walled'].append(k_)
            continue
        dests = sorted({q.component_ref for q in pcb.nets[pad.net_id].pads} - {ref})
        out[name] = dict(src=ref, dest='+'.join(dests or [ref]), group=group, nets=1, names=[name], legs=[],
                         walled=[k_])
    return list(out.values())


def pairs_of(names):
    """[(leg, leg)] the pairs the nets `names` (the whole route's names) hold, both legs (pairs.pair_names; a pair whose
    base is a net itself is none)"""
    import pairs as _pairs
    names = set(names)
    return [legs for b_, legs in sorted(_pairs.pair_names(sorted(names), admit_all=True).items()) if b_ not in names]


def pair_legs(names):
    """the legs of pairs_of's pairs, a set"""
    return {leg for legs in pairs_of(names) for leg in legs}


def cheap_first(pcb, sj, group):
    """THE CHEAP REPAIRS A GROUP'S FIRST LAY ASKS, IN TURN, BEFORE THE FAB ESCALATION: (the loads its lanes cut off a
    supply island -- tied first: _cut_ties --, the nets the router takes -- those its lay left open (bus_leftovers) and
    those of the pads it walled in (walled_nets) -- routed on the board the ties leave: _router_step, the group not
    laid again) of a group whose grade (its summary SJ; `pcb` the board it hands on, or its path, read only where the
    grade asks it) fails on those alone -- one of the two, or both; else None (the escalation's, as before). Either
    alone is asked as it always was: the cut loads where cuts_first names them, the nets where router_first does. Both:
    the cut loads cuts_first names with those nets open and those pads walled (no violation, no router bus's net open,
    every other ball walled in one of the loads), every net open one of the router's
    leftovers. Each waited for the other's fault to be absent: a lay that left six of a row part's nets open AND cut
    two loads off their island was routed again whole, three rungs of eight minutes each, the cheap repairs never
    asked"""
    g = sj.get('grade')
    if not g or _group_key(sj)[1] != 0:
        return None
    cut = g['walled'].get('supply_cut') or []
    others = set(g['walled']['walled']) - {c.split(' ', 1)[0] for c in cut}
    if not g['open'] and not others:
        cut = cuts_first(sj)
        return (cut, []) if cut else None
    if isinstance(pcb, str):
        pcb = parse_kicad_pcb_quiet(pcb)
    lo = _routers(pcb, sj, group)
    if not lo:
        return None
    if not cut:
        return [], lo
    cut = cuts_first(sj, g['open'], others)
    return (cut, lo) if cut else None


def _clean_grade(g, open_ok=(), walled_ok=(), before=None):
    """whether a group's grade is clean: nothing open but the nets of `open_ok` (the router's, routed after it) -- the
    router buses' nets none --, no violation, nothing walled in but the pads of `walled_ok` (whose nets the router
    routes after it), no plane ball off its pour but those the grade `before` has there"""
    key = _group_key(dict(grade=g))
    off = lambda g_: set(((g_ or {}).get('plane_balls') or {}).get('off') or ())       # noqa: E731
    return key[1] == 0 and not set(g['walled']['walled']) - set(walled_ok) and not set(g['open']) - set(open_ok) \
        and not (g.get('router') or {}).get('open') and not off(g) - off(before)


def _cut_ties(board, step_out, step_json, sj, grp, log, sizes, open_ok=(), walled_ok=(), judge=None):
    """THE LOADS A GROUP'S LANES CUT OFF THEIR SUPPLY ISLAND, TIED WHERE THEY STAND (cuts_first): on a copy of the
    group's board STEP_OUT (its summary SJ; BOARD the board the group came in with), each load given ITS WAY INTO THE
    ISLAND -- the shortest run of tie track, measured against the copper as it stands, from its pad to the fill of
    its island's balls' piece inside the load's box (field_ties.ways; the box and the fill supply_cuts' `at` and `to`)
    -- and, for a load with no such way, route.py on its net, every other net protected (field_ties._pass), every
    piece of what it lays in that box kept. At the sizes the group stands at, then on each rung of the fab ladder
    below them for those ties alone, the project's minimums lowered to what they draw (field_ties.floors_to_drawn).
    Where the ways laid do not leave the board clean, the same rung is tried by route.py's pass alone, as before
    there were ways. A few square millimetres of an island cut by the lanes took the whole group a rung down -- its
    ends, fanout and every bus's lanes laid again, 1500 s and more -- where a track of the step's own sizes joined
    each load.

    KEPT where the board then grades clean (board_grade: nothing open, no violation, nothing walled) -- open, at most,
    the nets of `open_ok`, and walled in the pads of `walled_ok`, the router's to route on the tied board next
    (cheap_first). `judge` (path, tag): the grade of a tied board in board_grade's place -- a router round's own, for
    the loads that round's routes cut (_router_step's cuts_tied). Returns (OUT, its summary's
    path, its summary) of the kept board, its summary the group's with the new `grade` and `cut_ties` {cut, rung,
    tracks, vias, ways, secs}; None where no try left the board clean (the escalation's)"""
    import field_ties
    from copy_board import copy_board
    t0 = time.time()
    g0 = sj['grade']
    cut = cuts_first(sj, open_ok, walled_ok) or []
    at = g0['walled'].get('supply_cut_at') or {}
    to = g0['walled'].get('supply_cut_to') or {}
    if not cut or set(cut) - set(at):
        return None
    bus_events.doing('supply loads the lanes cut off, tied where they stand')
    stem = step_out[:-len('.kicad_pcb')]
    out_b, js_new = stem + '.cuts.kicad_pcb', stem + '.cuts.summary.json'
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    names_ = sorted({n_ for _s, _d, ns_ in bus for n_ in ns_})
    grade = judge or (lambda path, tag: board_grade(board, path, bus, os.path.join(os.path.dirname(step_out), 'cuts'),
                                                    log=lambda *a_: None, tag=tag, field=sj.get('field'), router=router))
    key_of = {c: c.split(' ', 1)[0] for c in cut}
    net_of = {c: c.split(' ', 1)[1][1:-1] for c in cut}
    keys = [key_of[c] for c in cut]
    rules0, _sz = _standing_sizes(board, sj, sizes)
    _r, _pol, rungs = _ladder(board, sizes)
    i0 = int((sj.get('escalation') or {}).get('kept') or 0)
    tries = [(i0, rules0)] + [(i0 + 1 + j, rr) for j, rr in enumerate(rungs[i0:])]
    for i, rr in tries:
        at_ = f'track {rr.track} via {rr.via_size}/{rr.via_drill} (rung {i})'
        # (the ways first, where a load's island has fill in its box; then route.py's pass alone)
        for by_way in ((True, False) if any(to.get(c) for c in cut) else (False,)):
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(step_out, out_b)
            tracks, vs, laid, over, rest = [], [], {}, {}, list(cut)
            with _installed(rr):
                if by_way:
                    w_ = field_ties.ways(out_b, [(key_of[c], at[c], to.get(c) or []) for c in cut])
                    tracks, vs, laid = list(w_['tracks']), list(w_['vs']), w_['laid']
                    over = w_.get('across') or {}
                    for k_, why in sorted(w_['none'].items()):
                        log(f'route_bus: supply cuts: {k_} -- no way into its island at {at_}: {why}')
                    if not laid:
                        continue
                    rest = [c for c in cut if key_of[c] not in laid]
                if rest:
                    pcb = parse_kicad_pcb_quiet(out_b)
                    pads = [q for c in rest if key_of[c].rsplit('.', 1)[0] in pcb.footprints
                            for q in pcb.footprints[key_of[c].rsplit('.', 1)[0]].pads
                            if q.pad_number == key_of[c].rsplit('.', 1)[1]]
                    got = field_ties._pass(out_b, sorted({net_of[c] for c in rest}), pads, (),
                                           within=[at[c] for c in rest], local=True)
                    if got['segments'] or got['vias']:
                        tracks, vs = tracks + list(got['tracks']), vs + list(got['vs'])
            if not (tracks or vs):
                log(f'route_bus: supply cuts: {", ".join(keys)} -- no tie at {at_}')
                continue
            if i > i0:
                field_ties.floors_to_drawn(out_b, tracks, vs)
            # (GRADED AT THE SIZES THE GROUP STANDS AT, as the grade that found the cuts was: a load is cut where no
            # track and via of those sizes get from it into its island (supply_cuts), and read at the sizes this
            # process starts with -- a finer track, a via half the width -- three loads' ties that reached none of
            # them graded clean, one load with no copper laid for it at all)
            with _installed(rules0):
                g = grade(out_b, f'cuts{i}')
            # A TIE THAT CUTS ANOTHER RAIL'S LOAD OFF ITS ISLAND IS NOT THROWN AWAY FOR IT: that load is tied too, by
            # its own way, and the board graded again (_tie_gate, the supply ties' gate as well). A capacitor's way
            # into its island ran across the one channel the capacitor beside it, of another rail, had to its own;
            # every rung's tie graded one load walled for one tied, and the whole group was routed again a rung down.
            told = []
            for lap_ in range(TIE_LAPS):
                if _clean_grade(g, open_ok, walled_ok, g0):
                    break
                with _installed(rr):
                    tracks, vs, did = _tie_gate(board, step_out, out_b, tracks, vs, g, g0, names_)
                if not did:
                    break
                told += did
                if i > i0:
                    field_ties.floors_to_drawn(out_b, tracks, vs)
                with _installed(rules0):
                    g = grade(out_b, f'cuts{i}g{lap_}')
            key = _group_key(dict(grade=g))
            clean = _clean_grade(g, open_ok, walled_ok, g0)
            said = (f'{", ".join(keys)} tied at {at_} -- {len(tracks)} tracks, {len(vs)} vias'
                    + (' (' + ', '.join(f'{k_} by its way into the island, {mm} mm'
                                        + (f' -- {over[k_]} mm of it over other nets\' pours' if over.get(k_) else '')
                                        for k_, mm in sorted(laid.items())) + ')' if laid else '')
                    + (f'; {"; ".join(told)}' if told else ''))
            if not clean:
                log(f'route_bus: supply cuts: {said}; the board grades {key} (nets open, violations, walled) -- not '
                    f'kept')
                continue
            sj_new = dict(sj, grade=g, cut_ties=dict(cut=cut, rung=i, tracks=len(tracks), vias=len(vs),
                                                     ways=sorted(laid), secs=int(time.time() - t0)))
            with open(js_new, 'w', encoding='utf-8') as f:
                json.dump(sj_new, f, indent=1)
            log(f'route_bus: supply cuts: {said}; the board grades clean'
                + (f' but for the {len(g["open"])} net(s) open and the {len(g["walled"]["walled"])} pad(s) walled in, '
                   f'the router\'s next -- kept' if g['open'] or g['walled']['walled'] else
                   ' -- kept, no fab escalation') + f' ({int(time.time() - t0)} s)')
            return out_b, js_new, sj_new
    log(f'route_bus: supply cuts: no tie left the board clean ({int(time.time() - t0)} s)'
        + ('' if judge else ' -- the fab escalation'))
    return None


def pockets_full(board, path, sj, sizes, names=(), of=None):
    """THE POCKETS of the group's board at `path` (its summary SJ; BOARD the board the group came in with) that hold
    more pads than they have ways out AT THE SIZES THE CHAIN ROUTES AT (_standing_sizes): pocket_ways.full, of the
    pads beside the copper of the group's buses' nets and of the nets `names` (a router's: full names, or the whole
    route's) -- `of`: the parts asked in their place"""
    import pocket_ways
    from coherent_nets import net_keys
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    names_ = {n_ for _s, _d, ns_ in bus for n_ in ns_} | set(names)
    refs = sorted({r_ for s_, ds_, _n in bus for r_ in [s_] + list(ds_)})
    rules0, _sz = _standing_sizes(board, sj, sizes)
    pcb = parse_kicad_pcb_quiet(path)
    keys = net_keys(pcb)
    by = {n_.name: n_.name for n_ in pcb.nets.values() if n_.name}
    by.update({keys.get(n_.name, n_.name): n_.name for n_ in pcb.nets.values() if n_.name})
    with _installed(rules0):
        return pocket_ways.full(pcb, path, refs, sorted({by.get(n_, n_) for n_ in names_}),
                                (rules0.track, rules0.via_size, rules0.clearance), of=of)


def pocket_shut(board, step_out, sj, sizes):
    """THE PADS A GROUP'S LANES SHUT IN TOGETHER, which no quick repair answers: of each pocket its board STEP_OUT (its
    summary SJ; BOARD the board the group came in with) leaves with more pads than ways out at the sizes the chain routes
    at (pockets_full), not a pocket that board had already, nor one with a pad of a poured net in it (_pocket_ties ties
    that pad inside it) -- the pads route.py leaves apart, given the pocket's nets together as the board stands
    (route_alone). ['REF.PAD (net)'], [] where it joins them all, or gives no verdict.
    Each such pad has a way out by itself, so the walls tests pass it, and at the finest sizes the raster passes the
    pocket: asked of route.py it is one net too many. A group the quick repairs had left clean at the sizes asked for
    was handed on so, three pads of a resistor pack behind a lane laid past them with two ways out: the chain found the
    third none in six passes, and shipped its net open, where a rung down the lane ran elsewhere"""
    from coherent_nets import net_keys
    full0 = [pk for pk in pockets_full(board, step_out, sj, sizes) if not pk['poured']]
    if full0:
        was = {k_ for pk in pockets_full(board, board, sj, sizes, of={r_ for pk in full0 for r_ in pk['refs']})
               for k_ in pk['pads']}
        full0 = [pk for pk in full0 if set(pk['pads']) - was]
    if not full0:
        return []
    pcb = parse_kicad_pcb_quiet(step_out)
    keys = net_keys(pcb)
    to = step_out[:-len('.kicad_pcb')] + '.pocket_ask.kicad_pcb'
    _fresh(to)
    with _installed(_standing_sizes(board, sj, sizes)[0]):
        why = route_alone(step_out, to, sorted({keys.get(n, n) for pk in full0 for n in pk['nets']}), keys,
                          router_args(pcb, sizes))
    if why is not None:
        return []
    now = parse_kicad_pcb_quiet(to)
    return [f'{k_} ({pk["net_of"][k_].split("/")[-1]})' for pk in full0 for k_ in sorted(pk['net_of'])
            if pad_join(pcb, now, *k_.split('.', 1)) is None]


def places_taken(lay, lay_path, now, now_path, names, rung):
    """THE PADS WHOSE LAST PLACE FOR A VIA A ROUTER ROUND'S ROUTES TOOK: of the bare surface pads beside the copper of
    the board `now` (at `now_path`) that `lay` (the board it was routed from, at `lay_path`) does not have, on none of
    the nets `names` (full names: the buses' and the round's), those with a place for a via of `rung` (track, via,
    clearance: the chain's sizes) in reach on the lay and none on `now` -- the pockets' own question of a pad by itself
    (pocket_ways.near_view: a via's reach round it, where only a via site or copper of its net is a way). Not walled
    in: such a pad may still leave along its own layer, and the walls tests read it free. But it has then one way
    left where it had two, and the chain's route step gives that one to whichever net it asks first -- a termination
    resistor's pad, a router's track laid along it over every place a via of its had, shipped open past an address
    line routed across the way it had left. Its place is held for the round after (_router_step). ['REF.PAD'], sorted"""
    import types
    import pocket_ways
    from kicad_parser import is_immutable_copper
    r3 = lambda v: round(v, 3)      # noqa: E731
    nm = lambda pcb, o: pcb.nets[o.net_id].name if o.net_id in pcb.nets else None       # noqa: E731
    run = lambda pcb, s_: (nm(pcb, s_), s_.layer) + tuple(sorted([(r3(s_.start_x), r3(s_.start_y)),      # noqa: E731
                                                                  (r3(s_.end_x), r3(s_.end_y))]))
    had = {run(lay, s_) for s_ in lay.segments} | {(nm(lay, v_), r3(v_.x), r3(v_.y)) for v_ in lay.vias}
    new = [(min(s_.start_x, s_.end_x), min(s_.start_y, s_.end_y), max(s_.start_x, s_.end_x), max(s_.start_y, s_.end_y))
           for s_ in now.segments if run(now, s_) not in had] + \
        [(v_.x, v_.y, v_.x, v_.y) for v_ in now.vias if (nm(now, v_), r3(v_.x), r3(v_.y)) not in had]
    if not new:
        return []
    reach = pocket_ways.near_view(rung)
    far = reach + rung[1] + rung[2]
    names = set(names)
    layers = list(now.board_info.copper_layers)
    pours = {(z_.net_id, z_.layer) for z_ in now.zones or () if z_.net_id}

    def way(pcb, fixed, pad, home):
        """the kind of the nearest way `pad` has in its near view: 'via', 'net' or None"""
        view = (pad.global_x - reach, pad.global_y - reach, pad.global_x + reach, pad.global_y + reach)
        walls = _walls(_cropped(pcb, types.SimpleNamespace(pads=[pad])), fixed, pad.net_id, is_immutable_copper)
        room = pocket_ways._net_rooms(walls, pcb, pad.net_id, home, layers, view, rung, CAGE_STEP)
        got = pocket_ways._nearest(pocket_ways._rooms(room, [pad], view, CAGE_STEP), False)
        return got[1] if got else None
    fixed_n, fixed_l = _fixed_nets(now, now_path, names), _fixed_nets(lay, lay_path, names)
    out = set()
    for ref, foot in now.footprints.items():
        for i, p in enumerate(foot.pads):
            on = [L for L in layers if L in p.layers]
            if not p.net_id or p.net_id not in now.nets or p.net_name in names or len(on) != 1 \
                    or len(now.nets[p.net_id].pads) < 2 or (p.net_id, on[0]) in pours \
                    or not any(b[0] - far <= p.global_x <= b[2] + far and b[1] - far <= p.global_y <= b[3] + far
                               for b in new) or not _bare_pad(now, p):
                continue
            if way(now, fixed_n, p, on[0]) is None and way(lay, fixed_l, lay.footprints[ref].pads[i], on[0]) == 'via':
                out.add(f'{ref}.{p.pad_number}')
    return sorted(out)


def pocket_fill(had, now):
    """THE PADS A ROUTER'S ROUTES LEAVE WITH NO WAY OUT OF A POCKET, beyond those the lay it routed from left: of the
    over-full pockets `now` (pockets_full, on the router's board) and `had` (on the lay), the pads left on the router's
    board that the lay did not leave, where it leaves more of them than the lay did -- else none (a pocket's best
    order may leave another pad of the same count). ['REF.PAD'], sorted"""
    left_now = {k_ for pk in now for k_ in pk['pads']}
    left_had = {k_ for pk in had for k_ in pk['pads']}
    return sorted(left_now - left_had) if len(left_now) > len(left_had) else []


def _pocket_ties(board, step_out, step_json, sj, grp, log, sizes):
    """THE POCKETS A GROUP'S LANES LEAVE WITH FEWER WAYS OUT THAN NETS, ANSWERED (pocket_ways), once its supply ties
    stand: on the group's board STEP_OUT (its summary SJ; BOARD the board the group came in with), each part beside
    its arrays whose bare pads on one layer, of two or more nets, cannot all have a way out at once AT THE SIZES THE
    CHAIN ROUTES AT (pocket_ways.full: a gap a track wide is one net's way, a via site one net's) has the pad of its
    POURED net tied inside the pocket -- a stub and a via to its pour, the other nets' ways out held while it is
    searched (pocket_ways.tie) -- so the way out is the pad's whose net has no pour, AND THAT WAY IS LAID FOR IT, a
    track of its own layer to the first place past the gap a via of the chain's fits (pocket_ways.way_out: the
    chain's search does not take a gap that is an exact fit, and the step's own walls test, which asks the search's
    question, names the pad walled in once the tie stands on the pocket's one via site). The step's walls tests ask
    each pad alone, at the finest a later step draws, and pass such a part: each pad has its way, the same one.
    Handed on so, the chain's route step gives that way to whichever net it asks first, and the other ships open.

    At the sizes the group stands at, then on each rung of the fab ladder below them FOR THOSE TIES ALONE, the
    project's minimums lowered to what they draw (field_ties.floors_to_drawn) -- as the supply cuts' ties are laid
    (_cut_ties): a pocket over-full at the chain's via has by that reading no place for one inside.

    KEPT, a rung at a time, where the board then grades no worse (board_grade: no more nets open, no more violations,
    nothing more walled in -- what a tie walls answered by the ties' own gate, _tie_gate) and fewer pads are left
    with no way. Where each tie found its place and shut others in, no finer rung is asked: that is for the lanes to
    answer (_lanes_aside). A POCKET STILL OVER-FULL IS NAMED WALLED IN: its pads with no way at the chain's sizes join
    the grade's `walled` (and `full`, apart). Returns (OUT, its summary's path, its summary): the tied board's, its
    summary the group's with the new `grade` and `pocket_ties` {pockets, tied, rung, tracks, vias, full, first, secs};
    STEP_OUT's own where no pocket is over-full.

    A POCKET IS THE ROOM, NOT THE PART (pocket_ways.full): the parts whose ways out cannot stand together are asked
    as one. AND WHAT THE LAY TEACHES (`first`): the bare pads of the poured nets of each pocket still over-full that
    the lanes made -- for the group laid again with them tied before its lanes (_lay_taught)"""
    import field_ties
    import pocket_ways
    from copy_board import copy_board
    t0 = time.time()
    g0 = sj['grade']
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    names_ = sorted({n_ for _s, _d, ns_ in bus for n_ in ns_})
    rules0, _sz = _standing_sizes(board, sj, sizes)
    rung0 = (rules0.track, rules0.via_size, rules0.clearance)
    rank = lambda g_: (len(g_['open']) + len((g_.get('router') or {}).get('open') or ()),       # noqa: E731
                       math.inf if g_['drc']['n'] is None else g_['drc']['n'], len(g_['walled']['walled']))

    def ask(path, of=None):
        """the pockets of the board at `path` that hold more pads than they have ways out, at the chain's sizes
        (`of`: the parts asked, pocket_ways.full's)"""
        return pockets_full(board, path, sj, sizes, of=of)

    def said(pk):
        return (f"{pk['ref']} on {pk['layer']} -- " + ', '.join(f"{nm.split('/')[-1]} ({', '.join(ps)})"
                                                               for nm, ps in sorted(pk['nets'].items()))
                + f": a way for {len(pk['served'])} of its {len(pk['net_of'])} pads")
    full0 = ask(step_out)
    if not full0:
        return step_out, step_json, sj
    at0 = f'track {rung0[0]} via {rung0[1]} clearance {rung0[2]}'
    log(f'route_bus: pockets: {len(full0)} pocket(s) of more pads than ways out at {at0} (the sizes the chain routes '
        f'at): ' + '; '.join(said(pk) for pk in full0))
    stem = step_out[:-len('.kicad_pcb')]
    out_b, js_new = stem + '.pockets.kicad_pcb', stem + '.pockets.summary.json'
    _r, _pol, rungs = _ladder(board, sizes)
    i0 = int((sj.get('escalation') or {}).get('kept') or 0)
    kept_t, kept_v, kept, kept_at, g_kept, now = [], [], {}, None, None, full0
    stands = False          # (whether OUT holds exactly the ties kept)
    for i, rr in [(i0, rules0)] + [(i0 + 1 + j, rr) for j, rr in enumerate(rungs[i0:])]:
        todo = [pk for pk in now if pk['poured']]
        if not todo:
            break
        at_ = f'track {rr.fan_track} via {rr.via_size}/{rr.via_drill} (rung {i})'
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(step_out, out_b)
        field_ties.relay(out_b, kept_t, kept_v)
        stands = False
        tracks, vs, laid, led, placed = [], [], {}, {}, 0
        with _installed(rr):
            a = field_ties._load(out_b)
            filled = field_ties._pours(out_b)
            for pk in todo:
                got = pocket_ways.tie(a, pk, filled, rules0.track, rules0.via_size, rules0.via_drill)
                for k_, why in sorted(got['none'].items()):
                    log(f'route_bus: pockets: {k_} -- no tie inside its pocket at {at_}: {why}')
                if not got['tied'] or got['none']:
                    continue                # (nothing of a pocket is laid until its every poured pad has its tie)
                # ...AND THE WAY OUT LAID FOR THE PADS IT IS LEFT TO (pocket_ways.way_out), at the sizes the group
                # stands at, else at this rung's
                grow = rules0.via_size + rules0.clearance
                with _installed(rules0):
                    w = pocket_ways.way_out(got['board'], pk, filled, grow)
                if w['none']:
                    w = pocket_ways.way_out(got['board'], pk, filled, grow)
                for k_, why in sorted(w['none'].items()):
                    log(f'route_bus: pockets: {k_} -- no way out of its pocket laid at {at_}: {why}')
                a = w['board']
                tracks, vs = tracks + list(got['tracks']) + list(w['tracks']), vs + list(got['vs']) + list(w['vs'])
                laid.update(got['tied'])
                led.update(w['joined'])
                placed += 1
        if not (tracks or vs):
            continue
        field_ties.relay(out_b, tracks, vs)
        all_t, all_v = kept_t + tracks, kept_v + vs
        field_ties.floors_to_drawn(out_b, all_t, all_v)
        base = g_kept or g0
        worse = lambda g_: rank(g_) > rank(base) or \
            bool(set(g_['walled']['walled']) - set(base['walled']['walled']))      # noqa: E731
        left = lambda pks: {k_ for pk in pks for k_ in pk['pads']}      # noqa: E731
        # (WHERE AS MANY PADS ARE LEFT WITH NO WAY nothing is kept, however the board grades: asked before each grade, which of a large board takes a minute)
        after, told, no_fewer = ask(out_b), [], lambda pks: len(left(pks)) >= len(left(now))      # noqa: E731
        none_said = lambda: log(f'route_bus: pockets: {", ".join(sorted(laid))} tied inside its pocket at {at_}{"; " + "; ".join(told) if told else ""} '      # noqa: E731
                                f'-- NOT KEPT: {len(left(after))} pad(s) with no way against {len(left(now))}')
        if no_fewer(after):
            none_said()
            continue
        with _installed(rules0):
            g = board_grade(board, out_b, bus, os.path.join(os.path.dirname(step_out), 'pockets'),
                            log=lambda *a_: None, tag=f'pockets{i}', field=sj.get('field'), router=router)
        for lap_ in range(TIE_LAPS):
            if not worse(g):
                break
            # (WHAT A TIE CUT OFF OR WALLED IN, ANSWERED BY THE MEASURE THAT NAMED IT: the ties' own gate)
            with _installed(rr):
                all_t, all_v, did = _tie_gate(board, step_out, out_b, all_t, all_v, g, g0, names_)
            if not did:
                break
            told += did
            field_ties.floors_to_drawn(out_b, all_t, all_v)
            after = ask(out_b) if all_t or all_v else now
            if no_fewer(after):
                break
            with _installed(rules0):
                g = board_grade(board, out_b, bus, os.path.join(os.path.dirname(step_out), 'pockets'),
                                log=lambda *a_: None, tag=f'pockets{i}g{lap_}', field=sj.get('field'), router=router)
        if no_fewer(after):
            none_said()
            # (every tie had its place and shut others in: a finer one stands in that place too. What frees such a pocket is a lane that moves, _lanes_aside)
            if placed == len(todo) and told:
                break
            continue
        line = (f'{", ".join(sorted(laid))} tied inside its pocket at {at_}'
                + (f', {", ".join(sorted(led))} given its way out of it' if led else '')
                + f' -- {len(tracks)} tracks, {len(vs)} vias '
                f'({", ".join(f"{k_} {mm} mm" for k_, mm in sorted({**laid, **led}.items()))})'
                + (f'; {"; ".join(told)}' if told else ''))
        if worse(g):
            log(f'route_bus: pockets: {line} -- NOT KEPT: the board grades {rank(g)} (nets open, violations, walled) '
                f'against {rank(base)}, {len(left(after))} pad(s) with no way against {len(left(now))}')
            continue
        kept_t, kept_v, g_kept, now, kept_at, stands = all_t, all_v, g, after, i, True
        kept.update(laid)
        kept.update(led)
        log(f'route_bus: pockets: {line}; the board grades {rank(g)} (nets open, violations, walled), kept')
    if (kept_t or kept_v) and not stands:
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(step_out, out_b)
        field_ties.relay(out_b, kept_t, kept_v)
        field_ties.floors_to_drawn(out_b, kept_t, kept_v)
    # A POCKET STILL OVER-FULL IS NAMED: its pads with no way at the chain's sizes are walled in there
    g = dict(g_kept or g0)
    named = sorted(f"{k_} ({pk['net_of'][k_]})" for pk in now for k_ in pk['pads'])
    if named:
        g['walled'] = dict(g['walled'], full=named,
                           walled=sorted(set(g['walled']['walled']) | {k_ for pk in now for k_ in pk['pads']}))
        log(f'route_bus: pockets: WALLED IN at {at0}, a pocket with fewer ways out than pads and no pad of a poured '
            f'net left to tie inside it: {", ".join(named)} -- the net ships open unless a later step lays a finer via')
    # ...AND WHAT IT TEACHES THE NEXT LAY (`first`): the bare pads of the poured nets of each pocket still over-full
    # THAT THE LANES MADE -- a pad of it left with no way that has one on the board the group came in with. Tied
    # inside the pocket they had no place at any rung: the lanes stand on every place a via of theirs fits. Tied
    # before the lanes (route_buses, field_ties.lay_rails) each has the place beside its pad, and the lanes go round it
    first = []
    if named:
        was = {k_ for pk in ask(board, of={r_ for pk in now for r_ in pk['refs']}) for k_ in pk['pads']}
        first = sorted({k_ for pk in now if set(pk['pads']) - was for nm in pk['poured'] for k_ in pk['nets'][nm]})
    sj_new = dict(sj, grade=g, pocket_ties=dict(
        pockets=[dict(ref=pk['ref'], layer=pk['layer'], nets=pk['nets'], served=pk['served'], left=pk['left'])
                 for pk in full0], tied=sorted(kept), rung=kept_at, tracks=len(kept_t), vias=len(kept_v),
        full=named, first=first, secs=int(time.time() - t0)))
    with open(js_new, 'w', encoding='utf-8') as f:
        json.dump(sj_new, f, indent=1)
    log(f'route_bus: pockets: {len(kept)} pad(s) tied, {len(named)} left with no way ({int(time.time() - t0)} s)')
    return (out_b if kept_t or kept_v else step_out), js_new, sj_new


def _other_pads(board, step_out, step_json, sj, grp, log, sizes):
    """THE PADS OF ITS NETS THAT LIE ON NO PART OF ITS BUSES, JOINED: the resistor a clock ends on, a second chip on the same line, a test connector. A bus's lanes join its own parts, and its
    grade asks no more (open_on), so a net with a pad elsewhere left the step open, and the chain's route step had to find that pad a way among all other nets, round lanes it may not move.
    Once a group's lanes and ties stand on STEP_OUT (its summary SJ; BOARD the board the group came in with) such a net gets the way it has in the plan of ALL nets, the chain's route step's own
    (plan_boxed_start's `lay`): laid by themselves, four lines to connectors across the board stood in the way of fifty others, 61 vias for 17. One the plan has no whole route for is given to route.py by
    itself as the board stands (route_alone), at the sizes the group stands at and, where it cannot join it otherwise, its own last rungs: of what it lays only the ways from such pads to the rest
    of their nets are taken (pad_join). No lane
    changes. KEPT where the board grades no worse (board_grade: nets open, violations, balls walled in; what a way shuts in is asked for with it, and laid too). Else without the nets whose ways
    shut a pad in (`beside`), as the others were laid, which costs a grade and no route: those left out are the route step's, which plans them with all the others. (Each net asked for by itself, in
    up to three laps, took twenty routes and as many grades for nine nets, a quarter of an hour, and joined one.) Each by itself, those of the most pads last, only where
    their ways together leave a net open or break a rule. Returns (OUT, its summary's path, its summary with `other_pads` {asked, joined, left: {pad: why}, tracks, vias, secs}); as they came where every pad is joined"""
    import field_ties
    from coherent_nets import net_keys
    from copy_board import copy_board
    from net_rescue import _net_component_info
    t0, g0 = time.time(), sj['grade']
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    rules0, sizes_ = _standing_sizes(board, sj, sizes)
    pcb = parse_kicad_pcb_quiet(step_out)
    keys = net_keys(pcb)
    its, parts = {n_ for _s, _d, ns_ in (*bus, *router) for n_ in ns_}, {r_ for s_, ds_, _n in (*bus, *router) for r_ in (s_, *ds_)}
    poured = {z_.net_id for z_ in pcb.zones or () if z_.net_id}

    def apart(p_):
        """{net (the whole route's name): the pads that hang on none of its largest piece} of the group's nets on the board P_"""
        out = {}
        for i_, n_ in p_.nets.items():
            if keys.get(n_.name, n_.name) not in its and n_.name not in its or i_ in poured or len(n_.pads) < 2:
                continue
            with contextlib.redirect_stdout(io.StringIO()):
                of = _net_component_info(p_, i_)[2]
            # (of two alike the one on the buses' parts is the net)
            most = max(of, key=lambda c: (len(of[c]), any(q.component_ref in parts for q in of[c]), -c), default=None)
            off = [q for c, ps in of.items() if c != most for q in ps]
            if off:
                out[keys.get(n_.name, n_.name)] = off
        return out
    todo = apart(pcb)
    if not todo:
        return step_out, step_json, sj
    stem = step_out[:-len('.kicad_pcb')]
    work = os.path.join(os.path.dirname(step_out), 'others')
    os.makedirs(work, exist_ok=True)
    rank = lambda g_: (len(g_['open']) + len((g_.get('router') or {}).get('open') or ()),       # noqa: E731
                       math.inf if g_['drc']['n'] is None else g_['drc']['n'], len(g_['walled']['walled']))
    args, tried, last = router_args(pcb, sizes_), [0], {}

    def pads_of(p_, ks):
        """{net: its pads} of the pads KS ['REF.PAD'] of the board P_"""
        out = {}
        for k_ in ks:
            ref, _dot, num = k_.partition('.')
            q = next((q for q in p_.footprints[ref].pads if str(q.pad_number) == num and q.net_id), None) if ref in p_.footprints else None
            if q is not None:
                out.setdefault(keys.get(q.net_name, q.net_name), []).append(q)
        return out

    def as_planned(cur, nets):
        """(the board `cur` with the routes of `nets` in the plan of all its nets laid, {net: (tracks, vias)} of them): those with a whole route there"""
        to = os.path.join(work, f'{tried[0]}_plan.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(cur, to)
        out = laid_as_planned(to, set(nets), keys)
        return (to, out) if out else (cur, out)

    def laid(cur, tr, vs):
        """(the board CUR with the tracks TR and vias VS laid, its grade)"""
        nxt = os.path.join(work, f'{tried[0]}_joined.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(cur, nxt)
        field_ties.relay(nxt, tr, vs)
        field_ties.floors_to_drawn(nxt, tr, vs)
        return nxt, board_grade(board, nxt, bus, work, log=lambda *a_: None, tag=f'others{tried[0]}', field=sj.get('field'), router=router)

    def beside(own, pads):
        """of the nets OWN {net: (its tracks, its vias)} the one that lies nearest to each of PADS, which the board with all of it walls in"""
        from geometry_utils import point_to_segment_distance as far
        off = lambda q, ts, vs: min([far(q.global_x, q.global_y, *t['start'], *t['end']) - t['width'] / 2 for t in ts]         # noqa: E731
                                    + [math.hypot(q.global_x - v['x'], q.global_y - v['y']) - v['size'] / 2 for v in vs])
        return {min(its, key=lambda n: (off(q, *own[n]), n)) for q in pads for its in ([n for n, (ts, vs) in own.items() if (ts or vs) and n != keys.get(q.net_name, q.net_name)],) if its}

    def joined(cur, nets, g_, plan=True):
        """the board `cur` (its grade `g_`) with the pads of `nets` joined, as the plan of all nets has it or else as route.py joins them: (board, grade, {pad: why not}, tracks, vias); None as
        grade: it grades worse, and LAST has, of its laps that left no net open and broke no rule, the one that walled the fewest pads in: what was laid for each net, and those pads. What their ways shut in is asked for WITH them on `cur`, so that the router's plan has a way for each,
        and laid with them"""
        name, ask = lambda q: f'{q.component_ref}.{q.pad_number}', dict(nets)                   # noqa: E731
        for _lap in range(TIE_LAPS):
            tried[0] += 1
            to = os.path.join(work, f'{tried[0]}_route.kicad_pcb')
            on, had = as_planned(cur, ask) if plan and not _lap else (cur, {})
            own, no, rest = {n: (list(t_), list(v_)) for n, (t_, v_) in had.items()}, {}, {n: qs for n, qs in ask.items() if n not in had}
            pb, why = parse_kicad_pcb_quiet(on), route_alone(on, to, sorted(rest), keys, args) if rest else None
            pt = parse_kicad_pcb_quiet(to) if rest and not why else None
            for n, q in ((n, q) for n in sorted(rest) for q in rest[n]):
                got = None if why else pad_join(pb, pt, q.component_ref, q.pad_number)
                if got is None:
                    no[name(q)] = why or 'route.py finds it no way as the board stands'
                    continue
                t_, v_ = own.setdefault(n, ([], []))
                t_ += [t for t in got[0] if t not in t_]
                v_ += [v for v in got[1] if v not in v_]
            tr, vs = ([x for its_ in own.values() for x in its_[i]] for i in (0, 1))
            if not (tr or vs):
                return cur, g_, no, [], []
            nxt, g = laid(cur, tr, vs)
            new = pads_of(pb, set(g['walled']['walled']) - set(g_['walled']['walled']))
            shut = {n: [q for q in qs if name(q) not in {name(o) for o in ask.get(n, ())}] for n, qs in new.items()}
            if rank(g)[:2] <= rank(g_)[:2] and len(g['walled']['walled']) <= len(g_['walled']['walled']) and not shut:
                return nxt, g, no, tr, vs
            in_ = [q for qs in new.values() for q in qs]
            if rank(g)[:2] <= rank(g_)[:2] and (not last or len(in_) < len(last['shut'])):
                last.update(own=own, no=no, shut=in_)
            if rank(g)[:2] > rank(g_)[:2] or not any(shut.values()):
                break
            ask = {n: [*ask.get(n, ()), *shut.get(n, ())] for n in {*ask, *shut}}
        return cur, None, no, [], []
    bus_events.doing('the other pads of the buses\' nets')
    cur, g_now, no, tracks, vias = joined(step_out, todo, g0)
    if g_now is None:
        # (their ways taken together shut something in: without those that do, one after the other)
        ways, shut = dict(last.get('own', {})), last.get('shut')
        for _lap in range(TIE_LAPS):
            ways = {n: its_ for n, its_ in ways.items() if n not in beside(ways, shut)} if shut else {}
            if not ways:
                break
            tried[0] += 1
            tr, vs = ([x for its_ in ways.values() for x in its_[i]] for i in (0, 1))
            to, g = laid(step_out, tr, vs)
            if all(a <= b for a, b in zip(rank(g), rank(g0))):
                cur, g_now, tracks, vias = to, g, tr, vs
                break
            shut = [q for qs in pads_of(pcb, set(g['walled']['walled']) - set(g0['walled']['walled'])).values() for q in qs]
        if last:
            no = {**last['no'], **{f'{q.component_ref}.{q.pad_number}': 'the board grades worse with its way' for n in set(todo) & set(last['own']) - set(ways) for q in todo[n]}}
            if g_now is None:
                cur, g_now, tracks, vias = step_out, g0, [], []
    if g_now is None:
        # (or come too near: each net's by itself)
        cur, g_now, no, tracks, vias = step_out, g0, {}, [], []
        for n in sorted(todo, key=lambda n: (len(todo[n]), n)):
            to, g, no_, tr, vs = joined(cur, {n: todo[n]}, g_now, plan=False)
            if g is None:
                no.update({f'{q.component_ref}.{q.pad_number}': 'the board grades worse with its way' for q in todo[n]})
                continue
            cur, g_now, tracks, vias = to, g, tracks + tr, vias + vs
            no.update(no_)
    left = apart(parse_kicad_pcb_quiet(cur)) if tracks or vias else todo
    asked = {n: [f'{q.component_ref}.{q.pad_number}' for q in qs] for n, qs in sorted(todo.items())}
    rec = dict(asked=asked, joined=sorted(set(todo) - set(left)), left={k: v for k, v in sorted(no.items())}, tracks=len(tracks), vias=len(vias), secs=round(time.time() - t0, 1))
    log(f'route_bus: {sum(map(len, asked.values()))} pad(s) of {len(asked)} net(s) of the buses on parts of none, joined: {", ".join(rec["joined"]) or "none"} '
        f'-- {len(tracks)} tracks, {len(vias)} vias' + ('; left: ' + ', '.join(f'{k} ({v})' for k, v in rec['left'].items()) if left else '')
        + f'; the board grades {rank(g_now)} (nets open, violations, walled) ({rec["secs"]:.0f} s)')
    if not (tracks or vias):
        return step_out, step_json, dict(sj, other_pads=rec)
    out_b, js_new = stem + '.others.kicad_pcb', stem + '.others.summary.json'
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(cur, out_b)
    sj_new = dict(sj, grade=g_now, other_pads=rec)
    with open(js_new, 'w', encoding='utf-8') as f:
        json.dump(sj_new, f, indent=1)
    return out_b, js_new, sj_new


def laid_as_planned(board, nets, keys):
    """{net: (tracks, vias)} THE ROUTES OF `nets` (the whole route's names, `keys` of the board) IN THE PLAN OF ALL NETS OF THE BOARD, the chain's route step's own, laid on BOARD in place: of those
    with a whole route there"""
    import field_ties
    pcb = parse_kicad_pcb_quiet(board)
    whole = {keys.get(n_.name, n_.name): (n_.name, i_) for i_, n_ in pcb.nets.items() if keys.get(n_.name, n_.name) in nets}
    ask = plan_boxed_start(board, pads=True, lay=[n_ for n_, _i in whole.values()])
    ask()
    got, out = ask.copper(), {}
    for n, (nm, i_) in sorted(whole.items()):
        if nm in got:
            out[n] = tuple([dict(o, net_id=i_, **({'start': tuple(o['start']), 'end': tuple(o['end'])} if 'start' in o else {})) for o in got[nm][k_]] for k_ in ('tracks', 'vias'))
    if out:
        field_ties.relay(board, [t for its_, _v in out.values() for t in its_], [v for _t, its_ in out.values() for v in its_])
    return out


def lanes_free(path, board):
    """THE STEP'S OWN LANES UNLOCKED on the board at PATH, in place, for a question that may lay them again: each bus hands them on locked (lock_lanes), for every step after it, and no repair moves a locked
    track. What BOARD, the one the group came in with, has locked stays so (autoroute.unlock_lanes). Returns their nets, and the call that locks them on a board as they were, (that board, the nets it was asked
    for): what was locked on PATH, and of a lane's net that was laid again what is new"""
    from autoroute import unlock_lanes
    from protected_nets import pro_path_for_board, read_protected_nets
    names = {n for n, why in read_protected_nets(pro_path_for_board(path)).items() if why == 'bus'} - set(read_protected_nets(pro_path_for_board(board)))
    r4 = lambda *v: tuple(round(q, 4) for q in v)       # noqa: E731

    def its(p_):
        """[(a place, the net, the item)] of the lanes' nets on the board at P_"""
        b = parse_kicad_pcb_quiet(p_)
        return [((nm, *((o.layer, *sorted([r4(o.start_x, o.start_y), r4(o.end_x, o.end_y)])) if hasattr(o, 'start_x') else r4(o.x, o.y))), nm, o)
                for o in [*b.segments, *b.vias] if o.net_id in b.nets for nm in [b.nets[o.net_id].name] if nm in names]
    had = {at: bool(o.locked) for at, _n, o in its(path)}
    unlock_lanes(path, board)

    def lock(on, asked=()):
        ours = [o for at, nm, o in its(on) if had.get(at, nm not in asked)]
        with open(on, encoding='utf-8') as f:
            txt, _n = lock_lanes(f.read(), {o.net_id for o in ours}, names, {o.uuid for o in ours})
        with open(on, 'w', encoding='utf-8') as f:
            f.write(txt)
    return names, lock


def made_lanes(path, nets):
    """the NETS (full names) of the board at PATH, in place, on record as the bus's own and locked, as a bus hands on its lanes: no later step rips them, or takes their pair for one that no bus has"""
    from protected_nets import persist_protected_nets, pro_path_for_board
    ids = {i for i, n in parse_kicad_pcb_quiet(path).nets.items() if n.name in nets}
    with open(path, encoding='utf-8') as f:
        txt, _n = lock_lanes(f.read(), ids, nets)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(txt)
    persist_protected_nets(pro_path_for_board(path), dict.fromkeys(sorted(nets), 'bus'), verbose=False)


def over_vias(was, now, lanes):
    """those of the LANES (full names) that have more vias on the board NOW than a lane may have (route_lanes.LANE_VIAS), and more than on WAS, both parsed"""
    from route_lanes import LANE_VIAS
    had, has = (collections.Counter(b.nets[v.net_id].name for v in b.vias if v.net_id in b.nets) for b in (was, now))
    return {n for n in lanes if has[n] > max(LANE_VIAS, had[n])}


def let_out(board, step_out, sj, lost, work, sizes, whole=False, laps=SHUT_IN_LAPS):
    """THE NETS `lost` (their full names) LET OUT OF WHAT THE GROUP'S LANES CLOSED, the lanes in their way laid again with them. No later step may move a lane; here they are the step's own still:
    what STEP_OUT (the group's board, its summary SJ) has over BOARD, the one the group came in with, their locks off while route.py is asked (lanes_free). It joins such a net as the board stands, and
    where it cannot it asks for it together with the routes in its way (route_alone's `since`; the legs of a pair stay). Two or three lanes go a track aside in seconds, where laying the group again takes a
    quarter of an hour. A lane that comes back with more vias than a lane may have (over_vias) stays where it is, and the question is asked once more. (Asked with the lanes locked, as they are handed on, nothing but the router's own copper could give way.) THE NET
    ITSELF then lies as the plan of all nets has it (laid_as_planned), where that has a whole route for it: laid by itself, a line across the board to a connector stands in others' way. One of the
    buses' own, which the lay had left open, is a lane from then on (made_lanes).
    WHOLE: they are nets whose pieces the lanes parted, and one is joined where it lies in one piece then: laid as far as it reaches a rail takes ground and closes nothing. A net whose pad their ways
    shut in is asked for WITH them then (SHUT_IN_LAPS times at the most): a rail laid whole had the last way of the line beside it to a resistor, and asked for together each had one.
    (the board, its grade, {asked, joined, moved: the nets laid again, left: {net: why}}): where more of them are joined and the board grades no worse in anything (nets open, violations, pads
    walled in); else (None, SJ's grade, the record)"""
    import shutil

    import field_ties
    import negotiated_buses as nb
    from coherent_nets import net_keys
    from copy_board import copy_board
    from net_rescue import _net_component_info
    from protected_nets import pro_path_for_board, read_protected_nets
    pcb = parse_kicad_pcb_quiet(step_out)
    keys = net_keys(pcb)
    full, short = {keys.get(n.name, n.name): n.name for n in pcb.nets.values() if n.name}, [keys.get(n, n) for n in lost]
    os.makedirs(work, exist_ok=True)
    since, nxt = (os.path.join(work, f'{q}.kicad_pcb') for q in ('since', 'joined'))
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(board, since)
        copy_board(step_out, nxt)
    pro, stay = pro_path_for_board(since), {full[n] for legs in pairs_of(full) for n in legs}
    none = lambda why: (None, sj['grade'], dict(asked=lost, joined=[], moved=[], left=dict.fromkeys(lost, why)))      # noqa: E731
    for lap in range(2):
        free, to = (os.path.join(work, f'{q}{lap or ""}.kicad_pcb') for q in ('free', 'route'))
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(step_out, free)
        lanes, lock = lanes_free(free, board)
        if os.path.isfile(pro):
            nb._set_protected(pro, {**read_protected_nets(pro), **dict.fromkeys(stay, PAIR_HOLD)})
        why = route_alone(free, to, short, keys, router_args(pcb, _standing_sizes(board, sj, sizes)[1]), since)
        if why:
            return none(why)
        lock(to, lost)
        got = parse_kicad_pcb_quiet(to)
        many = over_vias(pcb, got, lanes - set(lost))
        if not many:
            break
        stay |= many
    else:
        return none(f'no way but with four vias on a lane ({", ".join(sorted(keys.get(n, n) for n in many))})')

    def parts(p_, n):
        """in how many pieces the net N lies on the board P_"""
        with contextlib.redirect_stdout(io.StringIO()):
            return len(_net_component_info(p_, next(i for i, x in p_.nets.items() if x.name == n))[2])
    joined = [n for n in lost if parts(got, n) < (2 if whole else parts(pcb, n))]
    if not joined:
        return none('no way, whichever lanes give way')
    shutil.copyfile(to, nxt)
    ways = {n: w for n in changed_nets(step_out, to, set(full)) for w in [way_record(pcb, got, full[n])] if w}
    its = {keys.get(n, n) for n in joined} & set(ways)
    rec = os.path.join(work, 'ways.json')
    with open(rec, 'w', encoding='utf-8') as f:
        json.dump(dict(ways=[ways[n] for n in sorted(its)]), f)
    # (a supply's necked tracks end between the places a way is recorded to: not found again, the net lies as route.py laid it)
    had = {} if take_up_found(nxt, rec) else laid_as_planned(nxt, its, keys)
    if its - set(had):
        shutil.copyfile(to, nxt)
        had = {}
    laid = [(w['tracks'], w['vias']) for n, w in ways.items() if n not in had] + list(had.values())
    field_ties.floors_to_drawn(nxt, [t for ts, _v in laid for t in ts], [v for _t, vs in laid for v in vs])
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    g = board_grade(board, nxt, bus, work, log=lambda *a_: None, tag='let_out', field=sj.get('field'), router=router)
    rank = lambda g_: (len(g_['open']) + len((g_.get('router') or {}).get('open') or ()),       # noqa: E731
                       math.inf if g_['drc']['n'] is None else g_['drc']['n'], len(g_['walled']['walled']))
    if any(a > b for a, b in zip(rank(g), rank(sj['grade']))):
        if whole and laps:
            now, net = parse_kicad_pcb_quiet(nxt), {f'{p.component_ref}.{p.pad_number}': p.net_name for f in pcb.footprints.values() for p in f.pads}
            shut = {n for n in {net[k] for k in set(g['walled']['walled']) - set(sj['grade']['walled']['walled']) if net.get(k)} - set(lost) if parts(now, n) > 1}
            more = let_out(board, step_out, sj, sorted({*lost, *shut}), work, sizes, True, laps - 1) if shut else (None,)
            if more[0]:
                return more
        return none(f'the board grades worse with their ways: {rank(g)} against {rank(sj["grade"])} (nets open, violations, walled)')
    own = {n for n in joined if parts(got, n) == 1} & {full.get(k, k) for *_ends, nets in bus for k in nets}
    if own:
        made_lanes(nxt, own)
    return nxt, g, dict(asked=lost, joined=joined, moved=sorted(set(ways) - {keys.get(n, n) for n in lost}), left={n: 'no way, whichever lanes give way' for n in lost if n not in joined})


def pads_let_out(board, step_out, sj, lost, work, sizes):
    """THE PADS `lost` ['NET at REF.PAD'] JOINED, EACH BY ITSELF, while little else lies: the pads a lay walled in (_lanes_aside), and the balls it cut off their pour that the plan of the chain's route step
    has no place for a via of (_shut_out). What way such a ball has left is narrow, stands in no plan, and is often the only one of another rail's ball beside it as well: whichever of the two the route step
    came to first had it, and the other shipped open. The route step's own repair of a pour's cut pieces (pour_cut_exchange) is asked for the pieces these pads stand on alone, by the least copper -- to the
    main body of the pour, of a net without one to the nearest of its other pieces: with nothing moved; then, for what that leaves and for the pads it shuts in, with the group's lanes free to go aside
    (lanes_free), but for one that came back with more vias than a lane may have (over_vias). As let_out: (the board, its grade, {asked, joined, shut: the pads joined with them for being shut in, moved, left}), the best lap's, where one is joined and the board grades no worse in
    anything; else (None, SJ's grade, the record)"""
    import dataclasses

    import field_ties
    import kicad_exact_fill as kf
    import pour_cut_exchange
    import served_pairs
    import ship_vias
    from coherent_nets import net_keys
    from copy_board import copy_board
    from net_rescue import _net_component_info
    os.makedirs(work, exist_ok=True)
    nxt, got, back = (os.path.join(work, f'{q}.kicad_pcb') for q in ('next', 'joined', 'back'))
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(step_out, nxt)
    pcb, was, stay = parse_kicad_pcb_quiet(step_out), parse_kicad_pcb_quiet(board), set()
    keys, ids = net_keys(pcb), {n.name: i for i, n in pcb.nets.items() if n.name}
    full = {keys.get(n, n): n for n in ids}
    net = {f'{p.component_ref}.{p.pad_number}': p.net_name for f in pcb.footprints.values() for p in f.pads}
    bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in sj.get('buses') or ()]
    router = [(b_['src'], b_['dest'].split('+'), b_['nets']) for b_ in (sj.get('router') or {}).get('buses') or ()]
    legs, poured = {full[n] for n in pair_legs(full)}, {z.net_id for z in pcb.zones or () if z.net_id}
    rules0, sizes_ = _standing_sizes(board, sj, sizes)
    layers, costs = _route_costs(pcb)
    how = dict(layers=layers, layer_costs=costs, grid_step=_route_grid(pcb), board_edge_clearance=rules0.edge_clearance or rules0.clearance)
    rank = lambda g_: (len(g_['open']) + len((g_.get('router') or {}).get('open') or ()),       # noqa: E731
                       math.inf if g_['drc']['n'] is None else g_['drc']['n'], len(g_['walled']['walled']))
    worse = lambda g_: any(a > b for a, b in zip(rank(g_), rank(sj['grade'])))       # noqa: E731

    def apart(path, ks, g_):
        """those of the pads KS that are not joined on the board at PATH, graded G_: on no main body of their net's pour, by KiCad's fill; of a net without one, walled in still"""
        fill = _pieces(path, kf)[1]
        return [k for k in ks if (k in g_['walled']['walled'] if ids[net[k]] not in poured else
                                  not isinstance(fill, dict) or k not in max(fill.get(net[k]) or [(set(), 0)], key=lambda c: c[1])[0])]
    asked = apart(step_out, sorted({n.removesuffix(' piece').rsplit(' at ', 1)[-1] for n in lost} & set(net)), sj['grade'])
    pads, shut, g, stands = set(asked), set(), sj['grade'], None
    for lap in range(TIE_LAPS):
        now, may = parse_kicad_pcb_quiet(nxt), {}
        if lap:
            # (the lanes only after what is free: asked at once, the nearest ways cross them where they stand thickest, and none comes back. A NET IN PIECES STAYS: which of its pads it joins the
            # repair does not see, and a ball lost the via it had to another's join)
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(nxt, back)
                may = {n: its for n, its in pour_cut_exchange.laid_since(now, was, set()).items() if n not in legs | stay and _net_component_info(now, ids[n])[0] < 2}
            lanes, lock = lanes_free(nxt, board)
        cfg = dataclasses.replace(served_pairs.make_config(nxt, now, sizes_, rules0.track)[0], **how)
        # (a finer via and a narrower track where it needs them, but no net's clearance less than the group's: the step lays nothing nearer, and is graded so)
        clear = {**dict.fromkeys(ids, rules0.clearance), **{n: max(c, rules0.clearance) for n, c in cfg.net_clearances_by_name(now.nets).items()}}
        rec = pour_cut_exchange.repair_cut_pieces(nxt, [(n,) for n in sorted({net[k] for k in pads})], may, cfg, project_from=nxt, net_clearances_by_name=clear, log=lambda *a_: None, pads=pads)
        if lap:
            lock(nxt, {net[k] for k in pads})
        if not rec['repaired']:
            if lap:
                break
            continue
        many = over_vias(pcb, parse_kicad_pcb_quiet(nxt), lanes - {net[k] for k in pads}) if lap else ()
        if many:
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(back, nxt)
            stay |= many
            continue
        ship_vias.stamp(nxt)
        field_ties.floors_to_drawn(nxt, [dict(width=t.width) for t in rec['new_segments']], [dict(size=v.size, drill=v.drill) for v in rec['new_vias']])
        g = board_grade(board, nxt, bus, work, log=lambda *a_: None, tag=f'cut_off{lap}', field=sj.get('field'), router=router)
        new, left = set(g['walled']['walled']) - set(sj['grade']['walled']['walled']), apart(nxt, asked, g)
        if not worse(g) and len(left) < len(asked) and (not stands or (len(left), rank(g)) < (len(stands[1]), rank(stands[0]))):
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(nxt, got)
            stands = g, left, sorted(shut)
        # (...and what one join did not free is asked again from the piece it has now)
        pads, shut = new | {k for k in left if not lap or net[k] in rec['repaired']}, shut | new
        if not pads:
            break
    none = 'no way, whichever lanes give way'
    if not stands:
        return None, sj['grade'], dict(asked=asked, joined=[], moved=[], left=dict.fromkeys(asked, none if g is sj['grade'] or not worse(g) else
                                       f'the board grades worse with their ways: {rank(g)} against {rank(sj["grade"])} (nets open, violations, walled)'))
    g, left, shut = stands
    its = {keys.get(net[k], net[k]) for k in (*asked, *shut) if k in net}
    return got, g, dict(asked=asked, joined=[k for k in asked if k not in left], shut=shut, moved=sorted(changed_nets(step_out, got, set(full)) - its), left=dict.fromkeys(left, none))


def let_out_in_words(rec):
    """what let_out did, in one line"""
    return (f'{", ".join(rec["joined"])} joined' + (f' and with them, shut in, {", ".join(rec["shut"])}' if rec.get('shut') else '') + (f', {len(rec["moved"])} net(s) laid again with them ({", ".join(rec["moved"])})' if rec['moved'] else '') if rec['joined'] else 'none joined') \
        + (f'; left: {", ".join(f"{n} ({q})" for n, q in rec["left"].items())}' if rec['left'] else '')


def _lanes_aside(board, step_out, step_json, sj, log, sizes, most=HOPELESS):
    """A LAY WITH NETS OPEN OR PADS WALLED IN, AND NO VIOLATION, MENDED BY MOVING THE LANES IN THEIR WAY, before the group is laid again from another start or at a finer size: STEP_OUT and
    its summary in place, `let_out`, `pads_out`, `rails_out` in it. THE WHOLE NET first (let_out), one of few pads (plan_together.MAX_PADS); a pad that is walled in still is then ASKED FOR BY ITSELF
    (pads_let_out); and only for what that leaves a net of many is laid whole: for two balls of a rail of 57 pads that took the ground of so many others that four nets shipped open, where by themselves
    they were free with one lane a track aside. Of a lay that leaves more than `most` nothing is asked. The summary, and whether the board grades clean now"""
    key = _group_key(sj)
    if key == (0, 0, 0) or key[1] != 0 or key[0] == math.inf or sum(key) > most:
        return sj, False
    from coherent_nets import net_keys
    from copy_board import copy_board
    from plan_together import MAX_PADS
    pcb = parse_kicad_pcb_quiet(step_out)
    full = {k_: n_ for n_, k_ in net_keys(pcb).items()}
    net = {f'{r}.{p.pad_number}': p.net_name for r, f in pcb.footprints.items() for p in f.pads if p.net_name}
    stood, rails = False, {n for n, k in collections.Counter(net.values()).items() if k > MAX_PADS}
    for fn, what in ((let_out, 'let_out'), (pads_let_out, 'pads_out'), (let_out, 'rails_out')):
        t0, open_, walled = time.time(), sj['grade']['open'], sj['grade']['walled']['walled']
        lost = [f'{net[k]} at {k}' for k in walled if k in net] if fn is pads_let_out else \
            [n for n in sorted({full.get(n, n) for n in open_} | {net[k] for k in walled if k in net}) if (n in rails) == (what == 'rails_out')]
        if not lost:
            continue
        bus_events.doing('the lanes in the way of the nets they left open')
        got, g, rec = fn(board, step_out, sj, lost, step_out[:-len('.kicad_pcb')] + '.' + what, sizes)
        rec['secs'] = round(time.time() - t0, 1)
        log(f'route_bus: {f"{len(walled)} pad(s) walled in, each asked for by itself" if fn is pads_let_out else f"{len(open_)} net(s) open and {len(walled)} pad(s) walled in, {len(lost)} net(s) asked for"} together with the '
            f'lanes in their way: {let_out_in_words(rec)}' + (f' -- the board grades {_group_key(dict(grade=g))} (nets open, violations, walled)' if got else '') + f' ({rec["secs"]:.0f} s)')
        sj = dict(sj, grade=g, **{what: rec})
        if got:
            stood = True
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(got, step_out)
    with open(step_json, 'w', encoding='utf-8') as f:
        json.dump(sj, f, indent=1)
    return sj, stood and _group_key(sj) == (0, 0, 0)


def _shut_out(board, step_out, step_json, sj, grp, log, sizes):
    """THE NETS THAT THE GROUP'S COPPER LEFT NO WAY, JOINED, on the board it hands on. A lay is asked whether it shuts in a ball at the finest via of the chain's last rungs; by the time those are
    asked every other net lies. By the plan of the chain's route step itself (plan_boxed) a net or two had a way on BOARD, the one the group came in with, and none on STEP_OUT, on 4 boards of 24:
    a ball's line to its resistor, a connector's pin to a test point. Each shipped open or at a price; they are let out here (let_out). So is, on a board without inner layers, a net whose pieces had a way to one another on BOARD and have none
    on STEP_OUT: a rail in two rooms with the lanes between. (With inner layers a later step pours it: of 41 boards that all ended whole four had such a rail.) AND THE SUPPLY PADS OF THE GROUP'S PARTS THAT THAT PLAN HAS NO PLACE
    FOR A VIA OF, and had one on BOARD (pads_let_out): what leads them out is the group's own. (A capacitor's the later steps join, but for one the walls' grade names as left without a way, `no_way`:
    its net shipped open.) Returns (OUT, its summary's path, its summary with `shut_out`, `cut_off`,
    `parted` {asked, joined, moved, left, secs}); as they came where none has lost its way"""
    from copy_board import copy_board
    t0 = time.time()
    # (the pads only where the grade has a ball cut off its pour, by KiCad's fill: the plan with them takes half as long again as for the nets alone)
    cut, parts = ((sj.get('grade') or {}).get('plane_balls') or {}).get('cut'), {r_ for s_, d_ in grp for r_ in (s_, *str(d_).split('+'))}
    how = lambda pads_: dict(pads=True) if pads_ else dict(verdict=True)       # noqa: E731
    ask = plan_boxed_start(step_out, **how(cut))
    lost, pads = ask() or set(), {n for n in ask.pads() if n.rsplit(' at ', 1)[-1].partition('.')[0] in parts} if cut else set()
    if lost or pads:
        ask = plan_boxed_start(board, **how(pads))
        lost, pads = lost - (ask() or set()), pads - ask.pads() if pads else pads
    pcb = parse_kicad_pcb_quiet(step_out)
    two, still = len(pcb.board_info.copper_layers or ()) <= 2, None
    none = set(((sj.get('grade') or {}).get('walled') or {}).get('no_way') or ()) if not two else set()
    pads |= {f'{p_.net_name} at {k_}' for f_ in pcb.footprints.values() for p_ in f_.pads for k_ in (f'{p_.component_ref}.{p_.pad_number}',) if k_ in none}

    def split():
        """the nets whose pieces had a way to one another and have none now, once the others have been let out (a net laid whole for it takes the ground of a ball that had one way out)"""
        def of(path):
            ask_ = plan_boxed_start(path, verdict=True, parted=True)
            ask_()
            return ask_.parted()
        its_ = of(step_out) if two else set()
        return its_ - of(board) if its_ else its_

    def islands():
        """...and last, where there is no inner layer to pour it on, the pads of ANY part on a poured net that the plan has no place for a via of now, nor a way: what the lanes cut off of the ground, and what the nets let out took"""
        def of(path):
            ask_ = plan_boxed_start(path, pads=True)
            ask_()
            return ask_.pads()
        its_ = of(step_out) if two else set()
        return its_ - of(board) if its_ else its_
    def leaves(path):
        """on such a board, what the route step's plan of all nets leaves out at its finest sizes: of 27 lays of two boards of two layers that left nothing so or something, 24 ended whole or not accordingly. Each asked by
        itself the nets and pads had a way where the board shipped open, and a rail in pieces none where it ended whole, and each such name cost minutes"""
        ask_ = plan_boxed_start(path, joint=True)
        ask_()
        return ask_.left()
    for its, key, fn, what in ((lost, 'shut_out', let_out, 'net(s) that the group\'s copper left no way'), (pads, 'cut_off', pads_let_out, 'supply pad(s) that the group\'s copper left no place for a via'),
                               (split, 'parted', functools.partial(let_out, whole=True), 'net(s) that the group\'s copper left in pieces with no way between them'),
                               (islands, 'islands', pads_let_out, 'pad(s) of poured nets that the group\'s copper, as it lies now, left no place for a via')):
        if callable(its):
            still = leaves(step_out) if two and still is None else still
            its = its() if still else ()
        if not its:
            continue
        bus_events.doing('the balls that the lanes cut off their pour' if fn is pads_let_out else 'the nets that the lanes left no way')
        got, g, rec = fn(board, step_out, sj, sorted(its), os.path.join(os.path.dirname(step_out), key), sizes)
        rec['secs'], t0 = round(time.time() - t0, 1), time.time()
        log(f'route_bus: {len(its)} {what} in the route step\'s plan: {let_out_in_words(rec)} ({rec["secs"]:.0f} s)')
        sj = dict(sj, grade=g, **{key: rec})
        if got:
            stem = step_out[:-len('.kicad_pcb')]
            step_out, step_json = f'{stem}.{key}.kicad_pcb', f'{stem}.{key}.summary.json'
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(got, step_out)
            with open(step_json, 'w', encoding='utf-8') as f:
                json.dump(sj, f, indent=1)
    if two:
        left = leaves(step_out) if still is None or any(k_ in sj for k_ in ('parted', 'islands')) else still
        sj = dict(sj, plan_leaves=sorted(left))
        with open(step_json, 'w', encoding='utf-8') as f:
            json.dump(sj, f, indent=1)
        if left:
            log(f'route_bus: {len(left)} net(s) and supply pad(s) that the route step\'s plan of all of them leaves out at its finest sizes: {", ".join(sorted(left)[:6])}{" .." if len(left) > 6 else ""}')
    return step_out, step_json, sj


def router_round_key(grade, boxed=()):
    """A ROUTER ROUND'S KEY, the less the better: (the nets it leaves open -- the buses' and the router buses' -- AND
    THE NETS ITS ROUTES LEFT NO WAY, its violations, its balls walled in). `grade` the round's board_grade, `boxed`
    the nets the route step's own plan finds no way for on the round's board that it had one for on the group's lay
    (plan_boxed of each). route.py may take up the escape of a signal outside the router buses and route that whole
    net to its far pad, among signals that have only their escapes: a round that reserved one net first connected it
    so, across the exits of the signals beside it -- one net fewer open, two left no way, and by the open nets alone
    that round stood. A net with no way in that plan ships open as an open one does"""
    return (len(grade['open']) + len(grade['router']['open']) + len(boxed),
            math.inf if grade['drc']['n'] is None else grade['drc']['n'], len(grade['walled']['walled']))


def rounds_go_on(key, pair):
    """WHETHER A ROUND MORE MAY FOLLOW a router round of the key `key` (router_round_key's): what it taught is asked then
    (router_lessons and the pads beside it). Any nets' may. `pair` -- BOTH LEGS OF A PAIR ARE AMONG THE NETS and the
    group is not laid again (_router_step) --: only a round that JOINED EVERY NET, LEFT NONE WITHOUT A WAY AND BROKE NO
    RULE. A pad it shut in keeps its way for the round after as any does, and the pair is laid round it: 40 s of
    route.py and the grade, where a rung down laid a bus of 74 nets again, finer, for a pad or two -- 560 to 880 s on
    four runs that had joined a pair of that bus so, past the hour on three more.
    A ROUND THAT LEAVES A NET OPEN OR BREAKS A RULE IS THE PAIR'S LAST: route.py lays it as two nets, each its own way,
    and what joins them against such odds takes them apart, where a rung down lays the bus that left the pair with its
    legs side by side -- three pairs of one bus joined so in a third round, one leg of a pair 28 mm and the other 40,
    where that bus alone laid again in 90 s had them at 14 and 22 mm"""
    return not pair or tuple(key[:2]) == (0, 0)


def router_lessons(last, first, on_field, tried, tried_n):
    """WHAT A ROUTER ROUND TEACHES THE NEXT (_router_step), from its record `last` ({open, made_walls, boxed}): (the
    router nets it left open that are not reserved first yet -- `first` -- nor kept on the field -- `on_field`; the
    balls its routes walled in that no round has sought a way out for yet -- `tried`; the nets its routes left no way,
    the route step's own plan's measure, that no round has sought a way for yet -- `tried_n`). None of the three: the
    rounds end. A round that connected every router net and walled no ball in, but left another signal no way, used
    to end them, and stood: a pair's last hops stood a via on the site and the inner layer a ball's surface stub
    leaves by, and that net shipped open past the protected routes"""
    new = [n for n in last.get('open') or () if n not in first and n not in on_field]
    walls = [k_ for k_ in last.get('made_walls') or () if k_ not in tried]
    boxed = [n for n in last.get('boxed') or () if n not in tried_n]
    return new, walls, boxed


def router_rounds_end(keys, relaid, patience=None):
    """WHETHER THE ROUTER ROUNDS END ON WANT OF PROGRESS after the rounds whose keys are `keys` (router_round_key, in
    round order), each of which laid the group again where `relaid` says so, and the round that stands so far: (end,
    that round, counted from 1). They end once `patience` ROUNDS THAT LAID THE GROUP AGAIN, in a row, are no better
    than the best before them -- the lanes' own limit (whole_route.PATIENCE, where their loop ends, not converging).
    A round no better is one whose key is not less than the best's (of two alike the earlier stands). A round that
    only routes, the group not laid again, neither counts nor starts the count again; a better round, of either kind,
    starts it again. Lessons alone did not end them: each round reserved the nets the round before left open, every
    round opened others, and the rounds ran until nearly every router net had been reserved -- eight rounds, the five
    after the one that stood each worse than it, each laying the group again, over an hour of route.py and of the
    group's lays. Rounds that only route are a few minutes each, and on another board the fourth of four such rounds
    was the best"""
    if patience is None:
        import whole_route as wr
        patience = wr.PATIENCE
    best, idle = 0, 0
    for i in range(1, len(keys)):
        if keys[i] < keys[best]:
            best, idle = i, 0
        elif relaid[i]:
            idle += 1
    return idle >= patience, best + 1


def route_alone(board, to, nets, keys, args, since=None):
    """ROUTE.PY ON THE NETS `nets` (the whole route's names, `keys` of the board) BY THEMSELVES AS THE BOARD STANDS, into
    TO: nothing on it taken up, with the arguments `args` (router_args) at the sizes the chain's route step may use for
    a net it cannot join otherwise -- those asked for first, then its own last rungs of the fab ladder (--escalation).
    With `since`, a board, what stands on BOARD and not there may be laid again with a net that has no way beside it (route.py's KICAD_LAID_SINCE).
    Why TO is no answer, or None"""
    import awx_settings
    import whole_route as wr
    from coherent_nets import net_patterns
    stem = to[:-len('.kicad_pcb')]
    wr.run([os.path.join(HERE, '..', 'py_router', 'route.py'), board, to, '--nets', *net_patterns(list(nets), keys), *args, '--json-out', stem + '.json'],
           {**awx_settings.environ(), 'KICAD_RIP_PREEXISTING': '0', 'KICAD_RECONCILE_RIP_ESCALATION': '0', **({'KICAD_LAID_SINCE': since} if since else {})},
           log_path=stem + '.log', own_process=True)
    return 'route.py wrote no board' if not os.path.isfile(to) else \
        'route.py moved other nets\' copper' if not since and changed_nets(board, to, set(keys.values()) - set(nets)) else None


def pad_join(base, routed, ref, num):
    """THE COPPER THAT JOINS THE PAD REF.NUM TO THE REST OF ITS NET on `routed` (parsed), of what that board has over
    `base` (parsed), the board its net was routed on alone: the way by the shortest run of its new tracks and vias
    from the pad, or from the copper `base` already joins to it, to where the pad stands in the most-joined piece of
    its net as the connectivity check reads it (net_rescue._net_component_info: the pours too) -- not the rest of
    what route.py laid for the net, whose other pads nobody asked about. (tracks, vias, both as way_record's), ([], [])
    where `base` joins it already; None where route.py left it apart"""
    import heapq
    from types import SimpleNamespace
    from kicad_parser import Segment, Via
    from net_rescue import _net_component_info
    from pocket_ways import _gap
    pad = next(p for p in base.footprints[ref].pads if str(p.pad_number) == str(num))
    nid = pad.net_id

    def piece(tr, vs):
        """(the pads joined to `pad` on `base` with the tracks `tr` and vias `vs`, the most in any piece, every piece's points, its own, how many have so many)"""
        b = copy.copy(base)
        b.segments = list(base.segments) + [Segment(*t['start'], *t['end'], t['width'], t['layer'], nid) for t in tr]
        b.vias = list(base.vias) + [Via(v['x'], v['y'], v['size'], v['drill'], list(v['layers']), nid) for v in vs]
        with contextlib.redirect_stdout(io.StringIO()):
            _n, pts, of = _net_component_info(b, nid)
        me = next((c for c, ps in of.items() if any(p.component_ref == ref and str(p.pad_number) == str(num)
                                                    for p in ps)), None)
        many = [len(ps) for ps in of.values()]
        return len(of.get(me) or ()), max(many, default=0), pts, me, many.count(max(many, default=0))
    had, most, pts, me, alike = piece([], [])
    joined = lambda got: got[0] > 1 and got[0] == got[1] and got[0] > had      # noqa: E731
    if had > 1 and had == most and alike == 1:
        return [], []
    w = way_record(base, routed, pad.net_name)
    if w:           # (the net's number as `base`, whose copper it becomes, has it)
        w = dict(w, tracks=[dict(t, net_id=nid) for t in w['tracks']], vias=[dict(v, net_id=nid) for v in w['vias']])
    if not w or not joined(piece(w['tracks'], w['vias'])):
        return None
    cu = list(base.board_info.copper_layers)
    # (each piece as its line, its half width and its layers)
    P = [SimpleNamespace(line=[t['start'], t['end']], r=t['width'] / 2.0, on={t['layer']}, t=t, v=None)
         for t in w['tracks']] + \
        [SimpleNamespace(line=[(v['x'], v['y'])], r=v['size'] / 2.0,
                         on=set(cu[min(cu.index(L) for L in v['layers']):max(cu.index(L) for L in v['layers']) + 1]),
                         t=None, v=v) for v in w['vias']]
    a = math.radians(-(getattr(pad, 'rect_rotation', 0) or 0))
    hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
    box = [(pad.global_x + x * math.cos(a) + y * math.sin(a), pad.global_y - x * math.sin(a) + y * math.cos(a))
           for x, y in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy))]
    pad_on = set(cu) if pad.drill or '*.Cu' in pad.layers else set(pad.layers) & set(cu)

    def at_pad(q):
        u, v = q[0] - pad.global_x, q[1] - pad.global_y
        return abs(u * math.cos(a) - v * math.sin(a)) <= hx and abs(u * math.sin(a) + v * math.cos(a)) <= hy
    # (from the pad, and from every track end and via `base` joins to it)
    own = [q for q in pts.get(me) or () if math.dist(q, (pad.global_x, pad.global_y)) > EPS_JOIN]
    first = [i for i, p in enumerate(P)
             if (p.on & pad_on and (any(at_pad(q) for q in p.line) or _gap(p.line, box) < p.r - EPS_JOIN))
             or any(_gap(p.line, [q]) < p.r for q in own)]
    size = lambda p: math.dist(p.line[0], p.line[-1])      # noqa: E731
    # (...and over the net's other pieces on `base`, at no length: a way that goes in at one side of such a piece and out at the other was no way either)
    on_way, meets = {c: pts.island(c) for c in pts if c != me}, lambda p, qs: any((L is None or L in p.on) and _gap(p.line, [(x, y)]) < p.r for x, y, L in qs)      # noqa: E731
    # (a joint is two tracks that meet, or a track's copper on a via's: two ends that only lie within a track's width of
    # one another are a soft joint, a violation. Asked for a track's end within the via's own radius, a way was no way
    # where route.py had left out its last step into a small via, and the whole net was given for one pad's join)
    reach = lambda p, q: p.r + q.r - EPS_JOIN if p.v or q.v else EPS_JOIN       # noqa: E731
    dist = {i: size(P[i]) for i in first}
    prev, done = {i: None for i in first}, set()
    todo = [(d, i) for i, d in dist.items()]
    heapq.heapify(todo)
    while todo:
        d, i = heapq.heappop(todo)
        if i in done:
            continue
        done.add(i)
        way, j = [], i
        while j is not None:
            way.append(P[j])
            j = prev[j]
        tr, vs = [p.t for p in way if p.t], [p.v for p in way if p.v]
        if joined(piece(tr, vs)):
            return tr, vs
        past = [on_way.pop(c) for c in [c for c, qs in on_way.items() if meets(P[i], qs)]]
        for j, q in enumerate(P):
            if j not in done and d + size(q) < dist.get(j, math.inf) \
                    and (P[i].on & q.on and _gap(P[i].line, q.line) < reach(P[i], q) or any(meets(q, qs) for qs in past)):
                dist[j], prev[j] = d + size(q), i
                heapq.heappush(todo, (dist[j], j))
    return list(w['tracks']), list(w['vias'])       # (joined by the whole of it, and by no one run of it)


def take_up_found(board, ways_json):
    """THE WAYS KEPT FOR A ROUTER ROUND TAKEN UP AGAIN from the round's `board`, every piece of them found there
    (kept_ways.take_up), and the pieces not found: ([{way, net, layer, start, end} or {way, net, at}]). route.py may
    rework a held way that lies on a net it routes; such a piece is its copper now, the rest of the ways are still no
    copper of the board's. Where every piece is found, kept_ways.take_up alone. The pieces are matched as
    kept_ways.take_up matches them, and it takes up the found ones (a record of them beside `ways_json`)"""
    import types
    import kept_ways
    from kicad_writer import remove_segments_from_content, remove_vias_from_content
    ways = json.load(open(ways_json))['ways']
    pcb = parse_kicad_pcb_quiet(board)
    names = {i: n.name for i, n in pcb.nets.items()}
    with open(board, encoding='utf-8') as f:
        txt = f.read()
    gone_t, gone_v = [], []
    remove_segments_from_content(
        txt, [types.SimpleNamespace(start_x=t['start'][0], start_y=t['start'][1], end_x=t['end'][0],
                                    end_y=t['end'][1], layer=t['layer'], net_id=t['net_id'], width=t['width'],
                                    way=w, piece=t) for w in ways for t in w['tracks']],
        net_id_to_name=names, unmatched_out=gone_t, match_width=True)
    remove_vias_from_content(
        txt, [types.SimpleNamespace(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=v['layers'],
                                    net_id=v['net_id'], way=w, piece=v) for w in ways for v in w['vias']],
        net_id_to_name=names, unmatched_out=gone_v)
    if not gone_t and not gone_v:
        kept_ways.take_up(board, ways_json)
        return []
    lost = {id(g.piece) for g in gone_t + gone_v}
    found = [dict(w, tracks=[t for t in w['tracks'] if id(t) not in lost],
                  vias=[v for v in w['vias'] if id(v) not in lost]) for w in ways]
    found_json = os.path.splitext(ways_json)[0] + '.found.json'
    with open(found_json, 'w', encoding='utf-8') as f:
        json.dump({'ways': found}, f, indent=1)
    kept_ways.take_up(board, found_json)
    return [dict(way=g.way['ball'], net=g.way['net'], layer=g.layer, start=list(g.piece['start']),
                 end=list(g.piece['end'])) for g in gone_t] + \
        [dict(way=g.way['ball'], net=g.way['net'], at=[g.x, g.y]) for g in gone_v]


def piece_said(p):
    """a way's piece take_up_found did not find, for the round's log"""
    if 'at' in p:
        return f"{p['net']} via ({p['at'][0]:.3f}, {p['at'][1]:.3f})"
    return (f"{p['net']} {p['layer']} ({p['start'][0]:.3f}, {p['start'][1]:.3f})-"
            f"({p['end'][0]:.3f}, {p['end'][1]:.3f})")


def way_record(base, routed, name):
    """THE WAY the net `name` (its full name) was given on the board `routed` (parsed) over the board `base` (parsed)
    it was routed from, recorded as kept_ways lays a way: {ball (the net's name), net, net_id, tracks, vias, length} --
    its tracks and vias on `routed` that `base` does not have, at their own sizes -- or None where it has none new.
    kept_ways.write lays it on a board, and take_up takes exactly it up again"""
    nid = next((i for i, nn in routed.nets.items() if nn.name == name), None)
    if nid is None:
        return None
    r4 = lambda v: round(v, 4)  # noqa: E731
    bid = next((i for i, nn in base.nets.items() if nn.name == name), None)
    had = {(s_.layer, r4(s_.start_x), r4(s_.start_y), r4(s_.end_x), r4(s_.end_y)) for s_ in base.segments
           if s_.net_id == bid}
    had_v = {(r4(v_.x), r4(v_.y)) for v_ in base.vias if v_.net_id == bid}
    tr = [{'start': (r4(s_.start_x), r4(s_.start_y)), 'end': (r4(s_.end_x), r4(s_.end_y)), 'width': r4(s_.width),
           'layer': s_.layer, 'net_id': nid} for s_ in routed.segments
          if s_.net_id == nid and not getattr(s_, 'graphic', False)
          and (s_.layer, r4(s_.start_x), r4(s_.start_y), r4(s_.end_x), r4(s_.end_y)) not in had
          and math.hypot(r4(s_.end_x) - r4(s_.start_x), r4(s_.end_y) - r4(s_.start_y)) > 1e-6]
    vs = [{'x': r4(v_.x), 'y': r4(v_.y), 'size': v_.size, 'drill': v_.drill, 'layers': list(v_.layers), 'net_id': nid}
          for v_ in routed.vias if v_.net_id == nid and (r4(v_.x), r4(v_.y)) not in had_v]
    if not tr and not vs:
        return None
    from coherent_nets import net_keys
    return {'ball': net_keys(routed).get(name, name), 'net': name, 'net_id': nid, 'tracks': tr, 'vias': vs,
            'length': round(sum(math.hypot(t_['end'][0] - t_['start'][0], t_['end'][1] - t_['start'][1]) for t_ in tr),
                            3)}


class NoWay(Exception):
    """the nets a first round before the fab escalation has no way for (its `args`): _router_step"""


def _router_step(board, step_out, step_json, code, sj, grp, router, k, inproc, log, sizes,
                 lay_again=True):
    """THE ROUTER BUSES OF A GROUP after its lay (route_buses): `router` (router_buses' entries of the group GRP, its
    leftovers', bus_leftovers, and those of the pads its lanes walled in, walled_nets) routed by route.py on the
    group's board STEP_OUT (its summary SJ; BOARD the board the group came in with) from the escapes the group's field
    gave their balls -- the lanes locked, so route.py routes round them -- with the chain's own route arguments
    (router_args), every net it connects protected (ROUTER_PROTECT).

    THE LESSON, where a net is left open -- its way out was not enough: the next round RESERVES ITS WAY FIRST. Either
    its neighbours took it (route.py lays its nets in its own order: on one board two nets routed before another
    stood their vias either side of its stub's end, a track's room short between them) or the lanes did. Routed ALONE
    on the group's lay, before every other router net, it connects where the lanes left it a way: that route stands,
    protected, and the other nets are routed round it. Where it does not connect even alone the lanes took its way:
    its route is found on the group's FIELD -- the arrays fanned out as its model chose, no lane laid -- and KEPT
    THERE, protected, and the group is laid again on that field (negotiated_buses.route_on_field: the same model's
    ends, every bus routed round the kept route as round any copper), then the other nets routed on that lay. The nets
    reserved ACCUMULATE: a net reserved first stays so, as a route kept on the field stays kept -- one reserved can
    take the way of another, which the round after reserves too (on one board a net reserved first left two others
    open, and walled three balls in) -- and the rounds go on while a round leaves open a net that no round before
    reserved, so they end. A NET THE ROUNDS' ROUTES LEAVE NO WAY (the route step's own plan's measure, below) is a
    lesson too, as a ball they wall in is (router_lessons): its way is found on the group's lay, where that plan had
    one, by route.py with that net alone, and kept for the next round as a ball's way out is -- route.py routes round
    it, and it is taken up after; once a net, so the rounds end.
    THEY END ON WANT OF PROGRESS TOO: once two rounds in a row that laid the group again are no better than the best by
    router_round_key, the lanes' own limit (router_rounds_end); a round that only routes neither counts nor starts the
    count again -- every round reserving the nets the round before left open, and every round opening others, ran them
    until nearly every router net had been reserved, each round laying the group again. A WAY KEPT THAT ROUTE.PY
    REWORKED -- a held way on a net it routes -- ends nothing: every piece of the ways found again is taken up, the
    pieces not found are named in the round's log and record (take_up_found), and the rounds go on.
    `lay_again` False (the cheap repair tried before the fab escalation, _lay_group): the group is not laid again -- the
    rounds go on while a lesson asks route.py alone, and end where a net does not connect even by itself (the lanes
    took its way), or after as many rounds in a row no better than the best as the lanes' own loop allows. It counts only
    with every net joined, so where route.py's plan finds a net with no way, at the smallest via too, it ends in that
    first second and the lay is given back as it was (KICAD_PLAN_WHOLE): on one board 13 of 15 had none, and each was
    still asked with the others, by themselves and one by one, 956 s. WHERE A PAIR
    IS AMONG THE NETS, both legs, they go on only from a round that joined every net and broke no rule (rounds_go_on).
    The round that stands is the least by router_round_key: the fewest nets open -- the
    buses' and the router buses' together, and the nets its routes left no way --, then the fewest violations, then
    the fewest balls walled in; of two alike the earlier.
    A POCKET ITS ROUTES FILL IS A WALL TOO: the pads they leave with no way out of a pocket at the chain's sizes
    (pockets_full), beyond those the lay left (pocket_fill), are walled in in the round's grade (`walled`, and apart
    as `pockets`), so the cheap repair stands only where it fills none and a round that fills one ranks behind a round
    that does not. ITS PADS' WAYS ARE KEPT ALL AT ONCE for the round after, once a pad (pocket_outs): the ways out the
    group's lay leaves every pad of that pocket together, laid and held as a ball's way out is, route.py routing round
    them -- not a ball's way at a time (made_walls); a pad the walls test names already is walled and a lesson as
    before, not one of `pockets`.
    A PAD WHOSE LAST PLACE FOR A VIA ITS ROUTES TOOK (places_taken) IS NO WALL -- it may still leave along its own
    layer -- and its place is held for the round after all the same, once a pad, its way to it kept as a pocket's
    pads' are; of two rounds that grade alike the one that takes fewer such places stands. A round clean by itself
    ends the rounds as it always did, whatever place it took.
    A POUR ITS ROUTES CUT IS JUDGED AS ONE THE LANES CUT IS, by the round's grade: a ball or a load left with no way
    back into its pour is walled in, one with a way is a later step's to join. A run that joined every net is thrown
    away for neither -- not by this step, and where route.py's own improvement gate threw it away for the pour alone it
    is asked again with that gate set aside --, and THE LOADS IT CUT OFF THEIR ISLAND ARE TIED WHERE THEY STAND by the
    function that ties the lanes' (cuts_tied: _cut_ties). The lanes of a group had cut 21 balls off their pours and
    stood; the route of its last two nets took five pads more off theirs, was thrown away for them, and a bus was laid
    again a rung down, 1439 s, that left a net open. Kept, it stands after three rounds, 253 s.
    ROUTE.PY IS ASKED BEFORE A ROUND IS THROWN AWAY OR ANOTHER IS LAID (asked_alone): a pad the grade names walled in,
    on a board with no net open and no violation, has its net routed by itself as the board stands; joined, and the
    board clean with it, it was no wall and the round stands. The walls tests read a raster, or a pocket at the sizes
    asked for, and a pad they name may have its place for a finer via all the same. Clean is asked of the whole board
    again: a row part's pin joined so, by a track along the row, took the last way of the pin beside it.
    Measured: a bus's two leftover nets, routed whole on the pads' layer round both sides of a
    fine-pitch part, left it a way for 28 of its 35 pads (30 of 34 on the lay); the round graded clean, no rung was
    laid, and the chain shipped seven nets open at that part

    Returns (OUT, its summary's path, status, summary, record): the round that stands, its summary the group's with
    `grade` (board_grade, the router buses' nets with the buses') and `router`, the record -- the nets, each round's
    nets reserved first and kept on the field, what it left open, its seconds"""
    import shutil
    import awx_settings
    import negotiated_buses as nb
    import whole_route as wr
    from coherent_nets import net_keys, net_patterns
    from copy_board import copy_board
    from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets
    t0 = time.time()
    board, step_out = os.path.abspath(board), os.path.abspath(step_out)
    stem = step_out[:-len('.kicad_pcb')]
    work = stem + '.router'
    shutil.rmtree(work, ignore_errors=True)
    os.makedirs(work)
    checker = lambda name: os.path.join(HERE, '..', 'py_router', name)  # noqa: E731
    pcb = parse_kicad_pcb_quiet(step_out)
    keys = net_keys(pcb)
    full = {keys.get(n.name, n.name): n.name for n in pcb.nets.values() if n.name}
    nets = sorted({n for r in router for n in r['names'] if n in full})
    parts = [(r['src'], r['dest'].split('+'), [n for n in r['names'] if n in full]) for r in router]
    args = router_args(pcb, sizes)
    secs = collections.Counter()
    # (A NET WITH NO WAY ROUND WHAT STANDS IS ROUTED BY MOVING IT, and route.py lays what it takes up again a net at a
    # time, to its far pad: the legs of the board's pairs are no such net -- the chain's pair step lays the two side by
    # side. Held while it routes, lifted after. Held for the net of a pad the lay walled in alone, one leftover net had
    # a leg of a pair that had its escape only taken up and laid by itself, 44 mm of it, the other leg left behind)
    pairs_ = pairs_of(full)
    hold = {full[n]: PAIR_HOLD for legs in pairs_ for n in legs if n not in nets}
    pair_in = not lay_again and any(set(legs) <= set(nets) for legs in pairs_)
    mute = []                   # (route.py calls that wrote no board: no verdict, and no lesson to draw from one)
    field = sj.get('field')
    # (the group laid again on its field: a run of the whole group, whose field the summary names -- not a rung that
    # routed some of its buses again on a board the others' copper kept, _bus_rung)
    relay = bool(field and os.path.isfile(field) and not sj.get('held'))
    src = grp[0][0]
    log(f'route_bus: the router buses off {src}\'s group -- ' + ', '.join(f"{r['src']} -> {r['dest']} {r['nets']}"
                                                                         for r in router)
        + f': {len(nets)} net(s) routed by route.py on the group\'s board ({" ".join(args)})')
    bus_events.emit('router', 'start', group=src, bus=None, parts=[r['dest'] for r in router], nets=len(nets))

    def copy_(a, b):
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(a, b)

    def lift(path, what, was=None):
        """the nets held for `what` in the project of the board `path` held no more (`was`: a board whose project names
        them as they were held before, given back)"""
        pro = pro_path_for_board(path)
        before = read_protected_nets(pro_path_for_board(was)) if was else {}
        nb._set_protected(pro, {n_: before[n_] if v_ == what else v_ for n_, v_ in read_protected_nets(pro).items()
                                if v_ != what or n_ in before})

    def coupled(inp, which, tag):
        """THE PAIRS WHOSE TWO LEGS ARE BOTH AMONG THE NETS `which`, LAID SIDE BY SIDE by the chain's pair router (pair_router.lay) before route.py lays
        a net: at the width and the gap the bus's lanes give a pair, else those of the chain's own pair step. (the board that leaves, the nets left)"""
        import autoroute as ar
        import pair_router
        import pairs as _pairs
        import rules as _rules
        for legs in pairs_:
            if not set(legs) <= which:
                continue
            t = time.time()
            to = os.path.join(work, f'{tag}_{legs[0]}.kicad_pcb'.replace('/', '_'))
            asked = list(dict.fromkeys([(round(_rules.active().track, 6), round(_pairs.GAP, 6)), ar.pair_step_sizes(inp)]))
            got = pair_router.lay(inp, to, full[legs[0]], full[legs[1]], args, asked, work, f'{tag}_{legs[0]}'.replace('/', '_'),
                                  lambda argv, lg: wr.run([checker(argv[0]), *argv[1:]], {**awx_settings.environ(), 'KICAD_RIP_PREEXISTING': '0'},
                                                          log_path=lg, own_process=True), {n.name for n in pcb.nets.values() if n.name})
            secs['route'] += time.time() - t
            log(f'  the pair {"/".join(legs)}: ' + (f'laid coupled by the pair router, {got[0]:g} mm wide and {got[1]:g} apart' if got
                                                       else 'the pair router has no way for it -- its legs one at a time'))
            if got:
                inp, which = to, which - set(legs)
        return inp, which

    def route(inp, out, which, tag, env=None):
        """route.py on the nets `which` from INP to OUT, its log and JSON summary in the router's work directory: OUT
        the board as it came where route.py writes none"""
        t = time.time()
        inp, which = coupled(inp, set(which), tag)
        if not which:
            copy_(inp, out)
            return out
        src_ = inp
        if hold:
            src_ = os.path.join(work, f'{tag}_held.kicad_pcb')
            copy_(inp, src_)
            persist_protected_nets(pro_path_for_board(src_), hold, verbose=False)
        rc = wr.run([checker('route.py'), src_, out, '--nets', *net_patterns(sorted(which), keys), *args,
                     '--json-out', os.path.join(work, f'{tag}.json')], {**awx_settings.environ(), **(env or {})},
                    log_path=os.path.join(work, f'{tag}.log'), own_process=True)[0]
        secs['route'] += time.time() - t
        no_way = (env or {}).get(PLAN_WHOLE)
        if no_way and os.path.isfile(no_way):
            with open(no_way, encoding='utf-8') as f:
                raise NoWay(*sorted(keys.get(n, n) for n in json.load(f)['boxed']))
        if hold and os.path.isfile(out):
            lift(out, PAIR_HOLD, was=inp)
        if not os.path.isfile(out):
            log(f'  route.py ended {rc} with no board ({os.path.join(work, tag + ".log")}): the board as it came on')
            mute.append(tag)
            copy_(inp, out)
            return out
        # (a run route.py's own improvement gate threw away -- its output the board as it came, whatever it routed:
        # no net of it is open for want of a way, and no lesson is drawn from it)
        try:
            doc_ = json.load(open(os.path.join(work, f'{tag}.json')))
        except (OSError, ValueError):
            doc_ = {}
        gate_ = doc_.get('improvement_gate') or {}
        if isinstance(gate_, dict) and gate_.get('verdict') == 'reject':
            why = '; '.join(f'{k_} {gate_[k_]}' for k_ in ('lost', 'worsened', 'fragmented') if gate_.get(k_))
            # (...but ONE THROWN AWAY FOR A POUR ITS COPPER CUT, AND FOR NOTHING ELSE, is this step's to judge, as a cut
            # of its own lanes is (below): asked again with the gate set aside, the same routes laid and kept)
            if gate_.get('rejected_on_excluded_plane_nets_alone') and (env or {}).get(ROUTE_GATE) != '0':
                log(f'  route.py\'s improvement gate threw its run away for a pour it cut alone '
                    f'({os.path.join(work, tag + ".log")}): {why} -- routed again with the gate set aside')
                return route(inp, out, which, f'{tag}_ungated', env={**(env or {}), ROUTE_GATE: '0'})
            log(f'  route.py\'s improvement gate threw its run away ({os.path.join(work, tag + ".log")}): {why}')
            mute.append(f'{tag} (its improvement gate)')
        # (A POUR ITS COPPER CUT, as route.py's own audit names one (#1260: an island of a plane net outside its nets
        # left with more pads off it than the board came with), IS JUDGED AS A POUR THE LANES CUT IS -- by the round's
        # grade: a ball or a load with no way back into its pour is walled in, and tied where it stands (cuts_tied);
        # one with a way is a later step's to join. Thrown away for one ground ball with a way back, a run that had
        # joined the last net of a group sent its bus to be laid again at finer sizes, 311 s for a repair of 45)
        elif doc_.get('pour_cuts'):
            log(f'  route.py\'s pour guard names a pour its run cut ({os.path.join(work, tag + ".log")}): '
                + '; '.join(f"{c_['net']} {c_['open_pads_before']} -> {c_['open_pads_after']} pad(s) off it"
                            for c_ in doc_['pour_cuts']) + ' -- the round\'s grade says which have no way back')
        return out

    def opens(path, which):
        """the nets of `which` open on `path` between their router bus's two parts"""
        return {keys.get(n, n) for n in open_on(parse_kicad_pcb_quiet(path), [
            (s, ds, [full[n] for n in ns if n in which]) for s, ds, ns in parts])}

    def protect(path, which):
        """the nets of `which` that `path` has connected, protected in its project: no later route.py rips them"""
        done = sorted(set(which) - opens(path, set(which)))
        if done:
            persist_protected_nets(pro_path_for_board(path), {full[n]: ROUTER_PROTECT for n in done}, verbose=False)
        return done

    def attempt(r, lay_board, first, alone=None, ways_json=None):
        """round R on the group's board LAY_BOARD: the nets `first` routed alone first (ALONE: that board, already
        routed) and protected, then every router net still open; the WAYS kept on LAY_BOARD (WAYS_JSON, kept_ways'
        record) taken up from the board that leaves, and their nets' hold lifted -- every piece found again; one
        route.py reworked is named (take_up_found) and the rounds go on"""
        cur = lay_board
        if first:
            cur = alone or route(lay_board, os.path.join(work, f'r{r}_first.kicad_pcb'), first, f'r{r}_first')
            protect(cur, first)
        left = opens(cur, set(nets))
        out = os.path.join(work, f'r{r}.kicad_pcb')
        if left:
            route(cur, out, left, f'r{r}', env=None if lay_again or r > 1 else {PLAN_WHOLE: os.path.join(work, 'r1_no_way.json')})
        else:
            copy_(cur, out)
        if ways_json:
            gone = take_up_found(out, ways_json)
            if gone:
                ways_left[r] = [piece_said(p_) for p_ in gone]
                log(f'  router round {r}: {len(gone)} piece(s) of the ways kept for the round not found again on '
                    f'{os.path.basename(out)}, route.py\'s copper now: {", ".join(ways_left[r])} -- every other piece '
                    f'taken up, the rounds go on')
            lift(out, WAY_HOLD, was=lay['out'])
        protect(out, nets)
        return out

    def ways_for(out, lay_board, lay, balls):
        """THE WAYS OUT of `balls` ('REF.PAD') that the router buses' routes wall in on OUT (routed from LAY_BOARD):
        each found between those routes as kept_ways finds one between a plan's lanes (ball_channel: the copper
        route.py laid the soft walls, every other wall hard -- the buses' lanes, the protected, the pours, the pads),
        and recorded as kept_ways lays it: the finest track a later step draws and a raster cell either side wide -- where it
        asks a route to move (lanes_to_move: a way through room the routes already leave frees the ball of no wall of
        theirs). A ball the route grid alone walls -- free to the raster, near and far (_caged_on's `grid`) -- is
        handed on before a way is sought: a way kept on the raster adds no point of the grid. ([way], [ball with none],
        [ball whose way asks no route to move, handed on], [ball the route grid alone walls, handed on])"""
        po, pl = parse_kicad_pcb_quiet(out), parse_kicad_pcb_quiet(lay_board)
        rid = {i for i, n in po.nets.items() if n.name and keys.get(n.name, n.name) in set(nets)}
        r3 = lambda v: round(v, 3)  # noqa: E731
        had = {(s.net_id, s.layer, r3(s.start_x), r3(s.start_y), r3(s.end_x), r3(s.end_y)) for s in pl.segments}
        had_v = {(v.net_id, r3(v.x), r3(v.y)) for v in pl.vias}
        soft = {id(s): keys.get(po.nets[s.net_id].name, po.nets[s.net_id].name) for s in po.segments
                if s.net_id in rid and (s.net_id, s.layer, r3(s.start_x), r3(s.start_y), r3(s.end_x), r3(s.end_y))
                not in had}
        soft.update({id(v): keys.get(po.nets[v.net_id].name, po.nets[v.net_id].name) for v in po.vias
                     if v.net_id in rid and (v.net_id, r3(v.x), r3(v.y)) not in had_v})
        bus_full = [full.get(n, n) for r_ in lay['sj'].get('buses') or () for n in sorted(_bus_nets(r_) or ())]
        fixed = _fixed_nets(po, out, bus_full)
        rung = _cage_rung(po)
        cu = list(po.board_info.copper_layers)
        import rules as _rules
        drill = min(_rules.active().via_drill, rung[1] / 2)
        found, none, idle, grid_ = [], [], [], []
        reach_ = _cage_reach(po, bus_full)
        arrays_ = sorted(r_ for r_, f_ in po.footprints.items() if is_array(f_))
        for k_ in balls:
            ref, num = k_.split('.', 1)
            pad = next((p for p in po.footprints[ref].pads if p.pad_number == num), None) if ref in po.footprints \
                else None
            if pad is not None and not _caged_on(po, {ref: [num]}, fixed, rung, reach=reach_, grid=False,
                                                 sites=_array_sites(po, arrays_) if ref in arrays_ else None):
                grid_.append(k_)
                continue
            ch = ball_channel(po, pad, fixed, rung, soft) if pad is not None else None
            tr = [{'start': (round(a[0], 4), round(a[1], 4)), 'end': (round(b[0], 4), round(b[1], 4)),
                   'width': round(rung[0] + 2 * CAGE_STEP, 4), 'layer': L, 'net_id': pad.net_id}
                  for a, b, L in (ch or {}).get('lines') or ()
                  if math.hypot(round(b[0], 4) - round(a[0], 4), round(b[1], 4) - round(a[1], 4)) > 1e-6]
            if not tr:
                none.append(k_)
                continue
            if not lanes_to_move(ch):
                idle.append(k_)
                continue
            found.append({'ball': k_, 'net': pad.net_name, 'net_id': pad.net_id, 'tracks': tr,
                          'vias': [{'x': round(x, 4), 'y': round(y, 4), 'size': rung[1], 'drill': drill,
                                    'layers': [cu[0], cu[-1]], 'net_id': pad.net_id} for x, y in ch['vias']],
                          'lanes': list(ch['lanes']), 'short': ch['short'], 'end': ch['end'],
                          'length': round(sum(math.hypot(t['end'][0] - t['start'][0], t['end'][1] - t['start'][1])
                                              for t in tr), 3)})
        return found, none, idle, grid_

    def place_rooms(pl, pads, rung):
        """the pads `pads` of the lay `pl` whose last place for a via the routes took (places_taken), as the rooms their
        ways are asked in: those on one layer near enough that the way of one to its place may stand on another's asked
        together. [(layer, [parts], {'REF.PAD'})]"""
        import pocket_ways
        near = 2.0 * pocket_ways.near_view(rung) + rung[1] + rung[2]
        left = [(f'{r_}.{p.pad_number}', r_, next(L for L in pl.board_info.copper_layers if L in p.layers), p)
                for r_ in sorted({k_.partition('.')[0] for k_ in pads}) for p in pl.footprints[r_].pads
                if f'{r_}.{p.pad_number}' in set(pads)]
        rooms = []
        while left:
            room = [left.pop(0)]
            for a in room:
                by = [b for b in left if b[2] == a[2] and max(abs(b[3].global_x - a[3].global_x),
                                                              abs(b[3].global_y - a[3].global_y)) <= near]
                room += by
                left = [b for b in left if b not in by]
            rooms.append((room[0][2], sorted({a[1] for a in room}), {a[0] for a in room}))
        return rooms

    def pocket_outs(out, lay, pads, places=False):
        """THE WAYS OUT OF THE POCKETS the routes on OUT closed at `pads` (pocket_fill's, and those the walls test names
        in a pocket: walled_grade's `pocket`), ON THE GROUP'S LAY, where they had them: each such pocket's pads -- those
        of an over-full pocket (pockets_full), else the part's bare pads on the pad's layer -- asked together there
        (pocket_ways.ask, at the sizes the chain routes at, else at the walls test's, the finest a later step draws), the way
        of each that finds one recorded as kept_ways lays it -- that rung's track, its via at the way's end -- but a
        pad's of the router's own nets, whose way the routes are. `places`: the pads whose last place for a via the
        routes took (places_taken), each its way to that place, at the chain's sizes alone. ([way], [pad with none])"""
        bus_ = [n_ for r_ in lay['sj'].get('buses') or () for n_ in sorted(_bus_nets(r_) or ())]
        names_ = {full.get(n_, n_) for n_ in list(bus_) + list(nets)}
        rules0, _sz = _standing_sizes(board, lay['sj'], sizes)
        chain = (rules0.track, rules0.via_size, rules0.clearance)
        pl = parse_kicad_pcb_quiet(lay['out'])
        cu = list(pl.board_info.copper_layers)
        fixed = _fixed_nets(pl, lay['out'], names_)
        if places:
            return ways_of(place_rooms(pl, pads, chain), pl, fixed, (chain,), rules0, names_, ('via', 'net'))
        rooms = [(pk['layer'], pk['refs'], set(pk['net_of'])) for pk in full_on[out] if set(pk['pads']) & set(pads)]
        for k_ in pads:
            r_, _dot, n_ = k_.partition('.')
            on = [L for p in pl.footprints[r_].pads if str(p.pad_number) == n_ for L in cu if L in p.layers]
            if len(on) == 1 and not any(k_ in ks for _L, _r, ks in rooms):
                rooms.append((on[0], [r_], {f'{r_}.{p.pad_number}' for p in pl.footprints[r_].pads if p.net_id}))
        # (at the sizes the chain routes at; where they leave a pad none, at the walls test's own, the finest)
        return ways_of(rooms, pl, fixed, (chain, _cage_rung(pl)), rules0, names_)

    def ways_of(rooms, pl, fixed, rungs, rules0, names_, kinds=('via', 'net', 'edge')):
        """the ways out of the bare pads of each of `rooms` [(layer, [parts], {'REF.PAD'})] on the lay `pl`, a room's
        asked together at the first of `rungs` that serves them all, those that end in one of `kinds`"""
        import types
        import pocket_ways
        cu = list(pl.board_info.copper_layers)
        poured = {z_.net_id for z_ in pl.zones or () if z_.net_id}
        found, none = [], []
        for home, refs, ks in rooms:
            here = [p for r_ in refs for p in pl.footprints[r_].pads if f'{r_}.{p.pad_number}' in ks
                    and home in p.layers and not (p.drill or 0) and p.pad_type != 'np_thru_hole' and _bare_pad(pl, p)]
            if not here:
                continue
            feet = types.SimpleNamespace(pads=[q for r_ in refs for q in pl.footprints[r_].pads])
            crop = _cropped(pl, feet)
            for rung in rungs:
                got = pocket_ways.ask(pl, crop, home, here, fixed, rung, poured)
                if not got['full']:
                    break
            drill = min(rules0.via_drill, rung[1] / 2.0)
            for p in here:
                k_ = f'{p.component_ref}.{p.pad_number}'
                if p.net_name in names_ or any(w_['ball'] == k_ for w_ in found):
                    continue
                ln, kind = got['lines'].get(k_) or ([], None)
                # (nor one whose net a rule of the board holds wider than the rung: its way was found for the rung)
                if kind not in kinds or net_rule_width(pl, p.net_id, rung[0]) > rung[0] + 1e-9:
                    none.append(k_)
                    continue
                pts = [(round(x, 4), round(y, 4)) for x, y in ln]
                tr = [{'start': a, 'end': b, 'width': rung[0], 'layer': home, 'net_id': p.net_id}
                      for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-6]
                vs = [{'x': pts[-1][0], 'y': pts[-1][1], 'size': rung[1], 'drill': drill,
                       'layers': [cu[0], cu[-1]], 'net_id': p.net_id}] if kind == 'via' else []
                if not tr and not vs:
                    none.append(k_)
                    continue
                found.append({'ball': k_, 'net': p.net_name, 'net_id': p.net_id, 'tracks': tr, 'vias': vs, 'lanes': [],
                              'short': 0.0, 'end': kind,
                              'length': round(sum(math.dist(t['start'], t['end']) for t in tr), 3)})
        return found, none

    def boxed_ways(r, names):
        """THE WAYS OF THE NETS `names` (the whole route's names) THE ROUTES LEFT NO WAY on round R's board (plan_boxed,
        the route step's own measure; a way on the group's lay): each found by route.py with those nets alone on the
        lay -- the ways kept so far laid on it, no other net's copper taken up or moved -- and recorded as kept_ways
        lays a way (way_record: the net's new copper as route.py laid it). ([way], [net with none])"""
        held = ball_ways + net_ways
        base_n = with_ways(f'{r}_nets', lay['out'], held)[0] if held else lay['out']
        out_n = os.path.join(work, f'r{r}_boxed.kicad_pcb')
        t = time.time()
        wr.run([checker('route.py'), base_n, out_n, '--nets', *net_patterns(sorted(names), keys), *args,
                '--json-out', os.path.join(work, f'r{r}_boxed.json')],
               {**awx_settings.environ(), 'KICAD_RIP_PREEXISTING': '0', 'KICAD_RECONCILE_RIP_ESCALATION': '0'},
               log_path=os.path.join(work, f'r{r}_boxed.log'), own_process=True)
        secs['route'] += time.time() - t
        # (no way kept that was laid round copper the lay does not have: route.py took up or moved another net's)
        if not os.path.isfile(out_n) or changed_nets(base_n, out_n, set(keys.values()) - set(names)):
            return [], list(names)
        pb, po = parse_kicad_pcb_quiet(base_n), parse_kicad_pcb_quiet(out_n)
        found, none = [], []
        for n in names:
            nn = next((x for x in po.nets.values() if x.name == full.get(n, n)), None)
            refs = sorted({q.component_ref for q in nn.pads}) if nn is not None else []
            w_ = way_record(pb, po, nn.name) if refs and not open_on(po, [(refs[0], refs[1:], [nn.name])]) else None
            (found if w_ else none).append(w_ or n)
        return found, none

    def with_ways(r, lay_board, ways):
        """LAY_BOARD with the `ways` laid on it as kept_ways lays them, their nets held (WAY_HOLD: route.py rips no
        held copper), for route.py's round R: (the board, its ways' record)"""
        import kept_ways
        wb = os.path.join(work, f'r{r}_ways_kept.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            kept_ways.write(lay_board, wb, ways)
        persist_protected_nets(pro_path_for_board(wb), {w_['net']: WAY_HOLD for w_ in ways}, verbose=False)
        return wb, kept_ways.ways_file(wb)

    lay_boxed = {}              # (the nets with no way on a lay itself, plan_boxed's: asked once a lay)
    lay_full = {}               # (...and its over-full pockets, pockets_full's: asked once a lay)
    full_on = {}                # (...and a round's board's: pocket_outs asks their pads' ways)

    def graded(r, out, lay):
        """(round R's grade on OUT, its key): the grade's `boxed` the nets its routes left no way -- none where the
        route step's plan could not be asked of the lay -- and its `walled` with the pads its routes left no way out
        of a pocket (pocket_fill), named apart as `walled.pockets`"""
        t = time.time()
        bus = [(r_['src'], r_['dest'].split('+'), sorted(_bus_nets(r_) or ())) for r_ in lay['sj'].get('buses') or ()]
        # (the route step's plan asked of the lay and of the round's board while that board is graded: the three wait
        # on none of each other -- plan_boxed_start, as the supply ties ask theirs)
        # (...the nets with no way alone, plan_boxed_start's `verdict`: the grade reads nothing else of the plan)
        ask_lay = plan_boxed_start(lay['out'], verdict=True) if lay['out'] not in lay_boxed else None
        ask_out = plan_boxed_start(out, verdict=True) if ask_lay or lay_boxed[lay['out']] is not None else None
        g = board_grade(board, out, bus, work, log=log, tag=f'r{r}', router=parts)
        if ask_lay:
            lay_boxed[lay['out']] = ask_lay()
        had = lay_boxed[lay['out']]
        now = ask_out() if ask_out else None
        if had is None:
            now = None          # (no verdict on the lay: the round's board's is read against nothing)
        g['boxed'] = sorted(keys.get(n, n) for n in now - had) if now is not None else []
        # (...AND THE POCKETS ITS ROUTES FILL, at the chain's sizes: the pads left with no way out of one, beyond those
        # the lay left -- walled in, as the balls its routes wall in are)
        if lay['out'] not in lay_full:
            lay_full[lay['out']] = pockets_full(board, lay['out'], lay['sj'], sizes, names=nets)
        # (a pad the walls test names already is its as before -- walled, and a lesson)
        full_on[out] = pockets_full(board, out, lay['sj'], sizes, names=nets)
        fill = [k_ for k_ in pocket_fill(lay_full[lay['out']], full_on[out]) if k_ not in set(g['walled']['walled'])]
        if fill:
            g['walled'] = dict(g['walled'], walled=sorted(set(g['walled']['walled']) | set(fill)), pockets=fill)
        # (...AND THE PADS WHOSE LAST PLACE FOR A VIA THEY TOOK, which are not walled in: the last word between two
        # rounds that grade alike, and a place to hold in the round after)
        rules0, _sz = _standing_sizes(board, lay['sj'], sizes)
        with _installed(rules0):
            took = places_taken(parse_kicad_pcb_quiet(lay['out']), lay['out'], parse_kicad_pcb_quiet(out), out,
                                {full.get(n_, n_) for _s, _ds, ns_ in bus + parts for n_ in ns_},
                                (rules0.track, rules0.via_size, rules0.clearance))
        g['places'] = [k_ for k_ in took if k_ not in set(g['walled']['walled'])]
        secs['grade'] += time.time() - t
        return g, router_round_key(g, g['boxed']) + (len(g['places']),)

    def relay_group(r, fr):
        """the group laid again on the field FR, at the sizes of the run that stands (_standing_sizes): {out, json,
        code, sj}, or None where it handed on no graded board"""
        out_, js_ = os.path.join(work, f'r{r}_lay.kicad_pcb'), os.path.join(work, f'r{r}_lay.summary.json')
        rr, sizes_l = _standing_sizes(board, sj, sizes)
        t = time.time()
        with _installed(rr):
            code_, _g = nb.route_on_field(board, fr, out_, grp, k, inproc, log, js_,
                                          settings={'GROUP_ENDS': os.path.dirname(field)}, **sizes_l)
        secs['lay'] += time.time() - t
        try:
            sj_ = json.load(open(js_))
        except (OSError, ValueError):
            sj_ = {}
        return dict(out=out_, json=js_, code=code_, sj=sj_) if os.path.isfile(out_) and sj_.get('grade') else None

    lay0 = lay = dict(out=step_out, json=step_json, code=code, sj=sj)
    rounds, first, on_field, field_r = [], [], [], field
    ball_ways, tried = [], set()     # (the walled balls' ways kept for route.py's rounds; every ball one was sought for)
    tried_p = set()                  # (...and every pad of a pocket the routes filled)
    tried_v = set()                  # (...and every pad whose last place for a via they took)
    net_ways, tried_n = [], set()    # (...the ways of the nets the routes left none; every such net one was sought for)
    ways_left = {}                   # (round -> the pieces of its ways route.py reworked, not taken up: take_up_found)
    laid_again = {}                  # (round -> whether it laid the group again: router_rounds_end counts those)

    def made_walls(g, lay_):
        """the balls a round's grade `g` has walled in that the group's lay `lay_` did not wall, on no router bus's
        net (a router net left open is reserved first): the router buses' routes walled them. Not a pocket's pads
        that the walls test does not name (`walled.pockets`): no lesson is drawn from those"""
        before = set(((lay_['sj'].get('grade') or {}).get('walled') or {}).get('walled') or ()) | \
            set(g['walled'].get('pockets') or ())
        return sorted(k_ for k_ in g['walled']['walled'] if k_ not in before and k_ not in set(g['router']['walled']))

    def asked_alone(r, g, out):
        """THE ROUTER ASKED BEFORE A ROUND IS THROWN AWAY: a round R that left no net open and no violation on OUT, and
        pads its grade G names walled in, has each named pad's net given to route.py BY ITSELF as the board stands --
        nothing there taken up, no other net's copper moved (changed_nets), at the sizes the chain's route step may use
        for a net it cannot join otherwise: those asked for first, then its own last rungs of the fab ladder
        (--escalation). Joined, the pad was not shut in: the copper from it to the rest of its net (pad_join) is laid on
        the board, and nothing else route.py laid. The board graded again, whole, and clean -- a join may close
        another pad in --, the round stands with its joins (their sizes in the round's record, the log, the project's
        minimums and the step's design rules). Else None, the round as it was: the walls are answered as before. A
        pair's leg is not asked: route.py lays a net, not a coupled pair (bus_leftovers).
        (board, grade, key, [{pad, net, length, tracks: their widths, vias: their [size, drill]}])"""
        import field_ties
        names_ = list(g['walled']['walled'])
        if not names_ or router_round_key(g, g['boxed'])[:2] != (0, 0):
            return None
        po = parse_kicad_pcb_quiet(out)
        legs, by = pair_legs(set(keys.values())), collections.OrderedDict()
        for k_ in names_:
            ref, _dot, num = k_.partition('.')
            pad = next((p for p in po.footprints[ref].pads if str(p.pad_number) == num), None) \
                if ref in po.footprints else None
            n = keys.get(pad.net_name, pad.net_name) if pad is not None and pad.net_id else None
            if n is None or n in legs:
                return None
            by.setdefault(n, []).append((k_, ref, num, pad.net_id))
        # (a poured net's pads after the others: their join may end beside them)
        poured = {z_.net_id for z_ in po.zones or () if z_.net_id}
        cur, joins = out, []
        for i_, (n, ks) in enumerate(sorted(by.items(), key=lambda b_: b_[1][0][3] in poured)):
            t = time.time()
            to = os.path.join(work, f'r{r}_ask{i_}.kicad_pcb')
            why = route_alone(cur, to, [n], keys, args)
            secs['route'] += time.time() - t
            tr, vs = [], []
            if why is None:
                pb, pt = parse_kicad_pcb_quiet(cur), parse_kicad_pcb_quiet(to)
                for k_, ref, num, _i in ks:
                    got = pad_join(pb, pt, ref, num)
                    if got is None:
                        why = f'route.py by itself leaves {k_} apart too'
                        break
                    new_t, new_v = [t_ for t_ in got[0] if t_ not in tr], [v_ for v_ in got[1] if v_ not in vs]
                    tr, vs = tr + new_t, vs + new_v
                    joins.append(dict(pad=k_, net=n,
                                      length=round(sum(math.dist(t_['start'], t_['end']) for t_ in new_t), 3),
                                      tracks=[t_['width'] for t_ in new_t],
                                      vias=[[v_['size'], v_['drill']] for v_ in new_v]))
            if why is not None:
                log(f'  router round {r}: {", ".join(names_)} named walled in; {n} asked of route.py as the board '
                    f'stands: {why} -- a wall')
                return None
            if tr or vs:
                nxt = os.path.join(work, f'r{r}_joined{i_}.kicad_pcb')
                copy_(cur, nxt)
                field_ties.relay(nxt, tr, vs)
                field_ties.floors_to_drawn(nxt, tr, vs)
                cur = nxt
        g_j, key_j = graded(f'{r}_joined', cur, lay)
        line = ', '.join(f'{j["pad"]} ({j["net"]}'
                         + (f', {j["length"]:g} mm of track {min(j["tracks"]):g}' if j['tracks'] else '')
                         + (', via ' + ' '.join(f'{a_:g}/{b_:g}' for a_, b_ in j['vias']) if j['vias'] else '') + ')'
                         for j in joins)
        if tuple(key_j[:3]) != (0, 0, 0):
            log(f'  router round {r}: {line} joined by route.py as the board stands, which then grades '
                f'{tuple(key_j[:3])} (nets open or with no way, violations, walled)'
                + (f', no way left for {", ".join(g_j["boxed"])}' if g_j['boxed'] else '')
                + (f', {", ".join(g_j["walled"]["walled"])} walled' if g_j['walled']['walled'] else '')
                + ' -- not kept')
            return None
        log(f'  router round {r}: {", ".join(names_)} named walled in, and no wall: joined by route.py as the board '
            f'stands, nothing else moved -- {line}; the board clean, the round stands with it')
        return cur, g_j, key_j, joins

    def cuts_tied(r, g, out):
        """THE LOADS A ROUND'S ROUTES CUT OFF THEIR SUPPLY ISLAND, TIED WHERE THEY STAND, by the function that ties the
        ones the lanes cut (_cut_ties), on the round's board OUT with its routes: where round R left no net open and no
        violation, and its grade G names nothing walled in but such loads and what the group's lay had walled in. A
        tied board is judged as a round's is (graded). (board, grade, key), the ties' record in the grade
        (`cut_ties`); None where nothing is cut or no tie leaves the board clean: the pads stand walled in, answered as
        any other is"""
        # (...but the loads themselves, the lanes' own cuts among them: a tie that frees one of them not is none)
        had = set(((lay['sj'].get('grade') or {}).get('walled') or {}).get('walled') or ()) \
            - {c_.split(' ', 1)[0] for c_ in g['walled'].get('supply_cut') or ()}
        sj_r = dict(lay['sj'], grade=g, router=dict(buses=[dict(src=s_, dest='+'.join(ds_), nets=ns_)
                                                           for s_, ds_, ns_ in parts]))
        if router_round_key(g, g['boxed'])[:2] != (0, 0) or not cuts_first(sj_r, (), had):
            return None
        keys_g = {}

        def judged(path, tag):
            g_, keys_g[path] = graded(f'{r}_{tag}', path, lay)
            return g_
        got = _cut_ties(board, out, out[:-len('.kicad_pcb')] + '.summary.json', sj_r, grp, log, sizes, (), had, judged)
        if got is None or tuple(keys_g[got[0]][:2]) != (0, 0):
            return None
        return got[0], dict(got[2]['grade'], cut_ties=got[2]['cut_ties']), keys_g[got[0]]

    def answered(r, out, g, key):
        """round R's board OUT, its grade G and its key AS THEY STAND ONCE WHAT CAN BE ANSWERED WHERE IT STANDS IS: the
        loads its routes cut off their island tied (cuts_tied), then the pads still named walled in asked of route.py by
        themselves (asked_alone, whose joins are the last of the four) -- before the round is thrown away or another is
        laid; as they came where route.py gave no verdict"""
        if not mute:
            out, g, key = cuts_tied(r, g, out) or (out, g, key)
        return (asked_alone(r, g, out) if not mute else None) or (out, g, key, ())

    def said(r, g, out, joins=()):
        rec = dict(round=r, joined=list(joins), cut_ties=g.get('cut_ties'),
                   first=list(first) if r > 1 else [], on_field=list(on_field), relaid=lay is not lay0,
                   ways=[w_['ball'] for w_ in ball_ways] if r > 1 else [],
                   net_ways=[w_['ball'] for w_ in net_ways] if r > 1 else [],
                   open=sorted(keys.get(n, n) for n in g['router']['open']), bus_open=len(g['open']),
                   drc=g['drc']['n'], walled=len(g['walled']['walled']), router_walled=list(g['router']['walled']),
                   made_walls=made_walls(g, lay), pockets=list(g['walled'].get('pockets') or ()),
                   pocketed=[k_ for k_ in made_walls(g, lay) if k_ in set(g['walled'].get('pocket') or ())],
                   places=list(g.get('places') or ()),
                   boxed=list(g.get('boxed') or ()), ways_left=list(ways_left.get(r, ())),
                   laid_again=bool(laid_again.get(r)), secs_route=round(secs['route']), secs_lay=round(secs['lay']),
                   board=out)
        rounds.append(rec)
        log(f'route_bus: router round {r}: '
            + ('; '.join(x_ for x_ in (
                f'{", ".join(rec["first"])} reserved first' if rec['first'] else '',
                f'{", ".join(on_field)} kept on the field and the group laid again round '
                f'{"it" if len(on_field) == 1 else "them"}' if on_field else '',
                f'the way out of {", ".join(rec["ways"])} kept' if rec['ways'] else '',
                f'the way of {", ".join(rec["net_ways"])} kept' if rec['net_ways'] else '') if x_) + ' -- '
               if r > 1 else '')
            + f'{len(nets) - len(rec["open"])} of {len(nets)} router net(s) connected'
            + (f', open {", ".join(rec["open"])}' if rec['open'] else '')
            + f'; the board: {rec["bus_open"]} bus net(s) open, drc {rec["drc"]}, {rec["walled"]} walled'
            + (f' ({", ".join(rec["made_walls"])} by the router buses\' routes)' if rec['made_walls'] else '')
            + (f'; no way out of a pocket left by its routes for {", ".join(rec["pockets"])} (at the chain\'s sizes)'
               if rec['pockets'] else '')
            + (f'; no way left for {", ".join(rec["boxed"])} (the route step\'s plan)' if rec['boxed'] else '')
            + (f'; the last place for a via taken beside {", ".join(rec["places"])}' if rec['places'] else ''))
        bus_events.emit('router', 'round', group=src, bus=None, round=r, open=len(rec['open']), bus_open=rec['bus_open'],
                        drc=rec['drc'], walled=rec['walled'], relaid=rec['relaid'])

    try:
        out1 = attempt(1, step_out, [])
    except NoWay as none:
        log(f'route_bus: the router buses: no way for {", ".join(none.args)} as the board stands, at the smallest via too (route.py\'s plan, '
            f'{int(time.time() - t0)} s) -- no round of the router joins them all')
        bus_events.emit('router', 'end', group=src, bus=None, open=len(nets), nets=len(nets), kept=0, rounds=0, secs=int(time.time() - t0))
        return step_out, step_json, code, sj, None
    g1, key1 = graded(1, out1, lay)
    out1, g1, key1, joins = answered(1, out1, g1, key1)
    said(1, g1, out1, joins)
    best = dict(key=key1, round=1, out=out1, grade=g1, lay=lay)
    keys_r = [key1]                  # (each round's key, in order: router_rounds_end)
    r = 1
    while not mute and rounds_go_on(keys_r[-1], pair_in):
        new, walls, boxed = router_lessons(rounds[-1], first, on_field, tried, tried_n)
        # (the pads of a pocket the routes closed: those they left with no way out of one at the chain's sizes, and
        # those the walls test names in one)
        pocks = [k_ for k_ in rounds[-1]['pockets'] + rounds[-1]['pocketed'] if k_ not in tried_p]
        walls = [k_ for k_ in walls if k_ not in rounds[-1]['pocketed']]
        # (A ROUND CLEAN BY ITSELF ENDS THEM, a place taken by it or not: a place asks for a round of its own only where
        # an earlier round was thrown away for its walls, or this one stands by its joins (asked_alone) -- before the
        # fab escalation, whose rungs that round would have asked. Beside another lesson it is held as any way is)
        takes = [k_ for k_ in rounds[-1]['places'] if k_ not in tried_v]
        again_ = takes and not lay_again and (r > 1 or rounds[-1]['joined'])
        if not new and not walls and not boxed and not pocks and not again_:
            break
        r += 1
        first += new
        if walls:
            # (A BALL THE ROUTES WALLED IN: its way out between them kept for the round, as kept_ways keeps one between
            # a plan's lanes -- route.py routes round it, and it is taken up after. Its net ships open past the
            # protected routes, and no later step reaches it)
            tried.update(walls)
            got_w, none_w, idle_w, grid_w = ways_for(rounds[-1]['board'], lay['out'], lay, walls)
            ball_ways += got_w
            log(f'  router round {r}: walled in by the router buses\' routes: {", ".join(walls)}'
                + (f' -- the way out of {", ".join(w_["ball"] for w_ in got_w)} kept for the round' if got_w else '')
                + (f'; no way between the routes out of {", ".join(none_w)}' if none_w else '')
                + (f'; the way out of {", ".join(idle_w)} asks no route to move -- handed on' if idle_w else '')
                + (f'; {", ".join(grid_w)} walled on the route grid alone -- handed on' if grid_w else ''))
        if pocks:
            # (A POCKET THE ROUTES FILLED: the ways out its pads had on the lay, every one of them together, kept for
            # the round -- route.py routes round them, and they are taken up after)
            tried_p.update(pocks)
            got_p, none_p = pocket_outs(rounds[-1]['board'], lay, pocks)
            got_p = [w_ for w_ in got_p if w_['ball'] not in {x_['ball'] for x_ in ball_ways}]
            ball_ways += got_p
            log(f'  router round {r}: no way out of a pocket left by the router buses\' routes for {", ".join(pocks)}'
                + (f' -- the ways out of it the lay left {", ".join(w_["ball"] for w_ in got_p)} kept for the round'
                   if got_p else '') + (f'; no way on the lay out of {", ".join(none_p)}' if none_p else ''))
        if takes:
            # (THE LAST PLACE FOR A VIA OF A PAD'S, TAKEN: the way to it on the lay held for the round, as a pocket's)
            tried_v.update(takes)
            got_v, none_v = pocket_outs(rounds[-1]['board'], lay, takes, places=True)
            got_v = [w_ for w_ in got_v if w_['ball'] not in {x_['ball'] for x_ in ball_ways}]
            ball_ways += got_v
            log(f'  router round {r}: the last place for a via beside {", ".join(takes)} taken by the router buses\' '
                f'routes' + (f' -- the place the lay left {", ".join(w_["ball"] for w_ in got_v)} held for the round'
                             if got_v else '') + (f'; none held of {", ".join(none_v)}' if none_v else ''))
        if boxed:
            # (A NET THE ROUTES LEFT NO WAY: its way on the lay, where the route step's plan had one, kept for the round
            # as a ball's way out is -- route.py routes round it, and it is taken up after. Else it ships open past the
            # protected routes, and no later step reaches it)
            tried_n.update(boxed)
            got_n, none_n = boxed_ways(r, boxed)
            net_ways += got_n
            log(f'  router round {r}: no way left by the router buses\' routes for {", ".join(boxed)}'
                + (f' -- the way of {", ".join(w_["ball"] for w_ in got_n)} on the lay kept for the round' if got_n
                   else '')
                + (f'; no way of {", ".join(none_n)} found on the lay by itself' if none_n else ''))
        reserve = [n for n in first if n not in on_field]
        held_w = ball_ways + net_ways
        base_r, wj = with_ways(r, lay['out'], held_w) if held_w else (lay['out'], None)
        alone = route(base_r, os.path.join(work, f'r{r}_alone.kicad_pcb'), reserve, f'r{r}_alone') if reserve else None
        if mute:
            break
        blocked = sorted(opens(alone, set(reserve))) if reserve else []
        # (a net reserved first a round before and open AGAIN among the reserved: their order has had its turn, and the
        # lanes leave the reserved too little room together -- each by itself got through, the bundle of them did not.
        # Their ways are found together on the field, below)
        again = [n for n in blocked if n not in new]
        blocked = [n for n in blocked if n in new]
        if len(reserve) > 1 and blocked:
            # (...a net newly reserved that the reserved routed together leave open asked BY ITSELF on the lay: open
            # there too, the lanes took its way; else the other reserved nets did, which the next round's order answers)
            blocked = [n for i_, n in enumerate(blocked)
                       if n in opens(route(base_r, os.path.join(work, f'r{r}_by_itself{i_}.kicad_pcb'), [n],
                                           f'r{r}_by_itself{i_}'), {n})]
            if mute:
                break
        kept = []
        if (again or blocked) and not lay_again:
            log(f'  router round {r}: {", ".join(again or blocked)} not connected by route.py on the group\'s lay, '
                f'reserved first -- the lanes took {"its" if len(again or blocked) == 1 else "their"} way: a lay made '
                f'again is theirs to ask, and the rounds end')
            break
        if again:
            log(f'  router round {r}: {", ".join(again)} open again among the reserved, reserved first a round before '
                f'-- the lanes leave the reserved too little room together: their ways found together on the field'
                + ('' if relay else ', which this board has none of (the board that stands is a rung of some of its '
                                    'buses alone)'))
            blocked = list(reserve)
        elif blocked:
            log(f'  router round {r}: {", ".join(blocked)} not connected even by '
                f'{"itself" if len(blocked) == 1 else "themselves"} on the group\'s lay -- the lanes took '
                f'{"its" if len(blocked) == 1 else "their"} way'
                + ('' if relay else ': no field to lay the group on again (the board that stands is a rung of some of '
                                    'its buses alone)'))
        if blocked and relay:
            # (each one's way found on the field with no lane laid -- route.py taking up no other net's copper there:
            # no rip of an earlier step's, nor its reconciliation's own grant of one, which moved a stub of another
            # net and a lane's tooth on the field, the way laid round them and transplanted onto them -- and kept on a
            # copy of it: its copper as route.py laid it on that board, nothing else of route.py's)
            wf = route(field_r, os.path.join(work, f'r{r}_field_route.kicad_pcb'), blocked, f'r{r}_field_route',
                       env={'KICAD_RIP_PREEXISTING': '0', 'KICAD_RECONCILE_RIP_ESCALATION': '0'})
            got = sorted(set(blocked) - opens(wf, set(blocked)))
            moved = changed_nets(field_r, wf, set(keys.values()) - set(blocked)) if got else set()
            if moved:
                log(f'  router round {r}: route.py moved other nets\' copper on the field ({", ".join(sorted(moved))})'
                    f' -- no way of {", ".join(got)} kept: it was laid round copper the field does not have')
                got = []
            fr = os.path.join(work, f'r{r}_field.kicad_pcb')
            if got:
                copy_(field_r, fr)
                _transplant(fr, wf, parse_kicad_pcb_quiet(wf), [full[n] for n in got])
                kept = sorted(set(got) - opens(fr, set(got)))
            log(f'  router round {r}: on the field ' + (f'{", ".join(kept)} kept, the group laid again round '
                                                        f'{"it" if len(kept) == 1 else "them"}' if kept else
                                                        f'no way of {", ".join(blocked)} stands either'))
            if kept:
                persist_protected_nets(pro_path_for_board(fr), {full[n]: ROUTER_PROTECT for n in kept}, verbose=False)
                # (the buses' standing order read beside the field: negotiated_buses.standing_order)
                if os.path.isfile(os.path.join(os.path.dirname(field), 'group.json')):
                    shutil.copyfile(os.path.join(os.path.dirname(field), 'group.json'), os.path.join(work, 'group.json'))
                lay_r = relay_group(r, fr)
                if lay_r is None:
                    log(f'  router round {r}: the group laid again handed on no graded board -- round '
                        f'{best["round"]} stands')
                    break
                on_field += kept
                field_r, lay = fr, lay_r
                # (the balls' ways were found among the routes on the lay before: on this one the walls are asked anew)
                ball_ways, net_ways, base_r, wj = [], [], lay['out'], None
                tried.clear()
                tried_n.clear()
                tried_p.clear()
                tried_v.clear()
        laid_again[r] = bool(kept)
        out_r = attempt(r, base_r, [n for n in first if n not in on_field], alone=None if kept else alone,
                        ways_json=wj)
        g_r, key_r = graded(r, out_r, lay)
        out_r, g_r, key_r, joins = answered(r, out_r, g_r, key_r)
        said(r, g_r, out_r, joins)
        keys_r.append(key_r)
        if key_r < best['key']:
            best = dict(key=key_r, round=r, out=out_r, grade=g_r, lay=lay)
        else:
            log(f'  router round {r}: no better than round {best["round"]}, which stands so far')
        # (...AND THEY END ON WANT OF PROGRESS: the lanes' own limit of rounds in a row no better than the best,
        # counted of the rounds that laid the group again)
        # (...of every round, where none may lay it again: the rounds are the cheap repair there)
        if router_rounds_end(keys_r, [not lay_again or bool(laid_again.get(i_)) for i_ in range(1, r + 1)],
                             wr.PATIENCE)[0]:
            log(f'  router rounds: {wr.PATIENCE} in a row' + (' that laid the group again' if lay_again else '')
                + f' no better than round {best["round"]} -- not converging, they end')
            break
    if mute:
        log(f'  router: route.py gave no verdict ({", ".join(mute)}: no board, or its run thrown away) -- no lesson drawn, round '
            f'{best["round"]} stands')
    final, js_new = stem + '.router.kicad_pcb', stem + '.router.summary.json'
    copy_(best['out'], final)
    g_b, lay_b = best['grade'], best['lay']
    rec = dict(group=src, buses=[dict(src=r_['src'], dest=r_['dest'], nets=r_['names']) for r_ in router],
               nets=len(nets), args=args, rounds=rounds, kept=best['round'],
               open=sorted(keys.get(n, n) for n in g_b['router']['open']), drc=g_b['router']['drc'],
               walled=g_b['router']['walled'], relaid=lay_b is not lay0, out=final, mute=list(mute),
               joined=list(rounds[best['round'] - 1]['joined']),
               secs=int(time.time() - t0),
               secs_route=int(secs['route']), secs_lay=int(secs['lay']), secs_grade=int(secs['grade']))
    sj_new = dict(lay_b['sj'], grade=g_b, router=rec)
    if lay_b is not lay0 and sj.get('escalation'):
        sj_new['escalation'] = sj['escalation']
    with open(js_new, 'w', encoding='utf-8') as f:
        json.dump(sj_new, f, indent=1)
    log(f'route_bus: the router buses: round {best["round"]} of {len(rounds)} stands -- {len(nets) - len(rec["open"])} '
        f'of {len(nets)} net(s) connected' + (f', open {", ".join(rec["open"])}' if rec['open'] else '')
        + f' ({rec["secs"]} s: route.py {rec["secs_route"]} s, the group laid again {rec["secs_lay"]} s, the grades '
          f'{rec["secs_grade"]} s)')
    bus_events.emit('router', 'end', group=src, bus=None, open=len(rec['open']), nets=len(nets), kept=best['round'],
                    rounds=len(rounds), secs=rec['secs'])
    return final, js_new, lay_b['code'], sj_new, rec


def _route(board, out, src, dest, k, inproc, log, run_rules, json_out=None, settings=None):
    import make_bench as mb
    import flow_frame as ff
    import whole_route as wr
    from coherent_nets import coherent_nets, net_patterns, whole_pairs, net_keys
    from kicad_parser import parse_kicad_pcb
    from fix_kicad_drc_settings import fix_project_for_output
    import braid as te
    import source_realize as sr
    import rules as _rules

    t0 = time.time()
    board, out = os.path.abspath(board), os.path.abspath(out)
    if not out.endswith('.kicad_pcb'):
        out += '.kicad_pcb'
    work = out[:-len('.kicad_pcb')] + '.bus'
    os.makedirs(work, exist_ok=True)
    import run_trace
    run_trace.provenance(work, {'stage': 'route_bus', 'board': board, 'out': out, 'src': src, 'dest': dest})
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(board)
    keys = net_keys(pcb)
    short = lambda n: keys.get(n, n)        # (a net by the whole route's name for it: its last part, else in full)
    # (DEST may name several parts, 'U4+U3': one source, several ends -- the whole route's trunk runs to the first, a
    # branch off it to each other, whole_frame)
    dests = ff.dest_refs(dest)
    for r in [src] + dests:
        if r not in pcb.footprints:
            log(f'route_bus: no footprint {r} on the board')
            return 2, None
    log(f'route_bus: {os.path.basename(board)}, copper layers {pcb.board_info.copper_layers}, {src} -> {dest}')

    # 1. the bus, its copper stripped
    import awx_settings
    # the nets other pads alone keep out (pulled_nets: a pull, a termination, a test point, another part's pin) laid as
    # lanes, each a place in the bus's order: a fly-by DDR3 bus's address and command nets, terminated to its Vtt past
    # the memory, are as much the bus's as its data -- left to the router after it, a board lost 12 of 26 round the
    # lanes laid before them
    names, pulled = bus_claims(pcb, src, dest)
    for d in dests:
        log(f'  {len(mb.pair_nets(pcb, src, d))} nets between {src} and {d}')
    # ONE LANE A NET from the source (lane_owners): a net another bus of the group would lay as well -- it has a ball on that bus's
    # part too -- is the lane of the bus whose end of it is nearest its source ball. To every other bus it is no bus
    # net, and its ball there a stub pad of that lane -- but to one from chip to chip its line goes on by (line_buses)
    lays = line_buses(pcb, group_buses()) if group_buses() else {}
    theirs = {n_: lays[n_][0] for n_ in names if (src, dest) not in lays.get(n_, [(src, dest)])}
    if theirs:
        names = [n_ for n_ in names if n_ not in theirs]
        pulled = {n_: v_ for n_, v_ in pulled.items() if n_ not in theirs}
        by_bus_ = collections.defaultdict(list)
        for n_, b_ in sorted(theirs.items()):
            by_bus_[b_].append(short(n_))
        log(f'  {len(theirs)} more are another bus of the group\'s lanes, its end of each the nearer the source ball '
            f'-- no nets of this bus, their pads here stubs off those lanes: '
            + '; '.join(f'{b_[0]} -> {b_[1]} {", ".join(v_)}' for b_, v_ in sorted(by_bus_.items())))
    if pulled:
        names = sorted(set(names) | set(pulled))
        log(f'  {len(pulled)} more with other pads beside their two ends (a pull, a termination, a test point, another '
            f'part\'s), laid as lanes, each stub left to the rest of the chain: ' + ', '.join(f'{short(n)} ({", ".join(p.component_ref for p in v)})'
                                               for n, v in sorted(pulled.items())))
    # a pair through a termination ACROSS it between the arrays (waypoint_pairs: a two-pad part, a pad on each leg -- a
    # clock pair's termination) laid as a lane as every other termination is: the part's pads off the pair's nets for
    # the step, a stub each left to the rest of the chain (pulled). Refused -- the whole route lays no waypoint --, a
    # DDR3 bus's clock pair was left to the chain whole
    wps = {}
    for d in dests:
        for leg, pads_ in waypoint_pairs(pcb, names, src, d).items():
            wps.setdefault(leg, []).extend(pads_)
    if wps:
        for n in names:
            if short(n) in wps:
                pulled.setdefault(n, []).extend(wps[short(n)])
        log(f'  {len(wps)} more through a termination part between the arrays, across the pair, laid as lanes, each '
            f'stub to the part left to the rest of the chain: '
            + ', '.join(f'{leg} ({", ".join(sorted({p.component_ref for p in v}))})' for leg, v in sorted(wps.items())))
    refused = {}
    halves = half_pairs(pcb, names)
    if halves:
        refused.update(halves)
        names = [n for n in names if short(n) not in halves]
        log('  refused, left to the rest of the chain with their pair: '
            + '; '.join(f'{leg}: {why}' for leg, why in sorted(halves.items())))
    txt = open(board, encoding='utf-8').read()
    # THE GROUP'S ENDS (GROUP_ENDS=DIR, group_ends.py's output): the board is the group's field -- every array of the
    # buses off one array laid as their one search found it, this bus's teeth and berths among them -- and the bus's
    # copper on it is its ends: nothing stripped, nothing fanned out, no end chosen again (bus_ends.hand_on hands the
    # chain the group's own plan)
    group, n_cut = awx_settings.get('GROUP_ENDS'), 0
    if group:
        log(f'  the group\'s ends ({group}): the bus\'s copper on the board is its teeth and berths, kept as laid')
    else:
        txt, n_cut = mb.strip_pair_copper(txt, pcb, names)
    if n_cut:
        log(f'  their copper stripped ({n_cut} chars)')
    # (a pulled net's pull pads off its net for the step -- the net two-ended, as the whole route lays a lane and its
    # grade counts it -- and back on it in OUT)
    pull_pads = [p for n, v in sorted(pulled.items()) if n in set(names) for p in v]
    txt, held = unpull(txt, pull_pads)
    attached = []               # (the pull pads joined to their lanes on the routed board, attach_pulls)
    base = os.path.join(work, 'base.kicad_pcb')
    with open(base, 'w', encoding='utf-8') as f:
        f.write(txt)
    del txt
    import fanout_from_plan as fp
    fp.copy_pro(board, base)
    # (THE CAPTURE, ENDS_CAPTURE: what the group's search reads of the bus -- its nets' pads, its frame -- written from the
    # base board, and the run ends: lattice_capture)
    if not group:
        import lattice_capture
        raise SystemExit(lattice_capture.capture(base, src, dest, names, short,
                                                 {**awx_settings.environ(), **(settings or {}), **STEP_SETTINGS,
                                                  _rules.SETTING: _rules.as_setting(run_rules)}, work, log, name_here(src, dest)))

    # 2. the source fanned out, the project floor, the ladder
    log(f'  rules: clearance {te.SPEC_CLEARANCE}, track {te.TRACK}, fanout {sr.FAN_TRACK}/{sr.FAN_CLEAR}, '
        f'via {te.VIA_SIZE}/{te.VIA_DRILL}  [{run_rules.source}]')
    fanned = os.path.join(work, 'fanned.kicad_pcb')
    import shutil
    import group_ends
    shutil.copyfile(base, fanned)
    fp.copy_pro(base, fanned)
    if not keeps_board_rules():             # (fanout_from_plan.copy_pro)
        with contextlib.redirect_stdout(sys.stderr):
            fix_project_for_output(fanned, clearance=te.SPEC_CLEARANCE, track_width=sr.FAN_TRACK,
                                   via_diameter=te.VIA_SIZE, via_drill=te.VIA_DRILL, verbose=False)
    failed = []
    # (the run's nets and their order the model's: the ladder, one net a line)
    mine_ = {short(n) for n in names}
    here = name_here(src, dest)
    gnets = [n for n in group_ends.bus_nets(group, here) if n in mine_]
    # (the ends' layers the bus's own solve's, where the model left them to it -- its plan's `held_layers` names
    # the lanes it did not)
    group_free = group_ends.layers_free(group, here)
    with open(os.path.splitext(fanned)[0] + '.ladder.txt', 'w', encoding='utf-8') as f:
        f.write(f'# the group\'s ends: the nets its model gave the bus to {dest} ends, in its order\n'
                + ''.join(n + '\n' for n in gnets))
    log(f'  no fanout: {len(gnets)} of the bus\'s {len(names)} nets with ends in the group\'s model')
    with contextlib.redirect_stdout(sys.stderr):
        ladder = coherent_nets(10 ** 6, fanned)
    K = min(int(k), len(ladder)) if k else len(ladder)
    with contextlib.redirect_stdout(sys.stderr):
        nets = whole_pairs(ladder, K, fanned)            # (the chain's own cut: coherent_nets(K) cuts no pair)
    cut = [n for n in ladder[:K] if n not in nets]
    log(f'  the run: K={K} of the ladder\'s {len(ladder)} nets'
        + (f' -- {len(nets)} nets: {", ".join(cut)} left out with their pair\'s other leg' if cut else ''))
    bus_events.emit('bus', 'start', nets=len(nets), bus_nets=len(names), k=K, work=work)

    # 3. the flow frame
    with contextlib.redirect_stdout(sys.stderr):
        q, cx, cy = ff.turn_for_ends(parse_kicad_pcb(fanned), src, dest, set(nets))
    frame = os.path.join(work, 'frame.kicad_pcb')
    bad = ff.turn_file(fanned, frame, q, cx, cy)
    if bad:
        log('route_bus: the turn into the flow frame failed: ' + '; '.join(bad[:6]))
        return 2, None
    log(f'  turned into the flow frame: {q} quarter turn(s) about ({ff._fmt(cx)}, {ff._fmt(cy)})')
    # (the turn ON FILE, for whoever reads the run's frame coordinates on the board: every file under
    # work/run is in the flow frame, a plan of pair chirality -1 also turned over about the board's mirror axis)
    with open(os.path.join(work, 'frame.json'), 'w', encoding='utf-8') as f_:
        json.dump({'q': q, 'cx': cx, 'cy': cy,
                   'to_board': 'board = (cx, cy) + flow_frame._q(fx - cx, fy - cy, (4 - q) % 4)',
                   'plan_mirror': 'a plan of chirality -1 (fo.plan.json chi): its y -> 2 CY - y first, CY = '
                                  'bga_fanout.flip_frame.mirror_axis(the flow-frame board)'}, f_, indent=1)
    # 4. the whole route
    wr.INPROC = inproc
    # (JOINT_DIR: buses off one shared array, each its own route_bus, their rounds' first plans one COUPLED solve --
    # whole_route.joint_sync, whole_joint.py: this bus's name and its flow frame's turn, and its end said)
    jsync = {'JOINT_BUS': here, 'JOINT_TURN': f'{q},{cx},{cy}'} if awx_settings.get('JOINT_DIR') else {}
    try:
        rc, grade = wr.chain(K, os.path.join(work, 'run'), frame, dest,
                             settings={**(settings or {}), **STEP_SETTINGS, _rules.SETTING: _rules.as_setting(run_rules),
                                       'BUS_TURN': f'{q},{cx},{cy}', 'BUS_NAME': here,
                                       **jsync,
                                       # (PULLED: the pull pads read off their nets for the step, each with its net --
                                       # a lay's violations are counted less its nets' own copper on them, and the
                                       # bench every stage reads holds each its lane's own copper: braid.own_pulls)
                                       **({'PULLED': json.dumps({f'{p_.component_ref}.{p_.pad_number}': short(p_.net_name)
                                                                 for p_ in pull_pads})} if pull_pads else {}),
                                       # (the group's ends: each end's layer the model's, held -- the model chose
                                       # them so that no two runs of any bus share a line on a layer under an array)
                                       **({'VIA_ENDS': '0'} if group and not group_free else {})})
    finally:
        if jsync:
            # (the run's laid result, the one handed on, for the buses still routing: their stages plan round it --
            # joint_lanes -- and only then this bus said ended)
            try:
                seq_ = _routed(os.path.join(work, 'run'))
                if seq_:
                    with awx_settings.given({**awx_settings.environ(), **jsync}):
                        import joint_lanes
                        joint_lanes.publish_board(seq_, list(nets), 'final')
            finally:
                open(os.path.join(awx_settings.get('JOINT_DIR'), f'{here}.finished'), 'w').close()
    seq = _routed(os.path.join(work, 'run'))
    for n in names:
        if short(n) in {short(f) for f in failed}:
            refused.setdefault(short(n), 'no escape at the source fanout')
        elif short(n) not in ladder:
            refused.setdefault(short(n), 'no ends in the group\'s model' if group else
                               'not in the ladder: no free stub end at the source')
        elif short(n) in cut:
            refused.setdefault(short(n), f'its pair cut by --k {K}: left out with its other leg')
        elif short(n) not in nets:
            refused.setdefault(short(n), f'beyond --k {K}')
    summary = dict(board=board, out=out, src=src, dest=dest, k=K, rules=_rules_dict(run_rules),
                   routed=[], refused=dict(refused), grade=None, secs=None, exit=None,
                   pulled={short(n): sorted(f'{p.component_ref}.{p.pad_number}' for p in v)
                           for n, v in pulled.items() if n in set(names)})

    def finish(code, why, g=None, routed=()):
        # a bus the step does not hand on clean is not handed on at all: OUT is the board as it came
        if code:
            from copy_board import copy_board
            with contextlib.redirect_stdout(sys.stderr):
                copy_board(board, out)
            for n in nets:
                refused.setdefault(n, why)
        HANDED_ON.add(out)          # (OUT written either way: routed, or the board as it came)
        summary.update(routed=sorted(routed), refused=dict(sorted(refused.items())), grade=g,
                       secs=int(time.time() - t0), exit=code, why=why if code else None)
        with open(json_out or os.path.join(work, 'summary.json'), 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=1)
        bus_events.emit('bus', 'end', exit=code, why=why if code else None, routed=len(routed),
                        refused=len(refused), secs=summary['secs'], grade=g)
        log(g or f'route_bus: {why}')
        if code:
            log(f'route_bus: {why} -- {os.path.basename(out)} is the board as it came')
        return code, g

    if seq is None:
        return finish(1, f'the whole route laid nothing (exit {rc})', grade)

    # 5. back into the board's own frame; a bus net the run did not route leaves as it came -- none of the step's
    # copper (a source stub beyond --k, a refused escape's), its own copper back if it had any
    routed_pcb = os.path.join(work, 'routed.kicad_pcb')
    bad = ff.turn_file(seq, routed_pcb, -q, cx, cy)
    if bad:
        return finish(2, 'the turn back failed: ' + '; '.join(bad[:6]), grade)
    side = routed_pcb[:-len('.kicad_pcb')] + '.ladder.txt'
    if os.path.exists(side):
        os.remove(side)
    checker = lambda name: os.path.join(HERE, '..', 'py_router', name)
    # ...and so does one the whole route left OPEN (its best round short of every lane, exit 1): the step hands on what
    # it laid connected, never nothing for the sake of a few nets, and the rest of the chain routes those
    pulled_of = {f'{p_.component_ref}.{p_.pad_number}': short(p_.net_name) for p_ in pull_pads}
    conn_pcb = lane_view(routed_pcb, pulled_of, os.path.join(work, 'routed_lanes.kicad_pcb'))
    if rc != 0:
        wr.run([checker('check_connected.py'), conn_pcb, '--nets'] + net_patterns(nets, keys), awx_settings.environ(),
               log_path=os.path.join(work, 'conn_open.log'), own_process=True)
        opened = sorted(open_nets(os.path.join(work, 'conn_open.log'), keys) & set(nets))
        for n in opened:
            refused.setdefault(n, 'left open by the whole route (its best round)')
        nets = [n for n in nets if n not in opened]
        if not nets:
            return finish(1, f'the whole route connected none of the bus (exit {rc})', grade)
    back = [n for n in names if short(n) not in set(nets)]
    if back:
        left_ = put_back(routed_pcb, board, pcb, back)
        log(f'  put back as they came: {", ".join(sorted(short(n) for n in back))}'
            + (f' -- {left_} piece(s) of their earlier copper left out, no longer clear or joined to nothing without those' if left_ else ''))
    # (the stubs the step joins itself: a stub pad of a routed net near either array, that a short tie reaches from its
    # net's copper there -- its tooth's or berth's via, else its ball -- joined on the routed board (attach_pulls). The
    # rest stay the chain's)
    if held:
        pad_net_ = {(p_.component_ref, p_.pad_number): short(p_.net_name) for p_ in pull_pads}
        mine_ = [h for h in held if pad_net_.get((h[0], h[1])) in set(nets)]
        if mine_:
            _rest, att_ = attach_pulls(routed_pcb, mine_, [src] + dests, log)
            held = [h for h in held if h not in att_]
            attached = attached + att_

    # 6. the grade: every bus net handed on connected, no violation on a bus net, and the whole board no worse than it
    # came (a board the chain hands on carries its earlier steps' violations; each is graded at its own project's floor).
    # The rows of the board's length rules (whole_route.LENGTH_ROWS) are named, not counted: the bus is laid untuned
    # (#1363), and an unrouted net is never measured, so the board as it came would always read cleaner than any bus
    length_rows = {}

    def drc(path, *asks):
        """check_drc of `path` for `asks` [(its tag, its arguments besides)], the whole board first (whole_route.checks), STARTED beside this
        thread (beside: a process of its own, its own files); returns the call that waits for it and gives their counts. The checks of one grade
        wait on none of another's: one after another -- the board as it came, the nets' connectivity, the board's -- they were 15 s
        of a 41-net bus's 28 s grade, each a process that reads its own board"""
        # (the routed board graded AS IT IS: the pull pads the step reads off their nets back on them -- a via of a
        # net standing in its own pull pad is no violation, and read off its net was two on a net put back whole)
        came = path == board
        if not came:
            # (the step's package escapes in the group its board's rules lift a clearance for, as the board it hands
            # on carries them: pair_rules.stamp_file -- the board as it came graded as it came)
            escape_stamp(path)
            path = true_view(path, held, os.path.join(work, 'routed_true.kicad_pcb'))
        env_ = awx_settings.environ()
        files = [(os.path.join(work, f'drc_{tag}.json'), os.path.join(work, f'drc_{tag}.log'), more) for tag, more in asks]
        ask_ = beside(lambda: wr.checks(path, files, env_, came))

        def answer():
            out = []
            for (tag, _more), (n, rows), (_jp, lp, _m) in zip(asks, ask_(), files):
                length_rows[tag] = rows
                if n is None:
                    txt = open(lp, encoding='utf-8', errors='replace').read()
                    m = re.search(r'FOUND (\d+) DRC VIOLATIONS', txt)
                    n = 0 if 'NO DRC VIOLATIONS' in txt else (int(m.group(1)) if m else None)
                out.append(n)
            return out
        return answer
    ask_in = drc(board, ('input', ()))
    d_in = None
    # ...and NEVER ALL OR NOTHING: a violation the step made on another net's copper it laid -- an array's other nets,
    # laid with the bus on the group's field -- puts THAT
    # net back as it came; a bus net that fails it on the board -- open there, or named in a
    # violation of the bus's (or of the board's, when the board came out worse) -- goes back as it came; the rest are
    # graded again. The bus is handed on whenever its own nets come out connected and clean: sdi_mipi_conv's SDI bus,
    # laid 14 nets clean, was refused whole for one GND cap pad on a DDR3 address via the whole-array field had laid
    # under it
    zone_nets = {short(pcb.nets[z.net_id].name) for z in (pcb.zones or []) if z.net_id in pcb.nets}
    put_others = set()
    bus_events.doing('grading its lanes on the board')
    for _ in range(6):
        pats = net_patterns(nets, keys)
        conn_pcb = lane_view(routed_pcb, pulled_of, os.path.join(work, 'routed_lanes.kicad_pcb'))
        env_c = awx_settings.environ()
        ask_cc = beside(lambda conn_pcb=conn_pcb, pats=pats, env_c=env_c: wr.run(
            [checker('check_connected.py'), conn_pcb, '--nets'] + pats, env_c,
            log_path=os.path.join(work, 'conn.log'), own_process=True)[0])
        ask_out = drc(routed_pcb, ('board', ()), ('bus', ('--nets', *pats)))
        if ask_in is not None:
            (d_in,), ask_in = ask_in(), None
        cc = ask_cc()
        d_out, d_bus = ask_out()
        # (the bus's nets are held clean; what else the board has more of than it came with is named)
        worse = None in (d_out, d_in) or d_out > d_in
        ok_drc = d_bus == 0 and not worse
        if cc == 0 and ok_drc:
            break
        # (another net's copper the step laid, in a violation of the bus's or one the board did not come with: back
        # first -- the bus is what the step is for. Never a plane's net, whose drops the whole-array field laid by the
        # dozen)
        named = drc_nets(os.path.join(work, 'drc_bus.log'), keys) if d_bus else set()
        if worse and d_out is not None:
            named |= drc_nets(os.path.join(work, 'drc_board.log'), keys)
        others_ = changed_nets(board, routed_pcb, named - set(nets) - zone_nets - put_others)
        if others_:
            put_others |= others_
            left_ = put_back(routed_pcb, board, pcb, sorted(others_full(pcb, others_)))
            log(f'  another net\'s copper the step laid in a violation, put back as it came: {", ".join(sorted(others_))}'
                + (f' ({left_} piece(s) of its earlier copper left out, no longer clear or joined to nothing without those)' if left_ else '')
                + ' -- the bus graded again')
            continue
        bad = set(nets) & (open_nets(os.path.join(work, 'conn.log'), keys)
                           | drc_nets(os.path.join(work, 'drc_bus.log'), keys)
                           | (drc_nets(os.path.join(work, 'drc_board.log'), keys)
                              if None not in (d_out, d_in) and d_out > d_in else set()))
        if not bad or bad == set(nets):
            break
        for n in sorted(bad):
            refused.setdefault(n, 'failed the grade on the board (open there, or in a violation)')
        nets = [n for n in nets if n not in bad]
        left_ = put_back(routed_pcb, board, pcb, [n for n in names if short(n) in bad])
        log(f'  failed the grade, put back as they came: {", ".join(sorted(bad))} -- the rest graded again'
            + (f' ({left_} piece(s) of their earlier copper left out, no longer clear or joined to nothing without those)' if left_ else ''))
    if put_others:
        summary['others_put_back'] = sorted(put_others)
    v, c = wr.grade_counts(routed_pcb, set(nets), group, here)
    planes = plane_grade(pcb, board, routed_pcb, log)
    # (what the lanes WALL IN is asked of the board the group's buses make together, right after: board_grade, by every ball of every bus's
    # parts. Asked here as well, on each bus's own board with its own lanes alone, it decided nothing, and took up to a minute a bus)
    # (drc: the violations the step answers for, 0 clean -- the bus's own and the board's past those it came with)
    n_drc = '?' if None in (d_bus, d_out, d_in) else max(d_bus, d_out - d_in, 0)
    g = (f'BUS {src}->{dest} K={K} {grade.split(" ", 2)[2] if grade else ""} | on the board: vias={v} copper={c}mm '
         f'connected={int(cc == 0)} drc={n_drc} (bus {d_bus}, board {d_out} vs {d_in} in'
         + (f', {length_rows["bus"]} length rows' if length_rows.get('bus') else '') + ') '
         + (f'planes={planes["out"]} vs {planes["in"]} in ' if planes and planes.get('out') is not None else '')
         + f'secs={int(time.time() - t0)}')
    summary['drc'] = dict(bus=d_bus, board=d_out, input=d_in)
    bus_events.emit('bus', 'graded', vias=int(v), copper_mm=int(c), connected=cc == 0, drc=n_drc, drc_bus=d_bus,
                    drc_board=d_out, drc_in=d_in, nets=len(nets))
    if length_rows.get('bus'):
        summary['length_rows'] = dict(bus=length_rows['bus'], board=length_rows.get('board'),
                                      input=length_rows.get('input'))
        log(f'  laid untuned: {length_rows["bus"]} row(s) of the board\'s length rules on the bus\'s nets, named, not '
            f'counted (#1363): {os.path.join(work, "drc_bus.log")}')
    if planes:
        summary['planes'] = planes
    if cc != 0 or d_bus != 0 or None in (d_out, d_in):
        # (a checker that gave NO VERDICT -- a crash: no JSON, no count, no 'FOUND N ISSUES' or 'ALL NETS FULLY
        # CONNECTED!' -- said so, not read as the bus failing its grade)
        txt_ = open(os.path.join(work, 'conn.log'), encoding='utf-8', errors='replace').read() \
            if os.path.isfile(os.path.join(work, 'conn.log')) else ''
        mute_ = [w_ for w_, bad_ in (('check_connected', cc != 0 and not re.search(
            r'ALL NETS FULLY CONNECTED!|FOUND \d+ ISSUES', txt_)), ('check_drc', None in (d_bus, d_out, d_in))) if bad_]
        if mute_:
            return finish(1, f'{" and ".join(mute_)} gave no verdict (its log in {work}) -- the bus not handed on', g)
        return finish(1, 'the routed bus is not connected and clean on the board', g)
    if d_out > d_in:
        # (the bus itself connected and clean: handed on, the board's added violations -- none on a bus net, none on
        # copper of the step's it could put back -- named for the rest of the chain, never the bus thrown away for them)
        summary['board_violations_added'] = d_out - d_in
        log(f'  handed on with {d_out - d_in} violation(s) more on the board than it came with, on no bus net: '
            f'{os.path.join(work, "drc_board.log")}')

    # 7. handed on: OUT, its routed nets protected in its project (#521) -- route.py's rip candidacy and the plane
    # finalize leave them alone
    from copy_board import SIBLING_EXTS, copy_board
    from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets
    with contextlib.redirect_stdout(sys.stderr):
        copy_board(routed_pcb, out)
    # ...with the board's own siblings: the step changes none of its rules (.kicad_dru), its brief or its local
    # settings, and a work board on the way lost them -- OUT went on with its .kicad_pro alone, and KiCad graded it
    # without the length windows its rules declare (#1316). The project stays the routed board's: its DRC floor is
    # the one the step routed to
    import shutil
    for ext in SIBLING_EXTS:
        if ext == '.kicad_pro':
            continue
        src_ = board[:-len('.kicad_pcb')] + ext
        if os.path.isfile(src_):
            shutil.copyfile(src_, out[:-len('.kicad_pcb')] + ext)
    if held:
        # (the pull pads back on their nets: the rest of the chain connects each to its lane)
        with open(out, encoding='utf-8') as f:
            txt_o = f.read()
        txt_o, missed = repull(txt_o, held)
        with open(out, 'w', encoding='utf-8') as f:
            f.write(txt_o)
        if missed:
            return finish(2, f'the pull pads {missed} not found again to put back on their nets', g)
    full = {short(n): n for n in names}
    # ...and LOCKED: KiCad's (locked yes) on every track and via of the lanes handed on. The project's protection is
    # lifted by a later step naming the net exactly (#521: a route.py --nets finishing a pull's stub names it), a lock
    # by nothing (#1261): the rest of the chain routes round the lanes and connects to them, never strips them
    escape_stamp(out)
    with open(out, encoding='utf-8') as f:
        txt_o = f.read()
    ids_ = {i for i, n_ in pcb.nets.items() if n_.name in {full[n] for n in nets}}
    txt_o, n_locked = lock_lanes(txt_o, ids_, {full[n] for n in nets})
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt_o)
    log(f'  locked: {n_locked} track(s) and via(s) of the {len(nets)} lane(s) handed on')
    # (the nets the board came with protected stay so -- an earlier bus's among them)
    persist_protected_nets(pro_path_for_board(out), {**read_protected_nets(pro_path_for_board(board)),
                                                     **{full[n]: 'bus' for n in nets}}, verbose=False)
    return finish(0, None, g, routed=nets)


def plane_grade(pcb, board, routed, log=print):
    """(more routing layers than two) the POURS the bus crossed: on each routing layer other than F.Cu and B.Cu that
    carries a pour, its nets' unconnected islands (kicad_exact_fill.exact_unconnected's links, counted without the
    places they start and end at: the board refilled by KiCad, an island a link) on the board as it came and as routed -- a lane across a plane can cut it in two, and no other check
    of the step's sees a pour. {layers, nets, in, out, split} (in / out None where KiCad's python is not to be had); None
    when the bus crosses no pour"""
    import route_layers
    inner = set(route_layers.layers()) - {'F.Cu', 'B.Cu'}
    pour = {z.layer for z in (pcb.zones or []) if z.net_id and z.layer in inner}
    if not pour:
        return None
    nets_ = sorted({pcb.nets[z.net_id].name for z in pcb.zones if z.net_id and z.layer in pour and z.net_id in pcb.nets})
    from kicad_exact_fill import exact_clusters, refill_islands
    from kicad_parser import board_key, kept, parse_kicad_pcb

    def links(path):
        with contextlib.redirect_stdout(io.StringIO()):
            fill = refill_islands(path)
            if fill is None:
                return None
            on = parse_kicad_pcb(path)
            pieces = {n.name: exact_clusters(on, i, [(L, p) for (nm, L), ps in fill.items() if nm == n.name for p in ps])
                      for i, n in on.nets.items() if n.name in nets_}
        return collections.Counter({nm: sum(bool(c['copper_points']) for c in cl[1:]) for nm, cl in pieces.items()})
    # (the board as it came is the same for every bus of a group: asked once a run)
    a, b = kept(lambda: ('pour links', board_key(board), nets_), lambda: links(board), good=lambda n: n is not None), links(routed)
    out = dict(layers=sorted(pour), nets=nets_, **{'in': None if a is None else sum(a.values()),
                                                     'out': None if b is None else sum(b.values())})
    if a is None or b is None:
        log(f'  planes crossed on {", ".join(sorted(pour))} ({", ".join(nets_)}): NOT graded -- no KiCad python for '
            f'the refill')
        return out
    out['split'] = sorted(n for n in nets_ if b[n] > a[n])
    log(f'  planes crossed on {", ".join(sorted(pour))}: {out["out"]} island link(s) routed vs {out["in"]} as it came'
        + (f'; SPLIT by the bus: {", ".join(out["split"])}' if out['split'] else ''))
    return out


def walled_grade(board, routed, refs, names, log=print, field=None, pads=True, stands=False):
    """(#1348) the balls of the step's arrays `refs` on no bus net (`names`) that the step WALLED IN: from the ball, a
    track of the finest size a later step draws reaches the rest of its net on the board as it came and not as routed. The
    lanes are handed on locked, so no later step reaches such a ball, at any size, and its net ships open -- and no
    other check of the step's sees it: the bus's grade is its own nets', and the board's DRC finds no violation in a
    ball nothing reaches. Measured: imx6ulz's U2.F1 (VMEM), escaped by a stub to the array's face, a DDR lane on In2.Cu
    under the stub's end and two on F.Cu turning across it. A ball whose net has no other pad has nothing to reach and
    is not asked. A WALL is copper no later step moves (_fixed_nets): the bus's own, a net an earlier step protected
    (#521), a pour's, KiCad-locked or held copper, and every pad. Another net's escape is none: the route step takes it
    up and lays it again elsewhere -- QSPI_SCK, U1.A5 of a DDR3 bus's source, read walled with USR_BTN's B.Cu stub under
    the ball; route.py ripped that stub, dropped a via beside the ball and laid USR_BTN again, both connected. A VIA ON
    AN ARRAY'S SITES IS A WALL of its balls, whatever its net (_caged_on's `sites`; a poured net's ball is its pour's).
    THE PADS LATER ROUTES MUST REACH beside the arrays are asked too (_cage_pads: another part's, by the bus's copper
    or beneath an array), against the same board as the balls: the board as it came. Of those walled, the ones the
    group's `field` (the board the lanes were laid on: the arrays fanned out, its parts nudged, no lane) walled in
    already are named apart (`by_field`) -- and counted, as walled as the rest: the fanout is the step's, its teeth
    and drops ship locked as the lanes do, and a rung lays the field again (a ground decoupler's pad walled by the
    field at the asked sizes, free at the first rung's). Read against the field, a pad the field walled was excused
    while a ball the field walled was counted.
    A WAY OUT ROUND THE BUS'S COPPER IS A WAY OUT: one caged in the far test's own box (the ball, its net's far pads
    and its part, a view round them) is asked again in the box that holds the bus's copper too, a view round it
    (_caged_on's `reach`) -- the box's edge is no way out, and a ball on the face an array's lanes fan out of, its only
    way out between two lanes of the fan, round the fan's far side and back to its net, read walled where that way
    passed the box's edge and came back, and free where it stayed inside -- ways of 50 to 66 mm alike.
    A PAD LEFT NO VIA SITE OF ITS OWN is walled too (_sites_closed: its first join one via, every site within a via's
    reach of its copper under the step's copper, and not so on the board as it came), named apart (`no_site`).
    A SUPPLY PAD LEFT NO WAY -- of the pads, or a row part's own pin: no via site its layer reaches, no via of its net
    (_ways_closed), and not so on the board as it came -- is named apart (`no_way`) and not counted with them.
    ONE SHUT IN BY EVERY OTHER NET'S COPPER TOGETHER, some of it a later step's to move (asked with `stands`), IS WALLED too, and named apart (`by_all`): route.py is asked for its net first
    (walled_nets), and takes up what it may. Let pass as free once a later step had moved another net's escape, four of seven such pads on twenty-eight boards ended open, and no board had
    another net open. A poured net's is its pour's to join: named (`shut`), not counted.
    `pads` False: the arrays' balls alone, their cages alone.
    {balls, pads, rung, walled: ['REF.PAD'], by_field: ['REF.PAD'], no_site: ['REF.PAD'], no_way: ['REF.PAD'],
    by_all: ['REF.PAD'], shut: ['REF.PAD'], secs}"""
    from kicad_parser import parse_kicad_pcb
    t0 = time.time()
    bus = set(names)
    with contextlib.redirect_stdout(io.StringIO()):
        b_out = parse_kicad_pcb(routed)
    rung = _cage_rung(b_out)
    fixed_out = _fixed_nets(b_out, routed, bus)
    asked = {r: [p.pad_number for p in pads] for r, pads in _cage_balls(b_out, refs, bus).items()}
    ids_ = {i for i, nn in b_out.nets.items() if nn.name in bus}
    pads_ = {r: [p.pad_number for p in ps] for r, ps in _cage_pads(
        b_out, refs, bus, [s for s in b_out.segments if s.net_id in ids_],
        [v for v in b_out.vias if v.net_id in ids_]).items()} if pads else {}
    reach = _cage_reach(b_out, bus)
    # (asked with `stands`, OF ALL COPPER FIRST: one with a way past all of it has a way past the part of it that no later step moves, and only the few with none are asked of that part. Each asked
    # both ways the walls were a twentieth of all the time a bus step took)
    in_all = [_caged_on(b_out, ks, {o.net_id for o in [*b_out.segments, *b_out.vias]} | fixed_out, rung, reach=reach) for ks in (asked, pads_)] if stands else None
    now = _caged_on(b_out, _by_ref(in_all[0]) if stands else asked, fixed_out, rung, reach=reach, sites=_array_sites(b_out, refs))
    now_p = _caged_on(b_out, _by_ref(in_all[1]) if stands else pads_, fixed_out, rung, reach=reach)
    walled, by_field, parsed = [], [], {}

    def on(path):
        if path not in parsed:
            with contextlib.redirect_stdout(io.StringIO()):
                parsed[path] = parse_kicad_pcb(path)
        return parsed[path]

    def caged_of(path, keys, balls=False):
        """the `keys` ('REF.PAD') caged on the board at `path` (`balls`: the arrays' own, the vias on its array
        sites walls)"""
        pcb_ = on(path)
        by_ref = collections.defaultdict(list)
        for k in keys:
            by_ref[k.split('.', 1)[0]].append(k.split('.', 1)[1])
        return set(_caged_on(pcb_, dict(by_ref), _fixed_nets(pcb_, path, bus), rung, reach=reach,
                             sites=_array_sites(pcb_, refs) if balls else None))
    if now:
        was = caged_of(board, now, balls=True)
        walled = [k for k in now if k not in was]
    if now_p:
        was_p = caged_of(board, now_p)
        walled += [k for k in now_p if k not in was_p]
    # (AND A PAD LEFT NO VIA SITE OF ITS OWN, of the balls and the pads alike: one whose first join is one via, every
    # site beside it under the step's copper -- _sites_closed; no cage, its own layer running on round the lanes, and
    # its via dropped by the fanout once a later step's pair took that layer beside it)
    sited = []
    if pads:
        caged_ = set(now) | set(now_p)
        keys_ = {r: [n for n in ns if f'{r}.{n}' not in caged_] for r, ns in list(asked.items()) + list(pads_.items())}
        now_s = _sites_closed(b_out, keys_, fixed_out, rung)
        if now_s:
            by_ref = collections.defaultdict(list)
            for k in now_s:
                by_ref[k.split('.', 1)[0]].append(k.split('.', 1)[1])
            b_in = on(board)
            was_s = set(_sites_closed(b_in, dict(by_ref), _fixed_nets(b_in, board, bus), rung))
            sited = [k for k in now_s if k not in was_s]
            walled += sited
    # (AND A PAD LEFT IN A POCKET, of the pads: the cage test with the other bare pads of its net lifted -- _pocketed;
    # two capacitors side by side between a memory bus's arrays, the lanes closing round the spot on every layer,
    # each pad reached its neighbour of its net and read free, and the rail and the ground shipped open at both)
    pocket = []
    if pads_:
        asked_ = set(now) | set(now_p) | set(now_s if pads else ())
        now_k = _pocketed(b_out, {r: [n for n in ns if f'{r}.{n}' not in asked_] for r, ns in pads_.items()},
                          fixed_out, rung)
        if now_k:
            b_in = on(board)
            was_k = set(_pocketed(b_in, _by_ref(now_k), _fixed_nets(b_in, board, bus), rung))
            pocket = [k for k in now_k if k not in was_k]
            walled += pocket
    # (AND A SUPPLY PAD LEFT NO WAY, of the pads and the row parts' own pins: no via site its layer reaches, no via of
    # its net -- _ways_closed -- and so on the board as it came. NAMED, not counted: the lanes keep a supply pin's way
    # (joint_lanes.kept), the field keeps a place for such a pad's via (group_ends.field_walls) and the lay's remedies
    # refuse to make one (walls_made); one left so all the same is the chain's to see, no rung's to lay the group again
    # for)
    no_way = []
    if pads:
        done_ = set(walled) | set(now) | set(now_p)
        keys_w = {r: [n for n in ns if f'{r}.{n}' not in done_] for r, ns in list(asked.items()) + list(pads_.items())
                  if r in b_out.footprints and not is_array(b_out.footprints[r])}
        now_w = _ways_closed(b_out, keys_w, fixed_out, rung)
        # (...and so with EVERY VIA ON THE ARRAYS' SITES A WALL, whatever its net, as for their balls -- where the route
        # step can move none of them: group_ends.shut_by_escapes, the field's own question. A capacitor's pad beneath an
        # array, three lanes' vias round it and the escape of a ball with no other site the fourth, was read free by
        # that escape, the step's word was clean, and its net shipped open)
        import group_ends
        on_site = _site_via(_array_sites(b_out, refs))
        esc = [v for v in b_out.vias if v.net_id not in fixed_out and on_site(v)]
        held = fixed_out | {v.net_id for v in esc}
        for k in _ways_closed(b_out, keys_w, held, rung) if esc else ():
            r, n = k.split('.', 1)
            p = next(q for q in b_out.footprints[r].pads if str(q.pad_number) == n)
            if k not in now_w and group_ends.shut_by_escapes(
                    b_out, p, ([(v.x, v.y)] for v in esc
                               if math.hypot(v.x - p.global_x, v.y - p.global_y) <= WALL_NEAR + rung[1]),
                    refs, fixed_out, held, rung, reach):
                now_w.append(k)
        if now_w:
            b_in = on(board)
            was_w = set(_ways_closed(b_in, _by_ref(now_w), _fixed_nets(b_in, board, bus), rung))
            no_way = [k for k in now_w if k not in was_w]
    # (AND WHO IS SHUT IN AS THE COPPER STANDS, every other net's a wall, and not so on the board as it came: free above only by what a later step
    # takes up first -- another ball's escape beside it. COUNTED, but for a poured net's, which its pour's steps join)
    shut, by_all = [], []
    if stands:
        known = {*walled, *no_way, *now, *now_p}
        shut = [k for k in in_all[0] + in_all[1] if k not in known]
    if shut:
        b_in = on(board)
        was_a = set(_caged_on(b_in, _by_ref(shut), {o.net_id for o in [*b_in.segments, *b_in.vias]} | _fixed_nets(b_in, board, bus), rung, reach=reach))
        shut = [k for k in shut if k not in was_a]
        poured_ = {z_.net_id for z_ in (b_out.zones or ()) if z_.net_id}
        id_ = {f'{r}.{p.pad_number}': p.net_id for r in {*asked, *pads_} for p in b_out.footprints[r].pads}
        by_all = [k for k in shut if id_[k] not in poured_]
        walled, shut = walled + by_all, [k for k in shut if id_[k] in poured_]
    if walled:
        # (A NET THAT LIES WHOLE has nothing left to reach, whatever shuts its pads in)
        whole_ = _whole_nets(b_out, {p.net_id for r in {*asked, *pads_} for p in b_out.footprints[r].pads if f'{r}.{p.pad_number}' in walled})
        of_ = {f'{r}.{p.pad_number}' for r in {*asked, *pads_} for p in b_out.footprints[r].pads if p.net_id in whole_}
        walled, sited, pocket, by_all = ([k for k in ks if k not in of_] for ks in (walled, sited, pocket, by_all))
    if field and walled:
        balls_ = {f'{r}.{n}' for r, ns in asked.items() for n in ns}
        on_field = caged_of(field, [k for k in walled if k in balls_ and k not in sited], balls=True) | \
            caged_of(field, [k for k in walled if k not in balls_ and k not in sited and k not in pocket])
        if sited:
            by_ref = collections.defaultdict(list)
            for k in sited:
                by_ref[k.split('.', 1)[0]].append(k.split('.', 1)[1])
            f_in = on(field)
            on_field |= set(_sites_closed(f_in, dict(by_ref), _fixed_nets(f_in, field, bus), rung))
        if pocket:
            f_in = on(field)
            on_field |= set(_pocketed(f_in, _by_ref(pocket), _fixed_nets(f_in, field, bus), rung))
        by_field = sorted(k for k in walled if k in on_field)
    out = dict(balls=sum(len(v) for v in asked.values()), pads=sum(len(v) for v in pads_.values()), rung=list(rung),
               walled=walled, by_field=by_field, no_site=sited, pocket=pocket, no_way=no_way, by_all=by_all, shut=shut,
               secs=round(time.time() - t0, 1))
    nets_ = {f'{r}.{p.pad_number}': p.net_name for r in list(asked) + list(pads_) for p in b_out.footprints[r].pads}
    caged_k = [k for k in walled if k not in sited and k not in pocket and k not in by_all]
    if caged_k:
        log(f'  WALLED IN by the step, reached from nowhere at {rung[0]}/{rung[1]}/{rung[2]} (the finest a later step draws): '
            + ', '.join(f'{k} ({nets_.get(k)})' for k in caged_k) + ' -- each net ships open past the locked lanes')
    if by_all:
        log(f'  WALLED IN by the step, by other nets\' escapes with its own copper, as all of it stands at {rung[0]}/{rung[1]}/{rung[2]}: '
            + ', '.join(f'{k} ({nets_.get(k)})' for k in by_all))
    if sited:
        log(f'  WALLED IN by the step, no via site of its own within {_site_reach(rung):g} mm of its copper at '
            f'{rung[1]}/{rung[2]} (its first join one via): ' + ', '.join(f'{k} ({nets_.get(k)})' for k in sited))
    if pocket:
        log(f'  WALLED IN by the step, in a pocket of its layer at {rung[0]}/{rung[1]}/{rung[2]} with no via site and no '
            f'copper of its net that reaches on (its net\'s other pads there lifted): '
            + ', '.join(f'{k} ({nets_.get(k)})' for k in pocket))
    if by_field:
        log('  of those, walled in by the field before any lane (the fanout\'s copper): '
            + ', '.join(f'{k} ({nets_.get(k)})' for k in by_field))
    if no_way:
        log(f'  NO WAY left by the step, a supply pad that reaches no via site at {rung[0]}/{rung[1]}/{rung[2]} and no '
            f'via of its net (named, not counted): ' + ', '.join(f'{k} ({nets_.get(k)})' for k in no_way))
    if shut:
        log(f'  SHUT IN AS THE COPPER STANDS at {rung[0]}/{rung[1]}/{rung[2]}, a poured net\'s, its pour\'s steps\' to join (named, not '
            f'counted): ' + ', '.join(f'{k} ({nets_.get(k)})' for k in shut))
    return out


def _whole_nets(pcb, ids):
    """those of the nets IDS that no zone of PCB pours and whose pads its copper joins to one piece (a poured one's are its pour's to join, as KiCad fills it)"""
    from net_rescue import _net_component_info
    poured = {z.net_id for z in pcb.zones or () if z.net_id}
    with contextlib.redirect_stdout(io.StringIO()):
        return {i for i in ids if i and i not in poured and len(_net_component_info(pcb, i)[2]) == 1}


def _bare_board(routed, board, dst):
    """`routed` written to `dst` without the signal copper the step laid: every segment and via of a net no zone pours
    that the step's input `board` did not have -- compared by WHAT it is (a track's layer, ends and net, a via's place
    and net), not by its text: the step writes the copper it came with again, its fields in another order, and by its
    text a third of a field's escapes read as the step's own. A poured net's copper -- a plane ball's drop, a strap, a
    tie -- stays, and so does everything the board came with. The project and the rules beside it are copied too (a
    pour is filled at the project's rules)"""
    import shutil
    from kicad_parser import parse_kicad_pcb
    txt = open(routed, encoding='utf-8').read()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
        pcb0 = parse_kicad_pcb(board)
    poured = {z_.net_id for z_ in (pcb.zones or ()) if z_.net_id}
    sig_ids = {i for i in pcb.nets if i and i not in poured}
    sig_names = {pcb.nets[i].name for i in sig_ids if pcb.nets[i].name}
    r3 = lambda v: round(float(v), 3)  # noqa: E731

    def key(b, nets):
        m_ = re.search(r'\(net (\d+)\)', b)
        nm_ = nets[int(m_.group(1))].name if m_ and int(m_.group(1)) in nets else block_net_name(b)
        if b.lstrip('(').startswith('via'):
            at_ = re.search(r'\(at ([-\d.e]+) ([-\d.e]+)', b)
            return ('via', r3(at_.group(1)), r3(at_.group(2)), nm_) if at_ else b
        s_ = re.search(r'\(start ([-\d.e]+) ([-\d.e]+)', b)
        e_ = re.search(r'\(end ([-\d.e]+) ([-\d.e]+)', b)
        L_ = re.search(r'\(layer "?([^")\s]+)"?\)', b)
        if not (s_ and e_ and L_):
            return b
        a_, z_ = (r3(s_.group(1)), r3(s_.group(2))), (r3(e_.group(1)), r3(e_.group(2)))
        return ('segment', L_.group(1)) + min((a_, z_), (z_, a_)) + (nm_,)
    sig_ids0 = {i for i, n_ in pcb0.nets.items() if n_.name in sig_names}
    had = {key(b, pcb0.nets) for tok in ('segment', 'via')
           for b in net_blocks(open(board, encoding='utf-8').read(), tok, sig_ids0, sig_names)}
    # (each block the step laid taken out where it stands, in the file's order: at the first place its text is in the
    # file, where the scan first read it. Found again by its text, a scan of the file per block, it was 35 s of a
    # four-bus board's 66 s grade)
    gone = {}
    for tok in ('segment', 'via'):
        for at_, b in net_blocks_at(txt, tok, sig_ids, sig_names):
            if b not in gone and key(b, pcb.nets) not in had:
                gone[b] = at_
    out, i = [], 0
    spans = sorted((a, len(b)) for b, a in gone.items())
    for a, ln in spans:
        if a < i:
            continue
        out.append(txt[i:a].rstrip(' \t'))
        i = a + ln
        if i < len(txt) and txt[i] == '\n':
            i += 1
    out.append(txt[i:])
    with open(dst, 'w', encoding='utf-8') as f:
        f.write(''.join(out))
    for ext in ('.kicad_pro', '.kicad_dru'):
        s_ = os.path.splitext(routed)[0] + ext
        if os.path.isfile(s_):
            shutil.copyfile(s_, os.path.splitext(dst)[0] + ext)
    return len(gone)


def _pieces(path, kf):
    """(pcb, {net name: [(its pads 'REF.PAD', its islands' area)]}): each poured net's PIECES on the board at `path`,
    KiCad's own fill (refill_islands_ex) grouped by its copper (exact_clusters); None where it is not poured"""
    from kicad_parser import parse_kicad_pcb
    isl, st = kf.refill_islands_ex(path)
    if isl is None:
        return None, st
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    by_net = collections.defaultdict(list)
    for (nm, layer), polys in isl.items():
        by_net[nm] += [(layer, p_) for p_ in polys]
    area = lambda P: abs(sum(P[i][0] * P[(i + 1) % len(P)][1] - P[(i + 1) % len(P)][0] * P[i][1]   # noqa: E731
                             for i in range(len(P)))) / 2
    out, pcb.piece_fill = {}, {}            # (piece_fill: each piece's own islands, in the same order: {net name: [[(layer, polygon)]]})
    ids = {n_.name: i for i, n_ in pcb.nets.items() if n_.name}
    for nm, il in by_net.items():
        if nm not in ids:
            continue
        with contextlib.redirect_stdout(io.StringIO()):
            cl = kf.exact_clusters(pcb, ids[nm], il)
        out[nm] = [({f'{p_.component_ref}.{p_.pad_number}' for p_ in c.get('pads') or ()},
                    sum(area(il[k_][1]) for k_ in c.get('islands') or ())) for c in cl]
        pcb.piece_fill[nm] = [[il[k_] for k_ in c.get('islands') or ()] for c in cl]
    return pcb, out


def parted(now, areas, was):
    """which of a net's pieces of pour were parted from a larger one: {its number} of `now` [[(layer, polygon)]], `areas` [mm2] theirs, by the fill `was`
    [(layer, polygon)] before: two pieces that stand where one island stood. It asks nothing of who stands between them -- another rail's drops, or
    a track"""
    on = []
    for fill in now:
        on.append({k for L, poly in fill for k, (L0, poly0) in enumerate(was) if L0 == L
                   and sum(_in_poly_(q, poly0) for q in poly[::max(1, len(poly) // 24)]) * 2 > len(poly[::max(1, len(poly) // 24)])})
    return {i for i in range(len(now)) if any(on[i] & on[j] and (areas[j], -j) > (areas[i], -i) for j in range(len(now)))}


def _in_poly_(p, poly):
    inside = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < x0 + (p[1] - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


def supply_islands(pcb):
    """THE SUPPLY ISLANDS a run of another net's must not cut: [(layer, net id, outline, its box)] -- each pour on an
    INNER layer that is not its layer's background (the layer's lowest priority), of a net with a ball of a ball array
    inside it AND a pad off every array's pads inside it (a decoupling capacitor beside the array, a ferrite bead's
    feed): a rail poured as islands at its loads on a split power layer. Its loads beside the array reach its balls
    through the island alone, and the ends' runs on its layer across it -- an escape here, a lane's run there -- had
    cut a rail's island off its capacitors and feed, which no via of theirs then reached, and the net shipped open.
    The human leaves such a layer to the pours there. ITS LAYER'S BACKGROUND IS NONE: an outline is asked here
    (group_ends.island_runs), and a background's is the whole layer. The cuts of every pour, a background's too, are
    counted by its fill (pours.cut_pours)"""
    import pours
    cu = list(pcb.board_info.copper_layers or ())
    inner = set(cu[1:-1])
    arrays = [f for f in pcb.footprints.values() if is_array(f)]
    boxes = [(min(p.global_x for p in f.pads), min(p.global_y for p in f.pads),
              max(p.global_x for p in f.pads), max(p.global_y for p in f.pads)) for f in arrays if f.pads]
    in_arrays = {id(p) for f in arrays for p in f.pads}
    by_layer = collections.defaultdict(list)
    named = {id(z) for zs in pours.pours_of(pcb).values() for z in zs}
    for z in pcb.zones or ():
        if id(z) in named and z.layer in inner:
            by_layer[z.layer].append(z)
    out = []
    for L, zs in by_layer.items():
        for z in zs:
            if pours.kind_of(pcb, z) != 'island' or z.net_id not in pcb.nets:
                continue
            poly = [tuple(q[:2]) for q in z.polygon]
            pads = [p for p in pcb.nets[z.net_id].pads if _in_poly_((p.global_x, p.global_y), poly)]
            if not any(id(p) in in_arrays for p in pads):
                continue
            if not any(id(p) not in in_arrays and not any(b[0] <= p.global_x <= b[2] and b[1] <= p.global_y <= b[3]
                                                          for b in boxes) for p in pads):
                continue
            xs, ys = [q[0] for q in poly], [q[1] for q in poly]
            out.append((L, z.net_id, poly, (min(xs), min(ys), max(xs), max(ys))))
    return out


def supply_cuts(routed, board, log=print, work=None):
    """THE LOADS OF A SUPPLY ISLAND THE STEP CUT OFF IT (supply_islands, read on the step's input `board`): each island
    poured for real on the board `routed` (kicad_exact_fill) and on it without the signal copper the step laid
    (_bare_board) -- its piece holding the most of its array balls, and each of its loads beside the arrays (a
    decoupling capacitor, a feed) that piece reaches no longer within a via's reach (the pad's half diagonal, a via and
    the copper clearance) where the bare board's did. Such a load's net ships open: no later step finds a via of it a
    place on its pour, and none of the step's other grades asks it (its net is poured, its pad no ball).
    `work`: the directory its board is written in (else ROUTED's). {cut: ['REF.PAD (net)'], islands: [[layer, net name]], secs}; with no KiCad, {skipped: why}"""
    import kicad_exact_fill as kf
    import rules as _rules
    from kicad_parser import parse_kicad_pcb
    t0 = time.time()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb0 = parse_kicad_pcb(board)
    isl = supply_islands(pcb0)
    if not isl:
        return dict(cut=[], islands=[], secs=round(time.time() - t0, 1))
    r = _rules.active()
    arrays = {ref for ref, f in pcb0.footprints.items() if is_array(f)}

    def reach(path, where=None, to=None, asked=None):
        """{(layer, net name): {'REF.PAD' of its loads its balls' piece reaches}} on the board at `path`, None without
        KiCad. `asked`: keyed the same, the loads asked for alone (None: all). With `where` {}: for each load it does not reach, (layer, net name) -> 'REF.PAD' -> the box (x0, y0, x1,
        y1) of the piece the load is on -- its pads, copper and fill -- grown by its distance to the balls' piece and a
        via with its clearance: where a tie joins the two (_cut_ties). With `to` {}: and, keyed the same, the balls'
        piece's fill inside that box [[layer, polygon]] -- what a tie of the load has to reach (field_ties.way)"""
        fill, st = kf.refill_islands_ex(path)
        if fill is None:
            return None
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        out = {}
        for L, nid0, poly, _box in isl:
            nm = pcb0.nets[nid0].name
            nid = next((i for i, n_ in pcb.nets.items() if n_.name == nm), None)
            if nid is None or asked is not None and not asked.get((L, nm)):
                continue
            il, cl_all, main, mpolys = _balls_piece(pcb, nid, nm, fill, arrays)
            if main is None:
                out[(L, nm)] = set()
                continue
            polys = [P for L_, P in mpolys if L_ == L]
            # (a load in the balls' piece's own cluster -- its copper and fill joined to them -- is reached, however
            # far its pad stands from the piece: a tie's track and via into the piece join it)
            joined_ = {(q.component_ref, q.pad_number) for q in main.get('pads') or ()}
            fixed = None
            got = set()
            for p in pcb.nets[nid].pads:
                if p.component_ref in arrays or not _in_poly_((p.global_x, p.global_y), poly) \
                        or asked is not None and f'{p.component_ref}.{p.pad_number}' not in asked[(L, nm)]:
                    continue
                if (p.component_ref, p.pad_number) in joined_:
                    got.add(f'{p.component_ref}.{p.pad_number}')
                    continue
                R = math.hypot(p.size_x, p.size_y) / 2 + r.via_size + r.clearance
                c = (p.global_x, p.global_y)
                near = False
                for P in polys:
                    P = [tuple(q[:2]) for q in P]
                    if _in_poly_(c, P) or any(math.hypot(*_seg_pt(c, a, b_)) <= R for a, b_ in zip(P, P[1:] + P[:1])):
                        near = True
                        break
                # (...or a WAY to it: a track of the step's sizes from the pad, a via where one fits, into the piece's
                # fill on any layer -- the way the chain's own tap finds. Read by the fill's reach alone, a supply's
                # capacitors a millimetre past the piece read cut, and the chain joined every one)
                if not near:
                    if fixed is None:
                        import way_out
                        from kicad_parser import is_immutable_copper
                        fixed, sizes = _fixed_nets(pcb, path, ()), (r.track, r.via_size, r.clearance)
                        room = way_out.Room(_CageCrop(pcb, lambda o: o.net_id in fixed or is_immutable_copper(o) or _peer(o)), sizes, CAGE_STEP, CAGE_VIEW, square=True)         # noqa: B023
                    # (looked for point by point first, as the cage question's: way_out)
                    near = room.into(p, mpolys, *_fill_view(p, mpolys)) or _pour_reach(pcb, p, fixed, sizes, mpolys)
                if near:
                    got.add(f'{p.component_ref}.{p.pad_number}')
                elif where is not None:
                    box = _cut_box(p, cl_all, il, polys, r)
                    where.setdefault((L, nm), {})[f'{p.component_ref}.{p.pad_number}'] = box
                    if to is not None:
                        to.setdefault((L, nm), {})[f'{p.component_ref}.{p.pad_number}'] = \
                            [[L_, c_] for L_, c_ in ((L_, _clip_box(P, box, r.grid)) for L_, P in mpolys) if c_]
            out[(L, nm)] = got
        return out
    where_, to_ = {}, {}
    after = reach(routed, where_, to_)
    if after is None:
        return dict(skipped='no KiCad to pour with', secs=round(time.time() - t0, 1))
    # (what the board without the lanes is asked for is who of those not reached was: with all of them reached, nobody has been cut off)
    before = {}
    if where_:
        bare_dir = work or os.path.dirname(os.path.abspath(routed))
        bare = os.path.join(bare_dir, 'supply_cuts.bare.kicad_pcb')
        _bare_board(routed, board, bare)
        before = reach(bare, asked=where_) or {}
    cut, islands, at, to = [], [], {}, {}
    for (L, nm), got0 in sorted(before.items()):
        lost = sorted(got0 - after.get((L, nm), set()))
        if lost:
            cut += [f'{k} ({nm})' for k in lost]
            islands.append([L, nm])
            at.update({f'{k} ({nm})': where_[(L, nm)][k] for k in lost if k in where_.get((L, nm), {})})
            to.update({f'{k} ({nm})': to_[(L, nm)][k] for k in lost if k in to_.get((L, nm), {})})
    if cut:
        log(f'  SUPPLY LOADS CUT OFF THEIR ISLAND by the step\'s runs: {", ".join(cut)} -- on '
            + ', '.join(f'{nm.split("/")[-1]} {L}' for L, nm in islands))
    return dict(cut=cut, islands=islands, at=at, to=to, secs=round(time.time() - t0, 1))


def _balls_piece(pcb, nid, nm, fill, arrays):
    """A SUPPLY NET'S FILL AND ITS BALLS' PIECE on `pcb` (`fill`: every pour as KiCad fills it, kicad_exact_fill;
    `arrays`: the ball arrays' references): (the net's fill [(layer, polygon)], every cluster of its fill and copper
    (exact_clusters), the cluster holding the most of its array balls, that cluster's fill [(layer, polygon)]) --
    the last two None where none of its clusters holds fill. The one reading of "its island's balls' piece", the
    grade's (supply_cuts) and a remedy's (supply_way)"""
    import kicad_exact_fill as kf
    il = [(L_, P) for (n_, L_), ps in fill.items() if n_ == nm for P in ps]
    with contextlib.redirect_stdout(io.StringIO()):
        cl_all = kf.exact_clusters(pcb, nid, il) if il else []
    cl = [c for c in cl_all if c.get('islands')]
    if not cl:
        return il, cl_all, None, None
    main = max(cl, key=lambda c: (sum(1 for p in c.get('pads') or () if p.component_ref in arrays),
                                  len(c.get('islands') or ())))
    return il, cl_all, main, [(il[k][0], il[k][1]) for k in main.get('islands') or ()]


def supply_way(path, board, key):
    """THE WAY THE GRADE COUNTS ON for the supply load `key` ('REF.PAD') on the board at `path` (`board`: the board
    the step came in with, whose islands are read as supply_cuts reads them): from its pad into its island's balls'
    piece, by _pour_reach's own rooms and via places -- field_ties.on_way's `way`, with `net` the pad's net id on
    that board -- or None where the grade finds none (or there is no KiCad to pour with)"""
    import kicad_exact_fill as kf
    import rules as _rules
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb0, pcb = parse_kicad_pcb(board), parse_kicad_pcb(path)
    ref, num = key.rsplit('.', 1)
    pad = next((p for p in pcb.footprints[ref].pads if p.pad_number == num), None) if ref in pcb.footprints else None
    fill, _st = kf.refill_islands_ex(path)
    if pad is None or fill is None or pad.net_id not in pcb.nets:
        return None
    nm = pcb.nets[pad.net_id].name
    arrays = {r_ for r_, f in pcb0.footprints.items() if is_array(f)}
    r = _rules.active()
    for _L, nid0, poly, _box in supply_islands(pcb0):
        if pcb0.nets[nid0].name != nm or not _in_poly_((pad.global_x, pad.global_y), poly):
            continue
        _il, _all, main, mpolys = _balls_piece(pcb, pad.net_id, nm, fill, arrays)
        if main is None:
            continue
        w = _pour_reach(pcb, pad, _fixed_nets(pcb, path, ()), (r.track, r.via_size, r.clearance), mpolys, way=True)
        if w:
            return dict(w, net=pad.net_id)
    return None


def _clip_box(poly, box, grow=0.0):
    """the fill polygon `poly` cut to the box (x0, y0, x1, y1) grown by `grow`, as a polygon read the way a fill is --
    a point is in it where a line from it crosses its ring an odd number of times (_in_poly_) -- or [] where none of
    it lies there. Each side of the box in turn keeps the ring's points on its inner side and the points its edges
    cross the side at; a ring so cut may run along the box's sides and back, which that reading counts as no area"""
    x0, y0, x1, y1 = box[0] - grow, box[1] - grow, box[2] + grow, box[3] + grow
    pts = [(float(q[0]), float(q[1])) for q in poly]
    for axis, lim, keep_low in ((0, x0, False), (0, x1, True), (1, y0, False), (1, y1, True)):
        inside = (lambda q: q[axis] <= lim) if keep_low else (lambda q: q[axis] >= lim)
        out = []
        for a, b in zip(pts, pts[1:] + pts[:1]):
            if inside(a):
                out.append(a)
            if inside(a) != inside(b):
                t = (lim - a[axis]) / (b[axis] - a[axis])
                out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        pts = out
        if len(pts) < 3:
            return []
    return [[round(x, 6), round(y, 6)] for x, y in pts]


def _cut_box(pad, clusters, il, main, r):
    """the box (x0, y0, x1, y1) a tie of the load `pad` to its island's balls' piece stands in (supply_cuts): the
    piece of its net it is on (of `clusters`, exact_clusters' over the fill `il` [(layer, polygon)]) -- its pads, the
    points of its copper and its fill -- grown by that piece's distance to the balls' piece (`main`, its polygons on
    the island's layer), a via with its clearance and a step of the tie pass's grid (`r` the rules: a tie's end lands
    on that grid, and one 7 um past a box drawn to the via's edge was thrown out).
    EACH FILL IS READ BY ITS RING, never as an area: KiCad writes a fill with holes -- every other net's via through
    it leaves one -- as ONE ring that runs in to each hole and back along the same line, which is no valid polygon.
    Read as areas with the invalid ones left out, the balls' piece -- the island's largest, holed by every via under
    its array -- was left out every time: the distance to nothing came out none, the box was the load's own pad and a
    via's width round it, the pad's tie to its ball's via 0.9 mm off ended a quarter of a millimetre past it and was
    thrown out at every rung, and the whole group was routed again a rung down"""
    from shapely.geometry import LineString, MultiPoint
    from shapely.ops import unary_union
    me = next((c for c in clusters if any(q is pad or (q.component_ref, q.pad_number) ==
                                          (pad.component_ref, pad.pad_number) for q in c.get('pads') or ())), None)
    ring = lambda P: LineString([tuple(q[:2]) for q in P] + [tuple(P[0][:2])])      # noqa: E731
    pts = [(pad.global_x, pad.global_y)]
    shapes = []
    if me is not None:
        pts += [(q.global_x, q.global_y) for q in me.get('pads') or ()] + [tuple(t[:2]) for t in me.get('points') or ()]
        shapes = [ring(il[k][1]) for k in me.get('islands') or () if len(il[k][1]) > 2]
    geo = unary_union([MultiPoint(pts)] + shapes)
    mains = [[tuple(q[:2]) for q in P] for P in main if len(P) > 2]
    # (a point of the load's piece over the balls' piece -- its copper on another layer -- is no distance from it)
    d = 0.0 if any(_in_poly_(q, P) for P in mains for q in pts) else \
        min((geo.distance(ring(P)) for P in mains), default=0.0)
    g = d + r.via_size + r.clearance + 2 * r.grid
    x0, y0, x1, y1 = geo.bounds
    return [round(x0 - g, 3), round(y0 - g, 3), round(x1 + g, 3), round(y1 + g, 3)]


def _fill_view(pad, polys):
    """(the box _pour_reach reads for `pad` and the fill `polys` [(layer, polygon)], its raster's cell)"""
    its = [(pad.global_x, pad.global_y)] + [q for _L, P in polys for q in P]
    view = (min(q[0] for q in its) - CAGE_VIEW, min(q[1] for q in its) - CAGE_VIEW, max(q[0] for q in its) + CAGE_VIEW, max(q[1] for q in its) + CAGE_VIEW)
    return view, max(CAGE_STEP, max(view[2] - view[0], view[3] - view[1]) / CAGE_FAR_CELLS)


def _pour_reach(pcb, pad, fixed, rung, polys, way=False):
    """whether a track of `rung` (track, via, clearance) gets from `pad` into any of the fill `polys` [(layer,
    polygon)] -- _far_field's raster (each layer's room labelled, the layers joined where a via of `rung` fits on the
    route step's tap grid) over the box of the pad and the polygons grown by a view, `fixed`'s copper the walls, the
    target every cell inside a polygon on its layer. With `way`: THE WAY ITSELF, as field_ties.on_way reads one --
    the cells it takes through each room, the via places between the rooms (the fewest, each the nearest the pad) --
    or None where there is none: what a remedy measures a step's copper against (_tie_gate)"""
    import numpy as np
    from scipy import ndimage
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from PIL import Image, ImageDraw
    from kicad_parser import is_immutable_copper
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, via, clearance = rung
    view, step = _fill_view(pad, polys)
    walls = _walls(pcb, fixed, pad.net_id, is_immutable_copper)
    layers = list(pcb.board_info.copper_layers)
    # (A WAY THE ROUTE STEP'S GRID TAKES: a cell's room a track and two cells more, a via's site a cell more -- a gap
    # read open to the hundredth of a millimetre was a capacitor's one way to its island, and the route step's own tap
    # on its grid found it closed, at every rung, and the net shipped open)
    labs, via_ok, nlab, items = [], None, 0, field_items(walls)
    for L in layers:
        s, _o, D = slack_field(walls, pad.net_id, L, view, clearance, None, step, upto=max(track, via) / 2.0 + step, items=items)
        lab, n = ndimage.label(s >= track + 2 * step)
        labs.append(np.where(lab > 0, lab + nlab, 0))
        nlab += n
        via_ok = (D >= via / 2.0 + step) if via_ok is None else via_ok & (D >= via / 2.0 + step)
    H, W = via_ok.shape
    via_ok &= _tap_cells(view, W, H, step)
    # (the rooms joined where a via fits: at each place every layer's room with the first there, all places at once)
    yy, xx = np.nonzero(via_ok)
    at = np.array([lb[yy, xx] for lb in labs])
    on = at > 0
    first = np.broadcast_to(np.take_along_axis(at, on.argmax(0)[None], 0), at.shape)
    whole = connected_components(coo_matrix((np.ones(int(on.sum()), dtype=bool), (first[on], at[on])), shape=(nlab + 1, nlab + 1)), directed=False)[1]
    tgt = set()
    for L, P in polys:
        if L not in layers:
            continue
        im = Image.new('1', (W, H), 0)
        ImageDraw.Draw(im).polygon([((q[0] - view[0]) / step - 0.5, (q[1] - view[1]) / step - 0.5) for q in P], fill=1)
        tgt |= {int(whole[v]) for v in np.unique(labs[layers.index(L)][np.array(im, dtype=bool)]) if v}
    sy = min(H - 1, max(0, int((pad.global_y - view[1]) / step)))
    sx = min(W - 1, max(0, int((pad.global_x - view[0]) / step)))
    start = {int(whole[labs[i][sy, sx]]) for i, L in enumerate(layers) if labs[i][sy, sx]
             and (L in pad.layers or '*.Cu' in pad.layers)}
    if not way:
        return bool(start & tgt)
    if not (start & tgt):
        return None
    # ---- the way: the rooms as they are labelled (not their unions), joined by the via places
    room_of = {int(v): i for i in range(len(layers)) for v in np.unique(labs[i]) if v}
    join = collections.defaultdict(dict)        # room -> room -> the via place (x, y cell) nearest the pad
    if len(yy):
        for row, y_, x_ in zip(np.stack([lb[yy, xx] for lb in labs], axis=1).tolist(), yy.tolist(), xx.tolist()):
            row = [v for v in row if v]
            d_ = (x_ - sx) ** 2 + (y_ - sy) ** 2
            for a in row:
                for b in row:
                    if a != b and (b not in join[a] or d_ < join[a][b][2]):
                        join[a][b] = (x_, y_, d_)
    ends = set()
    for L, P in polys:
        if L in layers:
            im = Image.new('1', (W, H), 0)
            ImageDraw.Draw(im).polygon([((q[0] - view[0]) / step - 0.5, (q[1] - view[1]) / step - 0.5) for q in P],
                                       fill=1)
            ends |= {int(v) for v in np.unique(labs[layers.index(L)][np.array(im, dtype=bool)]) if v}
    first = [int(labs[i][sy, sx]) for i, L in enumerate(layers) if labs[i][sy, sx]
             and (L in pad.layers or '*.Cu' in pad.layers)]
    prev, todo, hit = {v: None for v in first}, collections.deque(first), None
    while todo:
        u = todo.popleft()
        if u in ends:
            hit = u
            break
        for v in join.get(u, ()):
            if v not in prev:
                prev[v] = u
                todo.append(v)
    if hit is None:
        return None
    chain = []
    while hit is not None:
        chain.append(hit)
        hit = prev[hit]
    chain.reverse()

    def run(room, a, b):
        """the cells of `room` from cell a to cell b (x, y), by the fewest steps, as points"""
        m = labs[room_of[room]] == room
        par, dq = {a: None}, collections.deque([a])
        while dq:
            c = dq.popleft()
            if c == b:
                break
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n_ = (c[0] + dx, c[1] + dy)
                if 0 <= n_[0] < W and 0 <= n_[1] < H and n_ not in par and m[n_[1], n_[0]]:
                    par[n_] = c
                    dq.append(n_)
        out, c = [], b if b in par else None
        while c is not None:
            out.append((view[0] + (c[0] + 0.5) * step, view[1] + (c[1] + 0.5) * step))
            c = par[c]
        return out[::-1]
    runs, places, at = [], [], (sx, sy)
    for a, b in zip(chain, chain[1:]):
        x_, y_, _d = join[a][b]
        runs.append((layers[room_of[a]], run(a, at, (x_, y_))))
        places.append((view[0] + (x_ + 0.5) * step, view[1] + (y_ + 0.5) * step))
        at = (x_, y_)
    return dict(runs=runs, places=places, half=track / 2.0, via=via, clearance=clearance, slack=2 * step)


def _seg_pt(p, a, b):
    """(dx, dy) from point `p` to its nearest point on segment a-b"""
    ax, ay, dx, dy = a[0], a[1], b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return p[0] - ax - t * dx, p[1] - ay - t * dy


def served_by_pour(pieces, ask):
    """of the pads `ask` ('REF.PAD'), which a net's pour joins to the rest of the net: `pieces` [(its pads, its islands' area)] (_pieces). A pad on the net's main piece -- the
    largest --, or on one another pad stands on that is not asked: the later steps join a piece by any pad of it that has a way out. A SCRAP with nothing on it but the pads asked,
    each of which no track leaves, is joined to nothing: a ball's drop between two lanes on the pour's layer stood on 0.8 mm2 of the ground, read as joined to it, and shipped open"""
    main = max(range(len(pieces)), key=lambda i: (pieces[i][1], len(pieces[i][0]), -i), default=None)
    return {k for i, (pads, area) in enumerate(pieces) if area > 0 and (i == main or pads - set(ask)) for k in pads & set(ask)}


def plane_balls_grade(routed, refs, log=print, board=None, ask=()):
    """the PLANE BALLS of the step's arrays `refs` on the board `routed`, POURED FOR REAL: its zones filled by KiCad's
    own filler (kicad_exact_fill.refill_islands_ex), each ball on a net with a pour read as joined to an island of it
    (exact_clusters: the fill's own geometry, no model of it) or not -- a ball fanned out as a signal and left a stub,
    a drop whose via stands in a part of a split layer its net does not pour, a pour a bus's run cut the ball off
    from. And each such net's islands, a pour cut to pieces by runs across it. "No ball walled in" is not "connected":
    a board with none walled had a quarter of its plane balls on no pour.
    ...and, with the step's input `board`, CUT OFF by the step: joined to a piece that stands where a larger one of its net did on that board (parted),
    or the same board poured again without the signal copper
    the step laid (_bare_board), each net's piece there split by that copper into pieces here -- a ball in any but
    the largest of them (its pour's area, then its pads) was joined to the rest of its net before the step and is not
    after. Joined to SOME island is not joined to its net: on a two-layer board a memory bus's runs across its array
    left 19 of its ground's 20 pieces cut off, every ball read joined. A pour already in pieces before the step is
    pieces after it too, which the chain joins: only a piece the step split counts.
    ...and of the pads `ask` ('REF.PAD', any part's: a row part's pin too, which the plane balls leave out), those the
    same fill joins to the REST of their net (served_by_pour): `on_pour`.
    {balls, joined, off: ['REF.PAD (net)'], cut: ['REF.PAD (net)'], islands: {net: count}, on_pour: ['REF.PAD'], secs};
    with no KiCad to pour with, {skipped: why}"""
    import kicad_exact_fill as kf
    t0 = time.time()
    pcb, pieces = _pieces(routed, kf)
    if pcb is None:
        log(f'  plane balls: not poured ({pieces.reason}{": " + pieces.detail if pieces.detail else ""}) -- not checked')
        return dict(skipped=pieces.reason)
    # (the ball arrays among them: a row part's pins on a plane's net are the chain's later steps' to tap)
    import escape_moves as em
    refs = [r for r in refs if r in pcb.footprints and not em.row_part(pcb.footprints[r])]
    before = None
    if board:
        d_ = tempfile.mkdtemp(prefix='bare_')
        try:
            bare_ = os.path.join(d_, 'bare.kicad_pcb')
            n_gone = _bare_board(routed, board, bare_)
            if n_gone:
                _pcb0, before = _pieces(bare_, kf)
                if _pcb0 is None:
                    log(f'  plane balls: the board without the step\'s copper not poured ({before.reason}) -- the '
                        f'pieces it cut not checked')
                    before = None
        finally:
            import shutil
            shutil.rmtree(d_, ignore_errors=True)
    n, off, cut, islands = 0, [], [], {}
    for nid, net in sorted(pcb.nets.items(), key=lambda kv: kv[1].name or ''):
        balls = [p_ for r in refs if r in pcb.footprints for p_ in pcb.footprints[r].pads if p_.net_id == nid]
        if not net.name or net.name not in pieces or not balls:
            continue
        cl = pieces[net.name]
        # (a piece with no island is a ball on no pour; one with islands, joined to some)
        joined = {k_ for ps_, a_ in cl if a_ > 0 for k_ in ps_}
        n += len(balls)
        keys_ = [f'{p_.component_ref}.{p_.pad_number}' for p_ in balls]
        off += [f'{k_} ({net.name})' for k_ in keys_ if k_ not in joined]
        if before is not None and net.name in before:
            # (each piece before the step: the pieces here its pads fall in, the largest kept, the rest cut off)
            for ps0_, _a0 in before[net.name]:
                parts_ = [(a_, len(ps_ & ps0_), i_) for i_, (ps_, a_) in enumerate(cl) if ps_ & ps0_]
                if len(parts_) < 2:
                    continue
                keep_ = max(parts_)[2]
                cut += [f'{k_} ({net.name})' for k_ in keys_ if k_ in ps0_ and k_ in joined
                        and k_ not in cl[keep_][0]]
        islands[net.name] = len(cl)
    # (...and those whose own drop stands on a scrap of a pour that was whole as the board came, whoever's copper parted it: the vias of other
    # rails stand on the board without the step's runs too, and a ball in a bay of theirs was counted as joined)
    was_ = kf.refill_islands_ex(board)[0] if board else None
    for nm_, cl in pieces.items() if was_ is not None else ():
        fill0 = [(L_, p_) for (n_, L_), ps_ in was_.items() if n_ == nm_ for p_ in ps_]
        gone_ = parted(pcb.piece_fill[nm_], [a_ for _ps, a_ in cl], fill0)
        cut += [f'{p_.component_ref}.{p_.pad_number} ({nm_})' for i_ in gone_ for r in refs if r in pcb.footprints for p_ in pcb.footprints[r].pads
                if f'{p_.component_ref}.{p_.pad_number}' in cl[i_][0]]
    cut = sorted(set(cut))
    out = dict(balls=n, joined=n - len(off) - len(cut), off=sorted(off), cut=cut, islands=islands,
               on_pour=sorted(k_ for cl_ in pieces.values() for k_ in served_by_pour(cl_, set(ask))), secs=round(time.time() - t0, 1))
    log(f'  plane balls, poured for real: {n - len(off) - len(cut)} of {n} joined to their net\'s pour'
        + (f' -- ON NO POUR: {", ".join(sorted(off)[:12])}{" ..." if len(off) > 12 else ""}' if off else '')
        + (f' -- CUT OFF by the step\'s copper: {", ".join(cut[:12])}{" ..." if len(cut) > 12 else ""}' if cut else '')
        + f' ({out["secs"]} s)')
    return out


def open_on(pcb, buses):
    """the nets of `buses` [(source, [destination parts], [its nets, full names])] whose pads on their own bus's parts
    are not one piece of copper on `pcb` (field_ties.one_piece: check_connected's test, zones credited; a net's pads
    elsewhere -- a termination's, a test point's -- are the chain's later steps' to join, and copper of the net all the
    same), and those the board has no net of: full names, sorted"""
    import field_ties
    by_name = {n.name: (i, n) for i, n in pcb.nets.items() if n.name}
    segs, vias, zones = (collections.defaultdict(list) for _ in range(3))
    for s_ in pcb.segments:
        segs[s_.net_id].append(s_)
    for v_ in pcb.vias:
        vias[v_.net_id].append(v_)
    for z_ in pcb.zones or ():
        zones[z_.net_id].append(z_)
    open_ = set()
    for s, ds, ns in buses:
        parts = {s} | set(ds)
        for n in ns:
            if n not in by_name:
                open_.add(n)
                continue
            nid, net = by_name[n]
            pads = [p for p in net.pads if p.component_ref in parts]
            if len(pads) < 2:
                continue                                    # (nothing of the bus's to join)
            if not field_ties.one_piece(pcb, nid, pads, segs[nid], vias[nid], zones[nid]):
                open_.add(n)
    return sorted(open_)


def board_grade(board, routed, buses, work, log=print, tag='board', field=None, router=()):
    """A bus step's output `routed` graded against the board it came in with, `board`, for the three things a step
    answers for on the BOARD -- `buses` [(source, [destination parts], [its nets, full names])]: every bus net's pads on
    its own bus's parts one piece of copper there (open_on: `open`, full names), no DRC violation the step made
    (check_drc at the project's floor, margin 0.1: the bus nets' own and the board's past those it came with -- `drc`),
    no ball of the buses' arrays walled in (walled_grade -- `walled`), and every plane ball of theirs joined to a pour
    of its net (plane_balls_grade -- `plane_balls`, where KiCad is there to pour). A step's own grade reads its own board
    alone; buses routed together (negotiated_buses' merge, the bus boards check) are graded here on the board they hand
    on. `field`: the board the buses' lanes were laid on (the group's field), on which the walled grade names the ones
    the field walled in already (walled_grade's `by_field`). `router` [(an array, [the router bus's part], [its nets])] (router_buses, _router_step): the ROUTER BUSES' nets
    graded with them -- each open on its two parts (`router.open`), its violations among the step's (`drc.n`, and
    `router.drc` its own), and the balls of theirs walled in, which the walls' grade asks as it asks every ball on no
    bus net (`router.walled`, of `walled`). {open, nets, drc: {bus, board, input, n}, walled, router: {open, nets, drc,
    walled}, ok}; its files in `work`, prefixed `tag`"""
    import awx_settings
    import whole_route as wr
    from coherent_nets import net_keys, net_patterns
    from kicad_parser import parse_kicad_pcb
    os.makedirs(work, exist_ok=True)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
    keys = net_keys(pcb)
    # (a net by its full name or the whole route's -- a step's summary names them so: by_key)
    by_name = {n.name: (i, n) for i, n in pcb.nets.items() if n.name}
    by_name.update({keys.get(n.name, n.name): (i, n) for i, n in pcb.nets.items() if n.name})
    full = lambda n: by_name[n][1].name if n in by_name else n  # noqa: E731
    buses = [(s, list(ds), [full(n) for n in ns]) for s, ds, ns in buses]
    router = [(s, list(ds), [full(n) for n in ns]) for s, ds, ns in router]
    names = sorted({n for _s, _d, ns in buses for n in ns})
    r_all = {n for _s, _d, ns in router for n in ns}       # (a bus's leftover the router takes is of these too)
    rnames = sorted(r_all - set(names))
    refs = sorted({r for s, ds, _n in buses for r in [s] + list(ds)})
    open_ = open_on(pcb, buses)
    r_open = open_on(pcb, router) if router else []
    pats = net_patterns(names + rnames, keys)

    def drc(path, *asks):
        files = [(os.path.join(work, f'{tag}_drc_{sub}.json'), os.path.join(work, f'{tag}_drc_{sub}.log'), more) for sub, more in asks]
        env = awx_settings.environ()
        ask = beside(lambda: wr.checks(path, files, env, came=path == board))
        return lambda: [n for n, _rows in ask()]
    # (the checks AT ONCE, each a process of its own that reads its board and writes its own files: one after
    # another they were 3.7 s of a four-bus board's 12.5 s grade)
    bus_events.doing('grading the board')
    if routed != board:
        escape_stamp(routed)
    ask_out = drc(routed, ('board', ()), ('bus', ('--nets', *pats)), *([('router', ('--nets', *net_patterns(rnames, keys)))] if rnames else ()))
    ask_in = drc(board, ('input', ()))
    # (...and THE GRADE'S OWN WORK BESIDE THEM: the walls, the plane balls and the supply cuts read nothing of the
    # checks' counts, which are taken where the verdict needs them, below -- waited for first, each grade stood three
    # seconds idle before it began, and longer where a group's ties ran the route step's plan beside it)
    bus_events.doing('grading the board: which balls are walled in')
    walled = walled_grade(board, routed, refs, names, log, field=field, stands=True)
    bus_events.doing('grading the board: the balls on a pour')
    plane_balls = plane_balls_grade(routed, refs, log, board=board, ask=walled.get('walled') or ())
    # (a ball JOINED BY A POUR TO THE REST OF ITS NET is served: it needs no way out, and is not walled in -- the walls'
    # grade asks for a track from the ball out of its window, and named a plane ball whose drop stood among a bus's
    # lanes, on its pour all the while. Joined as the fill reads it, each pad asked: a row part's pin, which the plane
    # balls leave out, was excused by its net's having a pour at all -- a connector's ground pins on the outer layer,
    # the ground poured inside, shipped open. A scrap of the pour is no join: served_by_pour)
    if walled.get('walled') and plane_balls.get('on_pour') is not None:
        on_p = set(plane_balls['on_pour'])
        on_pour = [k_ for k_ in walled['walled'] if k_ in on_p]
        if on_pour:
            walled = dict(walled, walled=[k_ for k_ in walled['walled'] if k_ not in on_pour], on_pour=on_pour)
            log(f'  not walled in, joined to the rest of their net by its pour: {", ".join(on_pour)}')
    # (...and every plane ball of the arrays on a pour of its net, poured for real: a run on a plane's layer is the
    # step's to lay only where it cuts no ball off its pour -- measured where KiCad is there to pour, part of the
    # verdict there)
    off_ = plane_balls.get('off') or []
    # (...and A PLANE BALL THE STEP'S RUNS CUT OFF ITS POUR, plane_balls_grade's `cut`, WITH NO WAY BACK: walled, as
    # its remedies read it (walls_made's `pour`, route_lanes.lift_walls) -- its piece reached from the main pour by no
    # track of the finest rung on any layer (pour_cut_walled); one the route step can join, on another layer if need
    # be, is not. Told and not counted, twelve ground balls a ring of lanes cut off the pour of a two-layer board
    # shipped, and the route step found no way to join them)
    bus_events.doing('grading the board: the balls cut off their pour')
    pcut_ = sorted(set(pour_cut_walled(routed, [k_.split(' ', 1)[0] for k_ in plane_balls.get('cut') or ()], names,
                                       refs))
                   - set(walled['walled']))
    if pcut_:
        walled = dict(walled, walled=list(walled['walled']) + pcut_, pour_cut=pcut_)
    # (...and THE LOADS OF A SUPPLY ISLAND the step cut off it, supply_cuts: walled from their net as a ball walled in
    # is -- counted with them, so the bus is not clean)
    bus_events.doing('grading the board: the supplies its lanes may have cut')
    sup = supply_cuts(routed, board, log, work=work)
    if sup.get('cut'):
        walled = dict(walled, walled=list(walled['walled']) + [k_.split(' ', 1)[0] for k_ in sup['cut']],
                      supply_cut=sup['cut'], supply_cut_at=sup.get('at') or {}, supply_cut_to=sup.get('to') or {})
    (d_out, d_bus, *more), (d_in,) = ask_out(), ask_in()
    d_router = more[0] if more else None
    # (the violations the step made: the board's past those it came with, of which the bus nets' own are a part -- the
    # larger of the two, never their sum, which counted a bus net's new violation twice)
    n_drc = None if None in (d_bus, d_out, d_in) else max(d_bus, d_out - d_in, 0)
    ok = not open_ and not r_open and n_drc == 0 and not walled['walled'] and not off_
    # (a ball of a router bus's net walled in: of the walls' grade, named for the router buses as well)
    net_at = {f'{r}.{p_.pad_number}': p_.net_name for r in refs if r in pcb.footprints for p_ in pcb.footprints[r].pads}
    r_walled = [k_ for k_ in walled['walled'] if net_at.get(k_) in set(rnames)]
    log(f'  on the board: {len(open_)} bus net(s) open of {len(names)}'
        + (f' ({", ".join(keys.get(n, n) for n in open_[:8])})' if open_ else '')
        + (f', {len(r_open)} router bus net(s) open of {len(r_all)}'
           + (f' ({", ".join(keys.get(n, n) for n in r_open[:8])})' if r_open else '') if router else '')
        + f', drc {n_drc} (bus {d_bus}, board {d_out} vs {d_in} in'
        + (f', router nets {d_router}' if router else '') + f'), walled {len(walled["walled"])}'
        + (f' ({len(r_walled)} on a router net)' if r_walled else '')
        + (f', {len(off_)} plane ball(s) on no pour of their net' if off_ else '')
        + (f', {len(plane_balls["cut"])} plane ball(s) cut off their net\'s pour by the step\'s runs'
           if plane_balls.get('cut') else '')
        + (f', {len(sup["cut"])} supply load(s) cut off their island' if sup.get('cut') else '')
        + ('' if not ok else ' -- clean' if not walled.get('no_way')
           else f' -- clean but for {len(walled["no_way"])} supply pad(s) left no way, named above'))
    return dict(open=open_, nets=len(names), drc=dict(bus=d_bus, board=d_out, input=d_in, n=n_drc), walled=walled,
                plane_balls=plane_balls, supply=sup, ok=ok,
                **(dict(router=dict(open=r_open, nets=len(rnames), drc=d_router, walled=r_walled)) if router else {}))


def _cage_rung(pcb):
    """(track, via, clearance) the sizes a cage is asked at: THE FINEST A LATER STEP DRAWS -- the clearance and the via of the fab ladder's last rung (autoroute's floor pass),
    and the track of route.py's last retry of a net (net_rescue's terminal escalation), which narrows it to the fab floor of the board's layer count
    (plane_pad_tap.fab_floor_clearance_track) and no further. Asked with the last rung's own track, which no later step lays, a supply ball let out between two lanes was free
    by a door between them that nobody could pass: neither the step's word nor a remedy named it, and its net shipped open. The run's own track where that is
    the narrower (`run_track`: whatever rung the group is on); its own sizes whole where the policy has no rung (off: nothing is narrowed)"""
    from list_nets import escalation_rungs
    from plane_pad_tap import fab_floor_clearance_track
    import rules as _rules
    r = _rules.active()
    rungs = escalation_rungs(len(pcb.board_info.copper_layers or ()) or 4, extra_floors=_rules.rung_floors() or None)
    if not rungs:
        return r.track, r.via_size, r.clearance
    finest, (_clear, floor) = rungs[-1], fab_floor_clearance_track(pcb)
    return max(finest['track_width'], min(r.run_track or r.track, floor)), finest['via_diameter'], finest['clearance']


def _cage_balls(pcb, refs, bus):
    """{ref: [pad]} the balls of `refs` a cage test asks: on a net of none of `bus` (full names) with another pad"""
    out = {}
    for r in refs:
        foot = pcb.footprints.get(r)
        if foot is not None:
            out[r] = [p for p in foot.pads if p.net_id and p.net_name and p.net_name not in bus
                      and p.pad_type != 'np_thru_hole' and len(pcb.nets[p.net_id].pads) > 1]
    return out


def _cage_pads(pcb, refs, bus, segs, vias):
    """{ref: [pad]} THE PADS LATER ROUTES MUST REACH that a cage test asks beside the balls of the arrays `refs`: a
    pad of any other part on a net of none of `bus` (full names) with another pad -- a decoupling capacitor's, a
    termination pack's supply pin, a test point -- whose copper stands within WALL_NEAR of the copper `segs` / `vias`
    (the bus's, or the copper a remedy moved) or beneath an array of `refs`. A bus's lanes run past such parts as past
    an array's balls, and a capacitor between two lanes on its face, the one beside its pad turned across the pad's
    open end, was reached from nowhere: its net shipped open past copper no later step moves, and no check of the
    step's asked it. Measured beside a memory bus: some 140 pads, 4 s of cage tests"""
    boxes = []
    for r in refs:
        foot = pcb.footprints.get(r)
        if foot is not None and foot.pads:
            xs, ys = [p.global_x for p in foot.pads], [p.global_y for p in foot.pads]
            boxes.append((min(xs), min(ys), max(xs), max(ys)))
    items = [(min(s.start_x, s.end_x) - s.width / 2, min(s.start_y, s.end_y) - s.width / 2,
              max(s.start_x, s.end_x) + s.width / 2, max(s.start_y, s.end_y) + s.width / 2, s) for s in segs] + \
        [(v.x - v.size / 2, v.y - v.size / 2, v.x + v.size / 2, v.y + v.size / 2, v) for v in vias]

    def near(p):
        x, y, r0 = p.global_x, p.global_y, math.hypot(p.size_x, p.size_y) / 2
        if any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in boxes):
            return True
        g = WALL_NEAR + r0
        for x0, y0, x1, y1, o in items:
            if x < x0 - g or x > x1 + g or y < y0 - g or y > y1 + g:
                continue
            if hasattr(o, 'start_x'):
                ax, ay, dx, dy = o.start_x, o.start_y, o.end_x - o.start_x, o.end_y - o.start_y
                L = dx * dx + dy * dy
                t = 0.0 if L == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
                d = math.hypot(x - ax - t * dx, y - ay - t * dy) - o.width / 2
            else:
                d = math.hypot(x - o.x, y - o.y) - o.size / 2
            if d <= g:
                return True
        return False
    # ...AND A PAD OF A BUS'S OWN NET that no copper of its net joins yet (field_ties.joined): a termination pack's pad
    # the ends left untied, its lane laid past it and its stub left to the rest of the chain, is a pad later routes
    # must reach as any other is -- left out as "the bus's", it was asked by no test, and the step handed on a board
    # the route step's own plan had no way for
    import field_ties
    out, own = {}, field_ties.copper_by_net(pcb)
    for r, foot in pcb.footprints.items():
        if r in refs:
            continue
        ps = [p for p in foot.pads if p.net_id and p.net_name
              and (p.net_name not in bus or not field_ties.joined(pcb, p, own))
              and p.pad_type != 'np_thru_hole' and len(pcb.nets[p.net_id].pads) > 1 and near(p)]
        if ps:
            out[r] = ps
    return out


def _fixed_nets(pcb, path, bus):
    """the nets of `pcb` (the board at `path`) whose copper no later step moves: the bus's, the protected, a pour's"""
    from protected_nets import read_protected_nets
    prot = set(read_protected_nets(os.path.splitext(path)[0] + '.kicad_pro'))
    return {i for i, nn in pcb.nets.items() if nn.name in set(bus) | prot} | \
        {z.net_id for z in (pcb.zones or []) if z.net_id}


def _array_sites(pcb, refs):
    """THE VIA SITES OF THE BALL ARRAYS among `refs` on `pcb`, as boxes [(x0, y0, x1, y1)]: each array's balls' box
    grown by half its pitch (bga_fanout's grid) -- the places between its balls and straight off its edge where the
    field stands a via for a ball"""
    from bga_fanout.grid import analyze_bga_grid
    out = []
    for r in refs:
        foot = pcb.footprints.get(r)
        if foot is None or not is_array(foot):
            continue
        g = analyze_bga_grid(foot)
        out.append((g.min_x - 1e-6, g.min_y - 1e-6, g.max_x + 1e-6, g.max_y + 1e-6))
    return out


def _site_via(sites):
    """whether copper `o` is a VIA standing on a via site of an array (`sites`: _array_sites' boxes) -- a wall of an
    array's ball whatever its net (_caged_on's `sites`)"""
    return lambda o: not hasattr(o, 'start_x') and any(b[0] <= o.x <= b[2] and b[1] <= o.y <= b[3] for b in sites)


def _caged_on(pcb, keys, fixed, rung, near=None, reach=None, sites=None, drop=None, grid=True, far=True):
    """['REF.PAD'] of `keys` ({ref: [pad number]}) caged on `pcb` with `fixed`'s copper the walls (`near`: {ref: the
    board _cropped round it}, reused; `drop`: ids of copper of `pcb` no wall, whatever its net -- what a remedy takes
    away). THE ONE CAGE QUESTION, the step's grade's and its remedies' alike: a ball free in its view whose net has a
    pad on another part is asked again over the whole way to that net (_far_caged). `reach` (x0, y0, x1, y1;
    _cage_reach): a ball caged in the far test's own box asked once more in the box that holds `reach` too, its
    answer the one taken. `grid`: the far raster's free balls asked again on the route step's own grid
    (_on_route_grid) -- the grade's question and every remedy's CHECK; False, A REMEDY'S SELECTION: the raster alone,
    the question a remedy's own way -- a way kept, a lane lifted, a via's site, measured on the raster -- can answer.
    Selected by the grid, a group's field named two pads beside a transceiver walled that the chain then joined,
    and the field laid again twice for them put a bus a rung down, 2500 s more; a memory bus's ways loop kept a way
    for a capacitor the raster read free, and the plan that way changed walled six balls in the lay.
    THE FAR QUESTION IS ASKED (`far`) WHEREVER THE NET'S OTHER PAD IS: the view's edge is a way out, so a ball whose net's
    pad stands inside the view was free in it by a way out to the edge that went nowhere -- a memory's calibration
    ball, its resistor 3 mm off, boxed in by the bus's lanes on both layers, free in the grade and in every remedy,
    and the route step found no way for it. Asked by the grade alone, the remedies could not see such a wall, and a
    wall only the grade sees sends the whole group up a rung for one ball.
    `sites` (_array_sites' boxes): EVERY VIA ON AN ARRAY'S SITES A WALL TOO, whatever its net, in the test of each
    ball's view. Under an array each ball has its own via on a site of its own, and a later step moves no other
    ball's: the route step lays a net on from its escape and leaves the others' as they stand -- with no site free
    round them it has nowhere to put one -- so a ball whose via the vias round it close in has no way out. Read as
    copper a later route takes up, eight vias of other balls' escapes and supply drops round one ball's via passed a
    field whose route step then found no way for that ball's net, nor for two more so closed in, and all three
    shipped open"""
    from kicad_parser import is_immutable_copper
    out = []
    # (a poured net's pad is its pour's to join -- plane_balls_grade's question, not a track's)
    poured_ = {z_.net_id for z_ in (pcb.zones or ()) if z_.net_id}
    gone = (lambda o: id(o) in drop) if drop else (lambda o: False)
    keep = lambda o: not gone(o) and (o.net_id in fixed or is_immutable_copper(o) or _peer(o))      # noqa: E731
    on_site = _site_via(sites) if sites else None
    keep_view = keep if on_site is None else (lambda o: keep(o) or (on_site(o) and not gone(o)))
    asked, order = collections.defaultdict(list), {}        # (the far questions: a net and part's balls, one raster)
    whole = _CageCrop(pcb, keep)
    # (A WAY IS LOOKED FOR FIRST, point by point (way_out): nearly every ball has one, and the rasters are asked of the others alone)
    found = _ways_found(whole, keys, rung, keep_view if on_site is not None else None, poured_, far, grid)
    for r in keys:
        foot = pcb.footprints.get(r)
        if foot is None:
            continue
        crop, by_num = None, {p.pad_number: p for p in foot.pads}
        # (the crop's copper read ONCE for every ball of the part: each ball's walls are the crop's walls and its own
        # net's copper -- _walls' filter, applied by the cage test per ball)
        arr = {}
        for n in keys[r]:
            if n in by_num:
                order[f'{r}.{n}'] = len(order)
                # (a poured net's ball is dropped to its pour: the site walls are a signal's)
                kv_ = on_site is not None and by_num[n].net_id not in poured_
                has = found.get(id(by_num[n]), 0)
                if not has & 2:
                    if crop is None:
                        crop = near[r] if near and r in near else _cropped(pcb, foot)
                    if kv_ not in arr:
                        arr[kv_] = _CageCrop(crop, keep_view if kv_ else keep)
                    if _caged(crop, by_num[n], *rung, arrays=arr[kv_]):
                        out.append(f'{r}.{n}')
                        continue
                if has & 1:
                    continue
                # ...and one free in its view whose net has a pad on another part, asked again in a view that reaches
                # that pad, the whole board's walls: a memory bus's trunk ran a millimetre past the end of a VREF ball's
                # stub, between its edge and the net's capacitors on the array's far side -- free in the view, walled
                # from its net, and the net shipped open past the locked lanes
                q = by_num[n]
                far_ = [o for o in (pcb.nets[q.net_id].pads if q.net_id in pcb.nets else ()) if o.component_ref != r]
                if not far or not far_ or q.net_id in poured_:
                    continue
                asked[(q.net_id, r)].append((q, far_))
    if asked:
        for balls in bus_events.ticking(list(asked.values())):
            qs = [q for q, _to in balls]
            got = _far_caged(whole, qs, rung, balls[0][1], grid=grid)
            caged = [bool(c_) for c_ in got]
            # (one SEALED is shut in however large the box)
            more = [c_ and c_ != SEALED for c_ in got] if reach is not None else []
            if any(more):
                again = iter(_far_caged(whole, [q for q, c_ in zip(qs, more) if c_], rung, balls[0][1], reach,
                                        grid=grid))
                caged = [bool(next(again)) if m_ else c_ for c_, m_ in zip(caged, more)]
            out += [f'{q.component_ref}.{q.pad_number}' for q, c_ in zip(qs, caged) if c_]
        out.sort(key=order.__getitem__)
    return out


def _ways_found(a, keys, rung, keep_view, poured, far, grid):
    """{id of a pad of `keys` ({ref: [pad number]}): 2 where the cage test of its own view would find it a way, 1 where the far test would (_far_caged, `grid` as there), 3 both} -- those for which a way is
    found point by point (way_out.Room) on the whole board's copper `a` (_CageCrop). `keep_view`: what is a wall in a ball's own view beside `a`'s (_caged_on's `sites`), of no net of `poured`, whose pads
    have no far question; `far` whether any has"""
    import shapely
    import numpy as np
    import way_out
    from sense_branch import protected_branches
    pcb, its = a.pcb, collections.defaultdict(list)
    held = {b.net_id for b in protected_branches(pcb)}          # (a branch that senses is no copper of its net to the map)
    for r, ns in keys.items():
        by_num = {p.pad_number: p for p in pcb.footprints[r].pads} if r in pcb.footprints else {}
        for n in ns:
            if n in by_num and by_num[n].net_id not in held:
                its[by_num[n].net_id, r].append(by_num[n])
    off = {(nid, r): [o for o in (pcb.nets[nid].pads if far and nid not in poured and nid in pcb.nets else ()) if o.component_ref != r] for nid, r in its}
    rings = lambda shapes: [[(float(x), float(y)) for x, y in ring.coords[:-1]] for s in shapes for p in shapely.get_parts(s) if p.geom_type == 'Polygon' for ring in (p.exterior, *p.interiors)]    # noqa: E731
    if grid and any(off.values()):
        g, art, (on, cuts, lines) = _grid_of(a)
        room = way_out.Room(a, rung, CAGE_STEP, CAGE_VIEW, _grid_config(a, rung, g), art, (rings([on] if on is not None else []), rings(cuts), [[(float(x), float(y)) for x, y in c.coords[:-1]] for c in lines]))
    else:
        g, room = 0.0, way_out.Room(a, rung, CAGE_STEP, CAGE_VIEW)
    wide = a.via_keep if keep_view is None else np.array([bool(keep_view(v)) for v in pcb.vias], dtype=bool)
    out = {}
    for (nid, r), balls in its.items():
        balls = [p for p in balls if id(p) in room.row]
        walls, to = a.via_keep if nid in poured else wide, off[nid, r]
        got = dict.fromkeys(map(id, balls), 0)
        if balls and to:
            view = _far_view(pcb, balls[0], to)
            step = max(CAGE_STEP, max(view[2] - view[0], view[3] - view[1]) / CAGE_FAR_CELLS)
            got.update(zip(map(id, balls), room.reach(balls, to, view, step, _screen_margin(g, step), walls)))
        left = [p for p in balls if not got[id(p)] & 2]
        for p, x in zip(left, room.leave(left, walls) if left else ()):
            got[id(p)] |= 2 * x
        out.update(got)
    return out


def _far_view(pcb, pad, to):
    """the box the far test reads for `pad`: its part and its net's pads `to` off it, CAGE_VIEW round them"""
    its = [pad, *to, *pcb.footprints[pad.component_ref].pads]
    xs, ys = [p.global_x for p in its], [p.global_y for p in its]
    return min(xs) - CAGE_VIEW, min(ys) - CAGE_VIEW, max(xs) + CAGE_VIEW, max(ys) + CAGE_VIEW


def _cage_reach(pcb, bus):
    """_caged_on's `reach`: the box of the copper of `bus` (full net names) on `pcb`, CAGE_VIEW round it (None with
    none) -- the one box the grade and its remedies ask a ball again in"""
    ids_ = {i for i, nn in pcb.nets.items() if nn.name in set(bus)}
    cu_ = [(x, y) for s in pcb.segments if s.net_id in ids_
           for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))] + [(v.x, v.y) for v in pcb.vias if v.net_id in ids_]
    return (min(x for x, _y in cu_) - CAGE_VIEW, min(y for _x, y in cu_) - CAGE_VIEW,
            max(x for x, _y in cu_) + CAGE_VIEW, max(y for _x, y in cu_) + CAGE_VIEW) if cu_ else None


def _far_caged(a, balls, rung, to, reach=None, grid=True):
    """for each of `balls` -- pads of ONE net on ONE part -- whether no track of `rung` gets from it to any of its
    net's pads `to` (those off its part) -- in the box of them all and the part grown by a
    view (a way out of an array runs round it: a VREF ball's out through the array's middle and round its far side),
    and `reach` (x0, y0, x1, y1) where it is given, the walls those of `a` (_CageCrop of the whole board, its `keep`
    the walls' filter: _walls), the layers joined
    where a via of `rung` fits on every layer on the route step's tap grid (_tap_cells). Unlike _caged's, the box's
    edge is NO way out: the far pad is in it, and a ball whose way reached the edge two millimetres past its stub,
    inside the bus's trunk, read free.
    The raster is the slack field's (placement.reachability, a cell CAGE_STEP or, past CAGE_FAR_CELLS of them across,
    coarser): a cell free where a track has its bare room -- no cell to spare, as _caged asks one: with that margin a
    gap of exactly a track and its clearances between two of an array's balls read closed in the far view and open in
    the near one --, the layers' free rooms joined at the via sites, a target every free cell in a far pad's own
    window on a layer it stands on. A VIA SITE IS MEASURED ON THE WALLS' SHAPES, at the tap grid's own point: the
    raster's room reads a wall up to a cell nearer than it is, and a two-pad net's way out ran through two vias 0.075
    mm from two lanes at a clearance of 0.1 -- free in the grade, no way for the route step -- while a margin of a
    cell closed a dogbone site with 0.018 mm to spare. A pad's corner and another via ask no more of it than their
    copper does (0.0 for the grid of the keep-outs), as on the route step's map. Compiled (grid_router.far_cage_test,
    the cells the slack field's own): the raster of a net and part is one, and one walk of its room from the targets
    answers each of its balls. A BALL IT READS FREE IS ASKED AGAIN ON THE ROUTE STEP'S OWN GRID (_on_route_grid): the raster's
    cells are not the grid's points, and a way through an exact fit no grid point lies in is no way for the route
    step's search -- the grade's question and a remedy's check; not a remedy's selection (`grid` False, _caged_on)"""
    import numpy as np
    rr_ = os.path.abspath(os.path.join(HERE, '..', 'rust_router'))
    if rr_ not in sys.path:
        sys.path.insert(0, rr_)
    try:
        from grid_router import far_cage_test
    except ImportError as exc:
        raise SystemExit(f'route_bus: grid_router has no far_cage_test ({exc}) -- rebuild it: python3 build_router.py')
    from routing_defaults import FINE_TAP_GRID_STEP as g
    track, via, clearance = rung
    pad = balls[0]
    view = _far_view(a.pcb, pad, to)
    if reach is not None:
        view = (min(view[0], reach[0]), min(view[1], reach[1]), max(view[2], reach[2]), max(view[3], reach[3]))
    step = max(CAGE_STEP, max(view[2] - view[0], view[3] - view[1]) / CAGE_FAR_CELLS)
    w = int(math.ceil((view[2] - view[0]) / step))
    h = int(math.ceil((view[3] - view[1]) / step))
    layers = a.layers
    room = max(view[2] - view[0], view[3] - view[1])
    # (the route step's tap grid: the via sites, _tap_cells -- each cell with the grid's own point in it, where the
    # compiled test measures a via against the walls' shapes)
    px_ = [(int((i * g - view[0]) / step), i * g)
           for i in range(int(math.ceil(view[0] / g)), int(math.floor(view[2] / g)) + 1)]
    py_ = [(int((j * g - view[1]) / step), j * g)
           for j in range(int(math.ceil(view[1] / g)), int(math.floor(view[3] / g)) + 1)]
    px_, py_ = [c for c in px_ if 0 <= c[0] < w], [c for c in py_ if 0 <= c[0] < h]
    if not (px_ and py_):
        px_, py_ = [], []
    cell = lambda x, y: (min(w - 1, max(0, int((x - view[0]) / step))), min(h - 1, max(0, int((y - view[1]) / step))))   # noqa: E731
    mask = lambda on: sum(1 << i for i, L in enumerate(layers) if on(L))        # noqa: E731
    tgt = [(*cell(o.global_x, o.global_y), max(1, int(min(o.size_x, o.size_y) / 2 / step)),
            mask(lambda L, o=o: L in o.layers or '*.Cu' in o.layers or (o.drill or 0) > 0)) for o in to]
    starts = [(*cell(q.global_x, q.global_y), mask(lambda L, q=q: L in q.layers or '*.Cu' in q.layers))
              for q in balls]
    args = [view, w, h, step, len(layers), a.segs, a.seg_layer, a.seg_net, a.seg_keep, a.vias, a.via_net,
            a.via_keep, a.holes, a.pads, a.pad_mask, a.pad_net, a.pad_polys, a.keepouts, int(pad.net_id),
            float(clearance), float(track), float(via), room, 2.0 * room + 1.0,
            [c for c, _m in px_], [c for c, _m in py_], [m for _c, m in px_], [m for _c, m in py_],
            0.0, np.array(tgt, dtype=np.int64).reshape(-1, 4), np.array(starts, dtype=np.int64).reshape(-1, 3)]
    # (first by the screen: one free with its margin is free without it, and on the route step's own grid. AND ALL OF IT FIRST
    # ROUND THE BALLS AND THE NEAREST FAR PAD OF EACH, on the same cells and the same grid, its sides walls: a way there is one in the
    # whole box, whose raster is most of the question -- nine balls in ten had theirs there, in a seventh of the room)
    at = [(q.global_x, q.global_y) for q in balls]
    at += [min(((o.global_x, o.global_y) for o in to), key=lambda o, q=q: math.dist(o, q)) for q in at]
    near = (max(view[0], min(x for x, _y in at) - SCREEN_NEAR), max(view[1], min(y for _x, y in at) - SCREEN_NEAR),
            min(view[2], max(x for x, _y in at) + SCREEN_NEAR), min(view[3], max(y for _x, y in at) + SCREEN_NEAR))
    left, out = list(range(len(balls))), [False] * len(balls)

    def unsealed(its):
        """those of ITS whose own room reaches the sides of a small box round them: of the others no larger box is asked"""
        for i in its:
            if _sealed(args, i):
                out[i] = SEALED
        return [i for i in its if not out[i]]
    if (near[2] - near[0]) * (near[3] - near[1]) < 0.6 * w * h * step * step:
        if grid:
            left = [i for i, c_ in enumerate(_screened(a, balls, rung, view, args, near)) if c_]
        left = unsealed(left)
        if left:            # (the raster with a cell to spare)
            got = _shut_in([*args[:19], args[19] + step, *args[20:-1], args[-1][left]], near)
            open_ = [i for i, c_ in zip(left, got) if not c_]
            if grid and open_:
                from plane_pad_tap import _ITEM_MARGIN
                # (a map of a part of the board knows the pads this far round it, no pad that asks for more)
                shut = open_ if a.asks + track > _ITEM_MARGIN else _shut_on_grid(a, balls, rung, to, open_, _grid_of(a)[0], near)
                open_ = [i for i in open_ if i not in shut]
            left = [i for i in left if i not in open_]
    else:
        left = unsealed(left)
    if left and grid:
        left = [i for i, c_ in zip(left, _screened(a, balls, rung, view, [*args[:-1], args[-1][left]])) if c_]
    if left:
        caged = _shut_in([*args[:-1], args[-1][left]])
        for i, c_ in zip(left, _on_route_grid(a, [balls[i] for i in left], rung, to, view, caged) if grid else caged):
            out[i] = c_
    return out


def chain_grids(board):
    """'FIRST LATER', GRIDS_SETTING's value for BOARD: the grids of the route passes that the chain runs on it after this step, as autoroute decides them (autoroute.chain_grids)"""
    import autoroute as ar
    with contextlib.redirect_stdout(io.StringIO()):
        return ' '.join(f'{g:g}' for g in ar.chain_grids(board, board_rules=keeps_board_rules()))


def _route_grid(pcb, first=False):
    """the grid the chain's route step routes `pcb` on, as autoroute decides it: with `first` that of its first pass, which plans all its nets together (plan_boxed_start), else that of the
    passes after it, which a pad has to be reached on (the cage question, the step's own route.py calls). A stage that runs by itself has no word of the chain's (GRIDS_SETTING): the fine grid
    where a part that is fanned out has a pitch of GRID_FINE_PITCH or less, else the coarse one. So the whole step read it once, of every board: since the chain moves such parts onto the
    coarse grid, two boards of three were planned here on a grid four times as fine as the route step's own, and a net that only the fine one lets through was no finding"""
    import awx_settings
    import autoroute as ar
    said = awx_settings.get(GRIDS_SETTING)
    if said:
        return float(said.split()[0 if first else -1])
    fine = any(t and p is not None and p <= ar.GRID_FINE_PITCH for t, p, _w in ar.fanout_census(pcb).values())
    return ar.GRID_FINE if fine else ar.GRID_COARSE


def _cage_drill(pcb, via):
    """the drill of a via `via` wide as a cage test lays it: the fab ladder's rung of that via (_cage_rung's), else the
    run's own via's, else a ring of 0.05"""
    from list_nets import escalation_rungs
    import rules as _rules
    for r_ in escalation_rungs(len(pcb.board_info.copper_layers or ()) or 4,
                               extra_floors=_rules.rung_floors() or None) or ():
        if abs(r_['via_diameter'] - via) < 1e-9 and r_.get('via_drill'):
            return r_['via_drill']
    r = _rules.active()
    return r.via_drill if abs(r.via_size - via) < 1e-9 else max(0.05, via - 0.1)


def _grid_of(a):
    """(the route grid, the walls the far raster leaves out and the route step's map stamps -- the board's mask
    artwork, a rule area no via may enter -- as the raster takes a rule area, the board's edge: what is on it (inside
    an outline ring, else its bounds; None where it has neither), its cut-outs, its milled inner contours) of crop
    `a`, read once a crop; the artwork read once a board too, as board_mask_artwork keeps it, so each far box's map
    takes it rather than reading the board file again (most of a map's time)"""
    got = getattr(a, 'route_grid', None)
    if got is None:
        from mask_artwork import board_mask_artwork
        pcb = a.pcb
        idx = {L: i for i, L in enumerate(a.layers)}
        art = [(1 << idx[L], [(float(q[0]), float(q[1])) for q in e['polygon']],
                [[(float(q[0]), float(q[1])) for q in h_] for h_ in (e.get('holes') or ())])
               for e in board_mask_artwork(pcb) for L in e.get('layers') or () if L in idx and len(e['polygon']) >= 3]
        bi = pcb.board_info
        from shapely import LinearRing, Polygon, box as sbox, prepare, unary_union
        rings = [r_ for r_ in (getattr(bi, 'board_outlines', None) or [getattr(bi, 'board_outline', None) or []])
                 if r_ and len(r_) >= 3]
        on = unary_union([Polygon(r_).buffer(0) for r_ in rings]) if rings else \
            (sbox(*bi.board_bounds) if bi.board_bounds else None)
        if on is not None:
            prepare(on)
        cuts = [Polygon(c).buffer(0) for c in (bi.board_cutouts or ()) if len(c) >= 3]
        contours = [LinearRing(c) for c in (getattr(bi, 'board_edge_contours', None) or ()) if len(c) >= 3]
        from placement.reachability import rule_area_keepouts
        art += [(1 << i, [(float(q[0]), float(q[1])) for q in poly], [[(float(q[0]), float(q[1])) for q in h_]
                                                                     for h_ in (hs or ())])
                for i, L in enumerate(a.layers) for poly, hs, tracks_ok, vias_ok in rule_area_keepouts(pcb, L)
                if tracks_ok and not vias_ok]
        got = a.route_grid = (_route_grid(pcb), art, (on, cuts, contours))
    return got


def _screen_edge_walls(a, box, band, t):
    """the board's edge in far box `box` grown by `band`, as walls the far raster takes (keep-outs on every layer): what
    of the box is off the board, in a cut-out or on a milled inner contour, grown by `t` (the raster's cell) and drawn
    no finer than it, in pieces of 64 cells across (the raster fills a piece cell by cell over its bounds). The far
    raster has no edge, and the route step's map keeps a track off it"""
    import numpy as np
    import shapely
    _g, _art, (on, cuts, contours) = _grid_of(a)
    b = shapely.box(box[0] - band, box[1] - band, box[2] + band, box[3] + band)
    parts = [] if on is None or on.contains(b) else [b.difference(on)]
    parts += [c.intersection(b) for c in cuts if c.intersects(b)]
    parts += [c.buffer(t).intersection(b) for c in contours if c.distance(b) <= t]
    off = shapely.unary_union([p_ for p_ in parts if not p_.is_empty]) if parts else None
    if off is None or off.is_empty:
        return []
    off = off.buffer(t).simplify(0.9 * t, preserve_topology=True)
    tile = 64.0 * t
    x0, y0, x1, y1 = off.bounds
    xs, ys = np.arange(x0, x1, tile), np.arange(y0, y1, tile)
    X, Y = np.meshgrid(xs, ys)
    tiles = shapely.box(X.ravel(), Y.ravel(), X.ravel() + tile, Y.ravel() + tile)
    full = (1 << len(a.layers)) - 1
    out = []
    for piece in shapely.intersection(off, tiles):
        for q in shapely.get_parts(piece):
            if q.geom_type == 'Polygon' and not q.is_empty:
                out.append((full, [(float(x), float(y)) for x, y in q.exterior.coords[:-1]],
                            [[(float(x), float(y)) for x, y in r_.coords[:-1]] for r_ in q.interiors]))
    return out


SEALED, SEAL_BOX = 2, 4.0                # (_far_caged's answer for a ball that is shut in close by; how far round it that is looked for, mm)


def _shut_in(args, box=None):
    """[whether far_cage_test's `args` shut in each of its balls] (`box`: read there alone, _cells_in). FIRST THE ROOM ROUND THE BALL ITSELF (_sealed). The test walks from the far pads and ends at the ball:
    a ball it reaches costs it a fiftieth of a second, for one it does not it walks all the room of a board, twenty times as long, and a tenth of the questions were nine tenths of a grade's time.
    (Not where what is read is little more than that room's own box)"""
    from grid_router import far_cage_test
    x0, y0, x1, y1 = box or args[0]
    far = [(x1 - x0) * (y1 - y0) < 2 * (2 * SEAL_BOX) ** 2 or not _sealed(args, i) for i in range(len(args[30]))]
    asked = [*args[:-1], args[-1][far]]
    got = iter(far_cage_test(*(asked if box is None else _cells_in(asked, box))) if any(far) else ())
    return [bool(next(got)) if f else True for f in far]


def _sealed(args, i):
    """whether the room of ball `i` of far_cage_test's `args` ends before the sides of the box SEAL_BOX round it, with no far pad in it. The raster's room is the same there in any larger box: it is shut in,
    however large a box is asked. (The box's sides are ways out here; and a wall just past them, which the raster of the box does not see, leaves it more room, never less)"""
    import numpy as np
    from grid_router import far_cage_test
    view, w, h, step = args[:4]
    (sx, sy), k = args[30][i][:2], int(SEAL_BOX / step)
    x0, y0, x1, y1 = max(0, sx - k), max(0, sy - k), min(w - 1, sx + k), min(h - 1, sy + k)
    xs, ys = np.arange(x0, x1 + 1), np.arange(y0, y1 + 1)
    ring = np.concatenate([np.column_stack([xs, np.full(len(xs), y)]) for y in (y0, y1)] + [np.column_stack([np.full(len(ys), x), ys]) for x in (x0, x1)])
    sides = np.column_stack([ring, np.zeros(len(ring), dtype=np.int64), np.full(len(ring), (1 << args[4]) - 1)]).astype(np.int64)
    mid = lambda c, o: o + (c + 0.5) * step                                     # noqa: E731
    return bool(far_cage_test(*_cells_in([*args[:29], np.concatenate([sides, args[29]]), args[30][[i]]], (mid(x0, view[0]), mid(y0, view[1]), mid(x1, view[0]), mid(y1, view[1]))))[0])


def _cells_in(args, box):
    """`args`, far_cage_test's, for those cells of its raster alone that lie in `box` (x0, y0, x1, y1), the box's sides walls"""
    import numpy as np
    view, w, h, step = args[:4]
    x0, y0 = (max(0, int((box[k] - view[k]) / step)) for k in (0, 1))
    x1, y1 = (min(n, int((box[k + 2] - view[k]) / step) + 1) for k, n in ((0, w), (1, h)))
    out = list(args)
    out[:3] = (view[0] + x0 * step, view[1] + y0 * step, view[0] + x1 * step, view[1] + y1 * step), x1 - x0, y1 - y0
    for c, m, lo, hi in ((24, 26, x0, x1), (25, 27, y0, y1)):           # (the via sites: their cells, their points)
        on = [(q - lo, p) for q, p in zip(args[c], args[m]) if lo <= q < hi]
        out[c], out[m] = [q for q, _p in on], [p for _q, p in on]
    tgt, back = args[29], np.array([x0, y0, 0, 0])
    out[29] = (tgt - back)[(tgt[:, 0] >= x0) & (tgt[:, 0] < x1) & (tgt[:, 1] >= y0) & (tgt[:, 1] < y1)]
    out[30] = args[30] - back[:3]
    return out


def _screened(a, balls, rung, view, args, near=None):
    """[whether the far raster (far_cage_test, `args` its arguments) shuts in each of `balls`, pads of one net, with a margin on the clearance]
    (`near`, a box: read there alone, _cells_in).
    THE SCREEN: a ball the raster reads free with a margin m = (1/sqrt2 + 1/2) g + (1 + 1/sqrt2) s (g the route grid,
    s the raster's cell) on the clearance -- another net's via grown by 2 g and each NPTH hole by 2 g, every rule area
    and mask artwork a wall, and the board's edge (_screen_edge_walls) -- is free on the grid without the map. Along
    its way each point x has the margin less s / 2 (a cell's centre to the next) and the raster's reading of a wall,
    up to s / sqrt2 nearer or farther than it is; the grid point nearest x is g / sqrt2 from it; the map stamps a
    track's copper exactly, a pad's corner and a via's disc farther by what a step cuts past a point (routing_utils.
    step_reach: less than g / 2), a via as far off its hole as a rule of the board's may ask, and the board's edge at
    the clearance and half the track, measured from the grid point. So every grid point nearest a point of the way is
    free, and as x runs along the way they step from one to an 8-neighbour: a way the route step's search takes.
    Where the way leaves the ball's copper, the grid point nearest is free on the same reading with s more (the
    margin's second term). Only a ball free bare and caged under the margin is asked of the map, whose build is most
    of the question's time."""
    import numpy as np
    track, _via, clearance = rung
    g, art, _edge = _grid_of(a)
    step = float(args[3])
    sc = list(args)
    sc[9] = a.vias.copy()
    sc[9][:, 2] += np.where(a.via_net != int(balls[0].net_id), 2.0 * g, 0.0)
    sc[12] = a.holes + np.array([0.0, 0.0, 0.0, 0.0, 2.0 * g]) if len(a.holes) else a.holes
    sc[17] = list(a.keepouts) + art + _screen_edge_walls(a, view, clearance + track / 2.0 + 2.0 * g, step)
    sc[19] = float(clearance) + _screen_margin(g, step)
    return _shut_in(sc, near)


def _on_route_grid(a, balls, rung, to, view, caged):
    """THE FAR QUESTION ASKED OF THE ROUTE STEP'S OWN MAP: each of `balls` (shut in by the screen, _screened) that the far
    raster reads free (`caged` False) asked again of the map the route step searches and by its own search --
    build_base_obstacle_map for the ball's net at the route step's grid (_route_grid), the walls those of `a`
    (_CageCrop: its `keep`) and the net's own copper, over the far box `view` (grown past the fence a window's side
    gets, so the box is the search's room as it is the raster's); GridRouter's A* from the cell the ball's centre
    rounds to, its free grid points on its copper and along its net's copper joined to it (an escape a fanout laid,
    its via), to the same of the far pads `to` (route.py starts from a net's copper, and from a pad's free on-pad
    cells where its centre's is blocked). Returns `caged` with those answers in.
    The raster's cells are not the grid's points. A memory's VREF ball, its one way out through two exact fits -- its
    mouth between a lane and the next ball, a 45-degree channel between two lanes 11 mm on, 0.012 and 0.006 mm to
    spare -- read free on the raster, and no point of a 0.1 mm grid lies in either: the route step's search from the
    ball was boxed in at 134 cells, and only its fine rescue fits such a way, in a window round the gap that never
    held it. Started from the ball's pad alone, two balls whose fanout had laid their escape read boxed in, and the
    route step starts from that escape; asked on the coarse grid of a board with a fine-pitch part, a ball read boxed
    in that its route step reaches on the fine grid.
    A BALL SHUT IN ON THAT GRID IS ASKED ONCE MORE AS THE ROUTE STEP'S RESCUE ASKS IT: on the rescue's finer grid, in the
    window it retries the gap in (net_rescue.gap_window, its own reading of both) and with its budget of steps, the gap
    from the ball's copper to the nearest of the far pads'. An exact fit no point of the route grid lies in may hold a point of that one: decoupling
    pads the grade named walled in, each sending its bus down a rung, the route step's rescue joined past every locked
    lane. Only inside that window: a way that needs the fine grid farther on is one the rescue does not walk"""
    free_ = [i for i, c_ in enumerate(caged) if not c_]
    if not free_:
        return caged
    from net_rescue import _closest_pair, _net_component_info, gap_window
    from routing_defaults import RESCUE_MAX_ITERATIONS
    track, _via, clearance = rung
    g = _grid_of(a)[0]
    fence = clearance + track / 2.0 + 2.0 * g
    box = (view[0] - fence, view[1] - fence, view[2] + fence, view[3] + fence)
    out = list(caged)
    shut = _shut_on_grid(a, balls, rung, to, free_, g, box)
    if shut:
        cid_of, pts = {}, {}
        _n, pts, of = _net_component_info(a.pcb, balls[0].net_id)
        for c_, ps in of.items():
            cid_of.update({(p.component_ref, p.pad_number): c_ for p in ps})
        cid = lambda p: cid_of.get((p.component_ref, p.pad_number))         # noqa: E731
        far_ = {cid(o) for o in to} - {None}
    for i in shut:
        me = cid(balls[i])
        gap = _closest_pair(pts.get(me) or [], [q for c_ in sorted(far_ - {me}) for q in pts[c_]])
        if gap is not None:
            cx, cy, hx, hy, fine = gap_window(gap, _grid_config(a, rung, g))
            hy = hx if hy is None else hy
            if not _shut_on_grid(a, balls, rung, to, [i], fine, (cx - hx, cy - hy, cx + hx, cy + hy),
                                 steps=RESCUE_MAX_ITERATIONS):
                continue
        out[i] = True
    return out


def _grid_config(a, rung, g):
    """the route step's settings as the grade asks it of crop `a`'s board: `rung`'s sizes on the grid `g`"""
    from routing_config import GridRouteConfig
    track, via, clearance = rung
    return GridRouteConfig(track_width=track, clearance=clearance, via_size=via, via_drill=_cage_drill(a.pcb, via),
                           grid_step=g, layers=list(a.layers))


def _copper_joined(segs, vias):
    """joined(x, y, r) -> [the pieces of one net's copper `segs`, `vias` joined to a pad there, `r` from its middle to its edge]: a segment with an end
    on it, a via whose middle is, and so on from each of those -- a segment's two ends, a via as far as its ring -- by a thousandth of a
    millimetre. EACH POINT COME TO IS ASKED ONCE, of all pieces at once by arrays: what is joined does not hang on the order it is found
    in. Every piece left asked again of every point found so far, for as long as one more was found, a net of a thousand pieces took a billion
    distances in one grade of a board, most of that grade's time"""
    import numpy as np
    E = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in segs], dtype=float).reshape(-1, 4)
    C = np.array([(v.x, v.y) for v in vias], dtype=float).reshape(-1, 2)

    def joined(x, y, r):
        out, todo = [], [(x, y, r)]
        s_left, v_left = np.ones(len(segs), dtype=bool), np.ones(len(vias), dtype=bool)
        while todo:
            x, y, r = todo.pop()
            on = lambda ex, ey, x=x, y=y, r=r: math.hypot(ex - x, ey - y) <= r + 1e-3           # noqa: E731
            # (the boxes a hair wider: the distance decides)
            box = np.abs(E - (x, y, x, y)) <= r + 1e-3 + 1e-6
            for i in np.flatnonzero(s_left & ((box[:, 0] & box[:, 1]) | (box[:, 2] & box[:, 3]))):
                s = segs[i]
                if on(s.start_x, s.start_y) or on(s.end_x, s.end_y):
                    s_left[i] = False
                    out.append(s)
                    todo += [(s.start_x, s.start_y, 1e-3), (s.end_x, s.end_y, 1e-3)]
            for i in np.flatnonzero(v_left & (np.abs(C - (x, y)) <= r + 1e-3 + 1e-6).all(axis=1)):
                v = vias[i]
                if on(v.x, v.y):
                    v_left[i] = False
                    out.append(v)
                    todo.append((v.x, v.y, v.size / 2.0))
        return out
    return joined


def _shut_on_grid(a, balls, rung, to, ask, g, box, steps=None):
    """those of `ask` (indices of `balls`, pads of one net on one part) from which the route step's search finds no way
    to the pads `to` on its own map of the box `box` at the grid `g` (_on_route_grid: the walls those of `a`, the box's
    sides walls too), in `steps` of it at most (None: every cell of the box)"""
    import copy as _copy
    import numpy as np
    from grid_router import GridRouter
    from obstacle_map import build_base_obstacle_map
    from plane_pad_tap import make_local_window
    from routing_config import GridCoord
    pcb, nid = a.pcb, balls[0].net_id
    S, V = a.segs, a.vias
    near_s = ((np.maximum(S[:, 0], S[:, 2]) + S[:, 4] >= box[0] - 1.0)
              & (np.minimum(S[:, 0], S[:, 2]) - S[:, 4] <= box[2] + 1.0)
              & (np.maximum(S[:, 1], S[:, 3]) + S[:, 4] >= box[1] - 1.0)
              & (np.minimum(S[:, 1], S[:, 3]) - S[:, 4] <= box[3] + 1.0))
    near_v = ((V[:, 0] + V[:, 2] >= box[0] - 1.0) & (V[:, 0] - V[:, 2] <= box[2] + 1.0)
              & (V[:, 1] + V[:, 2] >= box[1] - 1.0) & (V[:, 1] - V[:, 2] <= box[3] + 1.0))
    pcb.overlaid_pads(0)            # (read once, off the board: every window has it from there)
    walls = _copy.copy(pcb)
    walls.segments = [s_ for s_, k_, n_, nr_ in zip(pcb.segments, a.seg_keep, a.seg_net, near_s)
                      if (k_ or n_ == nid) and (nr_ or getattr(s_, 'graphic_ring', None))]
    walls.vias = [v for v, k_, n_, nr_ in zip(pcb.vias, a.via_keep, a.via_net, near_v) if (k_ or n_ == nid) and nr_]
    win = make_local_window(walls, (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0, (box[2] - box[0]) / 2.0,
                            (box[3] - box[1]) / 2.0)
    layers = list(a.layers)
    cfg = _grid_config(a, rung, g)
    obs = build_base_obstacle_map(win, cfg, [nid])
    co = GridCoord(g)
    # (the window's side a wall on every layer: the map stamps it as a board edge only where the board's outline is a
    # rectangle, and past it lies room with none of the walls in it)
    bb = win.board_info.board_bounds
    i0, j0 = co.to_grid(bb[0], bb[1])
    i1, j1 = co.to_grid(bb[2], bb[3])
    side = [(i, j) for i in range(i0 - 1, i1 + 2) for j in (j0 - 1, j1 + 1)] + \
        [(i, j) for i in (i0 - 1, i1 + 1) for j in range(j0, j1 + 1)]
    obs.add_static_blocked_cells_batch(np.array([(i, j, li) for i, j in side for li in range(len(layers))],
                                                dtype=np.int32))
    own_v = [v for v in walls.vias if v.net_id == nid]
    if own_v:
        obs.add_free_vias_batch([co.to_grid(v.x, v.y) for v in own_v])
    own_s = [s_ for s_ in walls.segments if s_.net_id == nid]
    joined, along = _copper_joined([s_ for s_ in own_s if s_.layer in layers], own_v), {}        # (along: {a segment: its cells})

    def cells(p):
        """(gx, gy, layer) the route step starts from at pad `p`: the cell its centre rounds to and its free grid points
        on its copper, on its layers (_free_on_pad_cells'), and along its net's copper joined to it"""
        on = [i for i, L in enumerate(layers) if L in p.layers or '*.Cu' in p.layers or (p.drill or 0) > 0]
        hx, hy = p.size_x / 2.0, p.size_y / 2.0
        i0, j0 = co.to_grid(p.global_x - hx, p.global_y - hy)
        i1, j1 = co.to_grid(p.global_x + hx, p.global_y + hy)
        out = {(*co.to_grid(p.global_x, p.global_y), li) for li in on}
        out |= {(i, j, li) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1) for li in on
                if abs(i * g - p.global_x) <= hx and abs(j * g - p.global_y) <= hy and not obs.is_blocked(i, j, li)}
        for s_ in joined(p.global_x, p.global_y, max(hx, hy)):
            if hasattr(s_, 'start_x'):
                if id(s_) not in along:
                    n_ = max(1, int(math.hypot(s_.end_x - s_.start_x, s_.end_y - s_.start_y) / (g / 2.0)))
                    along[id(s_)] = {(*co.to_grid(s_.start_x + (s_.end_x - s_.start_x) * t / n_,
                                                  s_.start_y + (s_.end_y - s_.start_y) * t / n_), layers.index(s_.layer))
                                     for t in range(n_ + 1)}
                out |= along[id(s_)]
            else:
                out |= {(*co.to_grid(s_.x, s_.y), li) for li in range(len(layers))}
        return sorted(out)
    in_box = lambda cs: [c_ for c_ in cs if i0 <= c_[0] <= i1 and j0 <= c_[1] <= j1]        # noqa: E731
    tgt = in_box(sorted({c_ for o in to for c_ in cells(o)}))
    n_cells = (int((bb[2] - bb[0]) / g) + 3) * (int((bb[3] - bb[1]) / g) + 3) * len(layers)
    shut = []
    for i in ask:
        src = in_box(cells(balls[i]))
        o_ = obs.clone_fresh()
        for gx, gy, li in src + tgt:
            o_.add_source_target_cell(gx, gy, li)
        router = GridRouter(via_cost=cfg.via_cost_units(), h_weight=cfg.heuristic_weight, turn_cost=cfg.turn_cost,
                            via_proximity_cost=0, layer_costs=cfg.layer_costs_for(layers),
                            proximity_heuristic_cost=cfg.get_proximity_heuristic_cost())
        path, _it, _b = router.route_with_frontier(o_, src, tgt, steps or n_cells + 1000, False, 0, None, None, 0, 0)
        if path is None:
            shut.append(i)
    return shut


def _screen_margin(g, step):
    """THE SCREEN'S MARGIN on the clearance (_on_route_grid): with it, a way the raster of cell `step` reads open keeps
    every grid point of a route grid `g` nearest it free -- (1/sqrt2 + 1/2) g + (1 + 1/sqrt2) step"""
    return (0.5 ** 0.5 + 0.5) * g + (1.0 + 0.5 ** 0.5) * step


def _grid_spare(pcb):
    """the room a remedy's way keeps past a track on `pcb` so the route step's grid finds it (ball_channel's `spare`,
    a remedy's second pass): the screen's margin (_screen_margin) on the route step's own grid (_route_grid), at the
    raster's cell"""
    return _screen_margin(_route_grid(pcb), CAGE_STEP)


def _peer(o):
    """copper of another bus's published lanes (joint_lanes.foreign: its uuid marked)"""
    return str(getattr(o, 'uuid', '') or '').startswith('joint-')


def _walls(crop, fixed, own, immutable, sites=None):
    """`crop` with only the ball's own copper and the walls: the rest of the copper the route step may take up
    (`sites`: _array_sites' boxes, every via on them a wall too -- _caged_on's `sites`).
    ANOTHER BUS'S LANES ARE WALLS, as this bus's own are: buses off one array routed negotiated each lay on a board of
    their own with the others' published lanes on it in memory (joint_lanes.foreign, their uuid marked), and those
    nets are none of this bus's -- read as copper a later step takes up, a pack's pad one bus's lanes had left one
    way out of was free to the guard of the bus whose via then closed it: neither lay walled it in, the two together
    did, and its net shipped open from a step that graded clean"""
    peer = lambda o: str(getattr(o, 'uuid', '') or '').startswith('joint-')        # noqa: E731
    on_site = _site_via(sites) if sites else (lambda o: False)
    walls = copy.copy(crop)
    walls.segments = [s for s in crop.segments if s.net_id in fixed or s.net_id == own or immutable(s) or peer(s)]
    walls.vias = [v for v in crop.vias if v.net_id in fixed or v.net_id == own or immutable(v) or peer(v) or on_site(v)]
    return walls


WALL_NEAR = 1.6         # mm from a ball: copper this near is a candidate wall of it (two pitches of a 0.8 mm array)


def _nets_near(segs, vias, copper):
    """THE NETS WHOSE COPPER `segs`, `vias` STANDS NEAR A PAD'S WAY OUT (walls_made's: the copper a remedy moved): near(p) -> {net id: how near} of
    those within WALL_NEAR of pad `p`'s way out, its own net's left out, in the order their pieces are come to. `copper`: every segment of the board.
    THE WAY OUT: the places the pad leaves by -- itself, and the ends of the copper that runs on from it, its escape's stub, piece by piece (its
    via stands on one of them), within the cage's view of it. What walls a ball in stands across the END of its way out: a ball in an array's
    second row leaves by a stub two pitches long, lanes across that end were past WALL_NEAR of the pad, the ball was not asked about, and it
    shipped walled in.
    ASKED OF ALL PIECES AT ONCE, by arrays, and the distance taken only to those whose box is near: each pad's way out held against each piece of a
    large bus, one after the other, was a quarter of what laying its lanes took"""
    import numpy as np
    col = lambda items, *names: (np.array([getattr(o, k) for o in items], dtype=float) for k in names)        # noqa: E731
    sx, sy, ex, ey = col(segs, 'start_x', 'start_y', 'end_x', 'end_y')
    vx, vy = col(vias, 'x', 'y')
    wide, high = WALL_NEAR + np.abs(ex - sx), WALL_NEAR + np.abs(ey - sy)
    by_net, ends_of = collections.defaultdict(list), {}
    for s in copper:
        by_net[s.net_id].append(s)

    def way_out(p):
        pts, r0 = [(p.global_x, p.global_y)], max(p.size_x, p.size_y) / 2
        own = by_net.get(p.net_id) if p.net_id else None
        if not own:
            return pts
        if p.net_id not in ends_of:
            ends_of[p.net_id] = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in own], dtype=float)
        seen = np.flatnonzero((np.abs(ends_of[p.net_id] - (p.global_x, p.global_y, p.global_x, p.global_y)) < CAGE_VIEW).all(axis=1))
        E, meets, taken = ends_of[p.net_id][seen], np.zeros(len(seen), dtype=bool), np.zeros(len(seen), dtype=bool)

        def come_to(q, r):
            """the pieces with an end within `r` of the place `q` (their boxes a hair wider: the distance decides)"""
            near_ = np.abs(E - (q[0], q[1], q[0], q[1])) <= r + 1e-6
            for i in np.flatnonzero(~meets & ((near_[:, 0] & near_[:, 1]) | (near_[:, 2] & near_[:, 3]))):
                s = own[seen[i]]
                meets[i] = any(math.hypot(q[0] - x, q[1] - y) <= r for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))
        # (THE PIECES IN THEIR ORDER, again and again from the first one while any was taken: each place come to asked once, of all pieces
        # at once -- each piece asked again of every place found so far was a fifth of what laying a board's lanes took, for its supplies)
        come_to(pts[0], r0)
        at, grew = 0, False
        while True:
            next_ = np.flatnonzero(meets[at:] & ~taken[at:])
            if len(next_):
                i = at + int(next_[0])
                s, taken[i], at, grew = own[seen[i]], True, i + 1, True
                for q in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                    pts.append(q)
                    come_to(q, 1e-3)
            elif grew:
                at, grew = 0, False
            else:
                return pts

    def dist(q, s):
        ax, ay, dx, dy = s.start_x, s.start_y, s.end_x - s.start_x, s.end_y - s.start_y
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((q[0] - ax) * dx + (q[1] - ay) * dy) / L))
        return math.hypot(q[0] - ax - t * dx, q[1] - ay - t * dy)

    def near(p):
        d = {}
        for q in dict.fromkeys(way_out(p)):
            for i in np.flatnonzero((np.abs(sx - q[0]) < wide) & (np.abs(sy - q[1]) < high)):
                x, n = dist(q, segs[i]), segs[i].net_id
                if x < WALL_NEAR and x < d.get(n, 9e9):
                    d[n] = x
            # (the box a hair wider than WALL_NEAR: the distance decides)
            for i in np.flatnonzero((np.abs(vx - q[0]) < WALL_NEAR + 1e-6) & (np.abs(vy - q[1]) < WALL_NEAR + 1e-6)):
                x, n = math.hypot(vias[i].x - q[0], vias[i].y - q[1]), vias[i].net_id
                if x < WALL_NEAR and x < d.get(n, 9e9):
                    d[n] = x
        return {n: x for n, x in d.items() if n != p.net_id}
    return near


def walls_made(before, after, refs, bus, moved, project=None, only=None, pads=False, grid=True, pour=False,
               cut=None):
    """{'REF.PAD': [net]} the balls of `refs` on no bus net (`bus`, full names) that the board `after` walls in and
    `before` did not -- walled_grade's test at its finest rung -- each with the nets of `moved` (full names, whose
    copper is all that differs) that wall it: the nearest whose copper taken away alone frees the ball, else the fewest
    nearest first; [] when taking all of theirs away leaves it walled. Asked of the balls within WALL_NEAR of a moved
    net's copper only. A board is a path, or a PCBData with `project` the board path its protected nets are read
    beside. `only` ({net full name: ids of `after`'s copper}): the copper a remedy can take away -- a lane's, its
    fanout standing (route_lanes.lift_walls) -- and only that taken away: by the whole net, a stub of a walling lane's
    fanout under the ball named that lane, and lifting the lane freed nothing. `pads`: THE PADS LATER ROUTES MUST REACH
    beside the arrays asked too (_cage_pads: another part's, by the moved copper or beneath an array), as balls are --
    the lanes' own remedies (route_lanes.lift_walls, kept_ways, the relayer) ask them; a fanout's do not. With them a
    SUPPLY PAD LEFT NO WAY (_ways_closed: no via site its layer reaches, no via of its net) -- one of those pads, or a
    row part's own pin -- is walled too: a lane lifted off one connector's walled pin and routed again free stood its
    via just behind the next pin of the row, a ground pin, and no question of the remedy's own saw that pin lose its
    only via site. `grid` (_caged_on's): False where a remedy SELECTS what it answers (kept_ways.find, lift_walls), the
    default where it checks what it made (walls_elsewhere).
    `pour`: A PLANE BALL THE MOVED COPPER CUTS OFF ITS POUR WITH NO WAY BACK is walled too (_pour_cut_made: on a
    piece of its net's pour other than the main one, on the main one before, and no track of the finest rung joining
    the piece to the main one on any layer) -- the step's grade counts it so (pour_cut_walled), and its remedies ask it
    as they ask a ball no way reaches. Named with the nets bordering its piece; `cut` (a set) is given their keys"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        b_out, b_in = (parse_kicad_pcb(b) if isinstance(b, str) else b for b in (after, before))
    after, before = (b if isinstance(b, str) else project for b in (after, before))
    rung = _cage_rung(b_out)
    mv = {i for i, nn in b_out.nets.items() if nn.name in set(moved)}
    segs = [s for s in b_out.segments if s.net_id in mv]
    vias = [v for v in b_out.vias if v.net_id in mv]

    near_nets = _nets_near(segs, vias, b_out.segments)
    fixed = _fixed_nets(b_out, after, bus)
    asked_ = dict(_cage_balls(b_out, refs, bus))
    pads_ = {}
    if pads:
        pads_ = _cage_pads(b_out, refs, bus, segs, vias)
        asked_.update(pads_)
    cand = {r: {p.pad_number: near_nets(p) for p in ps} for r, ps in asked_.items()}
    cand = {r: {n: d for n, d in v.items() if d} for r, v in cand.items()}
    crops = {r: _cropped(b_out, b_out.footprints[r]) for r in cand if cand[r]}
    reach = _cage_reach(b_out, bus)
    now = _caged_on(b_out, {r: list(v) for r, v in cand.items() if v}, fixed, rung, crops, reach=reach, grid=grid)
    # (a pad left no via site of its own -- walled_grade's question too, with `pads`: _sites_closed)
    sited = set()
    # (...and a pad left in a pocket, the other bare pads of its net lifted -- walled_grade's question too: _pocketed)
    pocket = set()
    # (...and a supply pad left no way -- no via site its layer reaches, no via of its net: _ways_closed -- of the pads
    # and of the row parts' own pins, no array's ball: walled_grade names it too)
    noway = set()
    if pads:
        sited = set(_sites_closed(b_out, {r: [n for n in v if f'{r}.{n}' not in now] for r, v in cand.items() if v},
                                  fixed, rung))
        pocket = set(_pocketed(b_out, {r: [n for n in v if f'{r}.{n}' not in now and f'{r}.{n}' not in sited]
                                       for r, v in cand.items() if v and r in pads_}, fixed, rung))
        noway = set(_ways_closed(b_out, {r: [n for n in v if f'{r}.{n}' not in set(now) | sited | pocket]
                                         for r, v in cand.items() if v and not is_array(b_out.footprints[r])},
                                 fixed, rung, crops))
    cut_ = _pour_cut_made(b_in, b_out, refs, bus, segs, vias, rung, fixed) if pour else {}
    if cut is not None:
        cut |= set(cut_)
    if not now and not sited and not pocket and not noway:
        return dict(cut_)
    by_r = lambda ks: {r: [k.split('.', 1)[1] for k in ks if k.split('.', 1)[0] == r] for r in crops}  # noqa: E731
    was = set(_caged_on(b_in, by_r(now), _fixed_nets(b_in, before, bus), rung, reach=reach, grid=grid)) if now else set()
    if sited:
        was |= set(_sites_closed(b_in, by_r(sited), _fixed_nets(b_in, before, bus), rung))
    if noway:
        was |= set(_ways_closed(b_in, by_r(noway), _fixed_nets(b_in, before, bus), rung))
    if pads_:
        # (A PAD WALLED BEFORE BY EITHER QUESTION is none the step walled: a lane routed again between two pads of one
        # net in a pocket parts them, and the one it leaves reads caged where it read in a pocket before -- named a
        # wall the lane made, its remedy was not kept)
        fixed_in = _fixed_nets(b_in, before, bus)
        padk = [k for k in list(now) + sorted(sited) + sorted(pocket) + sorted(noway) if k.split('.', 1)[0] in pads_]
        if padk:
            was |= set(_pocketed(b_in, by_r(padk), fixed_in, rung))
        if pocket:
            was |= set(_caged_on(b_in, by_r(pocket), fixed_in, rung, reach=reach, grid=grid))
    out = {}
    for k in list(now) + sorted(sited) + sorted(pocket) + sorted(noway):
        if k in was:
            continue
        r, n = k.split('.', 1)
        pad = next(p for p in b_out.footprints[r].pads if p.pad_number == n)
        order = sorted(cand[r][n], key=cand[r][n].get)

        def frees(drop):
            if k in noway:
                # (a way of its own -- a via site or its net's via -- the walling copper taken away)
                if only is None:
                    return not _ways_closed(b_out, {r: [n]}, fixed - set(drop), rung, crops)
                ids_ = set().union(*(only.get(b_out.nets[i].name, ()) for i in drop))
                return not _ways_closed(b_out, {r: [n]}, fixed, rung, crops, drop=ids_)
            if k in pocket:
                # (out of its pocket, the walling copper taken away)
                if only is None:
                    return not _pocketed(b_out, {r: [n]}, fixed - set(drop), rung)
                ids_ = set().union(*(only.get(b_out.nets[i].name, ()) for i in drop))
                return not _pocketed(b_out, {r: [n]}, fixed, rung, drop=ids_)
            if k in sited:
                # (a via site of its own within reach, the walling copper taken away)
                if only is None:
                    return _site_free(crops[r], pad, fixed - set(drop), rung)
                ids_ = set().union(*(only.get(b_out.nets[i].name, ()) for i in drop))
                c_ = copy.copy(crops[r])
                c_.segments = [s for s in c_.segments if id(s) not in ids_]
                c_.vias = [v for v in c_.vias if id(v) not in ids_]
                return _site_free(c_, pad, fixed, rung)
            # (the grade's own question, the far one too: a wall only the grade saw named no net to lift)
            if only is None:
                return not _caged_on(b_out, {r: [n]}, fixed - set(drop), rung, crops, reach=reach, grid=grid)
            ids_ = set().union(*(only.get(b_out.nets[i].name, ()) for i in drop))
            return not _caged_on(b_out, {r: [n]}, fixed, rung, crops, reach=reach, drop=ids_, grid=grid)
        who = next(([i] for i in order if frees([i])), None)
        if who is None:
            who = next((order[:j] for j in range(2, len(order) + 1) if frees(order[:j])), [])
        out[k] = [b_out.nets[i].name for i in who]
    for k, who in cut_.items():
        out.setdefault(k, who)
    return out


CAGE_VIEW, CAGE_STEP = 4.0, 0.025       # mm round the ball (check_reachability's --margin), the raster's cell
CAGE_FAR_CELLS = 2000                   # a far view's cells across, at most (its cell CAGE_STEP or coarser)
SCREEN_NEAR = 2.0                       # mm round a ball and its nearest far pad: where a way between them is looked for first (_far_caged)


def _cropped(pcb, foot):
    """PCB with only the copper within CAGE_VIEW (and a millimetre) of `foot`'s pads -- each ball's raster reads no
    more, and a board's every track read per ball per layer was most of the census's time (sdi_mipi_conv: 22 s)"""
    xs, ys = [p.global_x for p in foot.pads], [p.global_y for p in foot.pads]
    return _cropped_box(pcb, (min(xs) - CAGE_VIEW, min(ys) - CAGE_VIEW, max(xs) + CAGE_VIEW, max(ys) + CAGE_VIEW))


def _cropped_box(pcb, box):
    """PCB with only the copper within a millimetre of `box` (x0, y0, x1, y1) and the parts with a pad within 3 mm of
    it -- _cropped's, for a raster read over a box that is not one part's (ball_channel's far way, pour_channel)"""
    import copy
    x0, y0, x1, y1 = box[0] - 1.0, box[1] - 1.0, box[2] + 1.0, box[3] + 1.0
    c = copy.copy(pcb)
    c.segments = [s for s in pcb.segments if max(s.start_x, s.end_x) >= x0 and min(s.start_x, s.end_x) <= x1
                  and max(s.start_y, s.end_y) >= y0 and min(s.start_y, s.end_y) <= y1]
    c.vias = [v for v in pcb.vias if x0 <= v.x <= x1 and y0 <= v.y <= y1]
    c.footprints = {k: f for k, f in pcb.footprints.items()
                    if any(x0 - 3 <= p.global_x <= x1 + 3 and y0 - 3 <= p.global_y <= y1 + 3 for p in f.pads)}
    return c


def _tap_cells(view, w, h, step):
    """the cells of a cage raster (`view`, `w` x `h` cells of `step`) that hold a point of the grid the route step
    lays a supply pad's via on (routing_defaults.FINE_TAP_GRID_STEP, the board's own coordinates): A VIA SITE IS ONE OF
    THOSE POINTS. Read at any cell, a site between the lanes of three layers was a blob a twentieth of a millimetre
    across that held none of them: a via at its middle cleared everything, the grid's nearest points each stood 0.002
    mm inside a lane's clearance, the route step's plan gave the pad no via, and its net shipped open"""
    import numpy as np
    from routing_defaults import FINE_TAP_GRID_STEP as g
    m = np.zeros((h, w), dtype=bool)
    cx = [int((i * g - view[0]) / step) for i in range(int(math.ceil(view[0] / g)), int(math.floor(view[2] / g)) + 1)]
    cy = [int((j * g - view[1]) / step) for j in range(int(math.ceil(view[1] / g)), int(math.floor(view[3] / g)) + 1)]
    cx, cy = [c for c in cx if 0 <= c < w], [c for c in cy if 0 <= c < h]
    if cx and cy:
        m[np.ix_(cy, cx)] = True
    return m


class _CageCrop:
    """a board's copper as the cage test (grid_router.cage_test) reads it -- its segments and vias (each with its net
    and whether it is a wall for every ball: `keep`), its NPTH drills, its pads (on which copper layers, as
    placement.reachability's slack field stamps them; each pad's SHAPE as check_drc grades it -- the corner radius,
    and a custom pad's outlines) and the rule areas no track crosses -- built once for every ball of a crop; the net's
    own pads per net as asked"""

    def __init__(self, pcb, keep):
        import numpy as np
        from kicad_parser import pad_drill_capsule
        from net_queries import pad_on_layer
        if os.path.join(HERE, '..', 'py_placer') not in sys.path:
            sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
        from placement.reachability import rule_area_keepouts
        self.pcb = pcb
        self.layers = layers = list(pcb.board_info.copper_layers)
        li = {L: i for i, L in enumerate(layers)}
        sg = pcb.segments
        self.segs = np.array([(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2.0) for s in sg],
                             dtype=np.float64).reshape(-1, 5)
        self.seg_layer = np.array([li.get(s.layer, -1) for s in sg], dtype=np.int64)
        self.seg_net = np.array([s.net_id for s in sg], dtype=np.int64)
        self.seg_keep = np.array([bool(keep(s)) for s in sg], dtype=bool)
        vs = pcb.vias
        self.vias = np.array([(v.x, v.y, v.size / 2.0) for v in vs], dtype=np.float64).reshape(-1, 3)
        self.via_net = np.array([v.net_id for v in vs], dtype=np.int64)
        self.via_keep = np.array([bool(keep(v)) for v in vs], dtype=bool)
        from check_drc import pad_corner_radius
        holes, pads, masks, nets, polys, self.pad_of = [], [], [], [], [], []             # (`pad_of`: [row of `pads`] the pad)
        self.asks = max((getattr(p, 'local_clearance', None) or 0.0 for fp in pcb.footprints.values() for p in fp.pads), default=0.0)
        for fp in pcb.footprints.values():
            for p in fp.pads:
                if getattr(p, 'pad_type', '') == 'np_thru_hole':
                    if (p.drill or 0) > 0:
                        p1, p2, r_ = pad_drill_capsule(p)
                        holes.append((p1[0], p1[1], p2[0], p2[1], r_))
                    continue
                m = 0
                for i, L in enumerate(layers):
                    if pad_on_layer(p, L):
                        m |= 1 << i
                if not m:
                    continue
                rot = getattr(p, 'rect_rotation', 0.0) or 0.0
                if abs(rot) > 1e-9:
                    th = math.radians(-rot)
                    tilt, c_, s_ = 1.0, math.cos(th), math.sin(th)
                else:
                    tilt, c_, s_ = 0.0, 0.0, 0.0
                # (the pad's copper as check_drc grades it: a round ball round, not its square -- stamped square,
                # the site between four 0.23 mm balls of a 0.5 mm array had 0.101 of room for a via's 0.125 where
                # the copper leaves 0.149, and no ball of the array changed layers: one walled in)
                pads.append((p.global_x, p.global_y, p.size_x, p.size_y, math.hypot(p.size_x, p.size_y) / 2.0,
                             tilt, c_, s_, min(pad_corner_radius(p), p.size_x / 2.0, p.size_y / 2.0)))
                for poly in getattr(p, 'polygons', None) or ():
                    if len(poly) >= 3:
                        polys.append((len(pads) - 1, [(float(q[0]), float(q[1])) for q in poly]))
                masks.append(m)
                nets.append(p.net_id)
                self.pad_of.append(p)
        self.holes = np.array(holes, dtype=np.float64).reshape(-1, 5)
        self.pads = np.array(pads, dtype=np.float64).reshape(-1, 9)
        self.pad_mask = np.array(masks, dtype=np.int64)
        self.pad_net = np.array(nets, dtype=np.int64)
        self.pad_polys = polys
        self.keepouts = []
        for i, L in enumerate(layers):
            for poly, hs, tracks_ok, _v in rule_area_keepouts(pcb, L):
                if not tracks_ok:
                    self.keepouts.append((1 << i, [(float(q[0]), float(q[1])) for q in poly],
                                          [[(float(q[0]), float(q[1])) for q in h_] for h_ in (hs or ())]))
        self.net_pads = {}

    def npads(self, nid):
        """(x, y, the board layers each pad of net `nid` is read on -- every one through a drilled or *.Cu pad, else
        those it names) as arrays, or None where the board has no such net"""
        if nid not in self.net_pads:
            import numpy as np
            net_ = self.pcb.nets.get(nid)
            if net_ is None:
                self.net_pads[nid] = None
            else:
                xs, ys, ms = [], [], []
                for q in net_.pads:
                    thru = '*.Cu' in q.layers or (q.drill or 0) > 0
                    m = 0
                    for i, L in enumerate(self.layers):
                        if thru or L in q.layers:
                            m |= 1 << i
                    xs.append(q.global_x)
                    ys.append(q.global_y)
                    ms.append(m)
                self.net_pads[nid] = (np.array(xs, dtype=np.float64), np.array(ys, dtype=np.float64),
                                      np.array(ms, dtype=np.int64))
        return self.net_pads[nid]


def _caged(pcb, pad, track, via, clearance, arrays=None):
    """no track `track` wide gets from `pad` to the rest of its net within CAGE_VIEW of it, nor to the view's edge --
    changing layers where a via `via` wide fits on every layer or at a via of the net's own. check_reachability's
    question (placement.reachability: its slack field, its own-copper islands) at one width: each layer's room
    thresholded and labelled, the layers joined where a via goes, not a widest path. Two answers differ from its: the
    view's edge is always a way out (it takes the edge only when the view holds none of the net), and the net's own
    vias join layers here as its copper does -- check_reachability joins them only where a new via of its --via fits,
    and read main's imx6ulz U1.N4, escaped through its own 0.3 mm via, CAGED. Pours are not read: a foreign one is
    filled round what is laid, and a ball's own counts as no copper to reach.
    The raster and its walk are grid_router.cage_test's (compiled, cell for cell the slack field's). `pcb` the ball's
    walls (_walls), or with `arrays` (_CageCrop, its `keep` the walls' filter) the crop they are of"""
    import numpy as np
    rr_ = os.path.abspath(os.path.join(HERE, '..', 'rust_router'))
    if rr_ not in sys.path:
        sys.path.insert(0, rr_)
    try:
        from grid_router import cage_test
    except ImportError as exc:
        raise SystemExit(f'route_bus: grid_router has no cage_test ({exc}) -- rebuild it: python3 build_router.py')
    from routing_defaults import FINE_TAP_GRID_STEP as g
    a = arrays if arrays is not None else _CageCrop(pcb, lambda o: True)
    nid, step = pad.net_id, CAGE_STEP
    view = (pad.global_x - CAGE_VIEW, pad.global_y - CAGE_VIEW, pad.global_x + CAGE_VIEW, pad.global_y + CAGE_VIEW)
    w = int(math.ceil((view[2] - view[0]) / step))
    h = int(math.ceil((view[3] - view[1]) / step))
    layers = a.layers
    home = next((L for L in layers if L in pad.layers), layers[0])
    order = [layers.index(home)] + [i for i, L in enumerate(layers) if L != home]
    room = max(view[2] - view[0], view[3] - view[1])
    # (the route step's tap grid: the via sites, _tap_cells)
    cx = [int((i * g - view[0]) / step) for i in range(int(math.ceil(view[0] / g)), int(math.floor(view[2] / g)) + 1)]
    cy = [int((j * g - view[1]) / step) for j in range(int(math.ceil(view[1] / g)), int(math.floor(view[3] / g)) + 1)]
    cx, cy = [c for c in cx if 0 <= c < w], [c for c in cy if 0 <= c < h]
    if not (cx and cy):
        cx, cy = [], []
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    np_ = a.npads(nid)
    if np_ is None:
        npads = np.zeros((0, 3), dtype=np.int64)
    else:
        npads = np.stack([((np_[0] - view[0]) / step).astype(np.int64), ((np_[1] - view[1]) / step).astype(np.int64),
                          np_[2]], axis=1)
    return cage_test(view, w, h, step, order, a.segs, a.seg_layer, a.seg_net, a.seg_keep, a.vias, a.via_net,
                     a.via_keep, a.holes, a.pads, a.pad_mask, a.pad_net, a.pad_polys, a.keepouts, int(nid),
                     float(clearance),
                     float(track), float(via), room, 2.0 * room + 1.0, cx, cy, sx, sy, npads)


def ball_way(pcb, pad, fixed, rung, with_path=False, sites=1):
    """((x, y), layer): the via site `pad` escapes by on `pcb`, `fixed`'s copper the walls -- the nearest point its own
    layer reaches with a track of `rung` where a via of `rung` fits on every layer, one off the pad's copper first (a
    site in the pad by a millimetre's handicap); None when there is none in the cage's view. _caged's raster.
    `with_path`: ((x, y), layer, [points]) -- and the way there on its layer, from the ball to the site, its turns.
    `sites` (with `with_path`) over one: a LIST of up to that many such ways, the nearest first, each site a via's
    width or more from every one before it"""
    import numpy as np
    from kicad_parser import is_immutable_copper
    via = rung[1]
    walls = _walls(_cropped(pcb, pcb.footprints[pad.component_ref]), fixed, pad.net_id, is_immutable_copper)
    step = CAGE_STEP
    view = (pad.global_x - CAGE_VIEW, pad.global_y - CAGE_VIEW, pad.global_x + CAGE_VIEW, pad.global_y + CAGE_VIEW)
    room = _site_room(walls, pad, rung, view)
    if room is None:
        return None
    home, reg, ys, xs, px, py = room
    if not len(xs):
        return None
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    import pairs as _pairs
    in_pad = _pairs.in_pad(px, py, pad)
    # (the nearest site along the WAY there -- the free cells' walk from the ball, an 8-way breadth-first search --
    # not across: the nearest across lay back inside the array round the end of a fanout's run, 1.2 mm from the ball
    # and a 3 mm walk, where one outside the array's face stood along the way)
    import collections as _col
    H_, W_ = reg.shape
    prev = {(sy, sx): None}
    dist = {(sy, sx): 0}
    q = _col.deque([(sy, sx)])
    while q:
        c_ = q.popleft()
        for dy_, dx_ in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n_ = (c_[0] + dy_, c_[1] + dx_)
            if 0 <= n_[0] < H_ and 0 <= n_[1] < W_ and reg[n_] and n_ not in prev:
                prev[n_] = c_
                dist[n_] = dist[c_] + 1
                q.append(n_)
    walk = np.array([dist.get((int(y_), int(x_)), 10 ** 9) for y_, x_ in zip(ys, xs)], float) * step
    cost = walk + in_pad * 1.0
    i = int(np.argmin(cost))
    if not with_path:
        return (float(px[i]), float(py[i])), home

    def way_to(i):
        # (the way itself, kept at its turns -- the site may lie round the end of a fanout's run the straight line
        # from the ball crosses)
        goal = (int(ys[i]), int(xs[i]))
        cells, c_ = [], goal
        while c_ is not None and c_ in prev:
            cells.append(c_)
            c_ = prev[c_]
        cells.reverse()
        pts = [(pad.global_x, pad.global_y)]
        for k_ in range(1, len(cells) - 1):
            d0 = (cells[k_][0] - cells[k_ - 1][0], cells[k_][1] - cells[k_ - 1][1])
            d1 = (cells[k_ + 1][0] - cells[k_][0], cells[k_ + 1][1] - cells[k_][1])
            if d0 != d1:
                pts.append((float(view[0] + (cells[k_][1] + 0.5) * step),
                            float(view[1] + (cells[k_][0] + 0.5) * step)))
        pts.append((float(px[i]), float(py[i])))
        return (float(px[i]), float(py[i])), home, pts
    if sites <= 1:
        return way_to(i)
    out, taken = [], []
    for j in np.argsort(cost, kind='stable'):
        if cost[j] >= 10 ** 8 or len(out) >= sites:
            break
        if all(math.hypot(px[j] - x_, py[j] - y_) >= via for x_, y_ in taken):
            taken.append((float(px[j]), float(py[j])))
            out.append(way_to(int(j)))
    return out


def _site_room(walls, pad, rung, view):
    """THE VIA SITES `pad` ESCAPES BY in `view`, on `walls` (_walls' board: the pad's walls and its own net's copper):
    (its layer, the free cells of that layer joined to the pad -- room for a track of `rung` and a cell to spare, as
    _caged asks -- and the cells (ys, xs) of them, and their centres (px, py), where a via of `rung` fits on every
    layer at a point of the route step's tap grid); None when the pad's own cell has no room. _caged's raster
    (placement.reachability's slack field), read by ball_way and _site_free alike"""
    import numpy as np
    from scipy import ndimage
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, via, clearance = rung
    step = CAGE_STEP
    layers = list(walls.board_info.copper_layers)
    home = next((L for L in layers if L in pad.layers), layers[0])
    free, via_ok, items = None, None, field_items(walls)
    for L in [home] + [L for L in layers if L != home]:
        s, _o, D = slack_field(walls, pad.net_id, L, view, clearance, None, step, upto=max(track, via) / 2.0 + step, items=items)
        # (a cell to spare, as _caged asks: the site is one a via is then laid at)
        free = s >= track + 2 * step if free is None else free
        via_ok = (D >= via / 2.0 + step) if via_ok is None else via_ok & (D >= via / 2.0 + step)
    via_ok &= _tap_cells(view, free.shape[1], free.shape[0], step)
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    lab, _n = ndimage.label(free)
    if not lab[sy, sx]:
        return None
    reg = lab == lab[sy, sx]
    ys, xs = np.nonzero(reg & via_ok)
    return home, reg, ys, xs, view[0] + (xs + 0.5) * step, view[1] + (ys + 0.5) * step


def _site_reach(rung):
    """how far off a pad's copper its own via may stand (_sites_closed): a via's width and its clearance, at `rung` --
    the via in the pad, or one beside it whose stub runs no further than the via is wide. The fanout escapes a pad by
    a via there (a four-sided package's via drop, a ball's dog-bone), and the route step's tap first looks there"""
    return rung[1] + rung[2]


def _layer_change(pcb, pad, poured, reach):
    """whether `pad`'s first join is ONE VIA: it stands on one copper layer, and its net's nearest other pad -- the
    join the route step's tree makes first (a tree over the net's pads by length always holds each pad's nearest) --
    stands on none of it, within `reach` (_site_reach) of its copper: the two pads joined by a via between them (a
    supply pin and its decoupler beneath it). A pad whose nearest lies further off may run on its own layer to a via
    anywhere on the way (a pair's leg to a connector on the far side), and is not asked. Nor one whose join has
    made the change already (_via_on_copper, of it or its near pad) or is laid some other way -- the two pads one
    piece of copper, however far off its via: a pin and the resistor under it joined by way of a connector five
    millimetres off read walled in on a board that had their net whole --, nor a poured net's pad: its pour joins it
    (plane_balls_grade's question)"""
    from net_queries import pad_on_layer
    from check_drc import point_to_pad_distance
    if not pad.net_id or pad.net_id in poured or pad.net_id not in pcb.nets or (pad.drill or 0) > 0:
        return False
    cu = [L for L in pcb.board_info.copper_layers if pad_on_layer(pad, L)]
    if len(cu) != 1:
        return False
    me = (pad.component_ref, str(pad.pad_number))
    others = [q for q in pcb.nets[pad.net_id].pads
              if (q.component_ref, str(q.pad_number)) != me and getattr(q, 'pad_type', '') != 'np_thru_hole']
    if not others:
        return False
    near = min(others, key=lambda q: math.hypot(q.global_x - pad.global_x, q.global_y - pad.global_y))
    if pad_on_layer(near, cu[0]):
        return False
    # (copper to copper: the near pad's centre off this one's copper, less its own half -- its short side's)
    if point_to_pad_distance(near.global_x, near.global_y, pad) - min(near.size_x, near.size_y) / 2.0 > reach:
        return False
    # (the change made: a via of its net on the copper that runs on from it, or from its near pad -- a ball's dog-bone
    # its decoupler beneath reaches on its own layer, the cage test's question then)
    return not (_via_on_copper(pcb, pad) or _via_on_copper(pcb, near) or _one_piece(pcb, pad, near))


def _one_piece(pcb, pad, near):
    """whether the pads `pad` and `near` of one net are ONE PIECE OF COPPER on `pcb` (field_ties.one_piece: by way of
    the net's other pads too)"""
    import field_ties
    nid = pad.net_id
    return field_ties.one_piece(pcb, nid, [pad, near], [s for s in pcb.segments if s.net_id == nid],
                                [v for v in pcb.vias if v.net_id == nid],
                                [z for z in pcb.zones or () if z.net_id == nid])


def _copper_from(pcb, pad):
    """[(x, y)] `pad` and the points that the copper running on from it comes to: its net's segments piece by piece, as
    walls_made's way_out follows them, within CAGE_VIEW of it"""
    pts, r0 = [(pad.global_x, pad.global_y)], max(pad.size_x, pad.size_y) / 2
    left = [s for s in pcb.segments if s.net_id == pad.net_id
            and max(abs(s.start_x - pad.global_x), abs(s.start_y - pad.global_y),
                    abs(s.end_x - pad.global_x), abs(s.end_y - pad.global_y)) < CAGE_VIEW]
    grew = True
    while grew and left:
        grew = False
        for s in list(left):
            ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
            if any(math.hypot(q[0] - e[0], q[1] - e[1]) <= (r0 if i == 0 else 1e-3)
                   for i, q in enumerate(pts) for e in ends):
                pts += ends
                left.remove(s)
                grew = True
    return pts


def _leaves_by(pcb, pad):
    """the side of its part, past the outermost pads, that the copper running on from `pad` comes out by: 0 to 3; None
    where it does not"""
    xs, ys = zip(*((p.global_x, p.global_y) for p in pcb.footprints[pad.component_ref].pads))
    far, side = max((d, k) for x, y in _copper_from(pcb, pad) for k, d in enumerate((min(xs) - x, x - max(xs), min(ys) - y, y - max(ys))))
    return side if far > 1e-3 else None


def _via_on_copper(pcb, pad):
    """whether a via of `pad`'s net stands on the copper that runs on from it, within CAGE_VIEW of it"""
    pts, r0 = _copper_from(pcb, pad), max(pad.size_x, pad.size_y) / 2
    own_v = [v for v in pcb.vias if v.net_id == pad.net_id and abs(v.x - pad.global_x) < CAGE_VIEW
             and abs(v.y - pad.global_y) < CAGE_VIEW]
    return any(math.hypot(v.x - q[0], v.y - q[1]) <= v.size / 2.0 + (r0 if i == 0 else 0.0)
               for v in own_v for i, q in enumerate(pts))


def _site_free(pcb, pad, fixed, rung):
    """whether `pad` has a via site of its own on `pcb` (`fixed`'s copper the walls, as the cage test's): a point of
    the route step's tap grid within _site_reach of its copper, reached on its own layer, where a via of `rung` fits on
    every layer. The raster a view round the pad that holds every wall within a via's clearance of such a site"""
    from kicad_parser import is_immutable_copper
    from check_drc import point_to_pad_distance
    reach = _site_reach(rung)
    g = math.hypot(pad.size_x, pad.size_y) / 2.0 + reach + rung[1] / 2.0 + rung[2] + rung[0] + 4 * CAGE_STEP
    view = (pad.global_x - g, pad.global_y - g, pad.global_x + g, pad.global_y + g)
    m = g + 1.0
    c = copy.copy(pcb)
    c.segments = [s for s in pcb.segments if max(s.start_x, s.end_x) >= view[0] - 1 and
                  min(s.start_x, s.end_x) <= view[2] + 1 and max(s.start_y, s.end_y) >= view[1] - 1 and
                  min(s.start_y, s.end_y) <= view[3] + 1]
    c.vias = [v for v in pcb.vias if abs(v.x - pad.global_x) <= m and abs(v.y - pad.global_y) <= m]
    c.footprints = {k: f for k, f in pcb.footprints.items()
                    if any(abs(p.global_x - pad.global_x) <= m + 3 and abs(p.global_y - pad.global_y) <= m + 3
                           for p in f.pads)}
    room = _site_room(_walls(c, fixed, pad.net_id, is_immutable_copper), pad, rung, view)
    if room is None:
        return False
    return any(point_to_pad_distance(float(x), float(y), pad) <= reach + 1e-9 for x, y in zip(room[4], room[5]))


def _sites_closed(pcb, keys, fixed, rung):
    """['REF.PAD'] of `keys` ({ref: [pad number]}) LEFT NO VIA SITE OF THEIR OWN on `pcb`, `fixed`'s copper the walls:
    each makes its first join by one via (_layer_change), and no via fits within _site_reach of its copper. Such a
    pad is no cage -- its own layer may run on round the lanes to a via far off -- but its join is that via:
    a four-sided package's pad between two pairs a later step lays from its neighbours, every site beside it under a
    bus's lanes on two inner layers, had its via dropped by the fanout and shipped open"""
    poured = {z_.net_id for z_ in (pcb.zones or ()) if z_.net_id}
    reach = _site_reach(rung)
    out = []
    for r, nums in keys.items():
        foot = pcb.footprints.get(r)
        if foot is None:
            continue
        by_num = {str(p.pad_number): p for p in foot.pads}
        for n in nums:
            pad = by_num.get(str(n))
            if pad is not None and _layer_change(pcb, pad, poured, reach) and not _site_free(pcb, pad, fixed, rung):
                out.append(f'{r}.{n}')
    return out


def _kept_copper(o):
    """copper marked by its uuid as told to the lanes and none of the board's (nothing marks any at present)"""
    return str(getattr(o, 'uuid', '') or '').startswith('kept-')


def _poured_layers(pcb):
    """{net id: the copper layers a pour of it stands on} on `pcb`"""
    out = collections.defaultdict(set)
    for z_ in pcb.zones or ():
        if z_.net_id:
            out[z_.net_id].add(z_.layer)
    return out


def _supply_pad(pcb, p, poured, own=None):
    """whether pad `p` is a SUPPLY PAD whose way is a via: on a poured net (`poured`: _poured_layers) with no pour on
    any of its layers, a surface pad (no drill, no *.Cu), its net of two pads or more, and no copper of its net joining
    it (field_ties.joined: a via in it, a track ending on it -- the copper the lanes are told it keeps left out).
    `own`: _own_copper's, by a caller that asks about many pads of the board"""
    import field_ties
    if not p.net_id or p.net_id not in poured or p.net_id not in pcb.nets or (p.drill or 0) > 0 \
            or '*.Cu' in p.layers or p.pad_type == 'np_thru_hole' or poured[p.net_id] & set(p.layers) \
            or len(pcb.nets[p.net_id].pads) < 2:
        return False
    return not field_ties.joined(pcb, p, own or _own_copper(pcb))


def _own_copper(pcb):
    """field_ties.copper_by_net of `pcb`, without the copper the lanes are told it keeps"""
    import field_ties
    real = copy.copy(pcb)
    real.segments = [s for s in pcb.segments if not _kept_copper(s)]
    real.vias = [v for v in pcb.vias if not _kept_copper(v)]
    return field_ties.copper_by_net(real)


def _way_reached(walls, pad, rung, view, band):
    """whether `pad` reaches A VIA SITE or a via of its own net on its own layer in `view`, on `walls` (_walls' board):
    _site_room's raster, the cells within `band` of the view's edge no room -- the walls past the edge are not drawn,
    and a site there may stand on one"""
    import numpy as np
    from scipy import ndimage
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, via, clearance = rung
    step = CAGE_STEP
    layers = list(walls.board_info.copper_layers)
    home = next((L for L in layers if L in pad.layers), layers[0])
    free, via_ok, items = None, None, field_items(walls)
    for L in [home] + [L for L in layers if L != home]:
        s, _o, D = slack_field(walls, pad.net_id, L, view, clearance, None, step, upto=max(track, via) / 2.0 + step, items=items)
        free = s >= track + 2 * step if free is None else free
        via_ok = (D >= via / 2.0 + step) if via_ok is None else via_ok & (D >= via / 2.0 + step)
    h, w = free.shape
    nb = int(math.ceil(band / step)) if band > 0 else 0
    if nb:
        free[:nb, :] = free[h - nb:, :] = False
        free[:, :nb] = free[:, w - nb:] = False
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    lab, _n = ndimage.label(free)
    if not (0 <= sy < h and 0 <= sx < w) or not lab[sy, sx]:
        return False
    reg = lab == lab[sy, sx]
    if (reg & via_ok & _tap_cells(view, w, h, step)).any():
        return True
    # (...or a via of its own net its layer reaches -- or a plated pad of its net: either joins the layers already)
    own = [(v.x, v.y) for v in walls.vias if v.net_id == pad.net_id and not _kept_copper(v)] + \
        [(q.global_x, q.global_y) for q in walls.nets[pad.net_id].pads if (q.drill or 0) > 0 and q is not pad]
    for x, y in own:
        cx, cy = int((x - view[0]) / step), int((y - view[1]) / step)
        if 0 <= cy < h and 0 <= cx < w and reg[cy, cx]:
            return True
    return False


def _supply_way(pcb, pad, fixed, rung, crop=None):
    """WHETHER SUPPLY PAD `pad` HAS A WAY on `pcb`, `fixed`'s copper the walls (as the cage test's): a via site its own
    layer reaches with a track of `rung` -- a point of the route step's tap grid where a via of `rung` fits on every
    layer -- or a via of its own net it reaches, within the cage's view (CAGE_VIEW) of it. A poured net's pad is joined
    by a via to its pour on another layer, and the view's edge is no way for it: a capacitor's rail pad under an array,
    the field's inner teeth of three lanes across its one free site, read free by the cage test (its way to the
    view's edge) and shipped open; a connector's ground pin, a lane's via standing just behind its inner end and the
    lane's run over its line, likewise. Asked first in a small view round the pad (most pads have a site within a
    millimetre), the whole view only where that finds none. `crop`: _cropped(pcb, the pad's part), reused"""
    from kicad_parser import is_immutable_copper
    track, via, clearance = rung
    if crop is None:
        crop = _cropped(pcb, pcb.footprints[pad.component_ref])
    band = via / 2.0 + clearance + 2 * CAGE_STEP
    g = math.hypot(pad.size_x, pad.size_y) / 2.0 + via + 2 * clearance + track + band
    view = (pad.global_x - g, pad.global_y - g, pad.global_x + g, pad.global_y + g)
    m = g + 1.0
    c = copy.copy(crop)
    c.segments = [s for s in crop.segments if max(s.start_x, s.end_x) >= view[0] - 1 and
                  min(s.start_x, s.end_x) <= view[2] + 1 and max(s.start_y, s.end_y) >= view[1] - 1 and
                  min(s.start_y, s.end_y) <= view[3] + 1]
    c.vias = [v for v in crop.vias if abs(v.x - pad.global_x) <= m and abs(v.y - pad.global_y) <= m]
    c.footprints = {k: f for k, f in crop.footprints.items()
                    if any(abs(p.global_x - pad.global_x) <= m + 3 and abs(p.global_y - pad.global_y) <= m + 3
                           for p in f.pads)}
    if _way_reached(_walls(c, fixed, pad.net_id, is_immutable_copper), pad, rung, view, band):
        return True
    view = (pad.global_x - CAGE_VIEW, pad.global_y - CAGE_VIEW, pad.global_x + CAGE_VIEW, pad.global_y + CAGE_VIEW)
    return _way_reached(_walls(crop, fixed, pad.net_id, is_immutable_copper), pad, rung, view, 0.0)


def _ways_closed(pcb, keys, fixed, rung, crops=None, drop=None):
    """['REF.PAD'] of `keys` ({ref: [pad number]}) that are SUPPLY PADS (_supply_pad) WITH NO WAY on `pcb`, `fixed`'s
    copper the walls (_supply_way; `crops`: {ref: _cropped}, reused; `drop`: ids of copper of `pcb` no wall)"""
    poured, own = _poured_layers(pcb), _own_copper(pcb)
    out = []
    for r, nums in keys.items():
        foot = pcb.footprints.get(r)
        if foot is None:
            continue
        by_num = {str(p.pad_number): p for p in foot.pads}
        crop = None
        for n in nums:
            pad = by_num.get(str(n))
            if pad is None or not _supply_pad(pcb, pad, poured, own):
                continue
            if crop is None:
                crop = crops[r] if crops and r in crops else _cropped(pcb, foot)
                if drop:
                    crop = copy.copy(crop)
                    crop.segments = [s for s in crop.segments if id(s) not in drop]
                    crop.vias = [v for v in crop.vias if id(v) not in drop]
            if not _supply_way(pcb, pad, fixed, rung, crop=crop):
                out.append(f'{r}.{n}')
    return out


def _by_ref(keys):
    """{ref: [pad number]} of ['REF.PAD']"""
    out = collections.defaultdict(list)
    for k in keys:
        out[k.split('.', 1)[0]].append(k.split('.', 1)[1])
    return dict(out)


def _bare_pad(pcb, q, own=None):
    """whether pad `q` is BARE: a surface pad no copper of its net joins (field_ties.joined, `own` its) -- a pad later
    routes must reach, which joins nothing on"""
    import field_ties
    return not (q.drill or 0) and '*.Cu' not in q.layers and q.pad_type != 'np_thru_hole' and not field_ties.joined(pcb, q, own)


def _pocketed(pcb, keys, fixed, rung, drop=None):
    """['REF.PAD'] of `keys` ({ref: [pad number]}) LEFT IN A POCKET on `pcb`, `fixed`'s copper the walls (`drop`: ids
    of copper of `pcb` no wall, as _caged_on's): the cage test of its view (_caged) asked with the OTHER BARE PADS OF
    ITS NET lifted (_bare_pad) -- a pad later routes must reach, as this one is, and no copper that reaches on. The
    cage test takes any copper of the pad's net it reaches for the rest of the net: two decoupling capacitors side
    by side between a memory bus's arrays, a rail's pads of the two side by side and the ground's beside them, the
    bus's lanes closing round the spot on every layer with no via site left in it, each pad reached its neighbour of
    its net and read free -- a poured net's pad asks that test alone, its pour's to join -- and the rail and the
    ground shipped open at all four. Asked only of a pad with such a pad of its net in its view, and not of one whose
    every other pad of its net is such a pad there: that net may close in the view, the cage test's own question"""
    from kicad_parser import is_immutable_copper
    gone = (lambda o: id(o) in drop) if drop else (lambda o: False)
    keep = lambda o: not gone(o) and (o.net_id in fixed or is_immutable_copper(o) or _peer(o))      # noqa: E731
    import field_ties
    bare, own = {}, field_ties.copper_by_net(pcb)
    out = []
    for r, nums in keys.items():
        foot = pcb.footprints.get(r)
        if foot is None:
            continue
        crop = None
        by_num = {str(p.pad_number): p for p in foot.pads}
        for n in nums:
            p = by_num.get(str(n))
            if p is None or not p.net_id or p.net_id not in pcb.nets or (p.drill or 0) or '*.Cu' in p.layers:
                continue
            others = [q for q in pcb.nets[p.net_id].pads if q is not p and q.pad_type != 'np_thru_hole']
            near = [q for q in others if abs(q.global_x - p.global_x) <= CAGE_VIEW
                    and abs(q.global_y - p.global_y) <= CAGE_VIEW]
            for q in near:
                if id(q) not in bare:
                    bare[id(q)] = _bare_pad(pcb, q, own)
            lift = [q for q in near if bare[id(q)]]
            if not lift or len(lift) == len(others):
                continue
            if crop is None:
                crop = _cropped(pcb, foot)
            ids_ = {id(q) for q in lift}
            c_ = copy.copy(crop)
            c_.footprints = {k: f for k, f in crop.footprints.items()}
            for k, f in crop.footprints.items():
                if any(id(q) in ids_ for q in f.pads):
                    f_ = copy.copy(f)
                    f_.pads = [q for q in f.pads if id(q) not in ids_]
                    c_.footprints[k] = f_
            if _caged(c_, p, *rung, arrays=_CageCrop(c_, keep)):
                out.append(f'{r}.{n}')
    return out


CHANNEL_SHORT = 100.0   # (ball_channel) a cell of the way with no room for a track as laid, by what it is short
CHANNEL_VIA = 1.0       # (ball_channel) a change of layer on the way, in mm of it
CHANNEL_CROSS = 10 * CHANNEL_SHORT     # (pour_channel) a cell of a lane's copper the pour's way crosses, by mm of it


def ball_channel(pcb, pad, fixed, rung, soft, far=None, spare=None):
    """THE WAY OUT OF ball `pad` BETWEEN THE LANES, on `pcb` with `fixed`'s copper the walls: from the ball's own copper
    to what the cage test asks it to reach (_caged: the rest of its net in its view, else the view's edge), over the
    cells a track of `rung` fits with the copper of `soft` gone ({id of a track or via of `pcb`: its lane} -- what a
    remedy can lay again) and never across a piece of that copper: two lanes PART round a way between them and keep
    their shape, a lane crossed has to go round the way's end. Of such ways the one through the least room that has to
    be made -- a cell with no room for the track as laid is dearer by what it is short (CHANNEL_SHORT), the ball's own
    copper next to free -- so it follows its stub to the end and goes on between the two lanes that close past it.
    (Room as laid is a track's and a raster cell to spare: a lane is laid a hair over the clearance, and one that
    stands the bare clearance off the way is routed again all the same.)
    Layers change where a via of `rung` fits on every layer as laid (CHANNEL_VIA) or at a via of the net's own.
    _caged's raster and its targets. A walled ball's via site alone, reserved, kept nothing open where the wall stood
    past it: a ball of an array's second row, its stub out between two lanes that ran on side by side a track's width
    short of a track's room.
    `far` (the pads of the ball's net off its part) and `spare`: THE WAY ASKED AS THE GRID ASKS IT, a remedy's second
    pass (kept_ways.find, route_lanes.lift_walls) for a ball the route grid's check walls in and the raster frees
    (_caged_on's `grid`). The far question's box -- the ball, its part and those pads, a view round them -- and no way
    out by its edge, as _far_caged asks it: in the near view such a ball's way reached the view's edge inside the pocket
    the lanes close a few millimetres on, and asked no lane to move. `spare` the room a cell of the way keeps past a
    track (and a via site past a via), else a raster cell: the route grid's screen margin (_grid_spare), with which
    every grid point nearest the way is free -- a way through an exact fit no grid point lies in is none for the route
    step. A ball whose net has no pad off its part is asked in its near view, `spare` kept.
    {'lines': [(p, q, layer)] the way from the end of the ball's own copper on, 'vias': [(x, y)] its changes of layer,
    'lanes': the lanes of `soft` a track along it is short of its clearance to, the nearest the ball first, 'short':
    the mm of it with no room as laid, 'end': 'net' or 'edge'}; None where there is no such way"""
    import heapq
    import numpy as np
    from kicad_parser import is_immutable_copper
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, via, clearance = rung
    if far:
        part_ = pcb.footprints[pad.component_ref].pads
        xs_ = [pad.global_x] + [o.global_x for o in far] + [p_.global_x for p_ in part_]
        ys_ = [pad.global_y] + [o.global_y for o in far] + [p_.global_y for p_ in part_]
        fview = (min(xs_) - CAGE_VIEW, min(ys_) - CAGE_VIEW, max(xs_) + CAGE_VIEW, max(ys_) + CAGE_VIEW)
        walls = _walls(_cropped_box(pcb, fview), fixed, pad.net_id, is_immutable_copper)
    else:
        walls = _walls(_cropped(pcb, pcb.footprints[pad.component_ref]), fixed, pad.net_id, is_immutable_copper)
    hard, lanes = copy.copy(walls), copy.copy(walls)
    hard.segments = [s for s in walls.segments if id(s) not in soft]
    hard.vias = [v for v in walls.vias if id(v) not in soft]
    lanes.segments = [s for s in walls.segments if id(s) in soft]
    lanes.vias = [v for v in walls.vias if id(v) in soft]
    lanes.footprints = {}
    if not lanes.segments and not lanes.vias:
        return None
    nid, step = pad.net_id, CAGE_STEP
    view = (pad.global_x - CAGE_VIEW, pad.global_y - CAGE_VIEW, pad.global_x + CAGE_VIEW, pad.global_y + CAGE_VIEW)
    if far:
        view = fview
    layers = list(pcb.board_info.copper_layers)
    home = next((L for L in layers if L in pad.layers), layers[0])
    layers = [home] + [L for L in layers if L != home]
    spare_ = step if spare is None else spare
    need, vneed = track / 2.0 + spare_, via / 2.0 + spare_
    ok, price, own, room, hroom = [], [], [], [], []
    fields = [(w_, field_items(w_)) for w_ in (hard, lanes)]
    for L in layers:
        # (the room as laid: the less of what the standing copper leaves and what the lanes do)
        (_s, oh, Dh), (_s, ol, Dl) = (slack_field(w_, nid, L, view, clearance, None, step, upto=max(need, vneed), items=i_) for w_, i_ in fields)
        o, D = oh | ol, np.minimum(Dh, Dl)
        ok.append(((Dh >= track / 2.0) | o) & (Dl > -0.5))      # (slack_field's own mark of a cell on copper: -1)
        price.append(np.where(o, 0.01, 1.0 + CHANNEL_SHORT * np.clip((need - D) / (need + clearance), 0.0, 1.0)))
        own.append(o)
        room.append(D)
        hroom.append(Dh)
    h, w = ok[0].shape
    # (A CHANGE OF LAYER WHERE THE CAGE TEST TAKES ONE: a cell of the route step's tap grid with a via's room and a
    # cell to spare on every layer -- _caged's own via site. Taken anywhere the bare room was, the way changed layer
    # off that grid where neither the test that walled the ball nor a later route step puts a via: its lanes were
    # read as asked to move none of them, nothing was lifted, and the ball shipped walled in)
    from routing_defaults import FINE_TAP_GRID_STEP as g_
    tap_ = np.zeros((h, w), dtype=bool)
    tx_ = [c for c in (int((i * g_ - view[0]) / step) for i in range(int(math.ceil(view[0] / g_)),
                                                                     int(math.floor(view[2] / g_)) + 1)) if 0 <= c < w]
    ty_ = [c for c in (int((j * g_ - view[1]) / step) for j in range(int(math.ceil(view[1] / g_)),
                                                                     int(math.floor(view[3] / g_)) + 1)) if 0 <= c < h]
    if tx_ and ty_:
        tap_[np.ix_(ty_, tx_)] = True
    # (a site the lanes crowd is one as a cell of track is: taken, dearer by what the lanes leave it short of -- as
    # they leave a track short over a via's width -- and the lanes it is short of are asked to part round it. Taken
    # only where room was, a ball beside its own via site took a way 4 mm long between the lanes instead)
    via_ok = tap_ & np.logical_and.reduce([Dh >= vneed for Dh in hroom])
    vroom = np.minimum.reduce(room)
    via_hop = CHANNEL_VIA + CHANNEL_SHORT * via * np.clip((vneed - vroom) / (vneed + clearance), 0.0, 1.0)
    own_via = set()
    for v in walls.vias:
        cx, cy = int((v.x - view[0]) / step), int((v.y - view[1]) / step)
        if v.net_id == nid and 0 <= cx < w and 0 <= cy < h:
            own_via.add((cy, cx))
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    if not (0 <= sy < h and 0 <= sx < w) or not own[0][sy, sx]:
        return None
    # the ball's own island (its net's copper joined through its own vias), and the targets: the rest of its net, the
    # view's edge
    isl = [np.zeros((h, w), dtype=bool) for _L in layers]
    todo = [(0, sy, sx)]
    isl[0][sy, sx] = True
    while todo:
        li, y, x = todo.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            y1, x1 = y + dy, x + dx
            if 0 <= y1 < h and 0 <= x1 < w and own[li][y1, x1] and not isl[li][y1, x1]:
                isl[li][y1, x1] = True
                todo.append((li, y1, x1))
        if (y, x) in own_via:
            for lj in range(len(layers)):
                if own[lj][y, x] and not isl[lj][y, x]:
                    isl[lj][y, x] = True
                    todo.append((lj, y, x))
    edge = np.zeros((h, w), dtype=bool)
    if not far:
        edge[0, :] = edge[-1, :] = edge[:, 0] = edge[:, -1] = True
    tgt = [(o & ~i_) | (edge & k_) for o, i_, k_ in zip(own, isl, ok)]
    dist, prev, heap, end = {(0, sy, sx): 0.0}, {(0, sy, sx): None}, [(0.0, 0, sy, sx)], None
    while heap:
        d, li, y, x = heapq.heappop(heap)
        if d > dist.get((li, y, x), 9e18):
            continue
        if tgt[li][y, x]:
            end = (li, y, x)
            break
        okL, prL = ok[li], price[li]
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            y1, x1 = y + dy, x + dx
            # (no step across a corner two walls meet at: the cage test's regions are joined by their sides)
            if not (0 <= y1 < h and 0 <= x1 < w) or not okL[y1, x1] or (dy and dx and not (okL[y, x1] and okL[y1, x])):
                continue
            d1 = d + step * (1.41421356 if dy and dx else 1.0) * prL[y1, x1]
            if d1 < dist.get((li, y1, x1), 9e18):
                dist[(li, y1, x1)], prev[(li, y1, x1)] = d1, (li, y, x)
                heapq.heappush(heap, (d1, li, y1, x1))
        hop = 0.0 if (y, x) in own_via else float(via_hop[y, x]) if via_ok[y, x] else None
        if hop is not None:
            for lj in range(len(layers)):
                if lj != li and ok[lj][y, x] and d + hop < dist.get((lj, y, x), 9e18):
                    dist[(lj, y, x)], prev[(lj, y, x)] = d + hop, (li, y, x)
                    heapq.heappush(heap, (d + hop, lj, y, x))
    if end is None:
        return None
    cells = []
    while end is not None:
        cells.append(end)
        end = prev[end]
    cells.reverse()
    # (from the end of the ball's own copper on: what stands on its own stub reserves nothing)
    k0 = max((i for i, (li, y, x) in enumerate(cells) if isl[li][y, x]), default=0)
    last = cells[-1]
    return dict(_channel_out(cells[k0:], layers, view, step, own, room, need, vroom, vneed, own_via, lanes, soft,
                             clearance), end='net' if own[last[0]][last[1], last[2]] else 'edge')


def _channel_out(way, layers, view, step, own, room, need, vroom, vneed, own_via, lanes, soft, clearance):
    """A WAY'S CELLS AS A REMEDY KEEPS THEM (ball_channel, pour_channel): `way` [(layer index, row, col)] on the
    raster `view` / `step`, each run on one layer its turns (a cell and a half off the line taken as the raster's),
    a via where it changes layer off a via of the net's own (`own_via`: cells); and the lanes of `soft` ({id of a
    track or via of `lanes`: its lane}) it is short of its clearance to -- their copper within a track's room
    (`need`) of a cell of it with none as laid (`room`, the clearance-adjusted room per layer; `own` the net's own
    copper, never short), on the cell's layer, and within a via's room (`vneed`, `vroom`) of a via of it with none
    as laid, on every layer -- the nearest the way's start first.
    {'lines': [(p, q, layer)], 'vias': [(x, y)], 'lanes': [lane], 'short': mm of the way with no room as laid}"""
    at = lambda c: (float(view[0] + (c[2] + 0.5) * step), float(view[1] + (c[1] + 0.5) * step))   # noqa: E731

    def turns(run):
        """a run of cells on one layer as its points: the ends and each turn worth one -- a cell's step aside in a
        straight stretch is the raster's, and reserved as drawn it took room from the lane beside it (Douglas-Peucker,
        a cell and a half)"""
        pts = [at(c) for c in run]

        def keep(i, j):
            if j - i < 2:
                return []
            (ax, ay), (bx, by) = pts[i], pts[j]
            L = math.hypot(bx - ax, by - ay) or 1e-12
            d = [abs((bx - ax) * (ay - y) - (ax - x) * (by - ay)) / L for x, y in pts[i + 1:j]]
            k = max(range(len(d)), key=d.__getitem__)
            return [] if d[k] <= 1.5 * step else keep(i, i + 1 + k) + [i + 1 + k] + keep(i + 1 + k, j)
        return [pts[i] for i in [0] + keep(0, len(pts) - 1) + ([len(pts) - 1] if len(pts) > 1 else [])]
    lines, vias_, vcells, run = [], [], set(), [way[0]]
    for c in way[1:] + [None]:
        if c is not None and c[0] == run[-1][0]:
            run.append(c)
            continue
        pts = turns(run)
        lines += [(a, b, layers[run[0][0]]) for a, b in zip(pts, pts[1:])
                  if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9]
        if c is not None:
            if (run[-1][1], run[-1][2]) not in own_via:
                vias_.append(at(run[-1]))
                vcells.add((run[-1][1], run[-1][2]))
            run = [c]
    # the lanes it is short of its clearance to: their copper within a track's room of a cell of it with none as laid,
    # on the cell's layer -- and within a via's room of a via of it with none as laid, on every layer
    short, seen_v = [], set()
    for i, c in enumerate(way):
        if not own[c[0]][c[1], c[2]] and room[c[0]][c[1], c[2]] < need:
            short.append((i, c, need, layers[c[0]]))
        if (c[1], c[2]) in vcells and (c[1], c[2]) not in seen_v:
            seen_v.add((c[1], c[2]))
            if vroom[c[1], c[2]] < vneed:
                short.append((i, c, vneed, None))
    first = {}
    for i, c, reach, layer in short:
        px, py = at(c)
        for s in lanes.segments:
            if (layer is not None and s.layer != layer) or soft[id(s)] in first:
                continue
            ax, ay, dx, dy = s.start_x, s.start_y, s.end_x - s.start_x, s.end_y - s.start_y
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
            if math.hypot(px - ax - t * dx, py - ay - t * dy) < reach + clearance + s.width / 2.0:
                first[soft[id(s)]] = i
        for v in lanes.vias:
            if soft[id(v)] not in first and \
                    math.hypot(px - v.x, py - v.y) < reach + clearance + v.size / 2.0:
                first[soft[id(v)]] = i
    return dict(lines=lines, vias=vias_, lanes=sorted(first, key=lambda m: (first[m], str(m))),
                short=round(len(short) * step, 3))


def lanes_to_move(ch, laid=None):
    """THE LANES A WALLED BALL'S REMEDY MOVES -- of its way out between them (`ch`, ball_channel's), those it is short
    of room to; of `laid` (the lanes a remedy can lay again) where it is given. A REMEDY ONLY WHERE THERE ARE SOME
    (kept_ways.find, route_lanes.lift_walls, the router step's ways_for): a way that asks no lane to move is room the
    lanes already leave, which no lane moved and no way kept adds to, so the wall the grade sees is none of the lanes'
    -- the route step's grid finds no way through room the raster reads open, or the wall stands past the near view
    the way reaches. Such a ball is named and handed on. Asked after every lane's wall, nine of a memory bus's balls
    had ways kept that asked no lane to move: the plan's loop ran again on them and the lay routed each walling lane
    again round six via sites, 135 s for the same seven balls walled, and every lane of the bus moved by the plan the
    kept ways had changed. [] where `ch` is None"""
    if not ch:
        return []
    return [m for m in ch['lanes'] if laid is None or m in laid]


# ---- THE POUR'S PIECES ON THE RASTER (the remedies' question of plane_balls_grade's `cut`) ----

def _pour_view(pcb, bus, refs=()):
    """the box the remedies and the grade ask a pour's pieces in: the bus's copper and the pads of the parts `refs`, a
    view round them (_cage_reach's), so a piece the bus cuts off round a part's plane balls lies inside it; and its
    raster's cell -- CAGE_STEP, coarser past CAGE_FAR_CELLS across; (None, None) with no bus copper"""
    view = _cage_reach(pcb, bus)
    if view is None:
        return None, None
    pads_ = [p for r in refs if r in pcb.footprints for p in pcb.footprints[r].pads]
    if pads_:
        view = (min(view[0], min(p.global_x for p in pads_) - CAGE_VIEW),
                min(view[1], min(p.global_y for p in pads_) - CAGE_VIEW),
                max(view[2], max(p.global_x for p in pads_) + CAGE_VIEW),
                max(view[3], max(p.global_y for p in pads_) + CAGE_VIEW))
    return view, max(CAGE_STEP, max(view[2] - view[0], view[3] - view[1]) / CAGE_FAR_CELLS)


def _own_mask(pcb, nid, layer, view, step):
    """the cells of `view` net `nid`'s copper stands on, on `layer`: its tracks there, its vias, its pads there"""
    import numpy as np
    from placement.reachability import _capsule, _rect
    from net_queries import pad_on_layer
    w = int(math.ceil((view[2] - view[0]) / step))
    h = int(math.ceil((view[3] - view[1]) / step))
    own = np.zeros((h, w), dtype=bool)
    for s in pcb.segments:
        if s.net_id == nid and s.layer == layer:
            _capsule(own, s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2.0, view, step)
    for v in pcb.vias:
        if v.net_id == nid:
            _capsule(own, v.x, v.y, v.x, v.y, v.size / 2.0, view, step)
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.net_id == nid and getattr(p, 'pad_type', '') != 'np_thru_hole' and pad_on_layer(p, layer):
                _rect(own, p.global_x, p.global_y, p.size_x, p.size_y, view, step, getattr(p, 'rect_rotation', 0.0) or 0.0)
    return own


def _pour_pieces(pcb, nid, view, step, rung):
    """THE PIECES OF NET `nid`'s POUR on `pcb`, read on the raster over `view` (cell `step`) as KiCad's filler leaves
    them: on each layer the net pours on, the cells inside its zones' outlines (their cut-outs out, another net's pour
    of a higher priority on the layer out) where the fill stands -- its minimum width's half and the clearance (the
    zone's, the rung's where that is more) clear of every other net's copper (slack_field's room, a track of the fill's
    minimum width) -- and on every layer the net's own copper; joined where they touch on a layer and, across the
    layers, at the net's own vias and plated-through pads. A piece with fill on the view's edge runs on past it: such
    pieces are all the MAIN piece, the pour the board holds round the bus; where none reaches the edge, the piece with
    the most fill. {'layers': [layer], 'lab': [the cells' piece per layer, 0 none], 'main': {piece}, 'fill': [cells
    the pour fills per layer], 'width': the fill's minimum width}; None where the net pours on no layer of the board"""
    import numpy as np
    from scipy import ndimage
    from kicad_parser import pour_zones, pad_is_plated_through
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field, _region, _capsule, _rect
    layers = list(pcb.board_info.copper_layers)
    pours = [z for z in pour_zones(pcb.zones or ()) if z.layer in layers and len(z.polygon) >= 3]
    mine = [z for z in pours if z.net_id == nid]
    if not mine:
        return None
    w = int(math.ceil((view[2] - view[0]) / step))
    h = int(math.ceil((view[3] - view[1]) / step))
    width = max([z.min_thickness or 0.0 for z in mine]) or rung[0]
    labs, fills, n0, items = [], [], 0, field_items(pcb)
    for L in layers:
        zs = [z for z in mine if z.layer == L]
        if zs:
            cl = max([z.clearance or 0.0 for z in zs] + [rung[2]])
            _s, own, D = slack_field(pcb, nid, L, view, cl, None, step, upto=width / 2.0, items=items)
            inside = np.zeros((h, w), dtype=bool)
            for z in zs:
                _region(inside, z.polygon, z.holes, view, step)
            top = max(z.priority for z in zs)
            for z in pours:
                if z.layer == L and z.net_id != nid and z.priority > top:
                    out_ = np.zeros((h, w), dtype=bool)
                    _region(out_, z.polygon, z.holes, view, step)
                    inside &= ~out_
            fill = inside & (D >= width / 2.0)
        else:
            own = _own_mask(pcb, nid, L, view, step)
            fill = np.zeros((h, w), dtype=bool)
        lab, n = ndimage.label(fill | own)
        lab[lab > 0] += n0
        n0 += n
        labs.append(lab)
        fills.append(fill)
    # (the layers joined at the net's own vias and plated-through pads)
    join = np.zeros((h, w), dtype=bool)
    for v in pcb.vias:
        if v.net_id == nid:
            _capsule(join, v.x, v.y, v.x, v.y, v.size / 2.0, view, step)
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.net_id == nid and pad_is_plated_through(p):
                _rect(join, p.global_x, p.global_y, p.size_x, p.size_y, view, step, getattr(p, 'rect_rotation', 0.0) or 0.0)
    parent = np.arange(n0 + 1)

    def root(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    if join.any() and len(layers) > 1:
        at = np.stack([lab_[join] for lab_ in labs], axis=1)
        for i in range(len(layers)):
            for j in range(i + 1, len(layers)):
                both = (at[:, i] > 0) & (at[:, j] > 0)
                for a, b in {(int(x), int(y)) for x, y in zip(at[both, i], at[both, j])}:
                    ra, rb_ = root(a), root(b)
                    if ra != rb_:
                        parent[max(ra, rb_)] = min(ra, rb_)
    roots = parent
    while (parent[roots] != roots).any():           # (each label's root)
        roots = parent[roots]
    roots = roots.astype(np.min_scalar_type(n0))
    for i, lab_ in enumerate(labs):
        labs[i] = roots[lab_]
    edge = np.zeros((h, w), dtype=bool)
    edge[0, :] = edge[-1, :] = edge[:, 0] = edge[:, -1] = True
    main = {int(r_) for lab_, f_ in zip(labs, fills) for r_ in np.unique(lab_[edge & f_]) if r_}
    if not main:
        area = collections.Counter()
        for lab_, f_ in zip(labs, fills):
            ids_, cnt_ = np.unique(lab_[f_], return_counts=True)
            for i_, c_ in zip(ids_, cnt_):
                if i_:
                    area[int(i_)] += int(c_)
        main = {area.most_common(1)[0][0]} if area else set()
    return dict(layers=layers, lab=labs, main=main, fill=fills, width=width)


def _piece_of(pieces, pad, view, step):
    """the piece of `pieces` (_pour_pieces') ball `pad` stands on: the label under its centre on a layer of its copper,
    else the most common label on its copper there; 0 where none"""
    import numpy as np
    w = pieces['lab'][0].shape[1]
    h = pieces['lab'][0].shape[0]
    cx, cy = int((pad.global_x - view[0]) / step), int((pad.global_y - view[1]) / step)
    if not (0 <= cx < w and 0 <= cy < h):
        return 0
    for li, L in enumerate(pieces['layers']):
        if L in pad.layers or '*.Cu' in pad.layers or (pad.drill or 0) > 0:
            r_ = int(pieces['lab'][li][cy, cx])
            if r_:
                return r_
            k = max(1, int(min(pad.size_x, pad.size_y) / 2 / step))
            box = pieces['lab'][li][max(0, cy - k):cy + k + 1, max(0, cx - k):cx + k + 1]
            ids_, cnt_ = np.unique(box[box > 0], return_counts=True)
            if len(ids_):
                return int(ids_[int(np.argmax(cnt_))])
    return 0


def _pieces_with_way(pcb, nid, pc, view, step, rung, fixed):
    """THE CAGE QUESTION ASKED OF A PIECE OF POUR: the pieces of net `nid`'s pour (`pc`, _pour_pieces' over `view` at
    `step`) other than the main one from which a track of `rung`, the finest a later step draws, reaches the main piece --
    on any layer, the layers joined wherever a via of the rung fits on every one -- past the copper no later step moves
    (`fixed`'s nets, locked or held copper, another bus's published lanes, every pad: _walls), the net's own copper
    and fill its own to cross. A piece with such a way is the route step's to join, on another layer if need be; one
    with none ships cut off. {piece}"""
    import numpy as np
    from scipy import ndimage
    from kicad_parser import is_immutable_copper
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, via, clearance = rung
    walls = _walls(_cropped_box(pcb, view), fixed, nid, is_immutable_copper)
    labs, Ds, n0, items = [], [], 0, field_items(walls)
    for li, L in enumerate(pc['layers']):
        _s, o, D = slack_field(walls, nid, L, view, clearance, None, step, upto=max(track, via) / 2.0, items=items)
        lab, n = ndimage.label((D >= track / 2.0) | o | (pc['lab'][li] > 0))
        lab[lab > 0] += n0
        n0 += n
        labs.append(lab)
        Ds.append(D)
    parent = np.arange(n0 + 1)

    def root(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    vok = np.logical_and.reduce([D >= via / 2.0 for D in Ds]) if len(Ds) > 1 else None
    if vok is not None and vok.any():
        at = np.stack([lab_[vok] for lab_ in labs], axis=1)
        for i in range(len(labs)):
            for j in range(i + 1, len(labs)):
                both = (at[:, i] > 0) & (at[:, j] > 0)
                for a, b in {(int(x), int(y)) for x, y in zip(at[both, i], at[both, j])}:
                    ra, rb_ = root(a), root(b)
                    if ra != rb_:
                        parent[max(ra, rb_)] = min(ra, rb_)
    # (the pour's own joins: each of its pieces one, as _pour_pieces joined it through the net's vias and plated pads)
    first = {}
    for li, lab_ in enumerate(labs):
        m_ = pc['lab'][li] > 0
        for a, r_ in {(int(x), int(y)) for x, y in zip(lab_[m_], pc['lab'][li][m_])}:
            if a:
                if r_ not in first:
                    first[r_] = a
                ra, rb_ = root(a), root(first[r_])
                if ra != rb_:
                    parent[max(ra, rb_)] = min(ra, rb_)
    main = {root(int(a)) for li, lab_ in enumerate(labs)
            for a in np.unique(lab_[np.isin(pc['lab'][li], list(pc['main']))]) if a}
    out = set()
    for li, lab_ in enumerate(labs):
        for r_ in np.unique(pc['lab'][li]):
            r_ = int(r_)
            if r_ and r_ not in pc['main'] and r_ not in out:
                if {root(int(a)) for a in np.unique(lab_[pc['lab'][li] == r_]) if a} & main:
                    out.add(r_)
    return out


def pour_cut_walled(routed, keys, bus, refs=()):
    """of the plane balls `keys` ('REF.PAD') the step's runs cut off their pour on the board `routed` (plane_balls_grade's
    `cut`, KiCad's fill), THOSE WITH NO WAY BACK: on the raster (_pour_pieces over the view round the copper of `bus`,
    full net names, and the parts `refs`) on a piece other than the main one that no track of the finest rung joins
    to it on any layer (_pieces_with_way) -- the walled ones, ['REF.PAD']"""
    if not keys:
        return []
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(routed)
    view, step = _pour_view(pcb, bus, refs or {k.split('.', 1)[0] for k in keys})
    if view is None:
        return []
    rung = _cage_rung(pcb)
    fixed = _fixed_nets(pcb, routed, bus)
    by_net = collections.defaultdict(list)
    for k in keys:
        r, n = k.split('.', 1)
        foot = pcb.footprints.get(r)
        pad = next((p for p in foot.pads if p.pad_number == n), None) if foot is not None else None
        if pad is not None and pad.net_id:
            by_net[pad.net_id].append((k, pad))
    out = []
    for nid, kp in bus_events.ticking(by_net.items()):
        pc = _pour_pieces(pcb, nid, view, step, rung)
        if pc is None:
            continue
        way = None
        for k, pad in kp:
            r_ = _piece_of(pc, pad, view, step)
            if not r_ or r_ in pc['main']:
                continue
            if way is None:
                way = _pieces_with_way(pcb, nid, pc, view, step, rung, fixed)
            if r_ not in way:
                out.append(k)
    return sorted(out)


def plane_balls_of(pcb, refs, bus):
    """{net id: [pad]} THE PLANE BALLS a pour's question asks (plane_balls_grade's): the balls of the ball arrays of
    `refs` on a net of none of `bus` (full names) that pours on a layer of the board, with another pad"""
    from kicad_parser import pour_zones
    layers = set(pcb.board_info.copper_layers or ())
    poured = {z.net_id for z in pour_zones(pcb.zones or ()) if z.net_id and z.layer in layers}
    out = collections.defaultdict(list)
    for r in refs:
        foot = pcb.footprints.get(r)
        if foot is None or not poured or not is_array(foot):
            continue
        for p in foot.pads:
            if p.net_id in poured and p.net_name not in set(bus) and len(pcb.nets[p.net_id].pads) > 1:
                out[p.net_id].append(p)
    return dict(out)


def pour_cut(pcb, balls, view, step, rung):
    """{'REF.PAD': (net id, piece)} the plane balls of `balls` ({net id: [pad]}, plane_balls_of') that stand on a piece
    of their net's pour other than its MAIN piece on `pcb` (_pour_pieces, over `view` at `step`), and the pieces of the
    nets of those {net id: _pour_pieces'}: ({...}, {...})"""
    out, got = {}, {}
    for nid, ps in balls.items():
        pc = _pour_pieces(pcb, nid, view, step, rung)
        if pc is None:
            continue
        for p in ps:
            r_ = _piece_of(pc, p, view, step)
            if r_ and r_ not in pc['main']:
                out[f'{p.component_ref}.{p.pad_number}'] = (nid, r_)
                got[nid] = pc
    return out, got


def _pour_cut_made(b_in, b_out, refs, bus, segs, vias, rung, fixed):
    """{'REF.PAD': [net]} THE PLANE BALLS THE MOVED COPPER CUT OFF THEIR POUR (walls_made's `pour`): of `refs`'
    plane balls (plane_balls_of), those on a piece of their net's pour other than its main one on `b_out` and on the
    main one on `b_in` (pour_cut, both over the bus's view on `b_out`) -- AND NO WAY BACK: a piece the finest rung's
    track still joins to the main one on any layer past `fixed`'s copper (_pieces_with_way) is the route step's to
    join, on another layer if need be, and is none -- each with the nets of the moved copper (`segs`, `vias`) that
    border its piece
    -- within a clearance, the fill's half width and their own half width, two raster cells more, of the piece's fill
    on a layer it pours on -- the nearest first. A RING OF LANES cuts a piece, no lane of it alone: the nets named are
    the ring's, not the fewest whose copper taken away rejoins it"""
    import numpy as np
    from scipy import ndimage
    balls = plane_balls_of(b_out, refs, bus)
    if not balls or not (segs or vias):
        return {}
    view, step = _pour_view(b_out, bus, refs)
    if view is None:
        return {}
    now, pieces = pour_cut(b_out, balls, view, step, rung)
    if not now:
        return {}
    was, _p = pour_cut(b_in, {nid: [p for p in ps if f'{p.component_ref}.{p.pad_number}' in now]
                              for nid, ps in balls.items()}, view, step, rung)
    cut = {k: v for k, v in now.items() if k not in was}
    way_ = {}
    for nid in {v[0] for v in cut.values()}:
        way_[nid] = _pieces_with_way(b_out, nid, pieces[nid], view, step, rung, fixed)
    cut = {k: v for k, v in cut.items() if v[1] not in way_[v[0]]}
    out, near = {}, {}
    for k, (nid, r_) in sorted(cut.items()):
        if (nid, r_) not in near:
            pc = pieces[nid]
            d_ = {}
            for li, L in enumerate(pc['layers']):
                piece = (pc['lab'][li] == r_) & pc['fill'][li]
                if not piece.any():
                    continue
                dist = ndimage.distance_transform_edt(~piece) * step
                h, w = piece.shape
                for o in list(segs) + list(vias):
                    if hasattr(o, 'start_x') and o.layer != L:
                        continue
                    pts = ([(o.start_x + (o.end_x - o.start_x) * t / n_, o.start_y + (o.end_y - o.start_y) * t / n_)
                            for n_ in [max(1, int(math.hypot(o.end_x - o.start_x, o.end_y - o.start_y) / step))]
                            for t in range(n_ + 1)] if hasattr(o, 'start_x') else [(o.x, o.y)])
                    r0 = (o.width if hasattr(o, 'start_x') else o.size) / 2.0
                    reach = rung[2] + pc['width'] / 2.0 + r0 + 2 * step
                    for x, y in pts:
                        cx, cy = int((x - view[0]) / step), int((y - view[1]) / step)
                        if 0 <= cx < w and 0 <= cy < h and dist[cy, cx] <= reach and dist[cy, cx] < d_.get(o.net_id, 9e9):
                            d_[o.net_id] = float(dist[cy, cx])
            near[(nid, r_)] = [b_out.nets[i].name for i in sorted(d_, key=lambda i: (d_[i], i))]
        out[k] = near[(nid, r_)]
    return out


def pour_channel(pcb, pad, fixed, rung, soft, bus, spare=None, refs=None, straight=False):
    """THE WAY OF A CUT PIECE OF POUR BACK TO ITS NET'S MAIN PIECE ACROSS THE FEWEST LANES (route_lanes.lift_walls: a
    plane ball the lanes cut off its pour, _pour_cut_made): on the layers ball `pad`'s net pours on, from the piece it
    stands on to the main piece (_pour_pieces over the bus's view, `bus` its nets), over the cells a strip of the
    fill's minimum width (a track's where that is more) fits with the copper of `soft` gone -- ball_channel's way, priced
    as it prices one (CHANNEL_SHORT), changing layer at the net's own vias alone -- and ACROSS a lane of `soft` where
    that is cheaper, each cell of a lane's copper it crosses dear (CHANNEL_CROSS): the way is the POUR's, on its layer,
    so the fill joins across where the way was once the lanes it crosses or is short of room to move off it -- each
    off the poured layer at the crossing, or round. A ring of lanes and berths round half an array leaves its piece
    no way between the lanes short of a corridor along the bundle, millimetres long and short of room all along; across
    the one lane on the poured layer that closes the ring, the way is a few tenths. `spare` the room a cell of it keeps
    past the strip as laid, else a raster cell. `straight`: the SHORTEST way there is with the copper of `soft` gone, what
    it crosses nothing dearer (the field's question: a run of its is laid again elsewhere, and one is less than the two a
    way between them pushes apart).
    {'lines', 'vias': [], 'lanes': those it crosses or is short of room to, nearest the piece first, 'short', 'end':
    'net', 'width': the strip's width}; None where the ball's piece is its main one, or there is no such way"""
    import heapq
    import numpy as np
    from kicad_parser import is_immutable_copper
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import field_items, slack_field
    track, _via, clearance = rung
    view0, step = _pour_view(pcb, bus, [pad.component_ref] if refs is None else refs)
    if view0 is None:
        return None
    pc = _pour_pieces(pcb, pad.net_id, view0, step, rung)
    if pc is None:
        return None
    r0 = _piece_of(pc, pad, view0, step)
    if not r0 or r0 in pc['main']:
        return None
    width = max(track, pc['width'])
    # (THE WHOLE VIEW the pieces are read in: a ring of lanes round a piece is a bundle, and the way between them runs
    # along the bundle to where it opens -- past any view round the piece itself)
    poured = [li for li, f_ in enumerate(pc['fill']) if f_.any()]
    if not poured:
        return None
    view, i0, j0 = view0, 0, 0
    walls = _walls(_cropped_box(pcb, view), fixed, pad.net_id, is_immutable_copper)
    hard, lanes = copy.copy(walls), copy.copy(walls)
    hard.segments = [s for s in walls.segments if id(s) not in soft]
    hard.vias = [v for v in walls.vias if id(v) not in soft]
    lanes.segments = [s for s in walls.segments if id(s) in soft]
    lanes.vias = [v for v in walls.vias if id(v) in soft]
    lanes.footprints = {}
    if not lanes.segments and not lanes.vias:
        return None
    nid = pad.net_id
    layers = [pc['layers'][li] for li in poured]
    need = width / 2.0 + (step if spare is None else spare)
    ok, price, own, room, start, tgt = [], [], [], [], [], []
    fields = [(w_, field_items(w_)) for w_ in (hard, lanes)]
    for li, L in zip(poured, layers):
        (_s, oh, Dh), (_s, ol, Dl) = (slack_field(w_, nid, L, view, clearance, None, step, upto=need, items=i_) for w_, i_ in fields)
        o, D = oh | ol, np.minimum(Dh, Dl)
        h, w = o.shape
        lab = pc['lab'][li][j0:j0 + h, i0:i0 + w]
        if lab.shape != o.shape:
            lab_ = np.zeros(o.shape, dtype=lab.dtype)
            lab_[:lab.shape[0], :lab.shape[1]] = lab
            lab = lab_
        mains = np.isin(lab, list(pc['main']))
        start.append(lab == r0)
        tgt.append(mains)
        ok.append((Dh >= width / 2.0) | o | start[-1] | mains)
        price.append(np.where(o | start[-1] | mains, 0.01, 1.0 if straight else
                              1.0 + CHANNEL_SHORT * np.clip((need - D) / (need + clearance), 0.0, 1.0)
                              + np.where(Dl <= -0.5, CHANNEL_CROSS, 0.0)))
        own.append(o | start[-1] | mains)
        room.append(D)
    h, w = ok[0].shape
    own_via = set()
    for v in walls.vias:
        cx, cy = int((v.x - view[0]) / step), int((v.y - view[1]) / step)
        if v.net_id == nid and 0 <= cx < w and 0 <= cy < h:
            own_via.add((cy, cx))
    # (from the piece's edge: its every cell a start, the way's price from there on)
    dist, prev, heap, end = {}, {}, [], None
    for li in range(len(layers)):
        ys_, xs_ = np.nonzero(start[li] & ok[li])
        for y, x in zip(ys_.tolist(), xs_.tolist()):
            dist[(li, y, x)], prev[(li, y, x)] = 0.0, None
            heap.append((0.0, li, y, x))
    heapq.heapify(heap)
    while heap:
        d, li, y, x = heapq.heappop(heap)
        if d > dist.get((li, y, x), 9e18):
            continue
        if tgt[li][y, x]:
            end = (li, y, x)
            break
        okL, prL = ok[li], price[li]
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            y1, x1 = y + dy, x + dx
            if not (0 <= y1 < h and 0 <= x1 < w) or not okL[y1, x1] or (dy and dx and not (okL[y, x1] and okL[y1, x])):
                continue
            d1 = d + step * (1.41421356 if dy and dx else 1.0) * prL[y1, x1]
            if d1 < dist.get((li, y1, x1), 9e18):
                dist[(li, y1, x1)], prev[(li, y1, x1)] = d1, (li, y, x)
                heapq.heappush(heap, (d1, li, y1, x1))
        if (y, x) in own_via:
            for lj in range(len(layers)):
                if lj != li and ok[lj][y, x] and d < dist.get((lj, y, x), 9e18):
                    dist[(lj, y, x)], prev[(lj, y, x)] = d, (li, y, x)
                    heapq.heappush(heap, (d, lj, y, x))
    if end is None:
        return None
    cells = []
    while end is not None:
        cells.append(end)
        end = prev[end]
    cells.reverse()
    # (the way from the last cell of the piece to the first of the main piece: what stands on the fill reserves nothing)
    k0 = max((i for i, (li, y, x) in enumerate(cells) if start[li][y, x]), default=0)
    no_room = np.full((h, w), np.inf)
    return dict(_channel_out(cells[k0:], layers, view, step, own, room, need, no_room, 0.0, own_via, lanes, soft,
                             clearance), end='net', width=round(width, 4))


def changed_nets(board, routed, names):
    """the nets of `names` (the whole route's names, coherent_nets.net_keys) whose tracks or vias on `routed` are not
    the ones `board` has: copper the step laid"""
    from coherent_nets import key_of, net_keys
    if not names:
        return set()
    src, now = open(board, encoding='utf-8').read(), open(routed, encoding='utf-8').read()

    def items(txt):
        out = collections.defaultdict(set)
        pcb_ = parse_kicad_pcb_quiet_text(txt)
        keys = net_keys(pcb_)
        nm = {i: key_of(n.name, keys) for i, n in pcb_.nets.items()}
        for s_ in pcb_.segments:
            if not getattr(s_, 'graphic', False) and nm.get(s_.net_id) in names:
                a_, b_ = sorted([(round(s_.start_x, 3), round(s_.start_y, 3)), (round(s_.end_x, 3), round(s_.end_y, 3))])
                out[nm[s_.net_id]].add(('s', a_, b_, s_.layer, round(s_.width, 3)))
        for v_ in pcb_.vias:
            if nm.get(v_.net_id) in names:
                out[nm[v_.net_id]].add(('v', round(v_.x, 3), round(v_.y, 3), round(v_.size, 3)))
        return out
    a, b = items(src), items(now)
    return {n for n in names if a.get(n, set()) != b.get(n, set())}


def others_full(pcb, shorts):
    """the full names of the nets `shorts` (the whole route's names, coherent_nets.net_keys)"""
    from coherent_nets import net_keys
    keys = net_keys(pcb)
    return {n.name for n in pcb.nets.values() if n.name and keys[n.name] in set(shorts)}


def parse_kicad_pcb_quiet_text(txt):
    """a board's text parsed (written to a temporary file, read, removed)"""
    fd, tmp = tempfile.mkstemp(suffix='.kicad_pcb')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(txt)
        with contextlib.redirect_stdout(io.StringIO()):
            return parse_kicad_pcb_quiet(tmp)
    finally:
        os.remove(tmp)


def put_back(path, board, pcb, back):
    """`path` with the copper of the nets `back` (full names) as `board` has it: the step's taken out, the board's own
    put back (each block as the board spells it, its uuid with it) -- each only where it stands CLEAR of the copper
    `path` holds now: the step may have laid the board round it anew (an array fanned in one plan with its buses: an
    open bus net's earlier escape put back over the field's vias was ten violations on zynq U1, and every net the grade
    then put back met another). A block that would not stand is left out -- the net to the
    rest of the chain --, and with it every block that then reaches no pad of its net, though it did on `board`
    (_still_joined): twenty tracks of an open net's escape stood on the board handed on, joined to nothing. Returns the
    blocks left out"""
    import braid as te
    ids = {i for i, n in pcb.nets.items() if n.name in set(back)}
    txt = open(path, encoding='utf-8').read()
    for tok in ('segment', 'via'):
        txt = te.strip_net_items(txt, tok, ids, back)
    src = open(board, encoding='utf-8').read()
    own = [(tok, b) for tok in ('segment', 'via') for b in net_blocks(src, tok, ids, back)]
    left = 0
    if own:
        keep = _still_joined(pcb, own, _clear_blocks(path, txt, own, came=pcb))
        left = len(own) - len(keep)
        if keep:
            end = txt.rstrip().rfind(')')
            txt = txt[:end].rstrip() + '\n' + ''.join(f'  {b}\n' for b in keep) + txt[end:]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(txt)
    return left


def _clear_blocks(path, txt, blocks, came=None):
    """the `blocks` [(token, text)] -- a net's segments and vias -- that stand clear of every other net's copper on the
    board `txt` (written beside `path` to be read): a segment on its layer, a via on every copper layer, at the run's
    clearance, measured as the checker measures it (escape_plan.Copper's `exact`: pads, vias, segments). A pad read as
    its box, round corners and all, and a gap of exactly the clearance refused by a last bit, took legal copper from a
    net that was only to get back what it had: a via beside a resistor's pad, 0.104 mm off it at 0.1, and with it the
    whole escape it ended.

    `came`: the board the blocks are taken from, read. A pad a block stood on THERE is no copper met since -- the
    block came with it (_came_with). A step reads a net's pull pads off their net, and a via the plan before stood in
    one, of its own net on the board as it is, read as a short there: the via left out, its lane with no end"""
    import escape_plan as ep
    import rules as _rules
    tmp = path[:-len('.kicad_pcb')] + '.putback.kicad_pcb'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(txt)
    with contextlib.redirect_stdout(sys.stderr):
        now = parse_kicad_pcb_quiet(tmp)
    os.remove(tmp)
    clear = _rules.active().clearance
    by_name = {n.name: i for i, n in now.nets.items() if n.name}
    num = lambda s, k: [float(x) for x in re.search(r'\(' + k + r' ([-\d.e]+) ([-\d.e]+)', s).groups()]   # noqa: E731
    cu, keep, read = {}, [], []
    for tok, b in blocks:
        m_id = re.search(r'\(net (\d+)\)', b)
        m_nm = block_net_name(b)
        nid = int(m_id.group(1)) if m_id else by_name.get(m_nm if m_nm is not None else '', 0)
        if tok == 'segment':
            w = float(re.search(r'\(width ([\d.e-]+)\)', b).group(1))
            L = re.search(r'\(layer "?([^")\s]+)"?\)', b).group(1)
            a, z = num(b, 'start'), num(b, 'end')
            checks = [(w, tuple(a), tuple(z), L)]
        else:
            s = float(re.search(r'\(size ([\d.e-]+)\)', b).group(1))
            at = tuple(num(b, 'at'))
            checks = [(s, at, at, L) for L in now.board_info.copper_layers]
        read.append((b, nid, checks))
    _came_with(now, came, read, clear)
    for b, nid, checks in read:
        ok = True
        for w, a, z, L in checks:
            if w not in cu:
                cu[w] = ep.Copper(now, w, clear, exact=True)
            if not cu[w].seg_clear(a, z, L, nid)[0]:
                ok = False
                break
        if ok:
            keep.append(b)
    return keep


def _still_joined(came, blocks, keep):
    """`keep`, of a board's `blocks` [(token, text)] the ones put back, less each that joined a pad of its net through
    the others on that board, `came` (read), and through those kept joins none: a piece of an escape whose way to its
    ball was left out. What came joined to nothing stands as it came; so do a locked piece, and those of a net with a
    pour, a via of which is joined by the pour alone"""
    from geometry_utils import segment_to_segment_distance as gap
    import escape_plan as ep
    by_name = {n.name: i for i, n in came.nets.items() if n.name}
    poured = {z.net_id for z in came.zones}
    left = collections.Counter(b for _t, b in blocks)
    left.subtract(collections.Counter(keep))
    read, loose = collections.defaultdict(list), collections.Counter()
    for tok, b in blocks:
        m_id, m_nm = re.search(r'\(net (\d+)\)', b), block_net_name(b)
        nid = int(m_id.group(1)) if m_id else by_name.get(m_nm if m_nm is not None else '', 0)
        num = lambda k: tuple(float(x) for x in re.search(r'\(' + k + r' ([-\d.e]+) ([-\d.e]+)', b).groups())  # noqa: E731,B023
        wide = float(re.search(r'\((?:width|size) ([\d.e-]+)\)', b).group(1))
        if tok == 'segment':
            a, z, on = num('start'), num('end'), {re.search(r'\(layer "?([^")\s]+)"?\)', b).group(1)}
        else:
            a, on = num('at'), set(came.board_info.copper_layers)
            z = a
        out = left[b] > 0
        left[b] -= out
        read[nid].append((b, a, z, wide, on, not out))
    for nid, ps in read.items():
        if nid in poured or all(p[5] for p in ps):
            continue
        pads = came.nets[nid].pads if nid in came.nets else []
        steps = lambda a, z: max(1, int(math.hypot(z[0] - a[0], z[1] - a[1]) / 0.05))  # noqa: E731

        def at_pad(p):
            _b, a, z, w, on, _k = p
            n = steps(a, z)
            return any((on & set(q.layers) or '*.Cu' in q.layers or (q.drill or 0) > 0)
                       and any(ep.Copper._pad_dist(a[0] + (z[0] - a[0]) * k / n, a[1] + (z[1] - a[1]) * k / n, q)
                               < w / 2 + 1e-6 for k in range(n + 1)) for q in pads)

        def joined(of):
            """the pieces of `of` (places in ps) that reach a pad through one another"""
            got = {i for i in of if at_pad(ps[i])}
            todo = list(got)
            while todo:
                _b, a, z, w, on, _k = ps[todo.pop()]
                for i in of:
                    if i not in got and on & ps[i][4] \
                            and gap(*a, *z, *ps[i][1], *ps[i][2]) < (w + ps[i][3]) / 2 + 1e-6:
                        got.add(i)
                        todo.append(i)
            return got
        was = joined(range(len(ps)))
        now = joined([i for i, p in enumerate(ps) if p[5]])
        loose.update(p[0] for i, p in enumerate(ps) if p[5] and i in was and i not in now and '(locked yes)' not in p[0])
    out = []
    for b in keep:
        if loose[b] > 0:
            loose[b] -= 1
        else:
            out.append(b)
    return out


def _came_with(now, came, read, clear):
    """the pads of `now` with no net that a block of `read` [(text, net id, [(width, a, z, layer)])] stood on or
    within `clear` of, on the board `came` it is taken from, given the block's net on `now` (in memory): a pad where
    it was there, with no net or the block's own there, the block's copper on a layer of the pad"""
    if came is None:
        return
    import escape_plan as ep
    was = collections.defaultdict(list)
    for fp in came.footprints.values():
        for q in fp.pads:
            was[(q.component_ref, q.pad_number)].append(q)
    bare = [p for fp in now.footprints.values() for p in fp.pads
            if not p.net_id and p.pad_type != 'np_thru_hole'
            and any(abs(q.global_x - p.global_x) < 1e-3 and abs(q.global_y - p.global_y) < 1e-3
                    for q in was.get((p.component_ref, p.pad_number), ()))]
    for p in bare:
        there = [q for q in was[(p.component_ref, p.pad_number)]
                 if abs(q.global_x - p.global_x) < 1e-3 and abs(q.global_y - p.global_y) < 1e-3]
        for _b, nid, checks in read:
            name = now.nets[nid].name if nid in now.nets else None
            if not nid or any(q.net_id and q.net_name != name for q in there):
                continue
            for w, a, z, L in checks:
                if not (L in p.layers or '*.Cu' in p.layers or (p.drill or 0) > 0):
                    continue
                n = max(2, int(math.hypot(z[0] - a[0], z[1] - a[1]) / 0.05))
                if any(ep.Copper._pad_dist(a[0] + (z[0] - a[0]) * k / n, a[1] + (z[1] - a[1]) * k / n, p)
                       < w / 2 + clear for k in range(n + 1)):
                    p.net_id = nid
                    break
            if p.net_id:
                break


def parse_kicad_pcb_quiet(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def net_blocks(txt, token, net_ids, net_names=()):
    """every top-level `token` block ('segment', 'via') of the given nets, in either net dialect -- the blocks
    braid.strip_net_items would take out"""
    return [b for _j, b in net_blocks_at(txt, token, net_ids, net_names)]


def net_blocks_at(txt, token, net_ids, net_names=()):
    """net_blocks' blocks with where each begins in `txt`: [(its index, the block)], in the file's order"""
    out = []
    i = 0
    while True:
        j = txt.find('(' + token, i)
        if j < 0:
            return out
        k, depth = j, 0
        while True:
            c = txt[k]
            if c == '(':
                depth += 1
            elif c == ')':
                depth -= 1
                if depth == 0:
                    break
            k += 1
        block = txt[j:k + 1]
        m = re.search(r'\(net (\d+)\)', block)
        m2 = block_net_name(block)
        if (m and int(m.group(1)) in net_ids) or (m2 is not None and m2 in net_names):
            out.append((j, block))
        i = k + 1


def _rules_dict(r):
    return {k: getattr(r, k) for k in ('clearance', 'track', 'fan_track', 'via_size', 'via_drill', 'hole_to_hole',
                                       'edge_clearance', 'source')}


# a bus: two parts sharing at least this many nets the whole route admits (make_bench.pair_nets)
MIN_BUS_NETS = 8
#: a row part is a bus with this many nets or more, when one off the same face of the source has MIN_BUS_NETS (bus_plan)
MIN_GROUP_NETS = MIN_BUS_NETS // 2
# a net on both of a bus's parts and on no more parts than this is named as left to the router (more: a rail)
LEFT_PARTS = 6


def is_array(fp):
    """A ball array: its pads on a grid (bga_fanout's analyze_bga_grid), three rows and three columns at least, and
    balls past the outer two rings on two nets or more -- a QFN's interior is its exposed pad, on one net. A pad with
    no copper is no ball, and one with no net tells of none: the openings for solder paste over an exposed pad, drawn
    as pads of their own on the paste layer alone, were a second net beside its ground, and such a chip, its pins on
    four sides, was the centre of a bus as a ball array, for which the search of the ends has no lattice.
    A PAD AS WIDE AS THE GRID'S PITCH, BOTH WAYS, IS NO BALL: the next would touch it. A module's few large lands inside
    its rim, on nets of their own, made it an array. (One way alone is a jack's pins in staggered rows.)
    A PAD HALF AS LONG AGAIN AS WIDE IS A PIN (escape_moves._row_pads' measure), and a part most of whose pads past
    those rings are pins is none: a chip turned by 45 degrees has its pins on a slanted grid, nearly all of them past
    the outer two rings of it. Most of them decide and no single one, and the rim is not asked: a module with a rim of
    long lands round its square ones is an array"""
    from bga_fanout.grid import analyze_bga_grid
    g = analyze_bga_grid(fp)
    if g is None or len(g.rows) < 3 or len(g.cols) < 3:
        return False
    inner = [p for p in fp.pads if p.net_id and p.pad_type != 'np_thru_hole'
             and any(L.endswith('.Cu') for L in (getattr(p, 'layers', None) or ['.Cu']))
             and min(p.global_x - g.min_x, g.max_x - p.global_x) > 2 * g.pitch_x
             and min(p.global_y - g.min_y, g.max_y - p.global_y) > 2 * g.pitch_y]
    balls = [p for p in inner if max(p.size_x, p.size_y) < min(1.5 * min(p.size_x, p.size_y), max(g.pitch_x, g.pitch_y))]
    return 2 * len(balls) > len(inner) and len({p.net_id for p in balls}) >= 2


def shared_lines(pcb):
    """THE LINES A BALL ARRAY SHARES WITH SEVERAL OTHERS, a controller's to two memories: {(the source, (the other arrays, by name)): [the nets, full names]}, MIN_BUS_NETS
    or more that stand on the same arrays. A line has one pad on each of three arrays or more (is_array), the one with the most balls its source, and is no rail
    (pulled_nets': a zone's net, one on more than LEFT_PARTS parts). Each is a lane from the source to one of the others (lane_owners) and goes on from chip to chip
    (chip_hops). Fewer than a bus's nets are no lines: each a lane to one of the arrays, its pads on the others stubs"""
    from coherent_nets import no_via_nets
    zone_ids = {z.net_id for z in (pcb.zones or []) if z.net_id} | set(no_via_nets(pcb))
    arr, got = {}, collections.defaultdict(list)

    def isa(r):
        if r not in arr:
            arr[r] = r in pcb.footprints and len(pcb.footprints[r].pads) > 2 and is_array(pcb.footprints[r])
        return arr[r]
    for net in pcb.nets.values():
        on = collections.Counter(p.component_ref for p in net.pads)
        if not net.name or net.net_id in zone_ids or not 3 <= len(on) <= LEFT_PARTS:
            continue
        its = sorted((r for r in on if isa(r)), key=lambda r: (-len(pcb.footprints[r].pads), r))
        if len(its) > 2 and all(on[r] == 1 for r in its):
            got[(its[0], tuple(sorted(its[1:])))].append(net.name)
    return {k: sorted(ns) for k, ns in sorted(got.items()) if len(ns) >= MIN_BUS_NETS}


def lines_between(lines, a, b):
    """those of `lines` (shared_lines) that a lane from the one part to the other may lay: `a` or `b` their source, the other one of their arrays"""
    return [n for (s, chips), ns in lines.items() if (s == a and b in chips) or (s == b and a in chips) for n in ns]


def chip_hops(pcb, refs):
    """THE WAY FROM CHIP TO CHIP through the parts `refs`, on which a line they share goes on from the one it comes to first: [(part, part)], each joined to the nearest of
    those joined before it, their pads' boxes' middles measured -- two memories one hop, four in a row three. The part with the more balls is a hop's source"""
    def mid(r):
        xs, ys = [p.global_x for p in pcb.footprints[r].pads], [p.global_y for p in pcb.footprints[r].pads]
        return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    left = sorted(set(refs), key=lambda r: (-len(pcb.footprints[r].pads), r))
    at, rank = {r: mid(r) for r in left}, {r: i for i, r in enumerate(left)}
    on, out = left[:1], []
    left = left[1:]
    while left:
        _d, a, b = min((round(math.dist(at[a], at[b]), 6), a, b) for a in on for b in left)
        on.append(b)
        left.remove(b)
        out.append(tuple(sorted((a, b), key=rank.get)))
    return out


def find_buses(pcb, min_nets=MIN_BUS_NETS):
    """Every pair of parts sharing `min_nets` nets or more that the whole route admits (make_bench.pair_nets), the
    largest first: [{src, dest, nets, taken, why, left}]. Taken when both parts are ball arrays (is_array), the
    larger the source; otherwise named with why not (a row part at one end is the router's, unless --bus names the
    bus: escape_moves.row_part). A LINE THE SOURCE SHARES WITH SEVERAL ARRAYS (shared_lines) counts for each of them.
    `left`: the nets on both
    parts the whole route does not admit, each with why -- its other parts (fly-by, multi-drop, a pull-down), or more
    than one pad on a part -- the router's."""
    with step_policy():                 # (make_bench imports the chain's modules: under its policy, step_policy)
        import make_bench as mb
    from collections import Counter
    from coherent_nets import net_keys
    many = {r for r, f in pcb.footprints.items() if len(f.pads) > 2}
    count = Counter()
    for net in pcb.nets.values():
        ends = {p.component_ref for p in net.pads if p.component_ref in many}
        if len(ends) == 2:
            count[tuple(sorted(ends))] += 1
    lines = shared_lines(pcb)
    for (s, chips), ns in lines.items():
        for d in chips:
            count[tuple(sorted((s, d)))] += len(ns)
    zone_ids = {z.net_id for z in (pcb.zones or []) if z.net_id}
    arrays = {}
    out = []
    for (a, b), n in count.items():
        if n < min_nets:
            continue
        for r in (a, b):
            if r not in arrays:
                arrays[r] = is_array(pcb.footprints[r])
        if not (arrays[a] or arrays[b]):
            continue
        names = sorted({*mb.pair_nets(pcb, a, b), *lines_between(lines, a, b)})
        if len(names) < min_nets:
            continue
        balls = lambda r: len(pcb.footprints[r].pads)
        src, dest = sorted((a, b), key=lambda r: (-arrays[r], -balls(r), r))
        why = None if arrays[a] and arrays[b] else \
            f'{dest} is no ball array: left to the router -- the whole route takes it where --bus names it ' \
            f'({src}:{dest})'
        left = {}
        for net in pcb.nets.values():
            refs = {p.component_ref for p in net.pads}
            # (a plane's net, or one on many parts or pads -- a rail -- is no signal of the bus's)
            if net.name and {a, b} <= refs and net.name not in names and net.net_id not in zone_ids \
                    and len(refs) <= LEFT_PARTS and len(net.pads) <= 2 * LEFT_PARTS:
                on = Counter(p.component_ref for p in net.pads)
                left[net.name[1:] if net.name.startswith('/') else net.name] = '; '.join(
                    ([f'also on {", ".join(sorted(refs - {a, b}))}'] if refs - {a, b} else [])
                    + [f'{on[r]} pads on {r}' for r in (a, b) if on[r] > 1])
        keys = net_keys(pcb)
        out.append(dict(src=src, dest=dest, nets=sorted(keys.get(n_, n_) for n_ in names), taken=why is None,
                        why=why, left=dict(sorted(left.items()))))
    out.sort(key=lambda d: (-d['taken'], -len(d['nets']), d['src'], d['dest']))
    return out


#: a ROUTER BUS: a part no bus takes that shares this many nets or more the whole route admits with a ball array of a
#: group the step routes (router_buses)
MIN_ROUTER_NETS = 3


def _router_on():
    """BUS_ROUTER=1: the step routes the ROUTER BUSES it finds (router_buses) itself. Off by default: a small part's
    nets off an array are the chain's, whose route step plans them together with every other net of the board. Routed
    here, one net after another on the group's board and then protected, their copper stood in the way of that plan:
    nets with no way left, more of the board open. The nets of the step's OWN buses that its lay leaves at a small
    part -- a pair's last hops to its two parts, a lane the plan could not draw in -- are routed here either way
    (bus_leftovers)"""
    import awx_settings
    return awx_settings.get('BUS_ROUTER', '0') == '1'


def bus_leftovers(pcb, sj, group):
    """THE NETS A GROUP'S LAY LEFT OPEN: of each bus of the group's summary SJ (`pcb`: the board the group hands on),
    the nets of its own that the group's grade has open -- the router's, as a router bus's are (_router_step). The
    plan draws a bus's lanes side by side in their order, each on its layer, and where it cannot draw one into a small
    part's pads -- a via with no room in front of them, a run that does not fit beside them -- what is left of that
    net is a short route round the lanes laid, which route.py finds on the board as it is.
    A SINGLE NET LEFT OPEN BETWEEN TWO BALL ARRAYS is the router's too: route.py lays it on the board as it stands,
    every lane laid held, and where it cannot complete at the sizes asked it narrows that net alone -- a smaller via, a
    narrower neck at the one place that needs it (its own fab escalation) -- while the rest of the bus stays as the
    lay left it. Routed again whole a rung down the fab ladder instead, the buses that left three address lines open
    were laid anew at the advanced tier's sizes in three rungs of 200-1500 s each; route.py joined the same lines on
    the group's board as it stood in 27 s, none narrowed but one via. A PAIR's legs left open between ball arrays stay
    the whole route's: route.py lays a net, not a coupled pair. Entries as router_buses gives them: [{src, dest,
    group, nets, names (the whole route's), legs}]"""
    from coherent_nets import net_keys
    keys = net_keys(pcb)
    open_ = {keys.get(n, n) for n in (sj.get('grade') or {}).get('open') or ()}
    legs = pair_legs(keys.values())
    out = []
    for r in sj.get('buses') or ():
        if any(d in pcb.footprints and is_array(pcb.footprints[d]) for d in r['dest'].split('+')):
            names = sorted(((_bus_nets(r) or set()) & open_) - legs)
            if names:
                out.append(dict(src=r['src'], dest=r['dest'], group=group, nets=len(names), names=names, legs=[]))
            continue
        names = sorted((_bus_nets(r) or set()) & open_)
        if names:
            out.append(dict(src=r['src'], dest=r['dest'], group=group, nets=len(names), names=names, legs=[]))
    return out


def _routers(pcb, sj, group):
    """THE NETS OF A GROUP'S LAY THAT ARE THE ROUTER'S, of the group's grade (its summary SJ) on the board `pcb` it
    hands on: its leftovers (bus_leftovers) and the nets of the pads it walled in (walled_nets), where every net open is
    one of the leftovers and every pad walled in, but the loads cut off a supply island, on one of those nets; else
    None"""
    from coherent_nets import net_keys
    walled = walled_nets(pcb, sj, group)
    if walled is None:
        return None
    lo = bus_leftovers(pcb, sj, group)
    keys = net_keys(pcb)
    if {keys.get(n, n) for n in sj['grade']['open']} - {n for r in lo for n in r['names']}:
        return None
    return lo + walled


def router_first(pcb, sj, group):
    """THE ROUTER BEFORE THE FAB ESCALATION: the group's leftovers (bus_leftovers, on the board `pcb` the group hands
    on -- or its path, read only when the grade asks it -- its summary SJ) and the nets of the pads its lay walled in
    (walled_nets), where every net its grade leaves open is one of the leftovers -- a short route round the lanes laid
    into a small part's pads, or a single net between two ball arrays -- and every pad walled in on one of those nets,
    with no violation; else None (the escalation's, as before)"""
    key = _group_key(sj)
    if key[1] != 0 or key == (0, 0, 0) or sj['grade']['walled'].get('supply_cut'):
        return None
    return _routers(parse_kicad_pcb_quiet(pcb) if isinstance(pcb, str) else pcb, sj, group) or None


def router_buses(pcb, buses, min_nets=MIN_ROUTER_NETS):
    """THE ROUTER BUSES of the step's buses `buses` [(src, dest)]: each part in none of them, and no ball array, that
    shares `min_nets` nets or more the whole route admits (make_bench.pair_nets: on the two parts and on no other part
    of more than two pads) with a ball array of a group the step routes -- a pin header, a flash, a resistor array, a
    row part off a face no bus takes. The group's field fans out every ball of its arrays, theirs among them
    (group_ends: EVERY BALL SERVED), and after the group's lay route.py routes their nets from those escapes, the
    lanes locked (_router_step). Not a pair's leg (`legs`: the chain's pair step lays a pair whole), nor a part that
    is a ball array (its own fanout, or a bus's, comes first: a route into an array nobody has fanned out walls its
    balls). [{src, dest, group (the source of the group the array is in), nets, names (the whole route's), legs}],
    the larger first"""
    with step_policy():
        import make_bench as mb
    import pairs as _pairs
    from coherent_nets import net_keys
    keys = net_keys(pcb)
    short = set(keys.values())
    legs = {leg for b_, (pn, nn) in _pairs.pair_names(sorted(short), admit_all=True).items() if b_ not in short
            for leg in (pn, nn)}
    parts = {r for s, d in buses for r in [s] + d.split('+')}
    group = {}
    for s, d in buses:
        for r in [s] + d.split('+'):
            if r in pcb.footprints and is_array(pcb.footprints[r]):
                group.setdefault(r, s)
    many = {r for r, f in pcb.footprints.items() if len(f.pads) > 2}
    count = collections.Counter()
    for net in pcb.nets.values():
        ends = {p.component_ref for p in net.pads if p.component_ref in many}
        if len(ends) != 2:
            continue
        for a in ends:
            for b in ends - {a}:
                if a in group and b not in parts:
                    count[(a, b)] += 1
    out, arr = [], {}
    for (a, b), n in sorted(count.items()):
        if n < min_nets:
            continue
        if b not in arr:
            arr[b] = is_array(pcb.footprints[b])
        if arr[b]:
            continue
        names = sorted(keys.get(x, x) for x in mb.pair_nets(pcb, a, b))
        lg = [x for x in names if x in legs]
        names = [x for x in names if x not in legs]
        if len(names) >= min_nets:
            out.append(dict(src=a, dest=b, group=group[a], nets=len(names), names=names, legs=lg))
    return sorted(out, key=lambda r: (-r['nets'], r['src'], r['dest']))


def half_pairs(pcb, names):
    """{leg: why} for the pair legs among `names` whose partner is not among them (pairs.pair_names over the board's
    nets, by the whole route's names: coherent_nets.net_keys): a pair is laid whole or not at all, and a partner on a
    third part as well is no lane (the zynq's FB_CLK_N, pulled to RFGND by RX22)"""
    import pairs as _pairs
    from coherent_nets import net_keys
    keys = net_keys(pcb)
    short = {keys.get(n, n) for n in names}
    out = {}
    by = {keys[n.name]: n for n in pcb.nets.values() if n.name}
    for b_, (pn, nn) in _pairs.pair_names(sorted(by), admit_all=True).items():
        if b_ in by:                         # (a base that is a net of its own is no pair: pairs.members)
            continue
        for leg, mate in ((pn, nn), (nn, pn)):
            if leg in short and mate not in short:
                parts = sorted({p.component_ref for p in by[mate].pads})
                out[leg] = f'its pair\'s other leg {mate} is no lane between the arrays (on {", ".join(parts)})'
    return out


def group_buses():
    """the buses of the group this process's bus is routed in [(src, dest)], in the group's order
    (negotiated_buses.GROUP_BUSES, which gives every bus's process its whole group's) -- none for a bus by itself"""
    import awx_settings
    import negotiated_buses as nb_
    try:
        return [tuple(b_) for b_ in json.loads(awx_settings.get(nb_.GROUP_BUSES) or '[]')]
    except ValueError:
        return []


def bus_claims(pcb, src, dest):
    """(the nets the bus `src` -> `dest` would lay as lanes, sorted; {those of them other pads keep out: [its stub
    pads]}) on `pcb`: every net between `src` and a part of `dest` the ladder admits (make_bench.pair_nets) and
    every one other pads alone keep out (pulled_nets)"""
    with step_policy():
        import make_bench as mb
    import flow_frame as ff
    dests = ff.dest_refs(dest)
    names = sorted({n for d in dests for n in mb.pair_nets(pcb, src, d)})
    pulled = {k_: v_ for d in dests for k_, v_ in pulled_nets(pcb, src, d, names).items()}
    return sorted(set(names) | set(pulled)), pulled


def lane_owners(pcb, buses):
    """ONE LANE A NET: {net (full name): the bus (src, dest) that lays it} for every net MORE THAN ONE of `buses`
    [(src, dest)] -- one group's, in its order -- would lay as a lane (bus_claims): a net with a ball on its source
    and one on each of several buses' parts. Laid by each, it left its source ball by one tooth a bus, each bus read
    the other's end of it as a piece of its own net left open and put its lane back, and the copies' lanes crossed
    every lane between them. It is the lane of the bus whose END OF IT IS NEAREST ITS SOURCE BALL (pad centre to pad
    centre, the nearest two where a part holds more) -- the lane's run the shortest, the rest of the net a stub off
    it -- a tie the earlier bus of the group's. WHAT HAS TO ARRIVE TOGETHER GOES TOGETHER, to the bus its ends taken all together are nearest: a pair, and a memory's byte
    lane with its strobe or its addresses with their clock (length_matching.classify_ddr_nets). Net by net a byte was split between two memories, and some of its bits
    came by the farther one, 120 ps after their strobe.
    Read off the board alone, so every bus's process of the group names the same owner"""
    import pairs as _pairs
    from coherent_nets import net_keys
    from length_matching import classify_ddr_nets
    import flow_frame as ff
    if len(buses) < 2:
        return {}
    claims = collections.defaultdict(list)
    for b_ in buses:
        if b_[0] not in pcb.footprints or any(r_ not in pcb.footprints for r_ in ff.dest_refs(b_[1])):
            continue
        for n_ in bus_claims(pcb, b_[0], b_[1])[0]:
            claims[n_].append(b_)
    shared = {n_: bs_ for n_, bs_ in claims.items() if len(bs_) > 1}
    if not shared:
        return {}
    by_name = {n_.name: n_ for n_ in pcb.nets.values() if n_.name}

    def reach(n_, b_):
        ends_ = set(ff.dest_refs(b_[1]))
        at_s = [p_ for p_ in by_name[n_].pads if p_.component_ref == b_[0]]
        at_d = [p_ for p_ in by_name[n_].pads if p_.component_ref in ends_]
        return min(math.hypot(a_.global_x - c_.global_x, a_.global_y - c_.global_y) for a_ in at_s for c_ in at_d)
    keys = net_keys(pcb)
    full = {keys.get(n_, n_): n_ for n_ in shared}
    mate = {}
    for base_, (pn_, nn_) in _pairs.pair_names(sorted(keys.get(n_.name, n_.name) for n_ in pcb.nets.values()
                                                      if n_.name), admit_all=True).items():
        if pn_ in full and nn_ in full and shared[full[pn_]] == shared[full[nn_]]:
            mate[full[pn_]], mate[full[nn_]] = full[nn_], full[pn_]
    rank = {b_: i_ for i_, b_ in enumerate(buses)}
    ddr = {n_: g_ for g_, ns_ in classify_ddr_nets(sorted(shared), sorted(by_name))['groups'].items() for n_ in ns_}
    unit = collections.defaultdict(list)
    for n_, bs_ in shared.items():
        g_ = ddr.get(n_, ddr.get(mate.get(n_)))
        unit[('ddr', g_) if g_ is not None else ('net', min(n_, mate.get(n_, n_))), tuple(bs_)].append(n_)
    out = {}
    for (_u, bs_), ns_ in unit.items():
        first = min(bs_, key=lambda b_: (round(sum(reach(m_, b_) for m_ in ns_), 6), rank[b_]))
        out.update((n_, first) for n_ in ns_)
    return out


def line_buses(pcb, buses):
    """WHICH OF A GROUP'S BUSES LAY A NET, each a lane of its own: {net (full name): [its buses]} for every net more than one of `buses` [(src, dest)] would (bus_claims) --
    `buses` as bus_groups gives them, the group's source's first: ONE of that source's (lane_owners), and of those from chip to chip each its line goes on by (chip_hops)"""
    import flow_frame as ff
    own = [b_ for b_ in buses if b_[0] == buses[0][0]]
    out = {n_: [b_] for n_, b_ in lane_owners(pcb, own).items()}
    on = {n_.name: {p_.component_ref for p_ in n_.pads} for n_ in pcb.nets.values() if n_.name}
    ends = {r_ for _s, d_ in own for r_ in ff.dest_refs(d_)}
    for h_ in buses:
        if h_ in own or any(r_ not in pcb.footprints for r_ in (h_[0], *ff.dest_refs(h_[1]))):
            continue
        for n_ in bus_claims(pcb, *h_)[0]:
            its = out.setdefault(n_, [])
            if {h_[0], h_[1]} in [set(x_) for x_ in chip_hops(pcb, ends & on[n_])]:
                its.append(h_)
    return out


def pulled_nets(pcb, src, dest, names):
    """{net name: [its stub pads]} for the nets between `src` and `dest` that another pad keeps out of `names`
    (make_bench.pair_nets): one pad on each of the two parts, and any other pads -- a pull or a termination (a PHY's
    strap pins to their rails, a fly-by DDR3 bus's address and command nets terminated to its Vtt past the memory, the
    termination across a clock pair), a test point, another part's pin. A lane between the two parts is the net's run;
    each other pad a stub off it, the router's. Left to the router as they are: a rail (a plane's net, one that owns a
    zone, or a net on more parts than LEFT_PARTS) -- a termination voltage, a supply -- and a net with more than one pad
    on either part. Left to the router, a net with a test point between two arrays ran its way through the bus's
    corridor, and two such were left open there. One among `names` that is two-ended only because its own copper reaches
    its other pads (coherent_nets.admissible: a strap the field's lanes were laid with) is no less a lane with stubs: read
    on their net, the strap nearest a lane's end was taken for the part it starts at, and the lane was in no plan"""
    import pairs as _pairs
    import rules as _rules
    from coherent_nets import no_via_nets
    zone_ids = {z.net_id for z in (pcb.zones or []) if z.net_id}
    rails = zone_ids | {i for i, n in pcb.nets.items() if len({p.component_ref for p in n.pads}) > LEFT_PARTS} | set(no_via_nets(pcb))
    have = set(names)
    legs = {n for pr in _pairs.pair_names([n.name for n in pcb.nets.values() if n.name], admit_all=True).values() for n in pr}
    out = {}
    for net in pcb.nets.values():
        if not net.name or net.net_id in rails or net.name in have and (net.name in legs or len(net.pads) < 3):
            continue
        on = collections.Counter(p.component_ref for p in net.pads)
        rest = [p for p in net.pads if p.component_ref not in (src, dest)]
        if net.name in have:
            rest = [p for p in rest if _pairs.wired(pcb, p) and not any(_pairs.under_pad(q, p, _rules.active().via_size) for q in net.pads if q is not p)]
        if on.get(src) == 1 and on.get(dest) == 1 and rest:
            out[net.name] = rest
    return out


def _pad_block(fp_text, number, with_net):
    """(start, end) in `fp_text` of the pad block numbered `number`, the first with a (net ...) token if `with_net`, else
    the first without one; None when there is none"""
    from kicad_parser import find_matching_paren
    # a number is quoted, or bare in the older spelling KiCad still reads (#1290)
    pad_head = re.compile(r'\(pad\s+(?:"%s"|%s(?=[\s()]))' % ((re.escape(number),) * 2))
    i = 0
    while True:
        m = pad_head.search(fp_text, i)
        if m is None:
            return None
        j = m.start()
        k = find_matching_paren(fp_text, j)
        if (re.search(r'\(net\s', fp_text[j:k]) is not None) == with_net:
            return j, k
        i = k

ATTACH_PITCHES = 1.5        # (attach_pulls) a pull pad is joined to its lane by a stub this many of its array's ball
#                             pitches long at most: the tie beside the ball's via -- a longer one runs across the ball
#                             lines the bus's lanes need into the array


def attach_pulls(path, held, refs, log=print):
    """THE STUBS THE STEP JOINS (on its routed board, after the run): each stub pad `held` took off its net (unpull) -- a pull's, a termination's, a test point's, another
    part's -- that a stub of ATTACH_PITCHES of an array of `refs` reaches from its net's dog-bone via there
    (escape_plan.own_via; the ball itself where it has none and the pad is on its layer) put back on its net in the
    board at `path` and joined to it by that stub, on the pad's layer -- as the human ties zynq TX_FRAME_N's dog-bone
    into its pull RX10 under U1, 1.0 mm: straight, else the shortest way along the array's ball and gap lines, clear
    of every other net's copper by the fanout's rule. The pad is then its lane's own copper and every other net's
    obstacle, and the pull is connected when the lane is. (held, the pads not joined -- left off their nets, the stub
    the rest of the chain's; attached, those joined)"""
    import escape_plan as ep
    import escape_moves as em
    import rules as _rules
    from kicad_parser import parse_kicad_pcb
    from check_connected import check_net_connectivity
    from kicad_writer import add_tracks_and_vias_to_pcb
    txt = open(path, encoding='utf-8').read()
    with contextlib.redirect_stdout(sys.stderr):
        pcb0 = parse_kicad_pcb(path)
    grids = {r_: em.grid_of(pcb0.footprints[r_], pcb0) for r_ in refs if r_ in pcb0.footprints}
    lims = {r_: ATTACH_PITCHES * max(g_.pitch_x, g_.pitch_y) for r_, g_ in grids.items()}
    near = []
    for h in held:
        fp_ = pcb0.footprints.get(h[0])
        p_ = next((q for q in (fp_.pads if fp_ else ()) if q.pad_number == h[1]), None)
        if p_ is None:
            continue
        r_ = next((r_ for r_, g_ in grids.items()
                   if g_.bbox[0] - lims[r_] <= p_.global_x <= g_.bbox[2] + lims[r_]
                   and g_.bbox[1] - lims[r_] <= p_.global_y <= g_.bbox[3] + lims[r_]), None)
        if r_ is not None:
            near.append((h, r_))
    if not near:
        log(f'  stubs joined: none -- no stub pad within {ATTACH_PITCHES} pitches of {", ".join(sorted(grids))}; '
            f'{len(held)} left to the rest of the chain')
        return held, []
    txt2, _miss = repull(txt, [h for h, _r in near])
    tmp = path[:-len('.kicad_pcb')] + '.attach.kicad_pcb'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(txt2)
    with contextlib.redirect_stdout(sys.stderr):
        pcb = parse_kicad_pcb(tmp)
    os.remove(tmp)
    r = _rules.active()
    cop = ep.Copper(pcb, r.fan_track, r.fan_clear)

    def stub(s, t_, g_, L, nid, lim):
        # the shortest clear path from s to the pad's centre t_ on the array's half-pitch lattice (its ball lines and
        # gap lines, eight ways), its last step straight onto the pad -- every step clear of other nets' copper
        import heapq
        if cop.path_clear([s, t_], L, nid):
            return [s, t_] if math.hypot(t_[0] - s[0], t_[1] - s[1]) <= lim else None
        hx, hy = g_.pitch_x / 2, g_.pitch_y / 2
        ox, oy = g_.bbox[0], g_.bbox[1]
        node = lambda q: (round((q[0] - ox) / hx), round((q[1] - oy) / hy))
        pt = lambda n: (ox + n[0] * hx, oy + n[1] * hy)
        lo = (min(s[0], t_[0]) - 1.0, min(s[1], t_[1]) - 1.0)
        hi = (max(s[0], t_[0]) + 1.0, max(s[1], t_[1]) + 1.0)
        n0 = node(s)
        if math.hypot(pt(n0)[0] - s[0], pt(n0)[1] - s[1]) > 1e-3:
            return None                     # (a start off the lattice: no field to walk)
        dist, prev, todo = {n0: 0.0}, {}, [(0.0, n0)]
        best = None
        while todo:
            d0, n = heapq.heappop(todo)
            if d0 > dist.get(n, 1e18) + 1e-9 or d0 > lim:
                continue
            q = pt(n)
            if best is not None and d0 >= best[0]:
                break
            if math.hypot(q[0] - t_[0], q[1] - t_[1]) <= 2 * max(hx, hy) and cop.path_clear([q, t_], L, nid):
                tot = d0 + math.hypot(q[0] - t_[0], q[1] - t_[1])
                if best is None or tot < best[0]:
                    best = (tot, n)
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    m = (n[0] + i, n[1] + j)
                    qm = pt(m)
                    if (i, j) == (0, 0) or not (lo[0] <= qm[0] <= hi[0] and lo[1] <= qm[1] <= hi[1]):
                        continue
                    dm = d0 + math.hypot(qm[0] - q[0], qm[1] - q[1])
                    if dm < dist.get(m, 1e18) - 1e-9 and cop.path_clear([q, qm], L, nid):
                        dist[m], prev[m] = dm, n
                        heapq.heappush(todo, (dm, m))
        if best is None or best[0] > lim:
            return None
        chain_ = [best[1]]
        while chain_[-1] in prev:
            chain_.append(prev[chain_[-1]])
        pts = [s] + [pt(n) for n in reversed(chain_[:-1])] + [t_]
        # (collinear points merged)
        out = [pts[0]]
        for k_ in range(1, len(pts) - 1):
            a_, b_, c_ = out[-1], pts[k_], pts[k_ + 1]
            if abs((b_[0] - a_[0]) * (c_[1] - a_[1]) - (b_[1] - a_[1]) * (c_[0] - a_[0])) > 1e-9:
                out.append(b_)
        out.append(pts[-1])
        return ep.dedupe(out)
    tracks, attached, why, lens = [], [], [], []
    for h, r_ in near:
        fp_ = pcb.footprints[h[0]]
        p_ = next(q for q in fp_.pads if q.pad_number == h[1])
        nid = p_.net_id
        lays = [L for L in p_.layers if L.endswith('.Cu') and not L.startswith('*')]
        ball = next((q for q in pcb.footprints[r_].pads if q.net_id == nid), None)
        if not nid or ball is None or len(lays) != 1:
            why.append(f'{h[0]}.{h[1]} (no ball of its net at {r_}, or not on one layer)')
            continue
        L = lays[0]
        if check_net_connectivity(nid, [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid], [ball, p_], [], pcb_data=pcb)['connected']:
            attached.append(h)
            lens.append(f'{h[0]}.{h[1]} as laid')
            continue
        site = ep.own_via(pcb, ball, nid, grids[r_])
        starts = [site] if site is not None else ([(ball.global_x, ball.global_y)] if L in ball.layers else [])
        got = next((q for s in starts
                    for q in [stub(s, (p_.global_x, p_.global_y), grids[r_], L, nid, lims[r_])] if q), None)
        if got is None:
            why.append(f'{h[0]}.{h[1]} (no clear stub on {L} within {lims[r_]:.2f} mm of its ball at {r_})')
            continue
        tracks += [{'start': a, 'end': b, 'width': r.fan_track, 'layer': L, 'net_id': nid}
                   for a, b in zip(got, got[1:])]
        attached.append(h)
        lens.append(f'{h[0]}.{h[1]} {sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(got, got[1:])):.2f} mm')
    if attached:
        txt3, _miss = repull(txt, attached)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(txt3)
        # (the tracks' nets by the names of the board they were planned on: a name-net board's ids are the order its
        # nets first appear, and the board written has fewer pads put back than that one)
        with contextlib.redirect_stdout(sys.stderr):
            add_tracks_and_vias_to_pcb(path, path, tracks, [],
                                       net_id_to_name={i_: n_.name for i_, n_ in pcb.nets.items()})
    log(f'  stubs joined: {len(attached)} stub pad(s) joined to their lanes'
        + (f' ({", ".join(lens)})' if attached else '')
        + (f'; left to the rest of the chain: {"; ".join(why)}' if why else ''))
    return [h for h in held if h not in attached], attached


def lane_view(path, pulled, out):
    """the board `path` -- a step's, its pull pads off their nets -- without THE COPPER THAT STANDS ON A PULL PAD
    ALONE, written to `out` (its project beside it): what a connectivity check reads of the lanes. `pulled` {REF.PAD:
    its lane's net, by the whole route's name} (the step's PULLED). A pull pad may carry copper of its own before any
    lane is laid: a ball of another array of the group, which the group's field gives its way out. A piece of the
    net's copper that joins such a pad and NEITHER END of its lane is that stub's, the hop from it to the lane the
    rest of the chain's as every stub's is -- as a row of the net's copper against its own pull pad is no violation
    (whole_route.drc_count). Read as the lane's, the net was two pieces however its lane was laid: every such lane
    was refused and put back as it came. `path` itself where no pull pad carries such a piece"""
    import check_connected as _cc
    from coherent_nets import by_key
    from geometry_utils import UnionFind
    with step_policy():
        import make_bench as mb
    if not pulled:
        return path
    pcb = parse_kicad_pcb_quiet(path)
    bn = by_key(pcb)
    stubs = collections.defaultdict(list)
    for key_, lane_ in sorted(pulled.items()):
        ref_, _dot, num_ = key_.partition('.')
        fp_ = pcb.footprints.get(ref_)
        pad_ = next((q_ for q_ in (fp_.pads if fp_ else ()) if q_.pad_number == num_), None)
        if pad_ is not None and lane_ in bn and bn[lane_][0]:
            stubs[bn[lane_][0]].append(pad_)
    r3 = lambda x_, y_: (round(x_, 3), round(y_, 3))        # noqa: E731
    gone_s, gone_v = set(), set()
    for nid_, on_ in stubs.items():
        segs_ = [s_ for s_ in pcb.segments if s_.net_id == nid_]
        vias_ = [v_ for v_ in pcb.vias if v_.net_id == nid_]
        ends_ = [q_ for q_ in pcb.nets[nid_].pads if all(q_ is not o_ for o_ in on_)]
        if not (segs_ or vias_):
            continue
        with contextlib.redirect_stdout(io.StringIO()):
            g_ = _cc.check_net_connectivity(nid_, segs_, vias_, ends_ + on_, [], return_graph=True,
                                            pcb_data=pcb).get('graph') or {}
        uf_ = UnionFind()
        for a_, c_ in g_.get('edges') or ():
            uf_.union(a_, c_)
        at_ = g_.get('pad_index_repr') or {}
        of_ends = {uf_.find(at_[i_]) for i_ in range(len(ends_)) if i_ in at_}
        alone = {uf_.find(at_[i_]) for i_ in range(len(ends_), len(ends_) + len(on_)) if i_ in at_} - of_ends
        if not alone:
            continue
        gone_s |= {(nid_, s_.layer, frozenset((r3(s_.start_x, s_.start_y), r3(s_.end_x, s_.end_y))))
                   for i_, s_ in enumerate(segs_) if uf_.find(2 * i_) in alone}
        gone_v |= {(nid_, r3(v_.x, v_.y)) for j_, v_ in enumerate(vias_)
                   if j_ in (g_.get('via_index_repr') or {}) and uf_.find(g_['via_index_repr'][j_]) in alone}
    if not (gone_s or gone_v):
        return path
    name_id = {n_.name: i_ for i_, n_ in pcb.nets.items() if n_.name}

    def net_of(block):
        m_ = re.search(r'\(net (\d+)\)', block)
        return int(m_.group(1)) if m_ else name_id.get(block_net_name(block))

    def of_stub(token):
        def f(block):
            a_, c_, L_ = mb.block_geom(block, token)
            if token == 'via':
                return (net_of(block), r3(*a_)) in gone_v
            return (net_of(block), L_, frozenset((r3(*a_), r3(*c_)))) in gone_s
        return f
    txt = open(path, encoding='utf-8').read()
    txt = mb.walk_blocks(txt, 'segment', of_stub('segment'))
    txt = mb.walk_blocks(txt, 'via', of_stub('via'))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    from copy_board import copy_siblings
    copy_siblings(path, out)
    return out


def true_view(path, held, out):
    """the board `path` with the pads `held` (unpull's) back on their nets, written to `out` (its siblings beside
    it): what a clearance check reads of a board a step holds with those pads off their nets. `path` itself where
    none is held"""
    if not held:
        return path
    with open(path, encoding='utf-8') as f:
        txt, _missed = repull(f.read(), held)
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    from copy_board import copy_siblings
    copy_siblings(path, out)
    return out


def _fp_index(txt):
    """[[start, end]] of each footprint block of `txt` (iter_footprint_blocks: one scan of the board) and {key: its
    block's place in that list} -- unpull and repull look a pad's block up there and move the blocks after an edit by
    its length, where each pad's lookup used to scan the whole board again (a 20 MB board: a second a pad)"""
    from kicad_parser import iter_footprint_blocks
    blocks, first = [], {}
    for a, b, _t, _r, key in iter_footprint_blocks(txt):
        first.setdefault(key, len(blocks))
        blocks.append([a, b])
    return blocks, first


def _fp_moved(blocks, i, d):
    """the blocks after an edit of `d` characters inside block i: its end moved, every later block moved"""
    blocks[i][1] += d
    for bl in blocks[i + 1:]:
        bl[0] += d
        bl[1] += d


def unpull(txt, pads):
    """`txt` (a board's text) with each pad of `pads` taken off its net -- its (net ...) token removed -- and the tokens
    taken: (txt, held), held [(ref, pad number, the token with the white space before it)] for repull"""
    from kicad_parser import find_matching_paren
    held = []
    blocks, first = _fp_index(txt) if pads else ([], {})
    for p in pads:
        i = first.get(p.component_ref)
        blk = (blocks[i][0], blocks[i][1], txt[blocks[i][0]:blocks[i][1]]) if i is not None else None
        span = _pad_block(blk[2], p.pad_number, True) if blk else None
        if span is None:
            continue
        pad = blk[2][span[0]:span[1]]
        m = re.search(r'\s*\(net\s', pad)
        e = find_matching_paren(pad, m.end() - len('(net') - 1)
        tok = pad[m.start():e]
        at = blk[0] + span[0]
        txt = txt[:at + m.start()] + txt[at + e:]
        _fp_moved(blocks, i, -(e - m.start()))
        held.append((p.component_ref, p.pad_number, tok))
    return txt, held


def repull(txt, held):
    """`txt` with each pad unpull took off its net put back on it: the token after the pad's (layers ...), where KiCad
    writes it. (txt, the pads not found: [REF.PAD])"""
    from kicad_parser import find_matching_paren
    missed = []
    blocks, first = _fp_index(txt) if held else ([], {})
    for ref, num, tok in held:
        i = first.get(ref)
        blk = (blocks[i][0], blocks[i][1], txt[blocks[i][0]:blocks[i][1]]) if i is not None else None
        span = _pad_block(blk[2], num, False) if blk else None
        if span is None:
            missed.append(f'{ref}.{num}')
            continue
        pad = blk[2][span[0]:span[1]]
        lay = pad.find('(layers')
        at = blk[0] + span[0] + (find_matching_paren(pad, lay) if lay >= 0 else len(pad) - 1)
        txt = txt[:at] + tok + txt[at:]
        _fp_moved(blocks, i, len(tok))
    return txt, missed


def escape_stamp(path, log=None):
    """THE STEP'S PACKAGE ESCAPES IN THE GROUP ITS BOARD'S RULES LIFT A CLEARANCE FOR (pair_rules.stamp_file): the
    board at `path` rewritten with them, in place, before every check of the step reads it and on the board it hands
    on. Its counts, or None -- a board whose rules name no such group untouched, read no further than its rules file"""
    import pair_rules
    return pair_rules.stamp_file(path, log=log)


def lock_lanes(txt, net_ids, net_names=(), only=None):
    """`txt` with KiCad's (locked yes) on every track and via of the nets (their ids, or their full names in the
    string dialect) -- `only` those of these uuids --, where KiCad writes it: before the (layer ...) of a track, the
    (layers ...) of a via. (txt, the items locked)"""
    from kicad_parser import find_matching_paren
    n = 0
    for tok, before in (('segment', '(layer '), ('arc', '(layer '), ('via', '(layers ')):
        out, i = [], 0
        while True:
            j = txt.find('(' + tok, i)
            while j >= 0 and txt[j + 1 + len(tok)] not in ' \n\t':
                j = txt.find('(' + tok, j + 1)
            if j < 0:
                out.append(txt[i:])
                break
            k = find_matching_paren(txt, j)
            block = txt[j:k]
            m = re.search(r'\(net (\d+)\)', block)
            m2 = block_net_name(block)
            at = block.find(before)
            if ((m and int(m.group(1)) in net_ids) or (m2 is not None and m2 in net_names)) and at > 0 \
                    and (only is None or (u := re.search(r'\((?:uuid|tstamp) "?([^"\s)]+)', block)) and u[1] in only) \
                    and not re.search(r'\(locked[\s)]|^\(\w+\s+locked\b', block):
                block = block[:at] + '(locked yes) ' + block[at:]
                n += 1
            out.append(txt[i:j] + block)
            i = k
        txt = ''.join(out)
    return txt, n


def waypoint_pairs(pcb, names, src, dest):
    """{leg: [its pads on them]} for the pairs among `names` that pass through a termination part between the arrays
    (pairs.pair_waypoints: a two-pad part with one pad on each leg, neither array) -- each pad of it nothing serves
    yet, a pad under its own leg's ball or touched by its net's copper left on its net"""
    import pairs as _pairs
    from coherent_nets import by_key, net_keys
    by = {k: i for k, (i, _n) in by_key(pcb).items()}
    keys = net_keys(pcb)
    short = [keys.get(n, n) for n in names]
    out = {}
    for _b, (pn, nn) in _pairs.pair_names(short, admit_all=True).items():
        if pn in by and nn in by:
            for pp, qn in _pairs.pair_waypoints(pcb, by[pn], by[nn], src, dest, each=True):
                for leg_, pad_ in ((pn, pp), (nn, qn)):
                    if pad_ is not None:
                        out.setdefault(leg_, []).append(pad_)
    return out


def open_nets(conn_log, keys=None):
    """the nets check_connected's log finds open: unrouted, or in pieces (whole_route.open_nets), by the whole route's
    names (`keys`, coherent_nets.net_keys)"""
    import whole_route as wr
    return wr.open_nets(conn_log, keys)


def drc_nets(drc_log, keys=None):
    """the nets check_drc's log names in its violations, by the whole route's names (`keys`, coherent_nets.net_keys):
    both sides of a line between two items, and the net of a line naming one (the warnings after them are not read,
    nor the rows of the board's length rules, whole_route.LENGTH_ROWS, which the grade does not count)"""
    import whole_route as wr
    from fanout_from_plan import drc_side_net
    out, found, kind = set(), False, None
    for ln in open(drc_log, encoding='utf-8', errors='replace') if os.path.isfile(drc_log) else ():
        found = found or ln.startswith('FOUND ')
        if ln.startswith('WARNINGS'):
            break
        m = re.match(r'([A-Z][A-Z-]*) violations \(', ln)
        if m:
            kind = m.group(1).lower()
        if not found or not ln.startswith('  ') or ln.startswith('   ') or kind in wr.LENGTH_ROWS:
            continue
        for side in ln.rstrip('\n').split(' <-> '):
            nm = drc_side_net(re.sub(r':\s*dist=.*$', '', side), keys)
            if nm:
                out.add(nm)
    return out


def _routed(run_dir):
    """the chain's best round's routed board (whole_route: OUTDIR/best.kicad_pcb), else the last round's"""
    if os.path.isfile(os.path.join(run_dir, 'best.kicad_pcb')):
        return os.path.join(run_dir, 'best.kicad_pcb')
    rs = sorted((d for d in os.listdir(run_dir) if d.startswith('r') and d[1:].isdigit()), key=lambda d: int(d[1:]))
    for d in reversed(rs):
        p = os.path.join(run_dir, d, 'seq.kicad_pcb')
        if os.path.isfile(p):
            return p
    return None


def main():
    # (a library's crash -- a signal, no Python exception -- leaves the interpreter's own traceback in the log of the
    # stage it died in: the step's stages run in this process, and a solver's abort ended it with no line at all)
    import faulthandler
    faulthandler.enable()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('board', metavar='BOARD.kicad_pcb')
    ap.add_argument('out', metavar='OUT.kicad_pcb', nargs='?', help='(omit with --find)')
    ap.add_argument('--src', help='with --dest: that one bus, a group of one, as --bus SRC:DEST names it (and how the '
                                  'step starts each bus\'s own process) -- without both, the buses bus_plan finds, '
                                  'each source\'s one group')
    ap.add_argument('--dest', help='the destination part (with --src)')
    ap.add_argument('--find', action='store_true',
                    help='print the buses the step would route, in order, and the ones it would not, each with why, '
                         'then the --bus line that names them -- at the sizes given -- and stop')
    import routing_defaults as _rd
    ap.add_argument('--bus-step', action=argparse.BooleanOptionalAction, default=_rd.BUS_STEP,
                    help='with --find: whether the full-route ways run the bus step, as its line before the --bus '
                         'line says (ON, where the user has asked for it: the plan skill plans it for every bus '
                         'listed; OFF: for none). Default: routing_defaults.BUS_STEP, which main ships '
                         'off; a route of the buses reads nothing from it')
    ap.add_argument('--bus', action='append', metavar='SRC:DEST',
                    help='a bus to route, in the order given (repeat for each), instead of the buses bus_plan finds; '
                         'DEST may be a row part (a QFN), and may name several parts, U4+U3 (one bus to all of '
                         'them, taken as one destination). The buses off one source are one group: planned '
                         'together and routed at the same time. Two chips on the same lines are three buses: '
                         'U1:U2, U1:U3 and U2:U3, the way from chip to chip')
    import routing_defaults as defaults
    ap.add_argument('--k', type=int, help="the ladder's first K nets (default: the whole ladder)")
    ap.add_argument('--rounds', type=int, metavar='R', help='taken and not used (a recorded chain may have it): a group '
                                                           'runs one round')
    ap.add_argument('--feedback-rounds', type=int, metavar='F', help='taken and not used, as --rounds')
    ap.add_argument('--round-edits', metavar='EDITS.json', help='taken and not used, as --rounds')
    ap.add_argument('--pack', action='store_true',
                    help='THE PACK, off by default (the setting BUS_PACK=1): after a round\'s lay each single lane is '
                         'pulled taut against its neighbour and laid again as packed octilinear copper (pack_lanes.py, '
                         'pack.py); the packed board is graded as the lay is and kept only where it has no more nets '
                         'open, violations or pads shut in, else the lay stands. A pair, and a lane the lay necked, stay '
                         'as laid')
    ap.add_argument('--keep-work', action='store_true',
                    help='keep the board and the models of every stage in <OUT>.bus/ (default: once every bus is routed '
                         'only its logs, events and summaries stay; a step that left one unrouted keeps all)')
    ap.add_argument('--inproc', action='store_true',
                    help="a bus's stages in one process rather than each in its own: faster, as a stage or an LP asked "
                         'again on the same inputs is answered from memory (every chain runs the step so)')
    ap.add_argument('--json-out', help='the summary: the nets routed and refused (and why), the rules, the grade '
                                     '(default: <OUT>.bus/summary.json). With --find: the buses found and not, as '
                                     'JSON -- {buses, left, step, arrays}: each bus {src, dest, nets, why}, the --bus '
                                     'arguments that name them, and the board\'s ball arrays')
    g = ap.add_argument_group('sizes', 'the chain\'s sizes, as the routing CLIs take them; one omitted is resolved as '
                                       'route.py resolves it (the board\'s Default net class, else the fallback)')
    g.add_argument('--clearance', type=float, help='the run\'s clearance (mm)')
    g.add_argument('--clearance-ceiling', type=float, help='cap the clearance at this (mm), as route.py does')
    g.add_argument('--track-width', type=float, help='the lanes\' track (mm)')
    g.add_argument('--fanout-track-width', type=float, help='the escapes\' track (mm; default: --track-width)')
    g.add_argument('--via-size', type=float, help='via diameter (mm)')
    g.add_argument('--via-drill', type=float, help='via drill (mm)')
    g.add_argument('--hole-to-hole-clearance', type=float, help='drill to drill (mm; default: the board\'s own)')
    g.add_argument('--board-edge-clearance', type=float, help='copper to edge (mm; default: the board\'s own)')
    import fab_tiers as _ft
    g.add_argument('--escalation', choices=list(_ft.ESCALATION_POLICIES), default=None,
                   help='how far below the sizes a group of buses that leaves nets open (or violations, or a ball '
                        'walled in) is routed again, as route.py\'s --escalation (default '
                        f'{_ft.DEFAULT_ESCALATION}): \'fab\' down the fab ladder to its floor, \'board\' to the '
                        'board\'s own declared floors (and with no --clearance-ceiling every size is held at the board\'s '
                        'own rules and its project left as it came), \'off\' never. The buses that left nets open are routed again '
                        'by themselves where the others are clean, else the whole group -- the lanes\' and the escapes\' '
                        'tracks and the vias a rung down together, the clearance never')
    a = ap.parse_args()
    # (a setting every bus's process reads -- the negotiated buses' too, each its own process: one with no flag of its
    # own runs under its parent's)
    if a.escalation:
        os.environ[ESCALATION_SETTING] = a.escalation
    if a.clearance_ceiling is not None:
        os.environ[CEILING_SETTING] = f'{a.clearance_ceiling:g}'
    if not os.path.isfile(a.board):
        print(f'route_bus: no board {a.board}', file=sys.stderr)
        sys.exit(2)
    sizes = {n: getattr(a, n) for n in SIZE_ARGS if getattr(a, n) is not None}
    if a.find:
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(sys.stderr):
            pcb = parse_kicad_pcb(a.board)
        with contextlib.redirect_stdout(sys.stderr):
            rules_ = resolve_rules(a.board, log=lambda *a_, **k_: print(*a_, file=sys.stderr), **sizes)
        plan = bus_plan(pcb, rules_)
        for ln in plan_lines(plan):
            print(ln)
        step = [f"{b['src']}:{b['dest']}" for b in plan['buses']]
        on_ = bool(a.bus_step)
        print('the full-route ways: the bus step ' + ('ON' if on_ else 'OFF') + ' (routing_defaults.BUS_STEP, or '
              '--bus-step) -- '
              + ('plan it for every bus listed; the plan checker\'s R21 holds the plan to that' if on_ else
                 'plan it for none of them: only where the user asks for it; R21 does not ask'))
        print('the step: ' + (' '.join(f'--bus {s_}' for s_ in step) or 'no bus -- OUT the board as it came'))
        if a.json_out:
            with open(a.json_out, 'w', encoding='utf-8') as f:
                json.dump(dict(plan, step=step, bus_step=on_, arrays=sorted(r for r, fp in pcb.footprints.items()
                                                              if len(fp.pads) > 8 and is_array(fp))), f, indent=1)
        sys.exit(0)
    if not a.out or (a.src is None) != (a.dest is None):
        ap.error('OUT is needed, and --src and --dest go together')
    if a.bus and a.src is not None:
        ap.error('--bus names the buses: no --src/--dest with it')
    # (the step's own process of one bus of a group -- its capture, ENDS_CAPTURE, or its lanes on the group's field,
    # GROUP_ENDS -- and else --src/--dest names one bus, a group of one)
    import awx_settings
    own = a.src is not None and bool(awx_settings.get('ENDS_CAPTURE') or awx_settings.get('GROUP_ENDS'))
    # (the step in the board's redo manifest, #132: after --find, which routes nothing -- it prints the buses, and its
    # --json-out is that listing -- and never a group's bus's own process, started by the step it is part of: that one gives
    # back what it frees too, for there is one a bus, all at the same time)
    if own:
        from freed_memory import stay_low
        stay_low()
    else:
        import step_processes
        step_processes.told_to_end()
        from redo_record import record_invocation
        record_invocation()
    # (before the run is spent: without ortools every stage that plans fails in a log of its own, #1355)
    from startup_checks import StartupCheckError, check_bus_dependencies
    try:
        check_bus_dependencies()
    except StartupCheckError as e:
        print(f'route_bus: {e}', file=sys.stderr)
        sys.exit(2)
    try:
        buses = [parse_bus(b) for b in a.bus] if a.bus else None
    except ValueError as e:
        ap.error(str(e))
    # (a recorded chain's flags of the rounds a group had: taken, so that it replays, and nothing done with them)
    gone = [f for f, v in (('--rounds', a.rounds), ('--feedback-rounds', a.feedback_rounds), ('--round-edits', a.round_edits))
            if v is not None]
    if gone:
        print(f'route_bus: {", ".join(gone)}: taken and not used -- a group runs one round, its ends the search\'s')
    named = buses if buses is not None else ([(a.src, a.dest)] if a.src is not None else [])
    bad = bus_usage_errors(a.board, named) if named else []
    if bad:
        for why in bad:
            print(f'route_bus: {why}', file=sys.stderr)
        sys.exit(2)
    if not own:
        buses = buses if a.src is None else [(a.src, a.dest)]
        os.environ[GRIDS_SETTING] = chain_grids(a.board)
        sys.exit(cli_exit(route_buses(a.board, a.out, buses, a.k, a.inproc, json_out=a.json_out,
                                      pack=a.pack, keep_work=a.keep_work, **sizes)[0], a.out))
    sys.exit(cli_exit(route_bus(a.board, a.out, a.src, a.dest, a.k, a.inproc, json_out=a.json_out,
                                pack=a.pack, **sizes)[0], a.out))


if __name__ == '__main__':
    main()
