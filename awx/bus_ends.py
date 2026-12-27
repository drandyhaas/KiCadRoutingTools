#!/usr/bin/env python3
"""bus_ends.py OUT.kicad_pcb BASE.kicad_pcb -- the first stage of a bus's round (whole_route): its ends as its group's
search laid them (GROUP_ENDS, group_ends.py's directory; DEST the bus's part, FANOUT_NETS the run's nets), handed on as
the round's board with its plan sidecar (OUT.plan.json), and audited: what the whole route would refuse on them. Exit 0,
or 3 with the board set aside (OUT.refused.kicad_pcb), the last resort's to lay without the lanes named."""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # #937: a research tool (awx), catalogued, shown at no door

import collections
import contextlib
import io
import json
import math
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
sys.path.insert(0, HERE)
import awx_settings  # noqa: E402
import braid as te  # noqa: E402
import group_ends  # noqa: E402


def set_aside(out_path, splits, far, stops):
    """a board the audit refuses, set aside: OUT.kicad_pcb becomes OUT.refused.kicad_pcb, with what a board
    carries beside it -- the whole route's last resort lays this board:
    - its project and rules (#441: a board with no project beside it is laid under a stock one, which the step's OUT
      then carries -- the board's DRC exclusions, rule severities and edge clearance lost);
    - its plan sidecar (OUT.plan.json, and the taut cache): the solve reads the ends' fronts from it, the braid
      its corridors, and on more than two layers the via ends are moved onto the solve's layers by it -- without it
      they stay as laid, on layers the plan does not route them on, and the band meets no tooth (TOOTH-OUT). Copied,
      not moved: the last resort reads the round's own OUT.plan.json too;
    and the findings beside it in OUT.refused.json: the lanes the last resort leaves out. Returns the set-aside board's path"""
    from copy_board import copy_siblings
    base = out_path[:-len('.kicad_pcb')]
    held = base + '.refused.kicad_pcb'
    os.replace(out_path, held)
    copy_siblings(out_path, held)
    for ext in ('.plan.json', '.taut.json'):
        if os.path.isfile(base + ext):
            shutil.copy2(base + ext, base + '.refused' + ext)
    with open(base + '.refused.json', 'w', encoding='utf-8') as f_:
        json.dump({'splits': [[pr_, end_, list(ls_)] for pr_, end_, ls_ in splits], 'far': list(far),
                   'stops': stops}, f_, indent=1)
    return held


def audit(board, names, dest):
    """what the whole route would refuse on BOARD, by its own tests on the bench the board becomes -- whole_ctx's reading of
    it (its frame, every run net's ends) and whole_frame.build, which stops on a pair SPLIT (another lane's end on the
    pair's layer between its tips, at its tooth or its berth).
    (splits, far, stops): splits [(pair, 'tooth' | 'berth', [the lanes between its tips])], far [the lanes whose
    tooth stands on the source's far face], stops [why] for anything else the whole route would stop on there. All
    empty: the board may be handed on."""
    import whole_ctx
    import whole_frame
    _d = awx_settings.get('DEST') or ''
    if len(te.dest_refs(_d)) > 1 and te.dest_refs(_d)[0] == dest:
        dest = _d                       # (DEST naming several parts, `dest` the first: the frame of the GROUP)
    with awx_settings.given({**awx_settings.environ(), 'BENCH': board, 'NETS': ','.join(names), 'DEST': dest}):
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                ctx, _cs = whole_ctx.plan()
                whole_frame.build(ctx, dest)
        except whole_frame.PairSplit as e:
            return e.splits, [], []
        except whole_frame.FarFace as e:
            return [], e.lanes, []
        except SystemExit as e:
            return [], [], [str(e)]
    return [], [], []


def audit_line(splits, far, stops):
    return '; '.join([f'{pr_} split at its {end_} (round {", ".join(ls_)})' for pr_, end_, ls_ in splits]
                     + ([f'{", ".join(far)} launch from the source\'s far face'] if far else []) + stops)


def hand_on(out_path, base, log=print):
    """THE BUS'S ENDS, as the group's search laid them (GROUP_ENDS, the group's directory: group_ends.py's OUT): BASE --
    the group's field, in the bus's frame -- is the round's board OUT_PATH as it stands, each of the bus's ends on it
    where the search left it, and the plan sidecar written beside it is the search's own (group.json): the ends, their
    layers, the escape directions, the cut. It STOPS, naming why, where BASE is not the board the search read: another
    frame, a net of the run with no ends, an end with none of its net's copper at its exit. Then the audit: 0, or 3
    where the whole route would refuse the board (set_aside)"""
    import fanout_from_plan as fp
    from coherent_nets import by_key
    from kicad_parser import parse_kicad_pcb
    group, dest = awx_settings.req('GROUP_ENDS'), awx_settings.req('DEST')
    g = json.load(open(os.path.join(group, 'group.json')))
    # (the bus by its name in the group, route_bus.bus_name: its destination's, but of one from chip to chip)
    name = awx_settings.get('BUS_NAME') or dest
    gb = (g.get('buses') or {}).get(group_ends.bus_key(name))
    if not gb or not gb.get('plan'):
        raise SystemExit(f'group ends: {os.path.join(group, "group.json")} holds no plan for the bus {name}')
    plan = gb['plan']
    names = [n for n in (awx_settings.get('FANOUT_NETS') or '').split(',') if n] or list(plan['nets'])
    miss = [n for n in names if n not in plan['ends']]
    if miss:
        raise SystemExit(f'group ends: {dest}: the run\'s nets with no ends in the group\'s model: {", ".join(miss)}')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(base)
    pads = {p.pad_number: (p.global_x, p.global_y) for p in pcb.footprints[gb['src']].pads}
    off = [n for n, q in gb['frame'].items() if n not in pads or math.hypot(pads[n][0] - q[0], pads[n][1] - q[1]) > 2e-3]
    if off:
        raise SystemExit(f'group ends: {dest}: {os.path.basename(base)} is not in the frame the group\'s model read '
                         f'the bus in ({gb["src"]}\'s pads {", ".join(off)} stand elsewhere)')
    byname = by_key(pcb)
    bare = []
    for nm in names:
        nid = byname[nm][0]
        pts = [q for s_ in pcb.segments if s_.net_id == nid for q in ((s_.start_x, s_.start_y), (s_.end_x, s_.end_y))]
        pts += [(v.x, v.y) for v in pcb.vias if v.net_id == nid]
        bare += [f'{nm} at its {("tooth", "berth")[k_]}' for k_ in (0, 1)
                 if not any(math.hypot(q[0] - plan['ends'][nm][k_][0], q[1] - plan['ends'][nm][k_][1]) < 2e-3 for q in pts)]
    if bare:
        raise SystemExit(f'group ends: {dest}: no copper of its net at the end the group\'s model laid for '
                         + ', '.join(bare))
    shutil.copyfile(base, out_path)
    fp.copy_pro(base, out_path)
    side = {k: {n: plan[k][n] for n in names} for k in ('ends', 'tooth_layer', 'dest_layer', 'tooth_dir', 'stub_dir')}
    side.update(nets=names, chi=int(plan['chi']), escape=True,
                ends_model={k: {} for k in ('over', 'load', 'x', 'front')})
    # (the blocked fronts the search chose, for the bus's solve)
    side['ends_model']['front'] = {n: v for n, v in (plan.get('front') or {}).items() if n in names}
    # (a bus to SEVERAL PARTS: each net's own part, as the bus's own fanout writes it -- the berths' box of each part
    # by itself. With none, the repair of its ends read ONE box round every part's berths, the gap between the parts
    # in it: a finding out between two parts was read as at the berths, a loop stopped for its ends on findings its
    # solve had still to answer)
    parts_ = [r_ for r_ in dest.split('+') if r_]
    if len(parts_) > 1:
        side['dest_of'] = {}
        for nm in names:
            ps_ = [p_ for p_ in byname[nm][1].pads if p_.component_ref in parts_]
            if ps_:
                e_ = plan['ends'][nm][1]
                side['dest_of'][nm] = min(ps_, key=lambda p_: math.hypot(p_.global_x - e_[0],
                                                                         p_.global_y - e_[1])).component_ref
    # (the cuts the model read the ends at, and a group's ways in: the frame takes the ones it is given)
    for k in ('dest_cut', 'src_cut', 'dest_entry', 'ends_at'):
        if plan.get(k) is not None:
            side[k] = plan[k]
    if len(parts_) > 1:
        side['dest_of'].update(plan.get('ends_at') or {})
    if plan.get('held_layers') is not None:     # (the lanes whose ends' layers stay the model's: layers_free)
        side['held_layers'] = [n for n in plan['held_layers'] if n in names]
    if plan.get('stay'):                        # (the lanes that pay for leaving their byte's layer: one_layer)
        side['stay'] = {n: plan['stay'][n] for n in names if n in plan['stay']}
    if plan.get('end_layers'):                  # (the layers each end has room on: bus_plan)
        side['end_layers'] = {n: plan['end_layers'][n] for n in names if n in plan['end_layers']}
    with open(out_path[:-len('.kicad_pcb')] + '.plan.json', 'w', encoding='utf-8') as f:
        json.dump(side, f, indent=1)
    by = collections.Counter((('tooth', 'berth')[k_], side[('tooth_layer', 'dest_layer')[k_]][n]) for n in names
                             for k_ in (0, 1))
    log(f'group ends: {len(names)} nets to {dest}, each end as the group\'s model laid it on '
        f'{os.path.basename(base)} -- nothing fanned out, no end chosen')
    log(f'  plan model (the group\'s ends): {gb.get("crossings")} crossings, {gb.get("changes")} lanes changing layer; '
        + ', '.join(f'{e_} {L_} {n_}' for (e_, L_), n_ in sorted(by.items())))
    sp, far, stops = audit(out_path, names, dest)
    if sp or far or stops:
        held = set_aside(out_path, sp, far, stops)
        log(f'REFUSED by the audit of the ends: {audit_line(sp, far, stops)} -- the board set aside as '
            f'{os.path.basename(held)}')
        return 3
    log('audit of the ends: clean')
    return 0


def main():
    if len(sys.argv) != 3 or sys.argv[1].startswith('-'):
        print('usage: ' + __doc__.split(' -- ', 1)[0].strip())
        sys.exit(0 if '--help' in sys.argv else 2)
    import rules as _rules
    import source_realize as sr
    # (the design rules installed once for the stage's process: the run's, supplied by the step)
    own = _rules.install_defaults()
    print(f'rules: clearance {te.SPEC_CLEARANCE} (hug {te.CLEAR}), track {te.TRACK}, fanout {sr.FAN_TRACK}/{sr.FAN_CLEAR}, '
          f'via {te.VIA_SIZE}/{te.VIA_DRILL}  [{own.source}]')
    sys.exit(hand_on(sys.argv[1], sys.argv[2]))


if __name__ == '__main__':
    main()
