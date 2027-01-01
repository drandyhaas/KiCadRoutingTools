"""negotiated_buses.py -- the buses off ONE source array routed as one GROUP (route_bus.route_buses: each source's
buses, found by route_bus.bus_plan or named by --bus; a bus alone on its array is a group of one).

    python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb [--bus SRC:DEST1 --bus SRC:DEST2 ..]

route_grouped:
1. CAPTURE: each bus read by itself on BOARD -- its nets, its pads, its frame, its cut, its sizes (route_bus --src/--dest
   under ENDS_CAPTURE, a process each, all at the same time).
2. THE GROUP'S ENDS (group_ends.py): every bus's teeth and berths found by ONE search, with the arrays' fanout -- every
   ball of the shared source and of each destination that is a ball array served -- and laid on BOARD: the SHARED
   FIELD.
3. ON THE FIELD (route_on_field): every bus routed on the shared field at the same time, a process each (GROUP_ENDS:
   its ends the field's), its own whole route in its own frame. With more buses than one their rounds' first plans
   and every loop's re-solve are one COUPLED SOLVE, the buses in step (JOINT_DIR: whole_route.joint_sync and
   joint_loop_sync, whole_joint.py: where two buses' laid-out lanes cross or come within a lane's pitch, their layers
   differ there or the coupling is paid for), and every stage plans round the other buses' lanes as they publish them
   (joint_lanes) in the buses' STANDING ORDER (standing_order): of two buses the later plans round the earlier one's
   planned lanes, the earlier round the later one's only once they are laid. A bus whose process ends is said ended
   right away, so no other waits for it. A net several of the buses would lay is one bus's lane, by the same rule
   in every bus's process (GROUP_BUSES, route_bus.lane_owners).
4. MERGED (merge): OUT is the first bus's board with every other bus's nets' copper from that bus's own board -- those
   it routed and those it put back as they came --, every routed net protected. Each DRC violation between two buses'
   nets, or between a bus's net and another, is named (conflicts.json); another net's copper in one is given back to
   the chain (give_back).

Every bus is its own routing step, in its own process with its own pool of threads, so N buses are N runs at the same
time. Everything is written in OUT's work directory, <OUT stem>.bus/: caps/, capture/DEST/, group/ (the ends' output,
the shared field), solo/DEST/ or neg/DEST/, negotiation/ (the buses' meeting place), conflicts.json and
summary.json.

Exits as route_buses does: 0 when every bus is handed on routed and the merge has no cross-bus conflict, 1 otherwise,
2 on a usage error.
"""
import collections
import contextlib
import io
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import awx_settings  # noqa: E402
import bus_events  # noqa: E402
from coherent_nets import block_net_name  # noqa: E402
from lattice_capture import file_name  # noqa: E402
import step_processes  # noqa: E402

# (s) between looks at the buses' processes: the merge waits for the last one's end and for no more. At 5 s it waited
# up to that long past the end, each time a group's buses were routed -- a round, a rung
EXIT_POLL = 0.25
RESERVED = 'reserved'   # (the protection a bus's nets carry on the shared field until the merge)
FIELD_NUDGE = 0.5       # (merge) mm: a field via a bus moved -- a crowded end's room (ends_nudge) -- stands this near


def _summary_of(bus):
    """the name of the file that `bus` (src, dest), routed by itself, writes its summary to"""
    return file_name(f'{bus[0]}-{bus[1]}', '_.-+~') + '.summary.json'


def _bus_argv(board, out, bus, k, inproc, sizes):
    """route_bus.py's command line for `bus` by itself, BOARD to OUT, at the run's sizes"""
    src, dest = bus
    # (the bus BY ITSELF: route_bus.route_bus, its summary where _bus_out reads it; its layers the environment's
    # ROUTE_LAYERS, which route_buses gives every bus's process)
    argv = [sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'route_bus.py'), board, out,
            '--src', src, '--dest', dest,
            '--json-out', os.path.join(out[:-len('.kicad_pcb')] + '.bus', _summary_of(bus))]
    if k:
        argv += ['--k', str(k)]
    if inproc:
        argv.append('--inproc')
    # (the sizes a bus's process takes: a group's without its own record of its rule regions, route_bus.step_sizes)
    import route_bus as rb
    for name, v in sorted(rb.step_sizes(sizes).items()):
        argv += ['--' + name.replace('_', '-'), str(v)]
    return argv


def _grade_line(log_path):
    """the last BUS line a bus's log has; without one why no lane of it was laid, where the log says so (whole_route.NO_LANE: the stage that lays them
    died, and the step went on with every net open and exit 0); or None"""
    from whole_route import NO_LANE
    got = why = None
    try:
        with open(log_path, encoding='utf-8', errors='replace') as f:
            for ln in f:
                if ln.startswith('BUS '):
                    got = ln.rstrip('\n')
                elif ln.strip().startswith(NO_LANE):
                    why = ln.strip()
    except OSError:
        pass
    return got or why


def _run_all(jobs, log, buses, ended=None, of=None):
    """`jobs` [(name, argv, env, log path)] run at the same time, a process each, in awx/; {name: exit code}.
    `ended(name)` is called as each ends. Every process still running when this one stops is stopped with it. `buses` {name: (its source, its destination)},
    for their progress events (bus_events), of the group off the source `of` (the first's own, where none is given)"""
    procs, group = {}, of or next(iter(buses.values()))[0]
    t0 = time.time()
    try:
        for name, argv, env, lp in jobs:
            f = open(lp, 'w', encoding='utf-8')
            procs[name] = (subprocess.Popen(argv, cwd=HERE, env=env, stdout=f, stderr=subprocess.STDOUT), f)
        codes = {}
        while len(codes) < len(procs):
            step_processes.with_parent()
            for name, (p, f) in procs.items():
                if name in codes or p.poll() is None:
                    continue
                f.close()
                codes[name] = p.returncode
                if ended:
                    ended(name)
                g = _grade_line(next(lp for n_, _a, _e, lp in jobs if n_ == name))
                log(f'  {name}: exit {p.returncode} after {int(time.time() - t0)} s' + (f' -- {g}' if g else ''))
                bus_events.emit('bus', 'exit', group=group, bus=':'.join(buses[name]), exit=p.returncode,
                                secs=int(time.time() - t0), log=next(lp for n_, _a, _e, lp in jobs if n_ == name))
            if len(codes) < len(procs):
                time.sleep(EXIT_POLL)
        return codes
    finally:
        for p, f in procs.values():
            step_processes.stop(p)
            f.close()


def _set_protected(pro, mapping):
    """`pro`'s protected nets made `mapping` (persist_protected_nets merges into the map, and a reservation lifted is
    one taken out of it)"""
    import tool_records
    from protected_nets import PRO_KEY, PRO_NAMESPACE
    proj = tool_records.load_project(pro)
    proj.setdefault(PRO_NAMESPACE, {})[PRO_KEY] = dict(sorted(mapping.items()))
    tool_records.stamp_revision(proj)
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=2)


def merge(out, boards, src=None, log=print, field=None, group=None):
    """OUT: the first of `boards` [(board, summary)] with each other's nets' copper taken from its own board -- every
    net of that bus, the ones it routed and the ones it put back as they came (its summary's 'routed' and 'refused'): a
    net put back keeps only the pieces of its escape the bus's lanes still clear, which the shared field's whole escape
    on the first board does not --, their copper on the first off first; OUT's project the first's, its protected nets
    every board's but the reservations (a net a bus routed protected as that bus has it); and with `field` (the board
    the buses were routed on), each part another bus moved from where the shared field has it -- a small part out of
    its lanes' way (whole_route.repair_passives) -- where that bus left it, and each VIA of the field's own copper (a
    net no bus routes: a plane's, a supply's) that a bus moved to give one of its ends room (field_via_moves) where that
    bus left it. A NET TWO OF THE BUSES LAY, each a lane of its own (route_bus.line_buses), has what each bus laid itself and has left of its own lane's ends on the field
    (`group`, its directory: group_ends.whose); what two lanes stand on, locked there, once and free again, from the first of the buses THAT STAND ON IT: of a line that runs on through
    several chips no bus is on every ball's via. Returns {net short name: the bus (route_bus.bus_name, of the group off
    `src`) that routed it, the first of two}"""
    import group_ends
    import make_bench as mb
    import route_bus as rb
    from copy_board import copy_board
    from coherent_nets import net_keys
    from kicad_parser import parse_kicad_pcb
    from protected_nets import read_protected_nets, pro_path_for_board
    base_b, rest = boards[0][0], boards[1:]
    with contextlib.redirect_stdout(io.StringIO()):
        pb = parse_kicad_pcb(base_b)
    txt = open(base_b, encoding='utf-8').read()
    full_of = {}
    for full, short in net_keys(pb).items():
        full_of.setdefault(short, full)
    bus_of, prot = {}, {}
    for b, s in boards:
        j = json.load(open(s))
        for n in j.get('routed') or []:
            bus_of.setdefault(n, rb.bus_name((j['src'], j['dest']), src))
        for n, why in read_protected_nets(pro_path_for_board(b)).items():
            if why != RESERVED or n not in prot:
                prot[n] = why
    add = []
    # (the field's own vias -- of the nets no bus routes -- for the moves the buses made of them: field_via_moves)
    fvias, nudged = None, []
    if field:
        every_ = set()
        for b, s in boards:
            j = json.load(open(s))
            every_ |= {full_of[n] for n in list(j.get('routed') or []) + list(j.get('refused') or {}) if n in full_of}
        with contextlib.redirect_stdout(io.StringIO()):
            fvias = field_vias(parse_kicad_pcb(field), every_)
    # OF A NET TWO OF THEM LAY each gives what it laid, and of the field's copper its own lane's; what two lanes stand on once (`once`: given), and the first of them what is nobody's, too
    uid = lambda blk: (re.search(r'\(uuid "([^"]+)"\)', blk) or (None, ''))[1]            # noqa: E731
    on_field, had, held, once = set(), set(), set(), set()
    if group and field:
        with open(field, encoding='utf-8') as f:
            on_field = set(re.findall(r'\(uuid "([^"]+)"\)', f.read()))

    def of_two(name):
        """(what the field says of the nets bus `name` lays and another too, group_ends.whose; those nets, by their full names)"""
        w = group_ends.whose(group, name)
        held.update(w.both)
        return w, {full_of[n] for n in w.nets if n in full_of}
    named = lambda s: (lambda j: rb.bus_name((j['src'], j['dest']), src))(json.load(open(s)))           # noqa: E731
    w, two = of_two(named(boards[0][1]))
    for token in ('segment', 'via') if two else ():
        txt = mb.walk_blocks(txt, token, lambda blk: uid(blk) in w.theirs)
    had, once = had | two, once | w.both
    for b, s in rest:
        j = json.load(open(s))
        names = {full_of[n] for n in list(j.get('routed') or []) + list(j.get('refused') or {}) if n in full_of}
        name = named(s)
        w, two = of_two(name)
        txt, _n = mb.strip_pair_copper(txt, pb, names - (two & had))
        with contextlib.redirect_stdout(io.StringIO()):
            pbb = parse_kicad_pcb(b)
        ids = {i for i, n in pbb.nets.items() if n.name in names}
        if fvias:
            for old_, new_, net_, gone_, laid_ in field_via_moves(fvias, pbb, open(b, encoding='utf-8').read()):
                # (one already moved on OUT -- by the first bus, on its own board, or by a bus before this one: its
                # first move stands, and this one is said)
                if f'(uuid "{old_}")' not in txt:
                    log(f'  merged: {name} moved a {net_} via another bus had moved -- the first move stands')
                    continue
                txt = mb.walk_blocks(txt, 'via', lambda blk, u=old_: f'(uuid "{u}")' in blk)
                if gone_:
                    txt = mb.walk_blocks(txt, 'segment', lambda blk, us=gone_: any(f'(uuid "{u}")' in blk for u in us))
                add += [new_, *laid_]
                nudged.append(f'{net_} ({name})')

        def grab(block, ids=ids, names=names, w=w, two=two, pbb=pbb):
            m = re.search(r'\(net (\d+)\)', block)
            m2 = block_net_name(block)
            if (m and int(m.group(1)) in ids) or (m2 is not None and m2 in names):
                net, u = m2 if m2 is not None else pbb.nets[int(m.group(1))].name, uid(block)
                if net not in two or u not in on_field or u in w.mine or (u not in once if u in w.both else net not in had and u not in w.theirs):
                    add.append(block)
            return False
        bt = open(b, encoding='utf-8').read()
        mb.walk_blocks(bt, 'segment', grab)
        mb.walk_blocks(bt, 'via', grab)
        had, once = had | two, once | w.both
        log(f'  merged: {name}\'s {len(names)} net(s), {len(j.get("routed") or [])} of them routed')
    if nudged:
        log(f'  merged: {len(nudged)} via(s) of the field\'s own copper where the bus that moved them left them: '
            + ', '.join(nudged))
    end = txt.rstrip().rfind(')')
    txt = txt[:end].rstrip() + '\n' + ''.join(f'\t{b_}\n' for b_ in add) + txt[end:]
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(base_b, out)
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    if field:
        import whole_route as wr
        was = wr.footprint_poses(field)
        moved = {}
        for b, s in rest:
            moved.update({r_: p_ for r_, p_ in wr.footprint_poses(b).items() if r_ in was and was[r_] != p_})
        if moved:
            got = wr.place_held(out, out[:-len('.kicad_pcb')] + '.posed.kicad_pcb', moved)
            if got != out:
                shutil.copyfile(got, out)
            log(f'  merged: {len(moved)} part(s) where their bus moved them: ' + ', '.join(sorted(moved)))
    # (the merged project's floors: the first board's, lowered to the copper every bus laid, as every stage's own board
    # is stamped. A bus whose step narrowed a lane's end to the fab floor wrote that floor to its own project alone,
    # and the merged board, graded at the first bus's, read that bus's tracks as under width)
    import fanout_from_plan as fp_
    with contextlib.redirect_stdout(io.StringIO()):
        fp_.copy_pro(base_b, out)
    _set_protected(pro_path_for_board(out), {n: v for n, v in prot.items() if v != RESERVED})
    group_ends.lock(out, held, on=False)
    return bus_of


def field_vias(field_pcb, names):
    """{uuid: via} of the shared field's own copper: its vias of the nets none of the buses routes (`names`, full
    names); {uuid} of every via the field has (to tell a via a bus added from one it kept); the nets' names; {uuid: track} of the same nets"""
    nm = {i: n.name for i, n in field_pcb.nets.items()}
    return ({v.uuid: v for v in field_pcb.vias if nm.get(v.net_id) and nm[v.net_id] not in names},
            {v.uuid for v in field_pcb.vias}, nm,
            {s.uuid: s for s in field_pcb.segments if nm.get(s.net_id) and nm[s.net_id] not in names})


def field_via_moves(fvias, pcb, txt):
    """[(the field via's uuid, the bus's via block, net, {uuid} of the field's tracks that ended at it, [the blocks of the tracks laid to its new place])]:
    each via of the shared field's own copper (field_vias) that a
    bus's board -- `pcb`, its text `txt` -- has no more, a via of the same net standing within FIELD_NUDGE of it there
    that the field has not: the bus MOVED it (ends_nudge gives a crowded end its room so, the via's uuid new). Its lanes
    were laid beside the via's new place; the field's, read off another board, stood across them. The nearest such via
    for each, each taken once. ITS TRACKS GO WITH IT: left where the field had them, they ended beside a via moved further than its own radius, and what
    hung on them -- a supply's ball -- was cut off"""
    import make_bench as mb
    own, every, fname, tracks = fvias
    nm = {i: n.name for i, n in pcb.nets.items()}
    have = {v.uuid for v in pcb.vias}
    new = [v for v in pcb.vias if v.uuid not in every and nm.get(v.net_id)]
    here = {s.uuid for s in pcb.segments}
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))              # noqa: E731
    at = lambda s, q: any(math.dist(p, q) < 5e-3 for p in ends(s))             # noqa: E731

    def block(token, u):
        got = []
        mb.walk_blocks(txt, token, lambda blk: (got.append(blk) if f'(uuid "{u}")' in blk else None) and False)
        return got
    out, taken = [], set()
    for u, v in sorted(own.items()):
        if u in have:
            continue
        near = [w for w in new if w.uuid not in taken and nm[w.net_id] == fname[v.net_id]
                and math.hypot(w.x - v.x, w.y - v.y) <= FIELD_NUDGE]
        if not near:
            continue
        w = min(near, key=lambda w_: (math.hypot(w_.x - v.x, w_.y - v.y), w_.uuid))
        got = block('via', w.uuid)
        if got:
            taken.add(w.uuid)
            net = fname[v.net_id]
            gone = {k for k, s in tracks.items() if fname[s.net_id] == net and k not in here and at(s, (v.x, v.y))}
            # (from its new place on, by the tracks of its net the field has not)
            left, tips, laid = [s for s in pcb.segments if nm.get(s.net_id) == net and s.uuid not in tracks], [(w.x, w.y)], []
            while tips:
                q = tips.pop()
                on = [s for s in left if at(s, q)]
                left, laid = [s for s in left if s not in on], laid + on
                tips += [p for s in on for p in ends(s) if math.dist(p, q) >= 5e-3]
            out.append((u, got[0], net, gone, [b_ for s in laid for b_ in block('segment', s.uuid)]))
    return out


def stand_clear(out, path, log=print):
    """A VIA OF NO BUS'S NET that stands in a bus's lane on the merged board `out` (`path`: its conflicts) moved clear of
    it: by what it lacks, a quarter of its size at most, to a place clear of everything there, its net joined as before
    (pcb_modification.nudge_grazing_vias, the router's pass for such a via). One with no such place stays, named. A bus
    gives a crowded lane end its room by moving a supply's via on its own board (field_via_moves), and the buses still
    planning lay their lanes round the place it left: two lanes of two buses came 0.03 and 0.05 mm inside the rule of
    one such via, the group was laid again a rung down for it, and the step reached its hour with no board. Returns the
    number moved"""
    import make_bench as mb
    import ship_vias
    from coherent_nets import net_keys
    from kicad_parser import is_immutable_copper, parse_kicad_pcb
    from list_nets import net_clearance_map_by_id
    from pcb_modification import nudge_grazing_vias
    conf = json.load(open(path))
    at_ = {n_: c_['at'] for c_ in conf if 'via' in c_['type'] and c_['at'] and bool(c_['bus1']) != bool(c_['bus2'])
           for n_ in [c_['net2'] if c_['bus1'] else c_['net1']]}
    if not at_:
        return 0
    graded = json.load(open(path[:-len('.json')] + '.drc.json'))['graded_at']
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(out)
        keys = net_keys(pcb)
        near = {}
        for v in pcb.vias:
            net = pcb.nets[v.net_id].name if v.net_id in pcb.nets else None
            xy = at_.get(keys.get(net, net))
            if xy and not is_immutable_copper(v) and math.hypot(v.x - xy[0], v.y - xy[1]) <= v.size:
                near[id(v)] = (v, net, v.x, v.y)
        nudge_grazing_vias([], pcb, {v.net_id for v, *_ in near.values()}, clearance=graded['clearance'],
                           hole_to_hole=graded['hole_to_hole_clearance'], allowed_via_ids=set(near),
                           max_shift=max((v.size for v, *_ in near.values()), default=0.0) / 4,
                           net_clearances=net_clearance_map_by_id(out, {i: n.name for i, n in pcb.nets.items()}),
                           board_edge_clearance=graded['board_edge_clearance'])
    moved = [(v, net, math.hypot(v.x - x, v.y - y)) for v, net, x, y in near.values() if (v.x, v.y) != (x, y)]
    if not moved:
        return 0
    txt, add = open(out, encoding='utf-8').read(), []
    for v, _net, _d in moved:
        def take(blk, v=v):
            if f'(uuid "{v.uuid}")' not in blk:
                return False
            add.append(re.sub(r'\(at [-\d.]+ [-\d.]+\)', f'(at {v.x:.6f} {v.y:.6f})', blk, count=1))
            return True
        txt = mb.walk_blocks(txt, 'via', take)
    end = txt.rstrip().rfind(')')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt[:end].rstrip() + '\n' + ''.join(f'\t{b_}\n' for b_ in add) + txt[end:])
    ship_vias.stamp(out, 'the merged board', log)       # (one moved under a pad of its own net declared filled and capped)
    log('  the merged board: moved clear of the lanes beside it: '
        + ', '.join(f'a {net} via ({d:.3f} mm)' for _v, net, d in moved))
    return len(moved)


def conflicts(out, bus_of, path, log=print):
    """The merged board's DRC (check_drc at its project's floor) read for violations between two buses' nets, or a
    bus's and another net's, written to `path` [{type, net1, bus1, net2, bus2, layer, at}]; their number, or None when
    the check gave nothing to read. With them there, not counted, those of NO BUS'S NET (`bus1` and `bus2` None): what the shared field laid a ball or a pad beside the buses"""
    from coherent_nets import net_keys
    from kicad_parser import parse_kicad_pcb
    jp = path[:-len('.json')] + '.drc.json'
    import whole_route as wr
    import route_bus as rb_
    rb_.escape_stamp(out)
    subprocess.run([sys.executable, os.path.join(HERE, '..', 'py_router', 'check_drc.py'), out, *wr.DRC_TOL,
                    '--max-print', '0', '--json', jp], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        items = [it for it in (json.load(open(jp)).get('items') or []) if not it.get('accepted')]
    except (OSError, ValueError):
        log('  the merged board\'s DRC gave nothing to read')
        return None
    with contextlib.redirect_stdout(io.StringIO()):
        keys = net_keys(parse_kicad_pcb(out))
    sk = lambda n: keys.get(n, (n or '').rsplit('/', 1)[-1])  # noqa: E731

    def at(it):
        for k in ('cross_point', 'closest_pt1', 'via_loc', 'pad_loc'):
            if it.get(k):
                return [round(float(v), 3) for v in it[k][:2]]
        l_ = it.get('loc1')
        if l_:
            return [round((l_[0] + l_[2]) / 2, 3), round((l_[1] + l_[3]) / 2, 3)] if len(l_) == 4 else list(l_[:2])
        return None
    conf, others = [], []
    for it in items:
        n1, n2 = sk(it.get('net1')), sk(it.get('net2'))
        b1, b2 = bus_of.get(n1), bus_of.get(n2)
        # (two NETS: a bus net against no net -- the board's edge, a hole -- is its own run's violation, which no
        # merge makes and nothing here settles; counted between buses, it failed the step with nothing to give back)
        row = {'type': it['type'], 'net1': n1, 'bus1': b1, 'net2': n2, 'bus2': b2, 'layer': it.get('layer'), 'at': at(it)}
        if n1 and n2 and '<no net>' not in (n1, n2) and (b1 or b2) and b1 != b2:
            conf.append(row)
        elif not (b1 or b2) and {n1, n2} - {'', '<no net>'} and it['type'] not in wr.LENGTH_ROWS:
            others.append(row)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(conf + others, f, indent=1)
    pairs = collections.Counter(tuple(sorted((x['net1'], x['net2']))) for x in conf)
    log(f'  the merged board: {len(items)} DRC violation(s), {len(conf)} between buses'
        + (': ' + ', '.join(f'{a}/{b}' for a, b in sorted(pairs))[:600] if conf else ''))
    return len(conf)


NEAR_THERE = 0.5            # (mm from where the check names a violation: copper of its net that near is what made it)


def give_back(out, board, path, log=print, order=()):
    """The merged board's conflicts between a bus's net and ANOTHER net (conflicts.json at `path`) settled by giving the
    other net back: its copper this step laid -- on `out` and not on the board the step came in with, `board` -- taken
    off `out`, the net left for the rest of the chain to route (another net's copper the step may take up, a bus net's
    never). A whole-array bus lays the shared array's other nets again each round, round its own escapes there, and the
    other buses, routed round the shared field's, never see it: an other net's escape laid onto the layer another bus's
    lane ran on was the merged board's one conflict.
    TWO BUSES' NETS MEETING, the buses in the STANDING ORDER `order` (standing_order): the net of the LATER bus given
    back the same way -- the bus that planned round the earlier one's lanes and laid after it, so the one that met
    copper it should have gone round. It stays the step's own: open now, the group's router routes it on the board
    as it stands, every other lane held (route_bus.bus_leftovers, router_first), a pair's leg the whole route's again
    -- a meeting at one via is answered there, not by laying every bus of the group again a rung down. A bus a lane's
    repair re-escaped into another bus's track that had been laid since met it at one via: the whole group was laid
    again at the advanced tier's sizes; given back, route.py joined that net on the group's board in 33 s. Two buses
    not in `order` stay as they are, named.
    ONE OF NO BUS'S NET, by itself or with another such -- a ball's or a pad's way that the shared field laid, too near the board's edge, or one leg of a pair too near the other --: each whose copper
    the step laid there. Left where it was, one such via, or two legs of a pair 0.01 mm too near, had a group of 128 lanes laid again and then given up. Returns the nets given back"""
    import make_bench as mb
    from coherent_nets import net_keys
    from kicad_parser import parse_kicad_pcb
    try:
        conf = json.load(open(path))
    except (OSError, ValueError):
        return []
    give = sorted({c_['net2'] if c_['bus1'] else c_['net1'] for c_ in conf
                   if bool(c_['bus1']) != bool(c_['bus2']) and (c_['net2'] if c_['bus1'] else c_['net1'])})
    rank = {d_: i_ for i_, d_ in enumerate(order or ())}
    later = sorted({(c_['net1'] if rank[c_['bus1']] > rank[c_['bus2']] else c_['net2']) for c_ in conf
                    if c_['bus1'] and c_['bus2'] and c_['bus1'] != c_['bus2']
                    and c_['bus1'] in rank and c_['bus2'] in rank and c_['net1'] and c_['net2']})
    give = sorted(set(give) | set(later))
    alone = [c_ for c_ in conf if not c_['bus1'] and not c_['bus2'] and c_['at']]
    if not give and not alone:
        return []
    with contextlib.redirect_stdout(io.StringIO()):
        po, pi = parse_kicad_pcb(out), parse_kicad_pcb(board)
    # (never a net with a POUR: its copper here is the whole-array fanout's drops at every array, and given back for
    # one drop that met a lane, every drop of the plane went -- as the step's own grade never puts a zone's net back;
    # its conflict stays named for the rest of the chain)
    keys_ = net_keys(po)
    r3 = lambda p_: (round(p_[0], 3), round(p_[1], 3))   # noqa: E731
    its = lambda o_: {r3((o_.x, o_.y)), 'via'} if hasattr(o_, 'drill') else {r3((o_.start_x, o_.start_y)), r3((o_.end_x, o_.end_y)), o_.layer}      # noqa: E731

    def on(pcb, names=None):
        """{what each track and via of `pcb` is known by: its net}, those of the nets `names` (full) alone"""
        return {frozenset(its(o_)): pcb.nets[o_.net_id].name for o_ in (*pcb.segments, *pcb.vias)
                if o_.net_id in pcb.nets and (names is None or pcb.nets[o_.net_id].name in names)}
    if alone:
        from geometry_utils import point_to_segment_distance
        had = set(on(pi))
        new = [(keys_.get(n_, n_), o_) for o_ in (*po.segments, *po.vias) if o_.net_id in po.nets and frozenset(its(o_)) not in had for n_ in (po.nets[o_.net_id].name,)]
        near = lambda o_, x, y: (math.hypot(o_.x - x, o_.y - y) if hasattr(o_, 'drill') else point_to_segment_distance(x, y, o_.start_x, o_.start_y, o_.end_x, o_.end_y)) < NEAR_THERE   # noqa: E731
        give = sorted({*give, *(n_ for c_ in alone for n_ in (c_['net1'], c_['net2']) if n_ and any(k_ == n_ and near(o_, *c_['at']) for k_, o_ in new))})
    zone_ = {keys_.get(po.nets[z_.net_id].name, po.nets[z_.net_id].name) for z_ in (po.zones or [])
             if z_.net_id in po.nets}
    kept_ = sorted(set(give) & zone_)
    give = [g_ for g_ in give if g_ not in zone_]
    if kept_:
        log(f'  the merged board: {", ".join(kept_)} met another net but pour(s) -- not given back, named')
    if not give:
        return []
    full = {f_ for f_, s_ in keys_.items() if s_ in give}
    ids = {i_ for i_, n_ in po.nets.items() if n_.name in full}
    came, gone = set(on(pi, full)), [0]

    def laid_here(token):
        def f(block):
            m = re.search(r'\(net (\d+)\)', block)
            m2 = block_net_name(block)
            if not ((m and int(m.group(1)) in ids) or (m2 is not None and m2 in full)):
                return False
            a_, b_, L_ = mb.block_geom(block, token)
            key = frozenset((r3(a_), r3(b_))) | {L_} if token == 'segment' else frozenset({r3(a_), 'via'})
            if key in came:
                return False
            gone[0] += 1
            return True
        return f
    txt = open(out, encoding='utf-8').read()
    txt = mb.walk_blocks(txt, 'segment', laid_here('segment'))
    txt = mb.walk_blocks(txt, 'via', laid_here('via'))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    mine_ = [g_ for g_ in give if g_ in later]
    log(f'  the merged board: {", ".join(give)} given back -- {gone[0]} piece(s) of copper the step laid them taken off, '
        + (f'{", ".join(mine_)} of a later bus in the standing order, open for the group\'s router' if mine_ else '')
        + ('; ' if mine_ and len(mine_) < len(give) else '')
        + (f'theirs to route in the rest of the chain (each met another net there, or the board\'s edge)' if len(mine_) < len(give) else ''))
    return give


def protect_laid(board, out, log=print):
    """The POURED nets the step laid copper of on `out` -- a plane ball's stub and via, a tie beneath a bus's part:
    copper `board`, the board as it came, has not -- recorded protected in `out`'s project beside the bus nets. A
    later step that rips such a net to try one of its taps again takes that copper with it, beneath the buses'
    lanes, where no later step can lay it again. Returns their names"""
    from kicad_parser import parse_kicad_pcb
    from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets
    with contextlib.redirect_stdout(io.StringIO()):
        a, b = parse_kicad_pcb(board), parse_kicad_pcb(out)
    poured = {z.net_id for z in (b.zones or []) if z.net_id}
    nm = lambda p, i: p.nets[i].name if i in p.nets else ''        # noqa: E731
    key = lambda p, s: (nm(p, s.net_id), s.layer, round(s.start_x, 3), round(s.start_y, 3),   # noqa: E731
                        round(s.end_x, 3), round(s.end_y, 3))
    had = {key(a, s) for s in a.segments if not getattr(s, 'graphic', False)}
    hadv = {(nm(a, v.net_id), round(v.x, 3), round(v.y, 3)) for v in a.vias}
    laid = {nm(b, s.net_id) for s in b.segments if s.net_id in poured and not getattr(s, 'graphic', False)
            and key(b, s) not in had} | \
        {nm(b, v.net_id) for v in b.vias if v.net_id in poured
         and (nm(b, v.net_id), round(v.x, 3), round(v.y, 3)) not in hadv}
    pro = pro_path_for_board(out)
    new = sorted(laid - set(read_protected_nets(pro)))
    if new:
        persist_protected_nets(pro, {n: 'bus' for n in new}, verbose=False)
        log(f'  protected with the bus nets: {len(new)} poured net(s) the step laid copper of ({", ".join(new)[:160]})')
    return sorted(laid)


# THE GROUP'S BUSES, as every bus's process takes them (route_bus.group_buses): a net that more than one bus of the
# group would lay as a lane is one bus's, and each process says which by the same rule (route_bus.lane_owners)
GROUP_BUSES = 'GROUP_BUSES'


def buses_setting(buses):
    """{GROUP_BUSES: `buses` [(src, dest)] as a bus's process reads them}"""
    return {GROUP_BUSES: json.dumps([list(b_) for b_ in buses])}


def _capture_all(jobs, files, log, buses, of):
    """`jobs` (_bus_job's: each bus by itself, ENDS_CAPTURE) run at the same time, each STOPPED as soon as
    its capture stands (`files` {name: its path}): what the group's search reads of the bus and its run's settings
    (lattice_capture).
    {name: whether its capture stands}. `buses`, `of`: _run_all's"""
    procs, t0, got = {}, time.time(), {}
    stop = (lambda p: os.killpg(p.pid, signal.SIGTERM)) if hasattr(os, 'killpg') else (lambda p: p.terminate())
    try:
        for name, argv, env, lp in jobs:
            f = open(lp, 'w', encoding='utf-8')
            procs[name] = (subprocess.Popen(argv, cwd=HERE, env=env, stdout=f, stderr=subprocess.STDOUT,
                                            start_new_session=hasattr(os, 'killpg')), f)
        left = set(procs)
        while left:
            step_processes.with_parent()
            for name in sorted(left):
                p = procs[name][0]
                if not os.path.isfile(files[name]) and p.poll() is None:
                    continue
                got[name] = os.path.isfile(files[name])
                left.discard(name)
                log(f'  {name}: ' + ('captured' if got[name] else f'NOT captured (exit {p.returncode})')
                    + f' after {int(time.time() - t0)} s')
                bus_events.emit('capture', 'end', group=of, bus=':'.join(buses[name]), ok=got[name], exit=p.returncode,
                                secs=int(time.time() - t0), log=next(lp for n_, _a, _e, lp in jobs if n_ == name))
            if left:
                # (EXIT_POLL, as the buses' exits are seen: at 5 s a capture that stood was read up to that late --
                # four buses' captures stood 12 to 21 s in and the group's ends began at 25)
                time.sleep(EXIT_POLL)
        return got
    finally:
        for p, f in procs.values():
            if p.poll() is None:
                try:
                    stop(p)
                    p.wait(timeout=30)
                except (OSError, subprocess.TimeoutExpired):
                    p.kill()
            f.close()


# group_ends' exit where a bus has no room at these sizes and a rung below has (its NO_ROOM)
ENDS_NO_ROOM = 7


def ends_of(out):
    """the directory of the group's ends of the lay that wrote (or was to write) the board `out`"""
    return os.path.join(out[:-len('.kicad_pcb')] + '.bus', 'group')


def no_line(board, buses):
    """[(part, mm)] THE BALL ARRAYS OF `buses` THAT HAVE NO LINE FOR A TRACK at the sizes in force (lattice_array.too_tight), with how far apart their rows of balls stand: a via of 0.6 mm
    in an array of 0.8 mm pitch leaves no track between it and the next. The search of the ends ended there with an error, and no finer size was tried for it"""
    import route_bus as rb
    import rules as _rules
    from kicad_parser import parse_kicad_pcb
    from lattice_array import too_tight
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    at, several = rb._rules_dict(_rules.active()), len(pcb.board_info.copper_layers or ()) > 1
    refs = dict.fromkeys(r_ for s_, d_ in buses for r_ in (s_, *d_.split('+')) if r_ in pcb.footprints and rb.is_array(pcb.footprints[r_]))
    return [(r_, mm) for r_ in refs for mm in [too_tight(pcb.footprints[r_], at, several)] if mm]


def route_grouped(board, out, buses, k=None, inproc=False, log=print, json_out=None,
                  t0=None, rungs_below=None, capture_board=None, whole=None, after=None, **sizes):
    """The buses off one array routed from THE GROUP'S ENDS (awx/group_ends.py): each bus
    captured by itself on `board` (work/caps, _capture_all), every bus's ends and the arrays' fanout found by one
    search and laid as one field (work/group, its log work/group.log), then every bus routed negotiated on that field
    with no fanout and no end of its own (route_on_field, GROUP_ENDS), each a plain bus there. No fallback: a bus with
    no capture, or a field that ends with no state, is the step's result, named.
    `rungs_below` [(the lanes' track, the via)] of the escalation's rungs
    below these sizes: an array with no line for a track at these sizes (no_line), and a field that leaves a bus net NO END at them, ends there where a rung is left
    (group_ends --rungs-below) -- nothing routed, the summary's `ends` {exit: ENDS_NO_ROOM} for the escalation to
    answer. `capture_board`: the board the buses are captured on, where it is not
    `board` -- the group's escalation's, a kept board with these buses' arrays bare (route_bus._bare_arrays); the
    field and the lay are on `board`. `whole`: every bus of the group `buses` are of, where they
    are some of it (a rung that routes the buses that failed again, the others kept): which bus lays a net several
    of the group's would is read off the whole group (GROUP_BUSES). `after`: the board an earlier lay of the same
    buses on the same board at the same sizes wrote: its ends' next best start is laid, nothing searched
    (lattice_group.starts_left). Returns (exit code, grade lines)"""
    from copy_board import copy_board
    work = out[:-len('.kicad_pcb')] + '.bus'
    caps = os.path.join(work, 'caps')
    shutil.rmtree(caps, ignore_errors=True)
    os.makedirs(caps)
    t0 = time.time() if t0 is None else t0
    import route_bus as rb
    of = (whole or buses)[0][0]
    names = {rb.bus_name(b, of): b for b in buses}
    shut = no_line(board, buses) if rungs_below else []
    if shut:
        log(f'route_bus: {", ".join(names)} off {of}: no track passes between two vias of ' + ', '.join(f'{r_}, its balls {mm:.2f} mm apart,' for r_, mm in shut)
            + ' at these sizes -- nothing routed at them: a rung below')
        if json_out:
            with open(json_out, 'w', encoding='utf-8') as f:
                json.dump(dict(out=out, ends=dict(exit=ENDS_NO_ROOM, no_line=[r_ for r_, _mm in shut]), secs=int(time.time() - t0)), f, indent=1)
        return 1, []
    log(f'route_bus: {len(buses)} bus{"" if len(buses) == 1 else "es"} off {of} from the group\'s ends -- ' + ', '.join(names))
    bus_events.emit('capture', 'start', group=of, bus=None, buses=[f'{s}:{d}' for s, d in buses])
    of_group = buses_setting(whole or buses)
    got = _capture_all([_bus_job(work, 'capture', b, capture_board or board,
                                 {**_env0(), **of_group, 'ENDS_CAPTURE': caps},
                                 k, inproc, sizes, of) for b in buses],
                       {n_: os.path.join(caps, file_name(n_) + '.ends.pkl') for n_ in names}, log, names, of)
    if not all(got.values()):
        log('route_bus: the group\'s ends: no capture of ' + ', '.join(sorted(n_ for n_, ok_ in got.items() if not ok_))
            + ' -- nothing routed')
        return 1, []
    t_r = time.time()
    group = os.path.join(work, 'group')
    shutil.rmtree(group, ignore_errors=True)
    glog = group + '.log'
    bus_events.emit('ends', 'start', group=of, bus=None, round=1, rounds=1, log=glog)
    with open(glog, 'w', encoding='utf-8') as f:
        p = subprocess.Popen([sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'group_ends.py'), caps, group,
                              '--board=' + board]
                             + (['--rungs-below=' + ','.join(f'{t_:g}:{v_:g}' for t_, v_ in rungs_below)]
                                if rungs_below else [])
                             + (['--after=' + ends_of(after)] if after else []),
                             cwd=HERE, env={**_env0(), **ONE_THREAD}, stdout=f, stderr=subprocess.STDOUT)
        try:
            while p.poll() is None:
                step_processes.with_parent()
                time.sleep(EXIT_POLL)
        finally:
            step_processes.stop(p)
        rc = p.returncode
    for ln in open(glog, encoding='utf-8', errors='replace'):
        if ln.startswith('group ends: '):
            log('  ' + ln.rstrip()[:300])
    bus_events.emit('ends', 'end', group=of, bus=None, round=1, exit=rc, secs=int(time.time() - t_r), log=glog)
    if rc == ENDS_NO_ROOM:
        log(f'route_bus: the group\'s ends: no room at these sizes ({os.path.relpath(glog, work)}) -- nothing '
            f'routed at them: a rung below')
        if json_out:
            with open(json_out, 'w', encoding='utf-8') as f:
                json.dump(dict(out=out, ends=dict(exit=rc), secs=int(time.time() - t0)), f, indent=1)
        return 1, []
    if rc:
        log(f'route_bus: the group\'s ends ended {rc} ({os.path.relpath(glog, work)}) -- nothing routed')
        return 1, []
    log(f'  the group\'s ends in {int(time.time() - t_r)} s')
    # (NOR ARE THE LANES OF A GROUP LAID WHERE MORE OF THEM HAVE NO END THAN THE STEP'S REMEDIES MEND, at the last sizes it may use: each ships open, and the group is given up for as many
    # when they lie, route_bus.HOPELESS. One of 25 such lanes took half an hour over the rest)
    bare = without_ends(group)
    if bare > rb.HOPELESS:
        log(f'route_bus: {bare} lanes have no end at the last size the step may use, more than its remedies mend ({rb.HOPELESS}): the group is GIVEN UP before any is laid, its buses are routed with the '
            f'other nets')
        if json_out:
            with open(json_out, 'w', encoding='utf-8') as f:
                json.dump(dict(out=out, ends=dict(exit=rc, without=bare), given_up=[bare, 0, 0], secs=int(time.time() - t0)), f, indent=1)
        return 1, []
    return route_on_field(board, os.path.join(group, 'shared_field.kicad_pcb'), out, buses, k, inproc, log, json_out,
                          t0=t0, settings={'GROUP_ENDS': group, **of_group}, **sizes)


def without_ends(group):
    """how many lanes of its buses the ends laid in the directory `group` leave without one at one of their arrays (group.json's `without`, bus by bus)"""
    try:
        with open(os.path.join(group, 'group.json'), encoding='utf-8') as f:
            return sum(len(b.get('without') or ()) for b in json.load(f)['buses'].values())
    except (OSError, ValueError, KeyError):
        return 0


# (the ends' process goes on as several copies of itself, lattice_group.Forks: no library in it may have threads of its own by then)
ONE_THREAD = dict.fromkeys(('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'), '1')


def _env0():
    """the environment a bus's process takes: the run's, but none of a meeting's (a JOINT_DIR left over would have a
    solo run wait for buses that never come)"""
    return {k_: v_ for k_, v_ in awx_settings.environ().items()
            if not k_.startswith('JOINT_')}


def _bus_job(work, phase, bus, inp, env, k, inproc, sizes, of):
    """(name, argv, env, log path): `bus`, of the group off `of`, routed by itself on its own copy of `inp`, in work/PHASE/NAME/ (route_bus.bus_name: its destination's)"""
    from copy_board import copy_board
    import route_bus as rb
    name = rb.bus_name(bus, of)
    d_ = os.path.join(work, phase, name)
    # (the bus's directory its own run's: a process that died before it wrote left an earlier run's board and summary
    # there for _bus_out to merge as this one's)
    shutil.rmtree(d_, ignore_errors=True)
    os.makedirs(d_, exist_ok=True)
    own = os.path.join(d_, 'input.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(inp, own)
    return (name, _bus_argv(own, os.path.join(d_, 'bus.kicad_pcb'), bus, k, inproc, sizes),
            env, os.path.join(d_, 'bus.log'))


def _bus_out(work, phase, bus, of):
    """(board, summary) a bus's process wrote in work/PHASE/NAME/, or None"""
    import route_bus as rb
    d_ = os.path.join(work, phase, rb.bus_name(bus, of))
    b_, s_ = os.path.join(d_, 'bus.kicad_pcb'), os.path.join(d_, 'bus.bus', _summary_of(bus))
    return (b_, s_) if os.path.isfile(b_) and os.path.isfile(s_) else None


def dead_bus_nets(group, name):
    """the nets of bus `name` that wrote no board, as the group's ends have them (their directory `group`): the bus's process
    ended before its summary, which named them, and the group gave every bus of the group its ends -- the same nets a
    bus routes and refuses (group_ends.bus_nets). None where the group holds no plan for it"""
    import group_ends as _ge
    try:
        return list(_ge.bus_nets(group, name))
    except (SystemExit, OSError, ValueError):
        return None


def group_status(runs, n_conf=0):
    """a group's status from its buses' runs [{exit, summary}] and its cross-bus conflicts N_CONF: the worst bus's, a
    bus that wrote no board or no status of its own failed (1) -- and so did one a signal ended, whose return code is
    negative and would be the least of all -- and a conflict, or a merge with no verdict, fails the group"""
    return max([1 if r['exit'] is None or r['exit'] < 0 or not r.get('summary') else r['exit'] for r in runs]
               + [0 if n_conf == 0 else 1])


def close_in_front(pcb, buses):
    """{name} of `buses` {name: (source, destination)} whose destination stands CLOSE IN FRONT of its source on the board `pcb`: the two
    exit lines of the bus give way to each other (escape_moves.reaches takes off one's whole reach) -- its lanes run
    straight across a channel a millimetre wide, too short to change layer or to step aside"""
    import escape_moves as em
    out = set()
    for name, (s_, d_) in buses.items():
        fps = [pcb.footprints[r_] for r_ in d_.split('+') if r_ in pcb.footprints]
        if s_ in pcb.footprints and fps:
            o_s, o_d = em.reaches(pcb.footprints[s_], fps)
            if o_s < em.EXIT_MARGIN or any(v_ < 0 for v_ in o_d.values()):
                out.add(name)
    return out


ROOM_SIDE = 1.0             # mm: the least side of the box round a bus's exits (one lane's, or a pair's, has no area)


def lane_room(plan):
    """the ROOM A LANE of a bus has, in mm2: the box round its lanes' exits -- every tooth's and every berth's, off the
    bus's plan as its group wrote it (group.json's `plan`: `ends` {net: [its tooth, its berth]}, in the bus's own frame)
    -- each side at least ROOM_SIDE, over its nets. None with no exit"""
    ends = (plan or {}).get('ends') or {}
    pts = [q for n in (plan or {}).get('nets') or () for q in ends.get(n) or ()]
    if not pts:
        return None
    w_ = max(ROOM_SIDE, max(q[0] for q in pts) - min(q[0] for q in pts))
    h_ = max(ROOM_SIDE, max(q[1] for q in pts) - min(q[1] for q in pts))
    return w_ * h_ / sum(1 for n in plan['nets'] if ends.get(n))


def ordered(dests, lanes, near=(), room=None):
    """`dests` in STANDING ORDER: the buses `near` (close_in_front) first, then the bus with the least `room` a lane
    {dest: mm2, lane_room} -- where none is given, or two have the same, the bus of fewer `lanes` {dest: its lanes} --,
    a tie by name"""
    room = room or {}
    return sorted(dests, key=lambda d_: (d_ not in near, room.get(d_) or 0.0, lanes.get(d_, 0), d_))


def standing_order(field, buses):
    """the names of `buses` {name (route_bus.bus_name): (source, destination)} in their STANDING ORDER, the first standing against every later one (joint_lanes.stands: of
    two buses whose plans cross, the later plans round the earlier one's lanes). First the buses whose destination
    stands close in front of its source (close_in_front): their lanes cannot give at all, and another bus's
    lane laid along their channel first, on their layer, left them no plan -- a memory a millimetre off its array,
    four of its six lanes open behind a five-lane bus's lane that had the whole board to go round by. Then the bus
    with the LEAST ROOM A LANE first (lane_room: the box round its lanes' exits over its lanes, by the ends the group
    gave each -- group.json beside the field): a bus of many lanes between two arrays fills its own cross-section
    and has nowhere to give, a few lanes to a row of pins have the board to go round by. By the lanes alone -- the
    bus of fewer first -- nine lanes to a header stood against forty-seven to a memory beside it: laid first and blind
    to the memory's plan, on the layers it had room on, and each run left one memory lane with no way past a header
    lane's track. A tie by the lanes (the bus of fewer first), then by name"""
    import group_ends
    gj = os.path.join(os.path.dirname(field), 'group.json')
    gb = (json.load(open(gj)).get('buses') or {}) if os.path.isfile(gj) else {}
    plan = {b_: (gb.get(group_ends.bus_key(b_)) or {}).get('plan') or {} for b_ in buses}
    n_ = {b_: len(plan[b_].get('nets') or ()) for b_ in buses}
    room = {b_: lane_room(plan[b_]) for b_ in buses}
    near = set()
    if len(buses) > 1:
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            near = close_in_front(parse_kicad_pcb(field), buses)
    return ordered(buses, n_, near, room)


def tell_crossings(group, buses, offset=0, log=print):
    """EACH BUS'S CROSSINGS AS ITS TWO READERS COUNT THEM, told once the buses `buses` {name (route_bus.bus_name): (src, dest)} of the group's
    ends in `group` (its directory) have run: the ends' own count of the bus's lanes out of order (group.json, the
    bus's 'crossings': the lattice's, two of its lanes out of order on one layer) beside the count its lanes' solve
    reads -- its frame's inverted pairs, on whatever layers, the bus's first solve's among the step's events from
    byte `offset` on (whole_solve's 'solve' 'end': the first solve is the whole bus's).
    A line a bus, to `log` and at the end of the group's own log (GROUP.log). The ends choose each lane's ends by
    what they count; where the lanes' frame then reads many times that, the ends were chosen blind to it -- an end
    turned away from the source rides round its part and crosses every lane between, and the ends count none of
    those. Told only: nothing reads the lines back, and no end and no lane is laid differently for them. Returns the
    lines"""
    import group_ends
    gdir = os.path.abspath(group)
    gj = os.path.join(gdir, 'group.json')
    gb = (json.load(open(gj)).get('buses') or {}) if os.path.isfile(gj) else {}
    first, path = {}, awx_settings.get(bus_events.ENV)
    for ev in (bus_events.read(path, offset)[0] if path else ()):
        if ev.get('stage') == 'solve' and ev.get('kind') == 'end' and ev.get('crossings') is not None:
            first.setdefault(ev.get('bus'), ev['crossings'])
    lines = []
    for name, (src, dest) in buses.items():
        ends, n = (gb.get(group_ends.bus_key(name)) or {}).get('crossings'), first.get(f'{src}:{dest}')
        lines.append(f'  {name}: its lanes\' crossings -- the ends count '
                     + ('none of their own' if ends is None else str(ends))
                     + ('; its lanes\' solve built no frame' if n is None
                        else f'; its lanes\' solve reads {n} pair(s) out of order in its frame, on whatever layers'))
    for ln in lines:
        log(ln)
    if os.path.isfile(gdir + '.log'):
        with open(gdir + '.log', 'a', encoding='utf-8') as f:
            f.write(''.join(ln + '\n' for ln in lines))
    return lines


def route_on_field(board, field, out, buses, k=None, inproc=False, log=print, json_out=None, t0=None, settings=None, **sizes):
    """The buses `buses` [(src, dest)] routed negotiated on the shared field `field` (the group's, from
    `board`), and merged to `out`. `settings`: more for every bus's process (GROUP_ENDS: `field` a group's, every end on it the
    group's -- group_ends.py). ONE bus (a group's field for a bus alone on its array): routed by itself on
    the field, nothing to negotiate, graded and summed up the same way. Returns (exit code, grade lines)"""
    from copy_board import copy_board
    board, field, out = os.path.abspath(board), os.path.abspath(field), os.path.abspath(out)
    work = out[:-len('.kicad_pcb')] + '.bus'
    os.makedirs(work, exist_ok=True)
    import route_bus as rb
    # (the group's source: of some of its buses alone, a rung's, the whole group's)
    src = json.loads((settings or {}).get(GROUP_BUSES) or json.dumps(buses))[0][0]
    names = {rb.bus_name(b, src): b for b in buses}
    t0 = t0 or time.time()
    jd = os.path.join(work, 'negotiation')
    shutil.rmtree(jd, ignore_errors=True)
    os.makedirs(jd)
    one = len(buses) == 1
    phase = 'solo' if one else 'neg'
    ordr = standing_order(field, names)
    log(f'  {buses[0][1]} on the field, by itself' if one else
        f'  every bus on the shared field, negotiated (meeting in {os.path.relpath(jd, os.path.dirname(out))}); '
        f'where two buses\' plans cross, the later of {", ".join(ordr)} plans round the earlier')
    jobs = [_bus_job(work, phase, b, field,
                     {**_env0(), **buses_setting(buses),
                      **({} if one else {'JOINT_DIR': jd, 'JOINT_PEERS': ','.join(names),
                                         'JOINT_ORDER': ','.join(ordr)}),
                      **(settings or {})},
                     k, inproc, sizes, src)
            for b in buses]
    ev0 = awx_settings.get(bus_events.ENV)
    ev0 = os.path.getsize(ev0) if ev0 and os.path.isfile(ev0) else 0    # (the step's events so far: the buses' follow)
    bus_events.emit('route', 'start', group=src, bus=None, buses=[f'{s_}:{d_}' for s_, d_ in buses], negotiated=not one)
    codes = _run_all(jobs, log, names, ended=lambda d: open(os.path.join(jd, f'{d}.finished'), 'w').close(), of=src)
    if (settings or {}).get('GROUP_ENDS'):
        tell_crossings(settings['GROUP_ENDS'], names, ev0, log)

    # 4. merged
    boards = [_bus_out(work, phase, b, src) for b in buses]
    have = [x for x in boards if x]
    n_conf, given = None, []
    if have:
        bus_of = merge(out, have, src, log=log, field=field, group=(settings or {}).get('GROUP_ENDS'))
        n_conf = conflicts(out, bus_of, os.path.join(work, 'conflicts.json'), log=log)
        if n_conf and stand_clear(out, os.path.join(work, 'conflicts.json'), log=log):
            n_conf = conflicts(out, bus_of, os.path.join(work, 'conflicts.json'), log=log)
        if n_conf is not None:
            # (a bus's net meeting another net there: the other net given back, for the chain -- give_back)
            given = give_back(out, board, os.path.join(work, 'conflicts.json'), log=log, order=ordr)
            if given:
                n_conf = conflicts(out, bus_of, os.path.join(work, 'conflicts.json'), log=log)
        protect_laid(board, out, log=log)
        bus_events.emit('merge', 'end', group=src, bus=None, conflicts=n_conf, given_back=given)
    else:
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(board, out)
        log('route_bus: no bus off the array wrote a board -- OUT is the board as it came')
    # (the merged board graded as a bus step's own board is: every bus net connected on its bus's parts, no DRC the step
    # made, no ball walled in -- each bus graded its own board alone, and the buses' lanes stand together here)
    grade_ = None
    if have:
        nets_ = []
        for b, x in zip(buses, boards):
            j_ = json.load(open(x[1])) if x else {}
            nets_.append((b[0], b[1].split('+'), list(j_.get('routed') or []) + list(j_.get('refused') or {})))
        # (A BUS THAT WROTE NO BOARD -- its process ended before its summary -- graded all the same: its nets, as the
        # group's model gave them, on its own parts of the merged board, where nothing of its lanes is laid: open
        # wherever its pads there are not one piece. Graded without them, two clean buses beside one that died were
        # "0 open" on a board that left its every net open)
        dead_ = sorted(n_ for n_, x in zip(names, boards) if not x)
        unnamed_ = []
        for (name, b), x in zip(names.items(), boards):
            if not x:
                dn_ = dead_bus_nets((settings or {}).get('GROUP_ENDS') or os.path.dirname(field), name)
                if dn_ is None:
                    unnamed_.append(name)
                nets_.append((b[0], b[1].split('+'), dn_ or []))
        grade_ = rb.board_grade(board, out, nets_, work, log=log, tag='merged', field=field)
        # (...and the grade names it: the group is not clean, whatever its nets' count -- the rounds and the rungs
        # take such a group's result for the worst)
        if dead_:
            grade_['dead'], grade_['ok'] = dead_, False
            log(f'route_bus: {", ".join(dead_)} wrote no board -- its nets graded on the board as it stands, '
                f'{len(grade_["open"])} open in all: the group is not clean'
                + (f' ({", ".join(unnamed_)}: no plan in the group\'s model, its nets unnamed)' if unnamed_ else ''))
        bus_events.emit('grade', 'end', group=src, bus=None, open=len(grade_['open']), drc=grade_['drc']['n'],
                        walled=len(grade_['walled']['walled']))
    runs = []
    for (name, b), x in zip(names.items(), boards):
        j = json.load(open(x[1])) if x else {}
        # (the step's own status is its summary's: the process exits 0 whenever it wrote OUT, #1738)
        ex = j.get('exit', codes.get(name)) if x else codes.get(name)
        runs.append(dict(src=b[0], dest=b[1], exit=ex, routed=len(j.get('routed') or []),
                         grade=_grade_line(os.path.join(work, phase, name, 'bus.log')), summary=x[1] if x else None))
    code = group_status(runs, n_conf)
    with open(json_out or os.path.join(work, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(board=board, out=out, negotiated=True, src=src, field=field,
                       buses=runs, conflicts=n_conf, given_back=given, grade=grade_, secs=int(time.time() - t0),
                       exit=code), f, indent=1)
    log(f'route_bus: {"on the field" if one else "negotiated"}, {sum(r["routed"] for r in runs)} nets routed by '
        f'{len(runs)} bus{"" if one else "es"}, '
        f'{"no" if n_conf == 0 else n_conf if n_conf is not None else "ungraded"} cross-bus conflict(s), '
        f'{int(time.time() - t0)} s -- {os.path.basename(out)}')
    return code, [r['grade'] for r in runs]
