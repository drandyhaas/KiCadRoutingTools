"""negotiated_buses.py -- the buses off ONE source array routed as one GROUP (route_bus.route_buses: each source's
buses, found by route_bus.bus_plan or named by --bus; a bus alone on its array is a group of one).

    python3 route_bus.py BOARD.kicad_pcb OUT.kicad_pcb [--bus SRC:DEST1 --bus SRC:DEST2 ..]

route_grouped:
1. CAPTURE: each bus's ends model captured by itself on BOARD (route_bus --src/--dest under ENDS_ONLY and
   ENDS_CAPTURE, a process each, all at the same time, each stopped as soon as its capture is written).
2. THE GROUP'S ENDS (group_ends.py): every bus's teeth and berths chosen in ONE model, with the arrays' fanout -- every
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
The group's ROUNDS: a round that leaves the board short of clean sends what its buses' steps found at their ends to the
model (group_ends --from --feedback), which answers from the state it had, and the buses are routed again on that field;
the best round's board is OUT.

Every bus is its own routing step, in its own process with its own pool of threads, so N buses are N runs at the same
time. Everything is written in OUT's work directory, <OUT stem>.bus/: caps/, capture/DEST/, group/ (the model's
output, the shared field), solo/DEST/ or neg/DEST/, negotiation/ (the buses' meeting place), conflicts.json and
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

POLL = 5.0          # (s) between looks at the buses' processes while their ends models are captured
# ...and while they route (_run_all): the merge waits for the last bus's process to end and for no more. At POLL it
# waited up to 5 s past that end, each time a group's buses were routed -- a round, a rung
EXIT_POLL = 0.25
RESERVED = 'reserved'   # (the protection a bus's nets carry on the shared field until the merge)
FIELD_NUDGE = 0.5       # (merge) mm: a field via a bus moved -- a crowded end's room (ends_nudge) -- stands this near


def _bus_argv(board, out, bus, k, rounds, inproc, feedback_rounds, sizes):
    """route_bus.py's command line for `bus` by itself, BOARD to OUT, at the run's sizes"""
    src, dest = bus
    # (the bus BY ITSELF: route_bus.route_bus, its summary where _bus_out reads it; its layers the environment's
    # ROUTE_LAYERS, which route_buses gives every bus's process)
    argv = [sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'route_bus.py'), board, out,
            '--src', src, '--dest', dest, '--rounds', str(rounds),
            '--json-out', os.path.join(out[:-len('.kicad_pcb')] + '.bus', f'{src}-{dest}.summary.json')]
    if k:
        argv += ['--k', str(k)]
    if inproc:
        argv.append('--inproc')
    if feedback_rounds:
        argv += ['--feedback-rounds', str(feedback_rounds)]
    # (the sizes a bus's process takes: a group's without its own record of its rule regions, route_bus.step_sizes)
    import route_bus as rb
    for name, v in sorted(rb.step_sizes(sizes).items()):
        argv += ['--' + name.replace('_', '-'), str(v)]
    return argv


def _grade_line(log_path):
    """the last BUS line a bus's log has, or None"""
    got = None
    try:
        with open(log_path, encoding='utf-8', errors='replace') as f:
            for ln in f:
                if ln.startswith('BUS '):
                    got = ln.rstrip('\n')
    except OSError:
        pass
    return got


def _run_all(jobs, log, ended=None, src=None):
    """`jobs` [(name, argv, env, log path)] run at the same time, a process each, in awx/; {name: exit code}.
    `ended(name)` is called as each ends. Every process still running when this one stops is stopped with it. `src`:
    the buses' source, for their progress events (bus_events)"""
    procs = {}
    t0 = time.time()
    try:
        for name, argv, env, lp in jobs:
            f = open(lp, 'w', encoding='utf-8')
            procs[name] = (subprocess.Popen(argv, cwd=HERE, env=env, stdout=f, stderr=subprocess.STDOUT), f)
        codes = {}
        while len(codes) < len(procs):
            for name, (p, f) in procs.items():
                if name in codes or p.poll() is None:
                    continue
                f.close()
                codes[name] = p.returncode
                if ended:
                    ended(name)
                g = _grade_line(next(lp for n_, _a, _e, lp in jobs if n_ == name))
                log(f'  {name}: exit {p.returncode} after {int(time.time() - t0)} s' + (f' -- {g}' if g else ''))
                bus_events.emit('bus', 'exit', group=src, bus=f'{src}:{name}', exit=p.returncode,
                                secs=int(time.time() - t0), log=next(lp for n_, _a, _e, lp in jobs if n_ == name))
            if len(codes) < len(procs):
                time.sleep(EXIT_POLL)
        return codes
    finally:
        for p, f in procs.values():
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    p.kill()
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


def merge(out, boards, log=print, field=None):
    """OUT: the first of `boards` [(board, summary)] with each other's nets' copper taken from its own board -- every
    net of that bus, the ones it routed and the ones it put back as they came (its summary's 'routed' and 'refused'): a
    net put back keeps only the pieces of its escape the bus's lanes still clear, which the shared field's whole escape
    on the first board does not --, their copper on the first off first; OUT's project the first's, its protected nets
    every board's but the reservations (a net a bus routed protected as that bus has it); and with `field` (the board
    the buses were routed on), each part another bus moved from where the shared field has it -- a passive off a row
    part's escapes (route_bus.clear_row_escapes) -- where that bus left it, and each VIA of the field's own copper (a
    net no bus routes: a plane's, a supply's) that a bus moved to give one of its ends room (field_via_moves) where that
    bus left it. Returns {net short name: the bus (dest) that routed it}"""
    import make_bench as mb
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
            bus_of[n] = j['dest']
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
    for b, s in rest:
        j = json.load(open(s))
        names = {full_of[n] for n in list(j.get('routed') or []) + list(j.get('refused') or {}) if n in full_of}
        txt, _n = mb.strip_pair_copper(txt, pb, names)
        with contextlib.redirect_stdout(io.StringIO()):
            pbb = parse_kicad_pcb(b)
        ids = {i for i, n in pbb.nets.items() if n.name in names}
        if fvias:
            for old_, new_, net_ in field_via_moves(fvias, pbb, open(b, encoding='utf-8').read()):
                # (one already moved on OUT -- by the first bus, on its own board, or by a bus before this one: its
                # first move stands, and this one is said)
                if f'(uuid "{old_}")' not in txt:
                    log(f'  merged: {j["dest"]} moved a {net_} via another bus had moved -- the first move stands')
                    continue
                txt = mb.walk_blocks(txt, 'via', lambda blk, u=old_: f'(uuid "{u}")' in blk)
                add.append(new_)
                nudged.append(f'{net_} ({j["dest"]})')

        def grab(block, ids=ids, names=names):
            m = re.search(r'\(net (\d+)\)', block)
            m2 = block_net_name(block)
            if (m and int(m.group(1)) in ids) or (m2 is not None and m2 in names):
                add.append(block)
            return False
        bt = open(b, encoding='utf-8').read()
        mb.walk_blocks(bt, 'segment', grab)
        mb.walk_blocks(bt, 'via', grab)
        log(f'  merged: {j["dest"]}\'s {len(names)} net(s), {len(j.get("routed") or [])} of them routed')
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
    return bus_of


def field_vias(field_pcb, names):
    """{uuid: via} of the shared field's own copper: its vias of the nets none of the buses routes (`names`, full
    names), and {uuid} of every via the field has (to tell a via a bus added from one it kept)"""
    nm = {i: n.name for i, n in field_pcb.nets.items()}
    return ({v.uuid: v for v in field_pcb.vias if nm.get(v.net_id) and nm[v.net_id] not in names},
            {v.uuid for v in field_pcb.vias}, nm)


def field_via_moves(fvias, pcb, txt):
    """[(the field via's uuid, the bus's via block, net)]: each via of the shared field's own copper (field_vias) that a
    bus's board -- `pcb`, its text `txt` -- has no more, a via of the same net standing within FIELD_NUDGE of it there
    that the field has not: the bus MOVED it (ends_nudge gives a crowded end its room so, the via's uuid new). Its lanes
    were laid beside the via's new place; the field's, read off another board, stood across them. The nearest such via
    for each, each taken once"""
    import make_bench as mb
    own, every, fname = fvias
    nm = {i: n.name for i, n in pcb.nets.items()}
    have = {v.uuid for v in pcb.vias}
    new = [v for v in pcb.vias if v.uuid not in every and nm.get(v.net_id)]
    out, taken = [], set()
    for u, v in sorted(own.items()):
        if u in have:
            continue
        near = [w for w in new if w.uuid not in taken and nm[w.net_id] == fname[v.net_id]
                and math.hypot(w.x - v.x, w.y - v.y) <= FIELD_NUDGE]
        if not near:
            continue
        w = min(near, key=lambda w_: (math.hypot(w_.x - v.x, w_.y - v.y), w_.uuid))
        got = []
        mb.walk_blocks(txt, 'via', lambda blk, u_=w.uuid: (got.append(blk) if f'(uuid "{u_}")' in blk else None) and False)
        if got:
            taken.add(w.uuid)
            out.append((u, got[0], fname[v.net_id]))
    return out


def conflicts(out, bus_of, path, log=print):
    """The merged board's DRC (check_drc at its project's floor) read for violations between two buses' nets, or a
    bus's and another net's, written to `path` [{type, net1, bus1, net2, bus2, layer, at}]; their number, or None when
    the check gave nothing to read"""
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
    conf = []
    for it in items:
        n1, n2 = sk(it.get('net1')), sk(it.get('net2'))
        b1, b2 = bus_of.get(n1), bus_of.get(n2)
        # (two NETS: a bus net against no net -- the board's edge, a hole -- is its own run's violation, which no
        # merge makes and nothing here settles; counted between buses, it failed the step with nothing to give back)
        if n1 and n2 and '<no net>' not in (n1, n2) and (b1 or b2) and b1 != b2:
            conf.append({'type': it['type'], 'net1': n1, 'bus1': b1, 'net2': n2, 'bus2': b2, 'layer': it.get('layer'),
                         'at': at(it)})
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(conf, f, indent=1)
    pairs = collections.Counter(tuple(sorted((x['net1'], x['net2']))) for x in conf)
    log(f'  the merged board: {len(items)} DRC violation(s), {len(conf)} between buses'
        + (': ' + ', '.join(f'{a}/{b}' for a, b in sorted(pairs))[:600] if conf else ''))
    return len(conf)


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
    not in `order` stay as they are, named. Returns the nets given back"""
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
    if not give:
        return []
    with contextlib.redirect_stdout(io.StringIO()):
        po, pi = parse_kicad_pcb(out), parse_kicad_pcb(board)
    # (never a net with a POUR: its copper here is the whole-array fanout's drops at every array, and given back for
    # one drop that met a lane, every drop of the plane went -- as the step's own grade never puts a zone's net back;
    # its conflict stays named for the rest of the chain)
    keys_ = net_keys(po)
    zone_ = {keys_.get(po.nets[z_.net_id].name, po.nets[z_.net_id].name) for z_ in (po.zones or [])
             if z_.net_id in po.nets}
    kept_ = sorted(set(give) & zone_)
    give = [g_ for g_ in give if g_ not in zone_]
    if kept_:
        log(f'  the merged board: {", ".join(kept_)} met a bus\'s net but pour(s) -- not given back, named')
    if not give:
        return []
    full = {f_ for f_, s_ in keys_.items() if s_ in give}
    ids = {i_ for i_, n_ in po.nets.items() if n_.name in full}
    r3 = lambda p_: (round(p_[0], 3), round(p_[1], 3))   # noqa: E731
    came = {frozenset((r3((s_.start_x, s_.start_y)), r3((s_.end_x, s_.end_y)))) | {s_.layer} for s_ in pi.segments
            if s_.net_id in pi.nets and pi.nets[s_.net_id].name in full}
    came |= {frozenset({r3((v_.x, v_.y)), 'via'}) for v_ in pi.vias
             if v_.net_id in pi.nets and pi.nets[v_.net_id].name in full}
    gone = [0]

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
        + (f'theirs to route in the rest of the chain (each met a bus\'s net there)' if len(mine_) < len(give) else ''))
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


# the group's ends, as its buses' runs take them
GROUP_SET = {'GROUP_LAYERS': 'free'}

# THE GROUP'S BUSES, as every bus's process takes them (route_bus.group_buses): a net that more than one bus of the
# group would lay as a lane is one bus's, and each process says which by the same rule (route_bus.lane_owners)
GROUP_BUSES = 'GROUP_BUSES'


def buses_setting(buses):
    """{GROUP_BUSES: `buses` [(src, dest)] as a bus's process reads them}"""
    return {GROUP_BUSES: json.dumps([list(b_) for b_ in buses])}


def _capture_all(jobs, files, log, src=None):
    """`jobs` (_bus_job's: each bus by itself, ENDS_ONLY, ENDS_CAPTURE) run at the same time, each STOPPED as soon as
    its capture stands (`files` {name: its path}): whole_ends.choose writes a bus's ends model -- its plan state, its
    menus, its run's settings -- before it searches the bus's own ends, and the group's model takes it from there.
    {name: whether its capture stands}. `src`: the buses' source, for their progress events (bus_events)"""
    procs, t0, got = {}, time.time(), {}
    stop = (lambda p: os.killpg(p.pid, signal.SIGTERM)) if hasattr(os, 'killpg') else (lambda p: p.terminate())
    try:
        for name, argv, env, lp in jobs:
            f = open(lp, 'w', encoding='utf-8')
            procs[name] = (subprocess.Popen(argv, cwd=HERE, env=env, stdout=f, stderr=subprocess.STDOUT,
                                            start_new_session=hasattr(os, 'killpg')), f)
        left = set(procs)
        while left:
            for name in sorted(left):
                p = procs[name][0]
                if not os.path.isfile(files[name]) and p.poll() is None:
                    continue
                got[name] = os.path.isfile(files[name])
                left.discard(name)
                log(f'  {name}: its ends model ' + ('captured' if got[name] else f'NOT captured (exit {p.returncode})')
                    + f' after {int(time.time() - t0)} s')
                bus_events.emit('capture', 'end', group=src, bus=f'{src}:{name}', ok=got[name], exit=p.returncode,
                                secs=int(time.time() - t0), log=next(lp for n_, _a, _e, lp in jobs if n_ == name))
            if left:
                # (EXIT_POLL, as the buses' exits are seen: at POLL a capture that stood was read up to 5 s late --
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

#: THE GROUPS' ENDS ALREADY FOUND ON THIS BOARD (route_bus --group-from): {a group's source: the group directory an
#: ends-only run of the step left on the very board this run is given}. A group's first lay takes them as found -- its
#: captures and its model are not made again, the same board and sizes making the same ends -- once, and only on the
#: board they were found on (found_here): a lay again (a lesson taught, a rung down), or a group laid on another board
#: (one after a group whose lanes the ends-only run never saw), finds its own
GROUP_FROM = {}
FOUND_ON = 'found_on.json'      # (in an ends-only run's group directory: the board its ends were found on)

#: THE CAPTURES AN EARLIER ENDS-ONLY RUN MADE (route_bus --caps-from): {a group's source: the group directory that run
#: left}. Its buses' captures serve this run's group as made -- not made again -- where this run's board differs from
#: the one they were made on only in its pours and nothing a capture reads of the pours changed (_caps_serve)
CAPS_FROM = {}
CAPS_BOARD = 'board.json'       # (in a captures' directory: the board they were made on)


def _without_pours(text):
    """a board's text without its POURS: every top-level zone block but a rule area's (a keepout) left out"""
    out, i = [], 0
    for m in re.finditer(r'\n\s*\(zone\b', text):
        s = text.index('(', m.start())
        if s < i:
            continue
        d, j = 0, s
        for j in range(s, len(text)):
            c = text[j]
            if c == '(':
                d += 1
            elif c == ')':
                d -= 1
                if d == 0:
                    break
        if '(keepout' in text[s:j + 1]:
            continue
        out.append(text[i:m.start()])
        i = j + 1
    out.append(text[i:])
    return ''.join(out)


def _caps_serve(old_group, board, buses, caps, env, log):
    """WHETHER THE CAPTURES AN EARLIER ENDS-ONLY RUN MADE SERVE THIS ONE, and if they do, put in `caps` (this run's
    captures' directory). The earlier run's group directory `old_group`; its captures beside it, with the board they
    were made on (CAPS_BOARD). A capture reads the board's pours in one place alone -- which routing layers carry a
    plane (route_layers.plane_kinds: the inner layers a via's run may take) -- and the group's model reads the pours
    off the board it is given, not off the captures. So where `board` differs from that board in nothing but its pours
    (the text of every other block the same) and every copper layer's plane kind is the same on both, each bus's
    capture is the one this run would make: copied, the earlier run's paths in its settings turned into this run's
    (its events, its captures' directory) -- where those settings are the ones this run's capture would run under
    (`env`), its sizes, its layers and its buses among them. The repour after the bus step's ends pours the planes again on the board
    it started from, and found every round's captures again, unchanged: a round's ends stood 26 s longer for them.
    True where they serve, else False (the reason said)"""
    import pickle
    import hashlib
    from kicad_parser import parse_kicad_pcb
    import route_layers
    name_of = lambda d_: ''.join(c if c.isalnum() or c in '_.-' else '_' for c in d_)     # noqa: E731
    old_caps = os.path.join(os.path.dirname(os.path.abspath(old_group)), 'caps')
    files = [name_of(b[1]) + '.ends.pkl' for b in buses]
    try:
        made_on = json.load(open(os.path.join(old_caps, CAPS_BOARD), encoding='utf-8'))['board']
    except (OSError, ValueError, KeyError):
        log(f"  the captures of {old_caps}: no record of the board they were made on -- made again")
        return False
    if not all(os.path.isfile(os.path.join(old_caps, f_)) for f_ in files) or not os.path.isfile(made_on):
        log(f"  the captures of {old_caps}: not every bus's, or their board gone -- made again")
        return False
    texts = [open(p_, encoding='utf-8').read() for p_ in (made_on, board)]
    if hashlib.md5(_without_pours(texts[0]).encode()).digest() != \
            hashlib.md5(_without_pours(texts[1]).encode()).digest():
        log(f"  the captures of {old_caps}: their board differs from this one in more than its pours -- made again")
        return False
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pa, pb = parse_kicad_pcb(made_on), parse_kicad_pcb(board)
    layers = list(pb.board_info.copper_layers or ())
    if list(pa.board_info.copper_layers or ()) != layers or \
            route_layers.plane_kinds(pa, layers) != route_layers.plane_kinds(pb, layers):
        log(f"  the captures of {old_caps}: a layer's plane kind differs on this board -- made again")
        return False
    old_root, new_root = os.path.dirname(os.path.dirname(old_caps)), os.path.dirname(os.path.dirname(caps))
    got = []
    for f_ in files:
        with open(os.path.join(old_caps, f_), 'rb') as fh:
            cap = pickle.load(fh)
        cap['env'] = {k_: (v_.replace(old_root, new_root) if isinstance(v_, str) else v_)
                      for k_, v_ in (cap.get('env') or {}).items()}
        off = sorted(k_ for k_, v_ in env.items() if cap['env'].get(k_) != v_)
        if off:
            log(f"  the captures of {old_caps}: made under other settings ({', '.join(off[:6])}) -- made again")
            return False
        got.append((f_, cap))
    for f_, cap in got:
        with open(os.path.join(caps, f_) + '.tmp', 'wb') as fh:
            pickle.dump(cap, fh, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(os.path.join(caps, f_) + '.tmp', os.path.join(caps, f_))
    log(f"  the captures of {old_caps} serve this board (only its pours differ, every layer's plane kind the same): "
        + ', '.join(b[1] for b in buses))
    return True


def _board_digest(path):
    """the md5 of the board file `path` as it stands, byte for byte"""
    import hashlib
    h = hashlib.md5()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def found_here(group, board):
    """WHETHER THE ENDS AN ENDS-ONLY RUN LEFT IN `group` WERE FOUND ON `board`: the board they were found on (FOUND_ON,
    written beside them by group_ends_only) byte for byte this one. Ends hold only on the board they were found on: the
    ends-only run finds a group's ends on the field the groups before it left -- their ends, not their lanes --, so a
    group laid after another lays on a board those ends never saw, and its found field would stand in for the board
    the group before handed on, that group's lanes left out. (True, '') where they were, else (False, why)"""
    try:
        with open(os.path.join(group, FOUND_ON), encoding='utf-8') as fh:
            rec = json.load(fh)
        md5 = rec['md5']
    except (OSError, ValueError, KeyError, TypeError):
        return False, 'carry no record of the board they were found on'
    if md5 != _board_digest(board):
        return False, f"were found on another board ({rec.get('board')})"
    return True, ''


def ends_worth(group_log):
    """THE ENDS' OWN WORTH as group_ends' log reads it: {'must_not', 'cost' (vias + 2 x dips), 'crossings' -- of the
    start the model kept --, 'unserved' (supply balls its arrays left with no copper), 'lost' (balls the lanes lost)};
    {} where there is no log"""
    if not group_log or not os.path.isfile(group_log):
        return {}
    txt = open(group_log, encoding='utf-8', errors='replace').read()
    st = re.findall(r'START \d+ \([^)]*\): \(what must not be, vias \+ 2 x dips, crossings\) \(([\d.]+), ([\d.]+), '
                    r'(\d+)\)(  -- its state as its own process found it)?', txt)
    kept = [s_ for s_ in st if s_[3]] or st
    out = {}
    if kept:
        b_ = min(kept, key=lambda s_: (float(s_[0]), float(s_[1])))
        out.update(must_not=float(b_[0]), cost=float(b_[1]), crossings=int(b_[2]))
    out['unserved'] = sum(int(m_) for m_ in re.findall(r'(\d+) left unserved', txt))
    out['lost'] = sum(int(m_) for m_ in re.findall(r'(\d+) LOST TO THE LANES', txt))
    return out


def group_ends_only(board, out, buses, k=None, inproc=False, log=print, rungs_below=None, **sizes):
    """THE GROUP'S ENDS ALONE (route_bus --ends-only): `buses`' ends models captured on `board` and the group's ends
    found in one model (group_ends, the lattice), as a group's first lay finds them (route_grouped), and nothing laid
    past them: OUT is the field -- `board` and the ends' copper. Returns (exit, the group directory or None, its worth:
    ends_worth); the directory is what route_bus --group-from hands a later run on the same board"""
    from copy_board import copy_board
    work = out[:-len('.kicad_pcb')] + '.bus'
    caps = os.path.join(work, 'caps')
    shutil.rmtree(caps, ignore_errors=True)
    os.makedirs(caps)
    name_of = lambda d_: ''.join(c if c.isalnum() or c in '_.-' else '_' for c in d_)     # noqa: E731
    log(f'route_bus: the ends of {len(buses)} bus{"" if len(buses) == 1 else "es"} off {buses[0][0]} alone -- '
        + ', '.join(b[1] for b in buses))
    of_group = buses_setting(buses)
    env_c = {**_env0(), **of_group, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps}
    old = CAPS_FROM.get(buses[0][0])
    if old and _caps_serve(old, board, buses, caps, env_c, log):
        got = {b[1]: True for b in buses}
    else:
        got = _capture_all([_bus_job(work, 'capture', b, board, env_c, k, 1, inproc, 0, sizes) for b in buses],
                           {b[1]: os.path.join(caps, name_of(b[1]) + '.ends.pkl') for b in buses}, log,
                           src=buses[0][0])
    # (the board the captures stand for, for a later run's --caps-from: _caps_serve)
    with open(os.path.join(caps, CAPS_BOARD), 'w', encoding='utf-8') as f:
        json.dump({'board': os.path.abspath(board)}, f)
    if not all(got.values()):
        log("route_bus: the group's ends: no capture of " + ', '.join(sorted(n_ for n_, ok_ in got.items() if not ok_)))
        return 1, None, {}
    group = os.path.join(work, 'group')
    shutil.rmtree(group, ignore_errors=True)
    glog = group + '.log'
    t_r = time.time()
    with open(glog, 'w', encoding='utf-8') as f:
        rc = subprocess.run([sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'group_ends.py'), caps, group,
                             '--board=' + board]
                            + (['--rungs-below=' + ','.join(f'{t_:g}:{v_:g}' for t_, v_ in rungs_below)]
                               if rungs_below else []),
                            cwd=HERE, env={**_env0(), **GROUP_SET}, stdout=f, stderr=subprocess.STDOUT).returncode
    worth = ends_worth(glog)
    field = os.path.join(group, 'shared_field.kicad_pcb')
    if rc or not os.path.isfile(field):
        log(f"route_bus: the group's ends: the model ended {rc} ({os.path.relpath(glog, work)})")
        return rc or 1, None, worth
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(field, out)
    # (the board the ends were found on, for a later run's --group-from: found_here)
    with open(os.path.join(group, FOUND_ON), 'w', encoding='utf-8') as f:
        json.dump({'board': os.path.abspath(board), 'md5': _board_digest(board)}, f)
    log(f"  the group's ends in {int(time.time() - t_r)} s: " + ', '.join(f'{k_} {v_}' for k_, v_ in worth.items()))
    return 0, group, worth


def route_grouped(board, out, buses, k=None, rounds=4, inproc=False, log=print, json_out=None, feedback_rounds=0,
                  t0=None, start=None, rungs_below=None, capture_board=None, whole=None, **sizes):
    """The buses off one array routed from THE GROUP'S ENDS (awx/group_ends.py): each bus's ends model
    captured by itself on `board` (work/caps, _capture_all), every bus's ends chosen in ONE model and the arrays
    fanned out once as chosen (work/group, its log work/group.log), then every bus routed negotiated on that field
    with no fanout and no end of its own (route_on_field, GROUP_ENDS), each a plain bus there, one round of its own.
    `rounds` are THE GROUP'S: a round that leaves the board short of clean (a net open, a violation, a ball walled in)
    sends what its buses' steps found at their ends to the model (group_ends --from --feedback: work/groupN), which
    answers them from the state it had, and the buses are routed again on that field (work/roundN.kicad_pcb); the
    board with the fewest nets open, then the fewest violations, then the fewest balls walled in, is `out`. No
    fallback: a bus with no capture, or a first model that ends with no state or no plan, is the step's result,
    named. `start` (an earlier run's group directory, its lay's work directory): the first model FROM that run's end,
    its lay's findings answered and every other lane held (group_ends --at-end) -- a rung of the group's escalation,
    the same buses at finer sizes. `rungs_below` [(the lanes' track, the via)] of the escalation's rungs below
    these sizes: a first model that finds a bus NO ROOM at these sizes, and room on one of them, ends there
    (group_ends --rungs-below) -- nothing routed, the summary's `ends` {exit: ENDS_NO_ROOM} for the escalation to
    answer from that end. `capture_board`: the board the buses' ends models are captured on, where it is not
    `board` -- the group's escalation's, a kept board with these buses' arrays bare (route_bus._bare_arrays); the
    model's menus, the field and the lay are on `board`. `whole`: every bus of the group `buses` are of, where they
    are some of it (a rung that routes the buses that failed again, the others kept): which bus lays a net several
    of the group's would is read off the whole group (GROUP_BUSES). Returns (exit code, grade lines)"""
    from copy_board import copy_board
    work = out[:-len('.kicad_pcb')] + '.bus'
    caps = os.path.join(work, 'caps')
    shutil.rmtree(caps, ignore_errors=True)
    os.makedirs(caps)
    t0 = time.time() if t0 is None else t0
    name_of = lambda d_: ''.join(c if c.isalnum() or c in '_.-' else '_' for c in d_)     # noqa: E731  (whole_ends.choose's)
    log(f'route_bus: {len(buses)} bus{"" if len(buses) == 1 else "es"} off {buses[0][0]} from the group\'s ends -- '
        + ', '.join(b[1] for b in buses))
    of_group = buses_setting(whole or buses)
    # (THE ENDS ALREADY FOUND ON THIS BOARD, GROUP_FROM: a first lay -- no start, no other board captured on -- takes
    # them as found, once, where they were found on the board it is given: found_here)
    found = GROUP_FROM.pop(buses[0][0], None) if start is None and capture_board is None else None
    if found and not os.path.isfile(os.path.join(found, 'shared_field.kicad_pcb')):
        log(f'route_bus: the ends handed on for {buses[0][0]} ({found}) have no field -- found again here')
        found = None
    if found:
        here_, why_ = found_here(found, board)
        if not here_:
            log(f'route_bus: the ends handed on for {buses[0][0]} ({found}) {why_} -- found again here')
            found = None
    if found:
        got = {b[1]: True for b in buses}
        log(f"  the group's ends as found on this board before: {found}")
    else:
        bus_events.emit('capture', 'start', group=buses[0][0], bus=None, buses=[f'{s}:{d}' for s, d in buses])
        got = _capture_all([_bus_job(work, 'capture', b, capture_board or board,
                                     {**_env0(), **of_group, 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps},
                                     k, 1, inproc, feedback_rounds, sizes) for b in buses],
                           {b[1]: os.path.join(caps, name_of(b[1]) + '.ends.pkl') for b in buses}, log,
                           src=buses[0][0])
    if not all(got.values()):
        log('route_bus: the group\'s ends: no capture of ' + ', '.join(sorted(n_ for n_, ok_ in got.items() if not ok_))
            + ' -- nothing routed')
        return 1, []
    R = max(1, int(rounds or 1))
    if awx_settings.group_ends_lattice():
        R = 1               # (the lattice's ends take no round's findings yet: one round, its board the step's)
    best, done, prev = None, [], None            # prev: (the round before's group, its buses' work)
    for r in range(1, R + 1):
        t_r = time.time()
        frm_ = [f'--from={prev[0]}', f'--feedback={prev[1]}'] if prev else \
            ([f'--from={start[0]}', f'--feedback={start[1]}', '--at-end'] if start else [])
        group = os.path.join(work, 'group' if r == 1 else f'group{r}')
        shutil.rmtree(group, ignore_errors=True)
        glog = group + '.log'
        bus_events.emit('ends', 'start', group=buses[0][0], bus=None, round=r, rounds=R, log=glog)
        if found and r == 1:
            # (the ends found on this board before: the group's directory as it was left, its log beside it)
            shutil.copytree(found, group)
            if os.path.isfile(found + '.log'):
                shutil.copy(found + '.log', glog)
            else:
                open(glog, 'w').close()
            rc = 0
        else:
            with open(glog, 'w', encoding='utf-8') as f:
                rc = subprocess.run([sys.executable, '-u', '-X', 'utf8', os.path.join(HERE, 'group_ends.py'), caps,
                                     group, '--board=' + board] + frm_
                                    + (['--captured-on=' + capture_board] if capture_board else [])
                                    + (['--rungs-below=' + ','.join(f'{t_:g}:{v_:g}' for t_, v_ in rungs_below)]
                                       if rungs_below and r == 1 else []),
                                    cwd=HERE, env={**_env0(), **GROUP_SET}, stdout=f,
                                    stderr=subprocess.STDOUT).returncode
        for ln in open(glog, encoding='utf-8', errors='replace'):
            if re.match(r'group ends: |  check \d+: |  the field as laid|  \S+: its step\'s findings', ln):
                log('  ' + ln.rstrip()[:300])
        bus_events.emit('ends', 'end', group=buses[0][0], bus=None, round=r, exit=rc, secs=int(time.time() - t_r),
                        log=glog)
        if rc == ENDS_NO_ROOM and r == 1:
            log(f'route_bus: the group\'s ends: no room at these sizes ({os.path.relpath(glog, work)}) -- nothing '
                f'routed at them: a rung below')
            if json_out:
                with open(json_out, 'w', encoding='utf-8') as f:
                    json.dump(dict(out=out, ends=dict(exit=rc), secs=int(time.time() - t0)), f, indent=1)
            return 1, []
        if rc:
            log(f'route_bus: the group\'s ends: the model ended {rc} ({os.path.relpath(glog, work)})'
                + (' -- nothing routed' if r == 1 else f' -- round {best[1]}\'s board stands'))
            if r == 1:
                return 1, []
            break
        log(f'  the group\'s ends in {int(time.time() - t_r)} s' + (f' (round {r})' if R > 1 else ''))
        # (one round alone: straight to `out`; more: each round's board in the work dir, the best one copied out)
        r_out = out if R == 1 else os.path.join(work, f'round{r}.kicad_pcb')
        r_json = json_out if R == 1 else os.path.join(work, f'round{r}.summary.json')
        code, grades = route_on_field(board, os.path.join(group, 'shared_field.kicad_pcb'), r_out, buses, k, 1, inproc,
                                      log, r_json, feedback_rounds, t0=t0,
                                      settings={'GROUP_ENDS': group, **of_group}, **sizes)
        # (the joins the group's ends laid by pour on the pads' layer, each with its neck: in the round's summary)
        _pour_joins(group, r_json)
        if R == 1:
            return code, grades
        try:
            g_ = json.load(open(r_json)).get('grade') or None
        except (OSError, ValueError):
            g_ = None
        key = (len(g_['open']), g_['drc']['n'] if g_['drc']['n'] is not None else 10 ** 9,
               len(g_['walled']['walled'])) if g_ and not g_.get('dead') else (10 ** 9, 10 ** 9, 10 ** 9)
        done.append(dict(round=r, open=key[0], drc=key[1], walled=key[2], secs=int(time.time() - t_r)))
        bus_events.emit('group', 'round', group=buses[0][0], bus=None, **done[-1])
        log(f'  round {r}: ' + (f'{key[0]} open, drc {key[1]}, {key[2]} walled' if g_ else 'no grade')
            + f' in {int(time.time() - t_r)} s')
        if best is None or key < best[0]:
            best = (key, r, r_out, r_json, code, grades)
        if key == (0, 0, 0):
            break
        prev = (group, r_out[:-len('.kicad_pcb')] + '.bus')
    key, r, r_out, r_json, code, grades = best
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(r_out, out)
    try:
        j_ = json.load(open(r_json))
    except (OSError, ValueError):
        j_ = {}
    j_.update(out=out, rounds=done, round=r, secs=int(time.time() - t0))
    with open(json_out or os.path.join(work, 'summary.json'), 'w', encoding='utf-8') as f:
        json.dump(j_, f, indent=1)
    log(f'route_bus: the group\'s round {r} of {len(done)} routed is the board -- {os.path.basename(out)}')
    return code, grades


def _pour_joins(group, summary):
    """the record of the joins the group's ends laid by pour on the pads' layer (GROUP/pour_joins.json, pour_join) put
    in the round's summary (`summary`, a path) as `pour_joins` -- where there is one of each"""
    pj = os.path.join(group, 'pour_joins.json')
    if not (summary and os.path.isfile(pj) and os.path.isfile(summary)):
        return
    try:
        rec, sj = json.load(open(pj)), json.load(open(summary))
    except (OSError, ValueError):
        return
    if rec.get('joined') or rec.get('kept_back'):
        sj['pour_joins'] = rec
        with open(summary, 'w', encoding='utf-8') as f:
            json.dump(sj, f, indent=1)


def _env0():
    """the environment a bus's process takes: the run's, but none of a meeting's (a JOINT_DIR left over would have a
    solo run wait for buses that never come)"""
    return {k_: v_ for k_, v_ in awx_settings.environ().items()
            if not k_.startswith('JOINT_') and k_ != 'ENDS_ONLY'}


def _bus_job(work, phase, bus, inp, env, k, rounds, inproc, feedback_rounds, sizes):
    """(name, argv, env, log path): `bus` routed by itself on its own copy of `inp`, in work/PHASE/DEST/"""
    from copy_board import copy_board
    d_ = os.path.join(work, phase, bus[1])
    # (the bus's directory its own run's: a process that died before it wrote left an earlier run's board and summary
    # there for _bus_out to merge as this one's)
    shutil.rmtree(d_, ignore_errors=True)
    os.makedirs(d_, exist_ok=True)
    own = os.path.join(d_, 'input.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(inp, own)
    return (bus[1], _bus_argv(own, os.path.join(d_, 'bus.kicad_pcb'), bus, k, rounds, inproc, feedback_rounds, sizes),
            env, os.path.join(d_, 'bus.log'))


def _bus_out(work, phase, bus):
    """(board, summary) a bus's process wrote in work/PHASE/DEST/, or None"""
    d_ = os.path.join(work, phase, bus[1])
    b_, s_ = os.path.join(d_, 'bus.kicad_pcb'), os.path.join(d_, 'bus.bus', f'{bus[0]}-{bus[1]}.summary.json')
    return (b_, s_) if os.path.isfile(b_) and os.path.isfile(s_) else None


def dead_bus_nets(group, dest):
    """the nets of bus DEST that wrote no board, by the group's model (its OUT directory `group`): the bus's process
    ended before its summary, which named them, and the model gave every bus of the group its ends -- the same nets a
    bus routes and refuses (group_ends.bus_nets). None where the model holds no plan for it"""
    import group_ends as _ge
    try:
        return list(_ge.bus_nets(group, dest))
    except (SystemExit, OSError, ValueError):
        return None


def group_status(runs, n_conf=0):
    """a group's status from its buses' runs [{exit, summary}] and its cross-bus conflicts N_CONF: the worst bus's, a
    bus that wrote no board or no status of its own failed (1) -- and so did one a signal ended, whose return code is
    negative and would be the least of all -- and a conflict, or a merge with no verdict, fails the group"""
    return max([1 if r['exit'] is None or r['exit'] < 0 or not r.get('summary') else r['exit'] for r in runs]
               + [0 if n_conf == 0 else 1])


def close_in_front(pcb, src, dests):
    """the buses of `dests` whose destination stands CLOSE IN FRONT of the source `src` on the board `pcb`: the two
    exit lines of the bus give way to each other (escape_moves.reaches takes off one's whole reach) -- its lanes run
    straight across a channel a millimetre wide, too short to change layer or to step aside"""
    import escape_moves as em
    sf = pcb.footprints.get(src)
    out = set()
    for d_ in dests if sf is not None else ():
        fps = [pcb.footprints[r_] for r_ in d_.split('+') if r_ in pcb.footprints]
        if fps:
            o_s, o_d = em.reaches(sf, fps)
            if o_s < em.EXIT_MARGIN or any(v_ < 0 for v_ in o_d.values()):
                out.add(d_)
    return out


ROOM_SIDE = 1.0             # mm: the least side of the box round a bus's exits (one lane's, or a pair's, has no area)


def lane_room(state):
    """the ROOM A LANE of a bus has, in mm2: the box round its lanes' exits -- every tooth's and every berth's, as the
    group's model gave them (group.json's `state` {lane: [its tooth's options, its berth's]}, an option [kind, face,
    layer, x, y, ...], in the bus's own frame) -- each side at least ROOM_SIDE, over its lanes. None with no exit"""
    pts = [(o_[3], o_[4]) for ends_ in (state or {}).values() for e_ in ends_ for o_ in e_
           if isinstance(o_, (list, tuple)) and len(o_) > 4 and all(isinstance(v_, (int, float)) for v_ in o_[3:5])]
    if not pts:
        return None
    w_ = max(ROOM_SIDE, max(x_ for x_, _y in pts) - min(x_ for x_, _y in pts))
    h_ = max(ROOM_SIDE, max(y_ for _x, y_ in pts) - min(y_ for _x, y_ in pts))
    return w_ * h_ / len(state)


def ordered(dests, lanes, near=(), room=None):
    """`dests` in STANDING ORDER: the buses `near` (close_in_front) first, then the bus with the least `room` a lane
    {dest: mm2, lane_room} -- where none is given, or two have the same, the bus of fewer `lanes` {dest: its lanes} --,
    a tie by name"""
    room = room or {}
    return sorted(dests, key=lambda d_: (d_ not in near, room.get(d_) or 0.0, lanes.get(d_, 0), d_))


def standing_order(field, dests, src=None):
    """the buses `dests` in their STANDING ORDER, the first standing against every later one (joint_lanes.stands: of
    two buses whose plans cross, the later plans round the earlier one's lanes). First the buses whose destination
    stands close in front of the source `src` (close_in_front): their lanes cannot give at all, and another bus's
    lane laid along their channel first, on their layer, left them no plan -- a memory a millimetre off its array,
    four of its six lanes open behind a five-lane bus's lane that had the whole board to go round by. Then the bus
    with the LEAST ROOM A LANE first (lane_room: the box round its lanes' exits over its lanes, by the ends the group's
    model gave each -- group.json beside the field): a bus of many lanes between two arrays fills its own cross-section
    and has nowhere to give, a few lanes to a row of pins have the board to go round by. By the lanes alone -- the
    bus of fewer first -- nine lanes to a header stood against forty-seven to a memory beside it: laid first and blind
    to the memory's plan, on the layers it had room on, and each run left one memory lane with no way past a header
    lane's track. A tie by the lanes (the bus of fewer first), then by name"""
    import group_ends
    gj = os.path.join(os.path.dirname(field), 'group.json')
    gb = (json.load(open(gj)).get('buses') or {}) if os.path.isfile(gj) else {}
    n_ = {d_: len((gb.get(group_ends.bus_key(d_)) or {}).get('state') or ()) for d_ in dests}
    room = {d_: lane_room((gb.get(group_ends.bus_key(d_)) or {}).get('state')) for d_ in dests}
    near = set()
    if src and len(dests) > 1:
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            near = close_in_front(parse_kicad_pcb(field), src, dests)
    return ordered(dests, n_, near, room)


def tell_crossings(group, buses, offset=0, log=print):
    """EACH BUS'S CROSSINGS AS ITS TWO READERS COUNT THEM, told once the buses `buses` [(src, dest)] of the group's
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
    for src, dest in buses:
        ends, n = (gb.get(group_ends.bus_key(dest)) or {}).get('crossings'), first.get(f'{src}:{dest}')
        lines.append(f'  {dest}: its lanes\' crossings -- the ends count '
                     + ('none of their own' if ends is None else str(ends))
                     + ('; its lanes\' solve built no frame' if n is None
                        else f'; its lanes\' solve reads {n} pair(s) out of order in its frame, on whatever layers'))
    for ln in lines:
        log(ln)
    if os.path.isfile(gdir + '.log'):
        with open(gdir + '.log', 'a', encoding='utf-8') as f:
            f.write(''.join(ln + '\n' for ln in lines))
    return lines


def route_on_field(board, field, out, buses, k=None, rounds=4, inproc=False, log=print, json_out=None,
                   feedback_rounds=0, t0=None, settings=None, **sizes):
    """The buses `buses` [(src, dest)] routed negotiated on the shared field `field` (the group's model's, from
    `board`), and merged to `out`. `settings`: more for every bus's process (GROUP_ENDS: `field` a group's, every end on it the
    group's model's -- group_ends.py). ONE bus (a group's field for a bus alone on its array): routed by itself on
    the field, nothing to negotiate, graded and summed up the same way. Returns (exit code, grade lines)"""
    from copy_board import copy_board
    board, field, out = os.path.abspath(board), os.path.abspath(field), os.path.abspath(out)
    work = out[:-len('.kicad_pcb')] + '.bus'
    os.makedirs(work, exist_ok=True)
    src, dests = buses[0][0], [b[1] for b in buses]
    t0 = t0 or time.time()
    jd = os.path.join(work, 'negotiation')
    shutil.rmtree(jd, ignore_errors=True)
    os.makedirs(jd)
    one = len(buses) == 1
    phase = 'solo' if one else 'neg'
    ordr = standing_order(field, dests, src)
    log(f'  {buses[0][1]} on the field, by itself' if one else
        f'  every bus on the shared field, negotiated (meeting in {os.path.relpath(jd, os.path.dirname(out))}); '
        f'where two buses\' plans cross, the later of {", ".join(ordr)} plans round the earlier')
    jobs = [_bus_job(work, phase, b, field,
                     {**_env0(), **buses_setting(buses),
                      **({} if one else {'JOINT_DIR': jd, 'JOINT_PEERS': ','.join(dests),
                                         'JOINT_ORDER': ','.join(ordr)}),
                      **(settings or {})},
                     k, rounds, inproc, feedback_rounds, sizes)
            for b in buses]
    ev0 = awx_settings.get(bus_events.ENV)
    ev0 = os.path.getsize(ev0) if ev0 and os.path.isfile(ev0) else 0    # (the step's events so far: the buses' follow)
    bus_events.emit('route', 'start', group=src, bus=None, buses=[f'{src}:{d}' for d in dests], negotiated=not one)
    codes = _run_all(jobs, log, ended=lambda d: open(os.path.join(jd, f'{d}.finished'), 'w').close(), src=src)
    if (settings or {}).get('GROUP_ENDS'):
        tell_crossings(settings['GROUP_ENDS'], buses, ev0, log)

    # 4. merged
    boards = [_bus_out(work, phase, b) for b in buses]
    have = [x for x in boards if x]
    n_conf, given = None, []
    if have:
        bus_of = merge(out, have, log=log, field=field)
        n_conf = conflicts(out, bus_of, os.path.join(work, 'conflicts.json'), log=log)
        if n_conf:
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
        import route_bus as rb
        nets_ = []
        for b, x in zip(buses, boards):
            j_ = json.load(open(x[1])) if x else {}
            # (a net laid to a gather short of its pad has nothing of the bus's to join there: its last hop is the
            # router's, graded with the router's nets after it -- route_bus.bus_leftovers)
            sh_ = set(j_.get('short') or {})
            all_ = list(j_.get('routed') or []) + list(j_.get('refused') or {})
            nets_.append((b[0], b[1].split('+'), [n_ for n_ in all_ if n_ not in sh_]))
            if sh_:
                nets_.append((b[0], [], [n_ for n_ in all_ if n_ in sh_]))
        # (A BUS THAT WROTE NO BOARD -- its process ended before its summary -- graded all the same: its nets, as the
        # group's model gave them, on its own parts of the merged board, where nothing of its lanes is laid: open
        # wherever its pads there are not one piece. Graded without them, two clean buses beside one that died were
        # "0 open" on a board that left its every net open)
        dead_ = sorted(b[1] for b, x in zip(buses, boards) if not x)
        unnamed_ = []
        for b, x in zip(buses, boards):
            if not x:
                dn_ = dead_bus_nets((settings or {}).get('GROUP_ENDS') or os.path.dirname(field), b[1])
                if dn_ is None:
                    unnamed_.append(b[1])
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
    for b, x in zip(buses, boards):
        j = json.load(open(x[1])) if x else {}
        # (the step's own status is its summary's: the process exits 0 whenever it wrote OUT, #1738)
        ex = j.get('exit', codes.get(b[1])) if x else codes.get(b[1])
        runs.append(dict(src=b[0], dest=b[1], exit=ex, routed=len(j.get('routed') or []),
                         grade=_grade_line(os.path.join(work, phase, b[1], 'bus.log')), summary=x[1] if x else None))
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
