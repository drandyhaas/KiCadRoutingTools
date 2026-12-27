"""lattice_capture.py -- A BUS'S CAPTURE for its group's search (lattice_group): each net's two pads, the bus's frame, its
chirality and its rivers, read on the bus's BASE board -- its copper stripped, its pull pads off their nets -- turned into
the bus's own frame (flow_frame.turn_for_ends reads the pads), so a later lay on the group's field reads the plan in the
frame it was written in. A net's source end is read off its copper, so each bus ball carries A STUB OF NO REACH: a track
from the ball's centre to just off its own pad, in memory alone."""
import contextlib
import io
import os
import pickle
import zlib

#: How long a file's name is at most, before what a stage adds to it (.rung2.kicad_pcb, .ends.pkl): no file system takes more than 255 characters
LONGEST = 120


def file_name(name, keep='_.-'):
    """NAME as a file or a folder is called: its letters, its digits and what is in KEEP, a _ for every other character. A group is named by all its buses, and a bus to a row of small
    parts by every one of them: five buses to 56 resistors took more than a file system does, and none was laid. Past LONGEST the beginning of it, and a sum over the whole, so that two
    such groups stay two"""
    out = ''.join(c if c.isalnum() or c in keep else '_' for c in name)
    return out if len(out) <= LONGEST else f'{out[:LONGEST - 9]}.{zlib.crc32(name.encode()):08x}'


def capture(base, src, dest, names, short, env, work, log=print, called=None):
    """the capture of the bus SRC -> DEST (its nets `names`, `short` their run names) written to ENDS_CAPTURE under what the bus is `called` in its group
    (route_bus.bus_name; its destination) -- what bus_state reads of the bus's base board `base`, and the settings `env` its stages would run under. Returns 0, or 2
    where the board will not turn into the bus's frame"""
    import awx_settings
    import fanout_from_plan as fp
    import flow_frame as ff
    from coherent_nets import by_key
    from kicad_parser import parse_kicad_pcb, Segment
    nets = [short(n) for n in names]
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(base)
    q, cx, cy = ff.turn_for_ends(pcb, src, dest, set(nets))
    frame = os.path.join(work, 'frame.kicad_pcb')
    bad = ff.turn_file(base, frame, q, cx, cy)
    if bad:
        log('route_bus: the turn into the flow frame failed: ' + '; '.join(bad[:6]))
        return 2
    fp.copy_pro(base, frame)
    log(f'  turned into the flow frame: {q} quarter turn(s) about ({ff._fmt(cx)}, {ff._fmt(cy)})')
    env = {**env, 'BASE': frame, 'DEST': dest, 'FANOUT_NETS': ','.join(nets), 'BUS_TURN': f'{q},{cx},{cy}'}
    with awx_settings.given(env):
        with contextlib.redirect_stdout(io.StringIO()):
            fpcb = parse_kicad_pcb(frame)
        byk = by_key(fpcb)
        n_stub = 0
        for n in nets:
            nid, net = byk[n]
            for pad in net.pads:
                if pad.component_ref != src:
                    continue
                r_ = max(pad.size_x, pad.size_y) / 2
                # (a ball that carries copper of its net already -- an escape an earlier step laid, kept -- has its end)
                if any(s_.net_id == nid and min(abs(s_.start_x - pad.global_x) + abs(s_.start_y - pad.global_y),
                                                abs(s_.end_x - pad.global_x) + abs(s_.end_y - pad.global_y)) < r_
                       for s_ in fpcb.segments):
                    continue
                d_ = (r_ + 0.03) * 0.7072
                fpcb.segments.append(Segment(pad.global_x, pad.global_y, pad.global_x + d_, pad.global_y + d_, 0.05,
                                             next((l_ for l_ in pad.layers if l_.endswith('.Cu')), 'F.Cu'), nid))
                n_stub += 1
        with contextlib.redirect_stdout(io.StringIO()):
            st = bus_state(fpcb, nets)
        path = os.path.join(awx_settings.req('ENDS_CAPTURE'), file_name(called or dest) + '.ends.pkl')
        with open(path + '.tmp', 'wb') as f:
            pickle.dump(dict(st=st, env=awx_settings.environ()), f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(path + '.tmp', path)
    log(f'  the lattice\'s capture: {len(nets)} net(s), {n_stub} ball(s) given a stub of no reach')
    return 0


def bus_state(pcb, names):
    """what the group's search reads of a bus's board `pcb`, in the bus's frame: its nets `names` and their full ones
    (`launch`, `byname`), each one's two pads (`src_pad`, `dst_pad`), the source and the parts it goes to (`sref`, `dref`,
    `dests`), its chirality (`chi`: pairs.pair_chirality) and its rivers (`buses`: the nets whose taut paths run together)"""
    import awx_settings
    import braid as te
    import detect_buses as db
    import escape_moves as em
    import fanout_from_plan as fp
    import pairs
    E = fp.ends_of(pcb, names, awx_settings.get('DEST') or '')
    kids = {E.byname[n][0] for n in names}
    at = lambda pads: {n: (p.global_x, p.global_y) for n, p in pads.items() if p is not None}     # noqa: E731
    chi = pairs.pair_chirality(at(E.src_pad), at(E.dst_pad), em.grid_of(pcb.footprints[E.sref], pcb).bbox,
                               em.grid_of(pcb.footprints[E.dref], pcb).bbox)
    # (the layer the taut paths relax against: the one the balls stand on, not F -- a board turned over)
    layer_at = {n: next((s.layer for s in pcb.segments if s.net_id == E.byname[n][0]
                         and min(abs(s.start_x - E.ends[n][0][0]) + abs(s.start_y - E.ends[n][0][1]),
                                 abs(s.end_x - E.ends[n][0][0]) + abs(s.end_y - E.ends[n][0][1])) < 0.005), 'F.Cu')
                for n in names}
    layer = te.bundle_layer_of(layer_at)
    paths = db.taut_paths(names, E.ends, lambda n: te.build_obstacles(pcb, E.byname[n][0], kids, layer))
    return dict(pcb=pcb, byname=E.byname, launch={n: E.ends[n][0] for n in names}, src_pad=E.src_pad, dst_pad=E.dst_pad,
                sref=E.sref, dref=E.dref, dests=E.dests, chi=chi, buses=db.cluster(names, paths))
