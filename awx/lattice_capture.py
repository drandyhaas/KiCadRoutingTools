"""lattice_capture.py -- A BUS'S CAPTURE FOR THE LATTICE (GROUP_ENDS_LATTICE=1): the plan state the group's lattice reads
(lattice_group: each net's two pads, the bus's frame and chirality, a row part's pads' own escapes), built on the bus's
BASE board -- its copper stripped, its pull pads off their nets, the passives off its row parts' escapes -- with NO
fanout of the source. A pair's room past its stubs' ends alone is read on that board with the passives where the
group's preparation puts them (`room`): the lattice lays its ends on the group's board.

The bus's own run fans its source out first (the comb, the refused balls' rescue, the passives moved off its vias, the
split pairs planned again) and builds its plan state on that board: copper the group's ends never read -- the group
lays every array itself -- and one to several minutes of each bus's capture. The plan state reads a net's source end
off its copper, so here each bus ball carries A STUB OF NO REACH: a track from the ball's centre to just off its own
pad, in memory alone (fanout_from_plan.plan_state's menus leave the run's own nets out, and the board on file has
none of it). The frame is the bus's own (flow_frame.turn_for_ends reads the pads), so a later lay on the group's field
reads the plan in the frame it was written in."""
import contextlib
import io
import os


def capture(base, src, dest, names, short, env, work, log=print, room=None):
    """the capture of the bus SRC -> DEST (its nets `names`, `short` their run names) written to ENDS_CAPTURE as
    whole_ends.choose writes it -- the plan state and the settings `env` its fanout stage would run under -- from the
    bus's base board `base`. `room`: the base with its row parts' passives where the group's preparation puts them,
    on which a pair's room past its stubs' ends is read (route_bus). Returns 0, or 2 where the board will not turn
    into the bus's frame"""
    import awx_settings
    import fanout_from_plan as fp
    import flow_frame as ff
    import whole_ends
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
    env = {**env, 'BASE': frame, 'DEST': dest, 'FANOUT_NETS': ','.join(nets), 'ROUND_EDITS_TURN': f'{q},{cx},{cy}'}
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
        fpcb_room = None
        if room is not None:
            frame_r = os.path.join(work, 'frame_room.kicad_pcb')
            if not ff.turn_file(room, frame_r, q, cx, cy):
                fp.copy_pro(room, frame_r)
                with contextlib.redirect_stdout(io.StringIO()):
                    fpcb_room = parse_kicad_pcb(frame_r)
        with contextlib.redirect_stdout(io.StringIO()):
            st = fp.plan_state(fpcb, nets, pair_room=fpcb_room)
        cap = awx_settings.req('ENDS_CAPTURE')
        name = ''.join(c if c.isalnum() or c in '_.-' else '_' for c in dest)
        whole_ends._capture(os.path.join(cap, name + '.ends.pkl'),
                            dict(st={k: v for k, v in st.items() if not callable(v)}, src_free=True, fixed=None,
                                 seed=None, learned=None, free_teeth=None, env=awx_settings.environ()), log)
    log(f'  the lattice\'s capture: {len(nets)} net(s), {n_stub} ball(s) given a stub of no reach, no fanout')
    return 0
