#!/usr/bin/env python3
"""whole_movie.py RUNDIR OUT.mp4 -- a film of one whole-route run (#622), from the ends to the final copper.

RUNDIR is whole_route.py's OUTDIR, or a bus step's run with --keep-work (route_bus.py's BUS.bus/run: the settings of its run are read from
the step's run.json, and what the step gave its chain over them from the chain's own chain.json); the round that
routed (rN/seq.kicad_pcb, or the lay the run handed on: standing_lays) is filmed. It draws a run on any number of layers, and COLOUR IS FOR LAYERS ONLY: each
copper layer a colour of its own on the board, in the braid and in the 2-D geometry, the eight apart by lightness as
well as hue and checked under colour-blind simulation (layer_col), a via a ring split in the two layers it joins; every
other meaning in greys, outlines and shapes (another net's copper one faint grey, a ball's class by its mark). The
header's legend lists the board's copper layers in their stack order beside a stack-up strip, the layers the frame
draws in their colours and the rest grey.

THE CUT (cut_film), five minutes at most: a cold open on the laid copper; the group's ends (below); then ONE bus end to
end -- its ends, strings, frame, solve, geometry, snap, audit and lay; then its loop told plainly, the negotiation with
the other buses, every bus together; WHAT THE STEP LAYS LAST on the board its buses were merged on (load_last: the nets
its own router joined, pads beside its parts tied, the starts of pairs no bus routes, the pairs' legs as wide as their net class
asks); and a closing on the board the step hands on, its OUT, which is the film's last frame. Each line of the narration
is its scene's caption, a name written there as the board writes it (written) where the voice spells it; every number is
read from the run's records; a panel that would list a log shows at most three large numbers. The scenes below that
the cut leaves out (the check, the repair, the polish, the settled layout, the result, the coda) are built still.

Of a group of several buses the film follows ONE, whichever of its buses RUNDIR is the run of: the group's featured bus
(featured_bus), said on the console. Of a group laid more than once it follows the lay the step handed on (standing_lay).
Each bus is called as the step's log calls it (group_buses): U2, or U2-U3 where it goes on from chip to chip. Of a line two
buses lay, each a lane of its own, the followed one's lane is drawn in colour and the other's faint, as the copper in the way
it was to every stage (joint_lanes.apart).

A bus step's run (route_bus under GROUP_ENDS: the group's directory, beside the bus's own run in SRC-DEST.bus/) opens
with its GROUP'S ENDS (lattice_scenes), each part in a magnifier of its own: THE LATTICE -- a point on every ball and
one or more between, the points free to a track on the pads' layer, the places a via fits, the edge, and one lane's end
worked through (its escape from its ball, its via, its tooth on the edge and its layer, its berth at the other part);
THE STARTS -- each order the lanes are taken in, searched side by side by the processes that searched them, each
start's worth as its process wrote it (starts/), the best kept; THE SEARCH of the start kept, as it ran -- everybody
takes the cheapest way and what is shared grows dearer, then one owner a place and whoever is put off waits its turn,
then the whole made cheaper, then the few it lays again once the rest stands, in the order they ran (read_search) --, the
lane that has just taken its way ringed, and how many still wait, the lanes' vias
and the pairs of lanes out of order counted; ONE PLACING of it, a lane that put another off and the way that one found
then; and THE FIELD it hands on (shared_field.kicad_pcb over prepared.kicad_pcb, and each bus's plan in group.json),
with the pads a first field walled in, where one did. Every state drawn is the search's own: the group's ends are run
again from its recorded inputs, through group_ends.py as the step runs it, under the settings it ran under, each
of its starts by a process of its own, watched (_trace_lattice, _SearchTrace: every way a party takes and is
put off, and what the search counts), and the re-run's group.json, its field's copper and its starts' worths are
compared with the run's (--check; a film whose re-run differs is refused without --force). It costs a run of the
search, once: kept in the bus's movie directory (trace_ends.json and its events). The coda closes on the group's
escalation as the step recorded it: a group left short of clean routed again a rung down the fab ladder, or, where its
grade is clean and no net was delivered below the sizes asked for, that no rung was needed.

Then the bus's own run, in order, on the board -- the ENDS (its teeth and berths: the fanout's, or on the group's field
the field's, and the two orders they fix), the TAUT STRINGS (each lane a string from its tooth to its berth, pulled
tight round the copper), the FRAME (the trunk and the rings: the one route coordinate u, and each string read in it as
a reference), the SOLVE, the GEOMETRY, the polish, the snap (the pairs first, then the singles), the audit and the gate
(and what a failing round sends back), and the LAY (the router's copper, and its wall guard where the lay's log names a
walled ball) -- and the solvers' own decision spaces:

  THE SOLVE (CP-SAT) as a BRAID under the board. Its x is the route coordinate u, which on the trunk IS distance
  along the board (the canonical frame runs source to destination along +x), so the braid shares the board's x
  axis; its y is each lane's ORDER, north to south; the colour is the layer. The solve's variables are where each
  crossing and each layer change sits along u, and its rules can be seen there: two strands that cross differ in
  colour, a white ring is a via (a colour change). The search is replayed from the plans CP-SAT really found, in
  the order it found them, with the bound that proved the last one (or, a plan it kept unproved, said so). On the
  board above, the same plan is drawn in the references' slots (each column's reference offsets, handed out in the
  solve's order): the solve knows order and layers, not millimetres, and the lanes swap exactly where it put each
  crossing.

  THE 2-D GEOMETRY (whole_embed.py, in a run whose loop ran it: its eN.json beside the frame geometry's gN.json) in
  board xy, which is its own space. The frame geometry's layout is then only its START, one short scene: the layout,
  and in white the rules its LP paid. Then the CELLS (each layer's free space cut into triangles on the fixed copper's
  corners, and the vias' own); the lanes' own POINTS (the start read onto them: a point on every cell edge a run
  crosses, free points between); the ROUNDS (the layout after every round's LP, the points that LP held -- it shrinks
  to what still moves -- the places that moved, and each round's events as bars); a closer look at ONE EVENT of each
  kind the rounds had (a via changing cell, a lane's point gone on into the next cell, a run pulled taut, a via slid
  along its lane to a more open place, and a breach where the plan has one); and WHAT STANDS at the end (the
  shortfalls, the margin given up, the folds cleared from the written lines, the cuts for the solve).

  THE FRAME GEOMETRY (whole_geo.py's LP) as FORCES on the board, in a run whose loop had no 2-D geometry. The LP's
  dual gives every rule a SHADOW PRICE; the rules with a price are the ones holding a lane where it is -- a same-layer
  neighbour at the bar, a via's room, a pad box or the board edge, an island's side, a turn limit -- and the price is
  how hard they push. A cursor column shows one column of the LP: its variables are those lanes' offsets, in the
  braid's order at the same u.

The stages are OBSERVED, never re-implemented: the round's root solve, its geometry and its 2-D geometry are run again
in-process under the chain's own environment -- CP-SAT with a solution callback; whole_geo under a profile hook that
keeps each LP pass's matrix, row tags and the dual HiGHS already solves, and, where that re-run relaxes the taut
strings itself (no memo of them on disk: a bus step's run), every string as it stood after rounds of its relaxation;
whole_embed under one that keeps its cells, the layout it starts from and, round by round, the layout, what the
round's LP held, what moved and every event (each count checked against the stage's own). Each re-run must write what
the chain wrote, byte for byte, or the film is refused (--force films it anyway, and says so on screen). The round's
first solve is run on the fanout's own board and its geometry on the board the loop's round stood on (the loop's
benches.json: on more than two layers, the fanout's with its via ends moved onto the plan's layers). A NEGOTIATED bus
(route_bus JOINT_DIR, its group's buses routed together) is re-run as its chain ran it: its first solve as the bus
solved it alone, compared with solve.solo.json -- the coupled solve wrote its own plan for the bus over solve.json, and
a scene of its own shows that plan, the one the loop laid out -- and its loop's stages with the other buses' published
lanes on the board (joint_lanes.foreign), the first solve with those of the buses already ended. The film then shows
the NEGOTIATION too, read from the step's records and never run again (load_negotiation): every bus of the group on one
clock (each one's fanout, first solve, wait for the coupled solve, loop, lay and end, from the step's events), the
coupled solve's couplings at their places (the ones the buses' own plans broke, the ones the coupled plan still breaks),
the others laying their copper while the filmed bus's loop runs, and every bus's copper on the merged board together,
the followed bus wider, with each one's numbers as laid -- the group's board in the left half, its table and clock on
the right. Under the filmed bus's own scenes the other buses' copper is drawn as the obstacle it was. The
traces are
kept in RUNDIR/rN/movie/, and a re-run writes nothing else: no event of its own is appended to the step's events
file (BUS_EVENTS is not given it). --check stops there: it says whether each re-run reproduced the chain's file (exit 1 when
one did not), for a run on any number of layers.

What is drawn BETWEEN two recorded states -- two plans, two rounds of the strings' relaxation or of the 2-D geometry,
before and after an event -- is a blend of the two, not a step of any stage. And where the strings came from a memo,
their relaxation is not filmed at all: the move from each straight line to its string is a blend, and the scene says
so.

With --sound the film gets a sound track (whole_movie_sound.py): a NARRATION of every scene, from the scene's own lines
(Scene.says, beside its captions, every number in them read from the run's files as the captions' are), EFFECTS on
the things the scenes draw (Scene.cues: a plan found, a bound raised, a round of a search, a via changing cell, a lane
laid ..), each at the moment its scene draws it, and MUSIC, all made here (numpy, scipy) and mixed by ffmpeg, the
music ducked under the voice. The film's timeline is FITTED to the narration: a scene's line starts at its moment of
the scene, and where a line is longer than the scene gives it the scene is slowed up to its next line (or to where
what it speaks of leaves the screen), its last frame held after its last, so no line runs into the line or the scene
after it. --scenes with --sound lists every line's and effect's time on the fitted timeline. The voice (--voice) is by
default the neural Kokoro-82M's kokoro:am_puck (whole_movie_sound.DEFAULT_VOICE): its first use installs it into a
venv of its own in the user's cache ($XDG_CACHE_HOME or ~/.cache, krt_tts) and fetches its weights there once, and it
then speaks offline; `python3 whole_movie_sound.py --fetch [kokoro:NAME]` does that ahead of time, for a machine that
will film offline. Where it cannot be had the film stops, saying how to fetch it -- or --voice NAME, a macOS `say`
voice (`say -v ?` lists them), needs nothing installed. Without --sound the film is the same as ever, frame for frame,
and nothing of the sound is needed.

With --short the run is not filmed but cut into a SHORT of about 30 seconds: a few of its moments,
each an excerpt of the film cut tighter and drawn as the film draws that stage, all at ONE framing of the bus (the
film's own, its source array to its destination) -- no words, no captions, no title or end card, something moving in
every frame. It opens on a hook, the copper as laid sweeping in, and goes back to the start; the search's terms are
counted by pictogram; the solve's plans are drawn on the lanes' own taut strings (the frame's slots and references,
which the film draws over its braid, follow the frame's rings round the destination); a stack-up strip with no names
shows the layers each frame draws. Which moments play, and for how long, is read from the run's own records
(short_clips), so a run gives the same short every time; its sound is the film's own music voice over a slow pulse the
cuts fall on, and the film's own effects (whole_movie_sound.short_score), brought to -14 LUFS, -1 dBTP.

usage: whole_movie.py RUNDIR OUT.mp4 [--fps 30] [--workers 6] [--stills DIR [--at T1,T2,..]] [--human BOARD]
                     [--speed X] [--force] [--scenes] [--sound [--voice kokoro:NAME | SAY_VOICE] | --short]
       whole_movie.py RUNDIR --check
The bench and its destination are the run's own (a bus step's, or its chain.json); BASE may name another board, from
before the bus's ends were laid (the ends' scene shows them laid), and DEST the destination. Needs ffmpeg (libx264) for the mp4, on the PATH or under /opt/homebrew or /usr/local; --stills alone
writes PNGs.
"""
KRT_TOOL = {'scope': [], 'kind': 'instrument'}   # #937: a research tool (awx), catalogued, shown at no door

import argparse
import collections
import contextlib
import filecmp
import functools
import io
import json
import math
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PYR = os.path.normpath(os.path.join(HERE, '..', 'py_router'))


# =============================================================================== tracing (runs in a subprocess)
def bus_step(rundir):
    """the record of the bus step (route_bus.py) RUNDIR is the run of -- its BUS.bus/run -- or None: the step's
    run.json (run_trace.provenance: the settings in force for the run -- its rules, its routing layers, its caches off --
    and its destination), with `work` its directory"""
    work = os.path.dirname(os.path.abspath(rundir))
    rj = os.path.join(work, 'run.json')
    if not (os.path.isfile(rj) and os.path.isfile(os.path.join(work, 'frame.kicad_pcb'))):
        return None
    return dict(json.load(open(rj)), work=work)


def group_buses(step):
    """{name: (source, destination)} of the buses of the group the bus of `step` (bus_step's) was routed in, its source's own first, by the names the step has for them
    (route_bus.bus_name): a bus off that source by its destination, one from chip to chip by both its parts. Where the record does not say them (negotiated_buses.GROUP_BUSES),
    each is a bus off the step's own source"""
    import negotiated_buses
    import route_bus
    st = step.get('settings') or {}
    peers = (st.get('JOINT_PEERS') or step.get('dest') or '').split(',')
    its = [tuple(b_) for b_ in json.loads(st.get(negotiated_buses.GROUP_BUSES) or '[]')] or [(step.get('src'), b_) for b_ in peers]
    return {b_[1] if b_[1] in peers and b_[0] == its[0][0] else route_bus.bus_name(b_, its[0][0]): b_ for b_ in its}


def goes_on(buses, name):
    """whether the bus `name` of the group `buses` (group_buses) goes from chip to chip: on from a part where another of them ends, not off the group's source"""
    return name in buses and buses[name][0] != next(iter(buses.values()))[0]


def standing_lay(rundir):
    """RUNDIR, or the same bus's run in the lay of its group the step HANDED ON, where that is another one: a group is
    laid again with what its lay taught it (route_bus._lay_taught), or a rung down the fab ladder, and the step's
    summary names each bus's record as it stands"""
    up = lambda p, n: up(os.path.dirname(p), n - 1) if n else p                            # noqa: E731
    run_ = os.path.abspath(rundir)                              # (.. STEP.bus/LAY.bus/neg|solo/BUS/bus.bus/run)
    lay, bus = lambda r_: os.path.basename(up(r_, 4)).split('.')[0], lambda r_: os.path.basename(up(r_, 2))      # noqa: E731
    try:
        rows = json.load(open(os.path.join(up(run_, 5), 'summary.json'))).get('buses') or ()
    except (OSError, ValueError, AttributeError):
        return rundir
    for r_ in rows:
        its = os.path.join(os.path.dirname(r_.get('summary') or ''), 'run')
        if bus(its) == bus(run_) and lay(its) == lay(run_) and its != run_ and os.path.isdir(its):
            return its
    return rundir


def featured_bus(rows):
    """THE BUS A GROUP'S FILM FOLLOWS, by rule: of `rows` ({'bus', 'crossings', 'lanes', 'worth'} each, one a bus), the
    one with the most crossings its ends fix, then the most lanes, then the most changes of layer planned -- the bus
    with the most to show; the first of equals in the order given; of the ones a plan of which passed (`passed`) where
    there is one. None for no rows"""
    return max(rows, key=lambda r_: (r_.get('passed', True), r_['crossings'], r_['lanes'], r_['worth']), default=None)


def group_bus_rows(rundir):
    """each bus of the negotiated group RUNDIR's bus is one of, from its own record -- its run's last round's solve
    (solve.json): the pairs of lanes its ends make cross, its lanes, the changes of layer its plan makes -- and its run
    (RUNDIR's own for its bus, so a run copied elsewhere is read where it now is). [] for a bus not in a group"""
    step = bus_step(rundir)
    if not step or not ((step.get('settings') or {}).get('JOINT_DIR')) or not step.get('out'):
        return []
    me_dir = os.path.dirname(step['out'])
    neg = os.path.dirname(me_dir)
    rows = []
    for b in sorted(os.listdir(neg)) if os.path.isdir(neg) else []:
        run_ = os.path.abspath(rundir) if b == os.path.basename(me_dir) else os.path.join(neg, b, 'bus.bus', 'run')
        rs = sorted((int(m.group(1)) for d in (os.listdir(run_) if os.path.isdir(run_) else ())
                     for m in [re.match(r'r(\d+)$', d)] if m), reverse=True)
        sj = next((os.path.join(run_, f'r{r_}', 'solve.json') for r_ in rs
                   if os.path.isfile(os.path.join(run_, f'r{r_}', 'solve.json'))), None)
        if sj is None:
            continue
        J = json.load(open(sj))
        rd_ = os.path.dirname(sj)
        rows.append({'bus': b, 'crossings': len(J.get('cross') or {}), 'lanes': len(J.get('launch') or ()),
                     'worth': sum(len(v) for v in (J.get('changes') or {}).values()), 'run': run_,
                     # (a bus whose loop ended with no plan passed cannot be filmed: load_story)
                     'passed': not os.path.isfile(os.path.join(rd_, 'loop.log'))
                     or any(loop_rounds(rd_, nm_)[1] is not None for nm_ in ('loop', 'loop_ends'))})
    return rows


def chain_record(rundir):
    """what the chain of RUNDIR was asked (whole_route.chain's chain.json: its bench, its destination, and the settings
    given it over the environment), or None -- a run from before the chain kept it"""
    p = os.path.join(os.path.abspath(rundir), 'chain.json')
    return json.load(open(p)) if os.path.isfile(p) else None


def round_bench(round_dir, i, loop='loop'):
    """the bench the loop's round i stood on (the loop's benches.json; `loop` the loop's directory, the round's loop or
    the one run again on repaired ends): the fanout's own, or -- a run on more routing layers than two -- that bench
    with its via ends moved onto the round's plan's layers. Looked for in this round's directory first, so a run copied
    elsewhere is read where it now is"""
    fo = os.path.join(round_dir, 'fo.kicad_pcb')
    try:
        b = json.load(open(os.path.join(round_dir, loop, 'benches.json'))).get(str(i))
    except (OSError, ValueError):
        return fo
    if not b:
        return fo
    for d in (round_dir, os.path.join(round_dir, loop)):
        if os.path.isfile(os.path.join(d, os.path.basename(b))):
            return os.path.join(d, os.path.basename(b))
    return b if os.path.isfile(b) else fo


def solo_ref(round_dir):
    """the file the round's first solve wrote: its solve.json -- or, a NEGOTIATED bus's round (route_bus JOINT_DIR),
    solve.solo.json, where the coupled solve (whole_joint.py) kept it before writing its own plan for the bus over
    solve.json"""
    sj, solo = os.path.join(round_dir, 'solve.json'), os.path.join(round_dir, 'solve.solo.json')
    try:
        coupled = bool(json.load(open(sj)).get('joint'))
    except (OSError, ValueError):
        coupled = False
    return solo if coupled and os.path.isfile(solo) else sj


def joint_finished(round_dir, events, jd):
    """(a negotiated bus) the other buses whose whole route had ended (JOINT_DIR/BUS.finished) when the round's first
    solve started -- by the step's events (its solve's start), else by the round's fanout board"""
    log = os.path.join(os.path.abspath(round_dir), 'solve.log')
    t0 = None
    if events and os.path.isfile(events):
        for ln in open(events):
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get('stage') == 'solve' and e.get('kind') == 'start' and os.path.abspath(e.get('log') or '') == log:
                t0 = e['t']
    if t0 is None:
        t0 = os.path.getmtime(os.path.join(round_dir, 'fo.kicad_pcb'))
    return sorted(f[:-len('.finished')] for f in os.listdir(jd)
                  if f.endswith('.finished') and os.path.getmtime(os.path.join(jd, f)) < t0)


def _chain_env(round_dir, dest, bench=None):
    """the environment whole_route.py gives a stage of this round: a bus step's round under that step's settings, and
    under what the step gave its chain over them (the chain's own record). `bench`: the board the stage reads (a loop
    round's: round_bench), the fanout's own when not given -- the round's first solve reads that one. A negotiated
    bus's stages (JOINT_DIR) read the other buses' lanes as they published them (joint_lanes.foreign): the loop's
    every one, the round's first solve only those of the buses ended when it started (whole_route.chain)"""
    nets = [ln.strip() for ln in open(os.path.join(round_dir, 'nets.lines')) if ln.strip()]
    env = dict(os.environ)
    rundir = os.path.dirname(os.path.abspath(round_dir))
    step = bus_step(rundir)
    if step:
        # (...and BASE the board the step handed its chain, whatever board the film's ends scene is given)
        env.update(step.get('settings') or {}, BASE=os.path.join(step['work'], 'frame.kicad_pcb'))
    rec = chain_record(rundir)
    if rec:
        # (a bus step gives its chain more than its own environment holds -- the bus's fanout mode, its end layers
        # held or free: the solve reads them)
        env.update(rec.get('settings') or {})
        if rec.get('base'):
            env['BASE'] = rec['base']
    if env.get('JOINT_DIR') and env.get('JOINT_BUS'):
        if bench is None:
            env.update(JOINT_FOREIGN='finished',
                       JOINT_FINISHED=','.join(joint_finished(round_dir, env.get('BUS_EVENTS'), env['JOINT_DIR'])))
        else:
            env['JOINT_FOREIGN'] = 'all'
    # (and nothing of a re-run's appended to the step's own record of its run, its events file: bus_events writes
    # nothing without BUS_EVENTS)
    for k in ('HINT', 'CUTS', 'HIST', 'GEO_FLIPS_FROM', 'SEED_FLIPS', 'SEED_CUTS', 'SEED_HIST', 'SNAP_KEEP',
              'BUS_EVENTS', 'BUS_EVENTS_BUS'):
        env.pop(k, None)
    env.update(OMP_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
               TAUT_MEMO=env.get('TAUT_MEMO', '1'),
               STAGE_CACHE=env.get('STAGE_CACHE', '1'),
               BENCH=bench or os.path.join(round_dir, 'fo.kicad_pcb'), NETS=','.join(nets), DEST=dest)
    return env


def _round_pins(round_dir, name, i, env):
    """the versions of the other buses' lanes a negotiated bus's loop round i read (whole_route joint_pins: the cuts
    its log names, 'pinned reads: the buses before at [r, L, i, 0] | their lay, the rest at [r, L, i, k]'), resolved
    again from the negotiation's marks -- which never change once made, so the round's stages read again what they read
    then, not what the other buses published since: {'JOINT_PINS': ...}, or {} for a bus not negotiated or a round whose
    log names no pins"""
    if not (env.get('JOINT_DIR') and env.get('JOINT_BUS')):
        return {}
    ln = next((l_ for l_ in (loop_rounds(round_dir, name)[0].get(i) or {}).get('lines', ())
               if re.match(r'\s+pinned reads: the buses before at', l_)), None)
    m = re.match(r'\s+pinned reads: the buses before at (their lay|\[[^\]]*\]), the rest at (\[[^\]]*\])', ln or '')
    if not m:
        return {}
    sys.path.insert(0, HERE)
    import awx_settings
    import joint_lanes
    jd, bus = env['JOINT_DIR'], env['JOINT_BUS']
    peers = [p_ for p_ in (env.get('JOINT_PEERS') or '').split(',') if p_ and p_ != bus]
    cut = tuple(json.loads(m.group(2)))
    r = cut[0] if m.group(1) == 'their lay' else json.loads(m.group(1))[0]
    early = (r, joint_lanes.END, joint_lanes.END, 3) if m.group(1) == 'their lay' else tuple(json.loads(m.group(1)))
    with awx_settings.given(env):
        ended = {p_ for p_ in peers if joint_lanes.ended_before(jd, p_, r)}
        return {'JOINT_PINS': joint_lanes.pins(jd, bus, peers, cut, early, ended=ended, wait=0.0)}


def _ix(v):
    return v.Index() if callable(getattr(v, 'Index', None)) else v.index


def _trace_solve(round_dir, out):
    """the round's ROOT solve (its solve.json) run again with every plan CP-SAT finds kept, and the model's own
    reading of the bench (the crossing windows, the face band, the built-in via cuts) from solve()'s locals"""
    sys.path.insert(0, HERE)
    # (a round's first solve, as whole_route.py runs it: a plan it cannot prove is kept, and laid all the same)
    os.environ.update(SOLVE_UNPROVED='1', SOLVE_CROWD='1')
    from ortools.sat.python import cp_model
    runs = []
    orig = cp_model.CpSolver.Solve

    class Plans(cp_model.CpSolverSolutionCallback):
        def __init__(self, model, run):
            super().__init__()
            self.vs = [model.GetIntVarFromProtoIndex(i) for i in range(len(model.Proto().variables))]
            self.run = run

        def on_solution_callback(self):
            # (every variable's value, kept compact: a search of an eight-layer bus finds its plans by the hundred, each
            # of a model of many thousand variables)
            self.run['plans'].append({'t': self.WallTime(), 'obj': self.ObjectiveValue(),
                                      'bound': self.BestObjectiveBound(),
                                      'x': np.fromiter((self.Value(v) for v in self.vs), np.int64, len(self.vs))})

    def observed(self, model, solution_callback=None):
        # (who asks: the search's own runs, or -- on more layers than two -- the plane tie, which chooses a found
        # plan's layers again by the planes they split, its crossings and changes held: no plan of the search)
        run = {'plans': [], 'log': [], 'who': sys._getframe(1).f_code.co_name}
        runs.append(run)
        passed = self.log_callback

        def log(line):
            run['log'].append(line)
            if passed is not None:
                passed(line)
        self.log_callback = log
        t0 = time.time()
        status = orig(self, model, Plans(model, run))
        run['secs'] = time.time() - t0
        return status
    cp_model.CpSolver.Solve = observed
    got = {}

    def hook(frame, event, arg):
        if event == 'return' and frame.f_code.co_name == 'solve' and frame.f_code.co_filename.endswith('whole_solve.py'):
            got.update(frame.f_locals)
    import whole_ctx
    import whole_solve
    ctx, _cs = whole_ctx.plan()
    sys.setprofile(hook)
    try:
        J = whole_solve.solve(ctx, os.environ['DEST'], fine=json.load(open(solo_ref(round_dir))).get('fine') or 1)
    finally:
        sys.setprofile(None)
    if J is None:
        raise SystemExit('whole_movie: the root solve proved no plan')
    J = json.loads(json.dumps(J))
    ref = json.load(open(solo_ref(round_dir)))
    L = got
    Gs = L['G']
    LAYN = list(L.get('LAYN') or ('F.Cu', 'B.Cu'))
    YL = L.get('YL') or {}

    def decode(x):
        x = [int(v) for v in x]
        cross = {f'{a}|{b}': x[_ix(v)] * Gs for (a, b), v in L['t'].items()}
        changes = {n: [x[_ix(cv)] * Gs for cv, av in zip(*L['chg'][n]) if x[_ix(av)]] for n in L['M']}
        # (more layers than two: each run's layer between the changes -- whole_solve's YL, read as its plan writes
        # 'layers'; on two a lane's layer is one bit, flipped by each change)
        layers = {n: [LAYN[x[_ix(YL[n][k])]] for k in range(len(changes[n]) + 1)] for n in L['M'] if n in YL}
        return cross, changes, int(sum(x[_ix(L['over'][n])] for n in L['M'])), layers
    out_runs = []
    for i, r in enumerate(runs):
        plans = []
        for p in r['plans']:
            cross, changes, over, layers = decode(p['x'])
            plans.append(dict({'t': p['t'], 'obj': p['obj'], 'bound': p['bound'], 'cross': cross, 'changes': changes,
                               'over': over, 'vias': sum(len(v) for v in changes.values())},
                              **({'layers': layers} if layers else {})))
        out_runs.append({'workers': 'bound-raising' if i == 0 else 'fallback', 'who': r['who'], 'plans': plans,
                         'secs': r.get('secs', 0.0), 'log': [ln for ln in r['log'] if ln.startswith('#')]})
    fl = lambda d: {k: float(v) for k, v in d.items()}
    res = {'identical': json.dumps(J, sort_keys=True) == json.dumps(ref, sort_keys=True),
           'final': J, 'runs': out_runs, 'G': Gs, 'W_V': whole_solve.W_V, 'W_OVER': L['W_OVER'],
           'KMAX': whole_solve.KMAX, 'M': list(L['M']), 'launch': list(L['Ln']), 'final_order': list(L['Fn']),
           'windows': {f'{a}|{b}': [float(v[0]), float(v[1])] for (a, b), v in L['win'].items()},
           'entry': fl(L['entry']), 'end': fl(L['end']), 'tend': fl(L['tend']), 'tl': L['tl'], 'dl': L['dl'],
           'branch': dict(L['bname']), 'Hn': fl(L['Hn']), 'BAND': float(L['BAND']), 'S_FACE': float(L['S_FACE']),
           'vcuts': [{'lane': c['lane'], 'u': float(c['u']), 'w': float(c['w'])} for c in L['VCUTS']],
           'pairs': sorted(n for n in (L['prs'] or {}) if n in L['M']), 'xo': sorted(L['XO']), 'SV': L['SV'],
           'triples': int(L['nt'])}
    if YL:
        # (more layers than two: the routing layers, and each lane's first and last run's layer by name)
        res.update(layn=LAYN, tooth_layer={n: LAYN[int(L['tli'][n])] for n in L['M']},
                   dest_layer={n: LAYN[int(L['dli'][n])] for n in L['M']})
    with open(out, 'w') as fh_w_:
        json.dump(res, fh_w_)
    print(f'whole_movie: root solve traced -- {sum(len(r["plans"]) for r in out_runs)} plan(s), identical to the '
          f'chain: {res["identical"]}')


def _prices(c, A, b, bounds, x):
    """[row]: the shadow price of every rule of a pass's program, min c'x subject to A x <= b, at its answer `x`. Its solver takes the rows as they come to bind and keeps no
    prices (lp_lazy): they are those of the same program on the rows that bind at the answer, for the others are 0. None where that has no end"""
    import numpy as np
    from scipy.optimize import linprog
    on = np.flatnonzero(A @ x - b > -1e-6)
    r = linprog(c, A_ub=A.tocsr()[on], b_ub=b[on], bounds=bounds, method='highs')
    if r.status != 0:
        return None
    y = np.zeros(len(b))
    y[on] = -r.ineqlin.marginals
    return y


def _trace_geo(round_dir, solve_path, flips, gref, out):
    """the round's geometry (whole_geo on its solve and flips) run again under a profile hook: each LP pass's
    matrix, row tags, primal and DUAL (every rule's shadow price), the static sides, and the frame it built"""
    sys.path.insert(0, HERE)
    import filecmp
    import runpy
    import numpy as np
    passes, sides = [], []
    relax, nround = [], {}

    def hook(frame, event, arg):
        co = frame.f_code
        if event == 'return' and co.co_name == '_round_b' and co.co_filename.endswith('taut_fast.py'):
            # the taut strings' own relaxation, where this process runs it (no memo of them on disk): every string
            # still moving, after rounds 1 to 4, each power of two and each 25th of a spacing's rounds
            lv = frame.f_back
            tp = lv.f_back.f_back if lv is not None and lv.f_code.co_name == '_level_many' and lv.f_back is not None else None
            if tp is not None and tp.f_code.co_name == 'taut_paths':
                L = lv.f_locals
                k = nround[(id(lv), L['step'])] = nround.get((id(lv), L['step']), 0) + 1
                if k <= 4 or k & (k - 1) == 0 or k % 25 == 0:
                    names, B = [t_[0] for t_ in tp.f_locals['todo']], L['B']
                    relax.append([float(L['step']), k, {names[s_]: [[round(float(x), 4), round(float(y), 4)] for x, y in
                                                                    simplify(B.P[:, B.off[i]:B.off[i + 1]].T, 0.002)]
                                                        for i, s_ in enumerate(L['active'])}])
            return
        if not co.co_filename.endswith('whole_geo.py'):
            return
        if event == 'return' and co.co_name == 'build_and_solve' and arg is not None:
            L = frame.f_locals
            b, x = np.asarray(L['rhs'], float), np.asarray(L['res'].x)
            passes.append(dict(A=L['Aub'], b=b, tags=list(L['tags']), var=dict(L['var']), x=x, sol=arg, dual=_prices(L['cost'], L['Aub'], b, L['bnd'], x)))
        elif event == 'return' and co.co_name == 'static_sides':
            sides.append(arg)
    GEO = os.path.join(HERE, 'whole_geo.py')
    tmp = out + '.g.json'
    sys.argv = [GEO, solve_path, tmp]
    if flips:
        os.environ['GEO_FLIPS_FROM'] = flips
    buf = io.StringIO()
    sys.setprofile(hook)
    try:
        with contextlib.redirect_stdout(buf):
            G = runpy.run_path(GEO, run_name='__main__')
    finally:
        sys.setprofile(None)
    identical = filecmp.cmp(tmp, gref, shallow=False)
    FR, PIECE, Fr, Gc = G['FR'], G['PIECE'], G['Fr'], G['G']
    svx = G['spine_xy_vec']
    cols = {}

    def col(f, k):
        if (f, k) not in cols:
            s = k * Gc
            X, Y = svx(FR[f]['sp'], s, np.array([0.0, 1.0]))
            cols[(f, k)] = {'f': f, 'k': k, 'u': float(FR[f]['u'](s)), 'b': [float(X[0]), float(Y[0])],
                            'n': [float(X[1] - X[0]), float(Y[1] - Y[0])]}
        return cols[(f, k)]
    route_key = lambda fk: (0 if fk[0] == 'T' else 1, fk[1])
    out_passes = []
    for P in passes:
        o = P['sol']['o']
        lanes = collections.defaultdict(list)
        for (f, n, k), v in o.items():
            col(f, k)
            lanes[n].append([f, k, float(v)])
        for n in lanes:
            lanes[n].sort(key=lambda e: route_key(e))
        A, Ar, b, x, y = P['A'].tocsc(), P['A'].tocsr(), P['b'], P['x'], P['dual']
        slack = b - Ar @ x
        best = {}
        for e, tg in P['tags']:
            rr = A.indices[A.indptr[e]:A.indptr[e + 1]]
            if not len(rr):
                continue
            r = int(rr[0])
            price = float(y[r]) if y is not None else 0.0
            key = repr(tg)
            cur = best.get(key)
            if cur is None or price > cur['price']:
                best[key] = {'tag': tg, 'r': r, 'price': price, 'slack': float(slack[r]),
                             'paid': max(float(x[e]), cur['paid'] if cur else 0.0)}
            else:
                cur['paid'] = max(cur['paid'], float(x[e]))

        def lane_pt(f, n, k):
            v = o.get((f, n, k))
            if v is None:
                return None
            c = col(f, k)
            return [c['b'][0] + v * c['n'][0], c['b'][1] + v * c['n'][1]]
        rows = []
        for R in best.values():
            if R['price'] < 1e-7 and R['paid'] < 1e-4:
                continue
            tg = R['tag']
            kind, f, k = tg[0], tg[1], int(tg[2])
            what, wall = '', 0
            if kind in ('pitch', 'via', 'viavia'):
                lanes_ = [tg[3], tg[4]]
                pts = [lane_pt(f, tg[3], k), lane_pt(f, tg[4], k)]
            elif kind in ('bound', 'static'):
                # a bound on one offset: the lane stands AT it when it binds -- the wall is on the side the
                # coefficient says (+1: an upper bound, the wall at larger offsets)
                n = tg[3]
                j = P['var'].get((f, n, k))
                coef = float(Ar[R['r'], j]) if j is not None else 0.0
                lanes_ = [n]
                pts = [lane_pt(f, n, k)]
                what = str(tg[4])
                wall = (1 if coef > 0 else -1) if coef else 0
            else:                                   # slope, turn, pturn, pdive, approach: a lane's own shape
                lanes_ = [tg[3]]
                pts = [lane_pt(f, tg[3], k)]
            if not pts or pts[0] is None:
                continue
            rows.append({'kind': kind, 'f': f, 'k': k, 'lanes': lanes_, 'price': R['price'], 'paid': R['paid'],
                         'slack': R['slack'], 'pts': [p for p in pts if p is not None], 'what': what,
                         'wall': wall, 'nv': col(f, k)['n']})
        out_passes.append({'lanes': lanes, 'rows': rows, 'nvar': len(P['var']), 'nrow': int(len(b)),
                           'paid': {k: len(v) for k, v in P['sol']['paid'].items()}})
    # each lane's reference offset (the LP's bound picks the free interval nearest it) at every column either pass
    # has -- the second pass starts a ring piece where its trunk ended (whole_geo.reanchor)
    refs = {}
    for P in passes:
        for (f, n, k) in P['var']:
            refs.setdefault(n, {})[(f, k)] = float(PIECE[(f, n)]['ref'](k * Gc))
    refs = {n: sorted([[f, k, o] for (f, k), o in v.items()], key=route_key) for n, v in refs.items()}
    side_of = {}
    for (f, n, k, lo_, hi_, side, what) in (sides[-1] if sides else []):
        e = side_of.setdefault((f, n, what), {'f': f, 'lane': n, 'island': what, 'side': side, 'k0': k, 'k1': k})
        e['k0'], e['k1'] = min(e['k0'], k), max(e['k1'], k)
    ctx = G['ctx']
    Mf = getattr(ctx, 'M', None)
    aff = None
    if Mf is not None:
        o0, ex, ey = Mf(0.0, 0.0), Mf(1.0, 0.0), Mf(0.0, 1.0)
        aff = [list(map(float, o0)), [float(ex[0] - o0[0]), float(ex[1] - o0[1])], [float(ey[0] - o0[0]), float(ey[1] - o0[1])]]
    P2 = lambda p: [float(p[0]), float(p[1])]
    res = {'identical': identical, 'flips': flips, 'G': Gc, 'cols': list(cols.values()), 'passes': out_passes,
           'refs': refs, 'sides': list(side_of.values()),
           'islands': [{'box': [float(s[0]), float(s[1]), float(s[2]), float(s[3])], 'layers': sorted(s[4]),
                        'label': s[5], 'own': s[6] if len(s) > 6 else None} for s in G['STATIC']],
           'M': list(G['M']), 'cls': dict(G['cls']), 'pairs': {n: list(v) for n, v in G['prs'].items() if n in G['M']},
           'tooth': {n: P2(v[0]) for n, v in G['TERM'].items()}, 'berth': {n: P2(v[1]) for n, v in G['TERM'].items()},
           'start': {n: P2(Fr.start[n]) for n in G['M']}, 'land': {n: P2(Fr.land[n]) for n in G['M']},
           'spine': [P2(p) for p in Fr.spine.P], 'rings': {k: [P2(p) for p in r.P] for k, r in Fr.rings.items()},
           'ring_u': {f: [float(G['HK'][f]), float(G['S0C'][f])] for f in G['S0C']},
           'SB': list(map(float, Fr.SB)), 'DB': list(map(float, Fr.DB)), 'H0': float(Fr.H0),
           'Hk': {k: float(v) for k, v in Fr.Hk.items()}, 'src': Fr.src, 'dst': Fr.dst,
           'chi': int(getattr(ctx, 'chi', 1) or 1), 'aff': aff,
           'rules': {'P_MIN': float(G['P_MIN']), 'P_COMF': float(G['P_COMF']), 'TW': float(G['TW']),
                     'CL': float(G['CL']), 'VIA_R': float(G['VIA_R']), 'PP': float(G['PP']),
                     'grid': float(ctx.cfg.grid_step), 'via': float(ctx.cfg.via_size)},
           'log': [ln for ln in buf.getvalue().splitlines() if 'joint LP' in ln or ln.startswith(('pass ', 'cuts', '  PAID'))],
           # each lane's TAUT STRING as every stage reads it (braid.setup's, in the plan's frame): the frame's
           # references are these, read in its own coordinates
           'strings': {n: [P2(p) for p in ctx.paths[n]] for n in G['M'] if n in ctx.paths},
           # ...and their relaxation as this re-run ran it: [spacing, round, {string: its points}] in turn (empty
           # where the strings came from a memo on disk)
           'relax': [[st_, k_, {n: v for n, v in d_.items() if n in G['M']}] for st_, k_, d_ in relax]}
    with open(out, 'w') as fh_w_:
        json.dump(res, fh_w_)
    print(f'whole_movie: geometry traced -- {len(passes)} LP pass(es), identical to the chain: {identical}')


def _trace_embed(round_dir, solve_path, gref, eref, out):
    """the round's 2-D geometry (whole_embed on its solve, from the frame geometry's layout gref) run again under a
    profile hook: its cells, the layout it starts from on its own points, and for every round what its LP held, what
    moved, the layout after it and its events -- a via's change of cell, a lane's point gone on into the next cell,
    a run pulled taut -- and, between the rounds, each via slid along its lane"""
    sys.path.insert(0, HERE)
    import filecmp
    import runpy
    EMB = os.path.join(HERE, 'whole_embed.py')
    tmp = out + '.e.json'
    sys.argv = [EMB, solve_path, tmp, '--ref=' + gref]
    r4 = lambda p: [round(float(p[0]), 4), round(float(p[1]), 4)]
    r3 = lambda p: [round(float(p[0]), 3), round(float(p[1]), 3)]
    nm = lambda key: f'{key[0]}|{key[1]}'
    rec = {'rounds': [], 'slides': [], 'shape': {}}
    held = {}

    def stand(g):
        """the layout as it stands: each run's line and its points' kinds (P on a cell edge, F free, X either side of
        a breach, D the end of a pair's dive: rigid with its via), each via and its cell of the vias' space -- and a
        pair's via as the stage holds it: its barrels' places (a crossover's on either side, the side not yet chosen)"""
        PL = g['layout']()
        VIA_, VH_ = g['VIA'], g['VH']
        return {'xy': {nm(k): [r4(p) for p in v] for k, v in PL.items()},
                'kind': {nm(k): ''.join(p['k'] for p in g['RUN'][k]['pts']) for k in g['KEYS']},
                'via': {nm(k): r4(v) for k, v in VIA_.items()},
                'cell': {nm(k): int(t) for k, t in g['TV'].items()},
                'barrel': {nm(k): [r4((VIA_[k][0] + o[0], VIA_[k][1] + o[1])) for o, kd in g['via_discs'](k) if kd == 'b']
                           for k in VIA_ if k in VH_}}

    def hook(frame, event, arg):
        if event != 'call' and event != 'return':
            return
        co = frame.f_code
        name = co.co_name
        if name not in ('round_of', 'pull_runs', 'slide_vias', 'shape_pass') or not co.co_filename.endswith('whole_embed.py'):
            return
        g = frame.f_globals
        RUN = g['RUN']
        cells = lambda vk: [int(g['TV'][vk]), int(RUN[vk]['last']), int(RUN[(vk[0], vk[1] + 1)]['first'])]
        if name == 'round_of' and event == 'call':
            if 'start' not in rec:
                rec['start'] = stand(g)
            # (the free points themselves are held, each with its cell and place: a point is the same object from
            # round to round, so one whose cell has changed when the round's moves are made went on into the next)
            held.update(pts=[(k, p, p['tri'], tuple(p['xy'])) for k in g['KEYS'] for p in RUN[k]['pts'] if p['k'] == 'F'],
                        kind={k: [p['k'] for p in RUN[k]['pts']] for k in g['KEYS']},
                        via=dict(g['VIA']), cells={vk: cells(vk) for vk in g['VKEYS']}, bulge=[], pull=[], places=[])
        elif name == 'pull_runs' and event == 'call':
            held['bulge'] = [{'run': nm(k), 'L': int(RUN[k]['L']), 'was': r4(q), 'xy': r4(p['xy']), 'from': int(t0),
                              'to': int(p['tri'])} for k, p, t0, q in held['pts'] if p['tri'] != t0]
            held['before'] = g['layout']()
        elif name == 'pull_runs' and event == 'return' and arg is not None:
            now = g['layout']()
            held['pull'] = [{'run': nm(k), 'L': int(RUN[k]['L']), 'before': [r4(p) for p in held['before'][k]],
                             'after': [r4(p) for p in now[k]]} for k in g['KEYS'] if now[k] != held['before'][k]]
            held['places'] = [r4(p) for p in arg]
        elif name == 'round_of' and event == 'return' and arg is not None:
            L = frame.f_locals
            # (own: a pair's via, whose cell is one of its OWN space -- the places its two barrels and its straight run
            # all stand clear -- not of the vias')
            hops = [{'via': nm(vk), 'from': r4(held['via'][vk]), 'to': r4(g['VIA'][vk]), 'was': held['cells'][vk],
                     'now': cells(vk), 'own': vk in g['VH']} for vk in g['VKEYS'] if cells(vk) != held['cells'][vk]]
            cur, live, sf = L['cur'], L['live'], L['sf']
            # (the points the round's program held: not a breach's two, nor a dive's end, which is its via's)
            lit = [r3(cur[k][j]) for k in g['KEYS'] for j in range(1, len(cur[k]) - 1)
                   if live[k][j] and held['kind'][k][j - 1] not in 'XD']
            rec['rounds'].append({
                'it': int(L['it']), 'nlive': int(L['nlive']), 'nvia': len(L['vvar']), 'nvar': len(L['lp'].c),
                'nrow': len(L['lp'].b), 'move': float(arg[1]), 'hops': int(L['hops']), 'nexc': int(L['nexc']),
                'npull': len(L['npull']) // 2, 'length': float(L['ln_']), 'crossings': len(L['xs_']),
                'standing': {k: [len(sf.get(k, [])), float(sf[k][0][0]) if sf.get(k) else 0.0]
                             for k in ('pitch', 'via', 'viavia')},
                'lit': lit, 'hot': [r3(q) for q in (g['HOT'] or [])],
                'vhop': hops, 'bulge': held['bulge'], 'pull': held['pull'], 'pulled': held['places'], 'after': stand(g)})
        elif name == 'slide_vias' and event == 'call':
            held['slid'] = set(g['SLID'])
            held['stand'] = stand(g)
        elif name == 'slide_vias' and event == 'return' and arg:
            rec['slides'].append({'after': len(rec['rounds']), 'vias': [nm(vk) for vk in sorted(g['SLID'] - held['slid'])],
                                  'before': held['stand'], 'now': stand(g)})
        elif name == 'shape_pass' and event == 'call':
            held['own'] = {k: list(v) for k, v in frame.f_locals['OWN'].items()}
        elif name == 'shape_pass' and event == 'return' and arg is not None:
            OWN = frame.f_locals['OWN']
            rec['shape'] = {'out': int(arg[0]), 'left': int(arg[1]),
                            'gone': [r4(p) for k, v in held['own'].items() for p in v if p not in OWN[k]]}
    buf = io.StringIO()
    sys.setprofile(hook)
    try:
        with contextlib.redirect_stdout(buf):
            G = runpy.run_path(EMB, run_name='__main__')
    finally:
        sys.setprofile(None)
    identical = filecmp.cmp(tmp, eref, shallow=False)
    import shapely
    from shapely.geometry import LineString, Point
    PL, VIA, RUN, SF = G['PL'], G['VIA'], G['RUN'], G['SF']

    def where(kind, what):
        """where a shortfall stands: the middle of the shortest line between the two things it is between"""
        a, b = what
        if kind == 'viavia':
            return r4(((VIA[a][0] + VIA[b][0]) / 2, (VIA[a][1] + VIA[b][1]) / 2))
        c = shapely.shortest_line(Point(VIA[a]) if kind == 'via' else LineString(PL[a]), LineString(PL[b])).centroid
        return r4((c.x, c.y))
    mesh = lambda m: {'V': [r4(p) for p in m.V], 'T': [[int(i) for i in t] for t in m.T]}
    # (the counts the stage's own log gives must be the events seen: a round whose events were not all seen is said)
    seen = all(sum(1 for h in r['vhop'] for a, b in zip(h['was'], h['now']) if a != b) == r['hops']
               and len(r['bulge']) == r['nexc'] and len(r['lit']) == r['nlive'] for r in rec['rounds'])
    res = dict(rec, identical=identical, seen=seen, layers=list(G['LNAME']),
               mesh=[mesh(m) for m in G['MESH']], vmesh=mesh(G['VMESH']),
               fixed=[[round(float(o[0]), 4), round(float(o[1]), 4), round(float(o[2]), 4), round(float(o[3]), 4),
                       sorted(int(x) for x in o[4]), str(o[5])] for o in G['FIXED']
                      if not (o[2] < G['WX0'] - 1 or o[0] > G['WX1'] + 1 or o[3] < G['WY0'] - 1 or o[1] > G['WY1'] + 1)],
               runs={nm(k): {'L': int(RUN[k]['L']), 'lead': r4(RUN[k]['lead']) if RUN[k].get('lead') else None,
                             'tail': r4(RUN[k]['tail']) if RUN[k].get('tail') else None} for k in G['KEYS']},
               rules={k: float(G[k]) for k in ('TW', 'PP', 'VIA_R', 'TRUST')}, via_size=float(G['bd'].VIA_SIZE),
               settled=not G['HOT'], slid=[nm(vk) for vk in sorted(G['SLID'])], nmouth=int(G['NMOUTH']),
               breach=[{'run': nm(k), 'L': int(RUN[k]['L']), 'from': r4(pa), 'to': r4(pb), 'copper': list(labs)}
                       for (k, pa, pb, labs) in G['BREACH']],
               short=[{'kind': k, 'mm': float(v), 'what': [nm(w[0]), nm(w[1])], 'at': where(k, w)}
                      for k in ('pitch', 'via', 'viavia') for v, w in SF.get(k, [])],
               tight=[{'kind': 'lane', 'mm': float(v), 'at': where('pitch', w)} for v, w in SF.get('slack-lane', [])]
               + [{'kind': 'via', 'mm': float(v), 'at': r4(VIA[w[0]])} for v, w in SF.get('slack-via', [])],
               faults=int(G['_f0']), log=[ln[:900] for ln in buf.getvalue().splitlines()])
    with open(out, 'w') as fh_w_:
        json.dump(res, fh_w_)
    print(f'whole_movie: 2-D geometry traced -- {len(rec["rounds"])} round(s), {len(rec["slides"])} slide(s), every event '
          f'the stage counted seen: {seen}, identical to the chain: {identical}')


class _SearchTrace:
    """THE ENDS' ONE SEARCH WATCHED (one_search.Search, as lattice_ends.solve_pair / solve_group start it), in one
    process: every way a party takes and every way it is put off, in the order they happened, written as JSON lines --

      ['A', a, {..}]                  part a's lattice as prepared: its lines, the points free to a track, its balls
      ['B', start, laid, {bus: [its lanes]}]   a search begins (`laid`: another process's state put on, nothing searched)
      ['C', stage], ['c', stage]      a stage of it begins, ends: rounds, turns, again, better, apart, go_on
      ['P', party, way, [[a, leg, points, via], ..]]   a party takes a way, its copper on each part (the first time only)
      ['R', party]                    ...and is taken off it
      ['D', party, [parties]]         a placing of the turns, and whom it put off
      ['N', left, vias, crossed]      how it stands: the parties without a place (in the rounds: that share one), the
                                      lanes' vias, the lanes out of order on one layer
      ['V', cost]                     what the whole costs, as `better` reads it
      ['Z', worth]                    the search is done
      ['L', line]                     a line it printed

    It OBSERVES only: the wrappers call the search's own functions and hand on their answers, and what they read of a
    way they read off the way -- so the search runs as the step ran it, which the comparison of its outputs with the
    run's says"""
    STAGES = ('rounds', 'turns', 'again', 'better', 'apart', 'go_on')

    def __init__(self, path):
        self.path, self.ev, self.aid, self.keep, self.rid = path, [], {}, [], {}
        self.lay, self.search, self.placings = {}, None, 0

    @staticmethod
    def name(k):
        """a party as the events name it: a lane by its net, any other by '#' and its key"""
        return k if isinstance(k, str) else '#' + '/'.join(str(v) for v in k)

    # ---------------------------------------------------------------- what is written
    def static(self, R, pcb, bus_pads, plane_nets):
        """the part as prepare left it: its lines, its points free to a track on each layer, its via places, its balls
        by kind -- a bus ball, a supply ball (a net that ties, its via kept), another signal's, none"""
        a = self.aid[R.ref] = len(self.aid)
        lay = list(dict.fromkeys([*R.layers, *(pcb.board_info.copper_layers or ())]))
        self.lay[a] = {L: i for i, L in enumerate(lay)}
        other_pads = {(p.component_ref, p.pad_number) for _n, pds in R.others.values() for p in pds}
        balls = []
        for p in R.pads:
            b = R.ball.get(p.pad_number)
            if b is None:
                continue
            kind = ('bus' if (R.ref, p.pad_number) in bus_pads else
                    ('plane' if R.sup[b] in plane_nets else 'supply') if b in R.sup else
                    'other' if (p.component_ref, p.pad_number) in other_pads else 'none')
            balls.append([p.pad_number, b[0], b[1], p.net_id, kind])
        self.ev.append(['A', a, {
            'ref': R.ref, 'X': [float(R.xy((i, 0))[0]) for i in range(R.ni)],
            'Y': [float(R.xy((0, j))[1]) for j in range(R.nj)], 'ptx': float(R.ptx), 'pty': float(R.pty),
            'pad_layer': R.pad_layer, 'layers': lay, 'free': {L: sorted(map(list, R.free.get(L, ()))) for L in lay},
            'site_ok': sorted(map(list, R.site_ok)), 'balls': balls}])

    def pieces(self, slf, k, w):
        """way w of party k as copper: [part, leg, [layer, i, j, ..] its points in turn, its via] on every part it has
        some on -- a lane's (a pair's: each leg's) from its ball out at both ends, and under a part in front"""
        out = []

        def add(s, leg, pts, v):
            a = self.aid.get(s.name)
            if a is not None and (len(pts) or v is not None):
                lay = self.lay[a]
                P = [q for r, c in pts for q in (lay.get(s.rows[r], -1), *divmod(int(c), s.nj))]
                out.append([a, leg, P, None if v is None else list(divmod(int(v), s.nj))])
        if k in slf.lanes:
            L_ = slf.lanes[k]
            legs = [(L_, w[2])] + ([(L_.leg, w[5]['leg'][0])] if L_.legs == 2 else [])
            for one, ends in legs:
                for (s, _st, _m), (pts, v) in zip(one.ends, ends):
                    add(s, one.key, pts, v)
            if w[5]['thru'] is not None:
                add(w[5]['thru'][0].side, k, w[5]['thru'][1], None)
            return out
        for s, (tr, v, *_c) in slf.cu[k][0]:
            add(s, self.name(k), tr, v)
        return out

    def put(self, slf, k, w):
        """a party takes way w: its copper written with the first event that names it"""
        got = self.rid.get(id(w))
        if got is not None and got[1] is w:
            self.ev.append(['P', self.name(k), got[0]])
            return
        n = len(self.keep)
        self.keep.append(w)
        self.rid[id(w)] = (n, w)
        self.ev.append(['P', self.name(k), n, self.pieces(slf, k, w)])

    def count(self, left=None):
        """how the search stands"""
        slf = self.search
        if slf is None:
            return
        ws = [slf.way[k] for k in slf.lanes if slf.way.get(k) is not None]
        vias = sum(w[1][0] != w[1][1] for w in ws) + sum(
            q[e][1] is not None for w in ws for q in (w[2], *w[5].get('leg', ())[:1]) for e in (0, 1))
        self.ev.append(['N', sum(slf.way.get(k) is None for k in slf.order) if left is None else left, vias,
                        len(slf.crossed())])

    # ---------------------------------------------------------------- the hooks
    def install(self):
        import bus_events
        import lattice_ends as FL
        import one_search as OS
        tr, S = self, OS.Search
        prepare0, pair0, group0, progress0 = FL.prepare, FL.solve_pair, FL.solve_group, bus_events.search_progress
        set0, off0, seen0, total0 = S.set_, S.off, S.seen, S.total

        def prepare(R, pcb, layers, rules, bus_pads, plane_nets, sign):
            out = prepare0(R, pcb, layers, rules, bus_pads, plane_nets, sign)
            tr.static(R, pcb, set(bus_pads), set(plane_nets))
            return out

        def lanes_of(cap):
            return sorted(l_ for l_ in cap['st']['src_pad'] if l_ in cap['st']['dst_pad'])

        def begin(start, laid, buses):
            tr.aid, tr.lay, tr.search = {}, {}, None
            tr.ev.append(['B', start, laid is not None, buses])

        def solve_pair(cap, *a_, **k_):
            if k_.get('group') is not None:
                return pair0(cap, *a_, **k_)
            begin(k_.get('start', 0), k_.get('laid'), {'': lanes_of(cap)})
            out = pair0(cap, *a_, **k_)
            tr.ev.append(['Z', [float(v) for v in out[1]]])
            return out

        def solve_group(caps, *a_, **k_):
            # (a line's second lane, from chip to chip, by its bus too: lattice_ends.lane_names)
            name = FL.lane_names(caps)
            begin(k_.get('start', 0), k_.get('laid'), {b: [name[b, l_] for l_ in lanes_of(cap)] for b, cap in caps.items()})
            out = group0(caps, *a_, **k_)
            tr.ev.append(['Z', [float(v) for v in out[1]]])
            return out

        def search_progress(*a_, **k_):
            feed = progress0(*a_, **k_)

            def tell(doing=None, left=None, of=None):
                if doing is not None:
                    tr.count(left if doing == 'looking for places' else None)
                return feed(doing, left, of)
            return tell

        def set_(slf, k, w, cu=None):
            tr.search = slf
            out = set0(slf, k, w, cu)
            tr.put(slf, k, w)
            return out

        def off(slf, k):
            stood = slf.way.get(k) is not None
            out = off0(slf, k)
            if stood:
                tr.ev.append(['R', tr.name(k)])
            return out

        def seen(slf, k, w, put, n):
            tr.placings += 1
            tr.ev.append(['D', tr.name(k), [tr.name(o) for o in put]])
            if n % 10 == 0:
                tr.count()
            return seen0(slf, k, w, put, n)

        def total(slf):
            out = total0(slf)
            tr.ev.append(['V', float(out)])
            return out

        def staged(nm, fn):
            def run(slf, *a_, **k_):
                tr.ev.append(['C', nm])
                out = fn(slf, *a_, **k_)
                tr.count()
                tr.ev.append(['c', nm])
                return out
            return run
        FL.prepare, FL.solve_pair, FL.solve_group, bus_events.search_progress = prepare, solve_pair, solve_group, search_progress
        S.set_, S.off, S.seen, S.total = set_, off, seen, total
        for nm in self.STAGES:
            setattr(S, nm, staged(nm, getattr(S, nm)))

    def write(self):
        with open(self.path, 'w') as f:
            for e in self.ev:
                f.write(json.dumps(e, separators=(',', ':')) + '\n')


class _Tee(io.TextIOBase):
    """the search's console: every line it prints kept as an event of the trace, in its place -- and written on to
    where it went (a start's own log, or the re-run's group.log)"""

    def __init__(self, tr, to):
        self.tr, self.to, self.buf = tr, to, ''

    def write(self, s):
        self.to.write(s)
        self.buf += s
        while '\n' in self.buf:
            ln, self.buf = self.buf.split('\n', 1)
            self.tr.ev.append(['L', ln])
        return len(s)

    def flush(self):
        self.to.flush()


def _lattice_env(run):
    """the environment the group's step ran its ends under (its run.json), with nothing of a re-run's appended to the
    step's own record of its run (no BUS_EVENTS) and every library on one thread"""
    env = dict(os.environ, **{k: v for k, v in (run.get('settings') or {}).items()
                              if k not in ('BUS_EVENTS', 'BUS_EVENTS_BUS')})
    for k in ('BUS_EVENTS', 'BUS_EVENTS_BUS'):
        env.pop(k, None)
    env.update(OMP_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    return env


def _no_events():
    """nothing this process does goes into a step's events file: the settings a capture kept, which the group's ends are
    given again, name the run's own"""
    import bus_events
    bus_events.ENV = 'NO_' + bus_events.ENV


def _trace_lattice_measure(tfile, lg, args):
    """a process of the search's starts (lattice_group.py --measure, as _measure_starts spawns it), run under the
    trace: the script itself, as __main__, its console on to the log its parent gave it"""
    sys.path.insert(0, HERE)
    import runpy
    _no_events()
    tr = _SearchTrace(tfile)
    tr.install()
    sys.argv = [lg] + list(args)
    out0 = sys.stdout
    sys.stdout = _Tee(tr, out0)
    try:
        runpy.run_path(lg, run_name='__main__')
    finally:
        sys.stdout = out0
        tr.write()


def _copper_of(path):
    """a board's copper as a comparison reads it: its tracks and its vias, each by its place, layer, size and net
    name -- whatever the uuids; and {uuid: the piece so}"""
    with contextlib.redirect_stdout(io.StringIO()):
        sys.path.insert(0, PYR)
        from kicad_parser import parse_kicad_pcb
        b = parse_kicad_pcb(path)
    nm = {i: n.name for i, n in b.nets.items()}
    r6 = lambda v: round(float(v), 5)                                   # noqa: E731
    segs = [(s.uuid, tuple(sorted([(r6(s.start_x), r6(s.start_y)), (r6(s.end_x), r6(s.end_y))]))
             + (s.layer, r6(s.width), nm.get(s.net_id))) for s in b.segments]
    vias = [(v.uuid, (r6(v.x), r6(v.y), r6(v.size), r6(v.drill), nm.get(v.net_id))) for v in b.vias]
    return (*(collections.Counter(q for _u, q in its) for its in (segs, vias)), dict(segs + vias))


def _trace_lattice(gdir, out):
    """THE GROUP'S ENDS (group_ends.py, lattice_group.solve) run again from the group's recorded inputs -- the captures,
    the board and the flags of its run.json -- into a directory of its own, through group_ends.py as the step ran it,
    but each of its starts by a process of its own (_measure_starts), run watched (_SearchTrace: OUT.start<i>.jsonl).
    Then what the re-run wrote compared with what the run wrote: group.json (every bus's plan), the shared field's
    copper (by place, layer, size and net), and each start's worth (starts/<i>.json): `identical` when all are"""
    sys.path.insert(0, HERE)
    import runpy
    import shutil
    import tempfile
    _no_events()
    run = json.load(open(os.path.join(gdir, 'run.json')))
    GE = os.path.join(HERE, 'group_ends.py')
    work = tempfile.mkdtemp(prefix='whole_movie_lattice.')
    rout = os.path.join(work, 'out')
    args = list(run['argv'][1:])
    args[1] = rout                                            # (the captures and the flags as run; the output here)
    sys.argv = [GE] + args
    t_start = time.time()
    # (the starts' processes, each run under the trace: lattice_group.py --measure ... as spawned, the film's own
    # entry in front of it. The step's are copies of the process that reads the board, where it may make any; they end alike)
    import lattice_group
    lattice_group.may_fork = lambda one_thread: False
    popen0 = subprocess.Popen
    traced = []

    def popen(argv, *a_, **k_):
        if isinstance(argv, list) and '--measure' in argv and str(argv[argv.index('--measure') - 1]).endswith('lattice_group.py'):
            i_ = argv.index('--measure')
            res = argv[i_ + 3]
            tf = out + f'.start{os.path.basename(res)[:-len(".json")]}.jsonl'
            traced.append(tf)
            argv = list(argv[:i_ - 1]) + [os.path.abspath(__file__), '--_trace', 'lattice_measure', tf] + list(argv[i_ - 1:])
        return popen0(argv, *a_, **k_)
    subprocess.Popen = popen
    G_ = runpy.run_path(GE, run_name='group_ends_film')['main'].__globals__
    logp = os.path.join(work, 'group.log')
    lf = open(logp, 'w')
    try:
        with contextlib.redirect_stdout(lf):
            G_['main']()
    except SystemExit:
        pass
    finally:
        subprocess.Popen = popen0
        lf.close()
    secs = time.time() - t_start
    # (what the re-run wrote, against what the run wrote)
    same = {}
    fa, fb = os.path.join(gdir, 'shared_field.kicad_pcb'), os.path.join(rout, 'shared_field.kicad_pcb')
    ca, cb = _copper_of(fa), (_copper_of(fb) if os.path.isfile(fb) else (None, None, {}))

    def record(d_, at):
        """the group's record as the re-run may differ from the run in nothing: the pieces of copper it names by their uuids, new in every run, by their places `at`"""
        g = json.load(open(os.path.join(d_, 'group.json')))
        return dict(g, whose={n: sorted(((at.get(u), of) for u, of in its.items()), key=str) for n, its in (g.get('whose') or {}).items()})
    same['group.json'] = os.path.isfile(os.path.join(rout, 'group.json')) and record(gdir, ca[2]) == record(rout, cb[2])
    same['field tracks'] = ca[0] == cb[0]
    same['field vias'] = ca[1] == cb[1]
    sa, sb = {}, {}
    for d_, to in ((os.path.join(gdir, 'starts'), sa), (os.path.join(rout, 'starts'), sb)):
        if os.path.isdir(d_):
            for f in sorted(os.listdir(d_)):
                if re.match(r'\d+\.json$', f):
                    to.update(json.load(open(os.path.join(d_, f))))
    # (a start's worth: what must not be, its vias' worth, its crossings, its finer measure -- the last rounded as the
    # search's own est rounds it)
    same['starts'] = {k: v[:4] for k, v in sa.items()} == {k: v[:4] for k, v in sb.items()}
    rec = {'identical': all(same.values()), 'same': same, 'secs': round(secs, 1), 'starts': sb, 'starts_run': sa,
           'start_files': [os.path.basename(f) for f in traced],
           'field_counts': [sum(ca[0].values()), sum(ca[1].values()), sum((cb[0] or {}).values()), sum((cb[1] or {}).values())],
           'log': open(logp).read().splitlines()}
    with open(out, 'w') as fh_w_:
        json.dump(rec, fh_w_)
    shutil.rmtree(work, ignore_errors=True)
    print(f'whole_movie: the group\'s ends run again through group_ends.py in {secs:.0f} s, '
          f'{len(traced)} process(es) of starts traced; ' + ', '.join(f'{k} {"identical" if v else "NOT identical"}'
                                                                      for k, v in same.items()))


# =============================================================================== the run's files
def _read(path):
    return open(path).read() if os.path.isfile(path) else ''


def _parse(path):
    sys.path.insert(0, PYR)
    with contextlib.redirect_stdout(io.StringIO()):
        from kicad_parser import parse_kicad_pcb
        return parse_kicad_pcb(path)


def loop_rounds(round_dir, name='loop'):
    """the loop's rounds as whole_route.py ran them, replayed from its log (NAME.log, its files in NAME/: the round's
    loop, or the loop run again on repaired ends, loop_ends): each round's solve and the side flips its geometry was
    given (GEO_FLIPS_FROM), and the round whose plan passed"""
    loop = os.path.join(round_dir, name)
    rounds, flips, cur, passed = {}, [], None, None
    for line in _read(os.path.join(round_dir, f'{name}.log')).splitlines():
        m = re.match(r'=== round (\d+): geometry of (\S+)', line)
        if m:
            cur = int(m.group(1))
            s = m.group(2)
            rounds[cur] = {'i': cur, 'solve': os.path.join(round_dir, s) if s == 'solve.json' else os.path.join(loop, s),
                           'flips': list(flips), 'lines': [line]}
            continue
        if cur is not None:
            rounds[cur]['lines'].append(line)
        m = re.match(r'=== round (\d+): (\d+) new side flip', line)
        if m:
            flips = [os.path.join(loop, f'p{m.group(1)}.json')]
        if re.match(r'\s+pairs held: \d+ new side flip', line) and cur is not None:
            qk = os.path.join(loop, f'qk{cur}.json')
            flips.append(qk if os.path.isfile(qk) else os.path.join(loop, f'q{cur}.json'))
        # (it passes its audit; or, short there, it was laid as it stands with no net open and no violation)
        if line.startswith('=== the plan passes') or re.match(r'=== round \d+: .*-- the plan passes: ', line):
            passed = cur
    return rounds, passed


def passed_by_lay(rounds, passed):
    """whether the round that passed was short at its audit and passed by its lay (whole_route's try_lay)"""
    return any(re.match(r'=== round \d+: the snapped plan laid with no net open and no violation', ln)
               for ln in (rounds.get(passed) or {}).get('lines', ()))


def standing_lays(round_dir):
    """[(folder, tag)] of the lays the copper of the round `round_dir` that stands is made of, each its board seq{tag}.kicad_pcb and its logs so tagged: the round's own -- and, where a
    lane that lay left open was planned again by itself on its board (whole_route's mini re-route) and that lay is the one the run handed on (best.kicad_pcb), that one after it"""
    lay = lambda d, *tags: next(([(d, t_)] for t_ in tags if os.path.isfile(os.path.join(d, f'seq{t_}.kicad_pcb'))), [])      # noqa: E731
    best = os.path.join(os.path.dirname(round_dir), 'best.kicad_pcb')
    for m in ('mini', 'mini_b') if os.path.isfile(best) else ():
        its = lay(os.path.join(round_dir, m), 'mini')
        if its and filecmp.cmp(best, os.path.join(its[0][0], 'seqmini.kicad_pcb'), shallow=False):
            return lay(round_dir, '', '_pass', '_held') + its
    return lay(round_dir, '')


class Story:
    """everything the film shows, read from the run and the traces"""


def load_story(a):
    S = Story()
    rdir = os.path.abspath(a.rundir)
    rs = sorted(int(m.group(1)) for d in os.listdir(rdir) for m in [re.match(r'r(\d+)$', d)] if m)
    lays = {r: standing_lays(os.path.join(rdir, f'r{r}')) for r in rs}
    routed = [r for r in rs if lays[r]]
    if not routed:
        raise SystemExit(f'whole_movie: no round of {rdir} routed (rN/seq.kicad_pcb) -- the film is of a run that routed')
    S.rn = routed[-1]
    S.nrounds = len(rs)
    rd = os.path.join(rdir, f'r{S.rn}')
    S.rd, S.loop = rd, os.path.join(rd, 'loop')
    S.dest, S.base_path = os.environ.get('DEST'), os.environ.get('BASE')
    step, rec = bus_step(rdir), chain_record(rdir)
    S.buses = group_buses(step) if step else {}
    if step:
        # (a bus step's run: its own destination, and the board it handed the round -- the bus's ends on it as an
        # earlier step laid them -- unless BASE names the board from before they were laid)
        S.dest = step.get('dest') or S.dest
        S.base_path = os.environ.get('BASE') or os.path.join(step['work'], 'frame.kicad_pcb')
    elif rec:
        # (a chain run by another harness, replay_round.py's: the destination and the bench its chain was asked)
        S.dest = rec.get('dest') or S.dest
        S.base_path = os.environ.get('BASE') or rec.get('base') or S.base_path
    # (the run's name on the title card: a bus step's work directory, else the run's own -- its parent's where it is
    # a harness's OUT/run)
    S.tag = os.path.basename(step['work'] if step else os.path.dirname(rdir) if os.path.basename(rdir) == 'run' else rdir)
    if not S.base_path or not S.dest:
        raise SystemExit(f'whole_movie: {rdir} says neither its bench nor its destination -- BASE= and DEST= name them')
    # (the bus by its step's name: two of a group may end at one part, the source's own and one that goes on to it from another)
    S.name = ((rec or {}).get('settings') or {}).get('BUS_NAME') or S.dest
    S.say = functools.partial(say_bus, S.buses)
    if not os.path.isabs(S.base_path):
        S.base_path = os.path.join(HERE, S.base_path)
    rounds, passed = loop_rounds(rd)
    # (a loop stopped at CROWDED ENDS: the fanout's bench repaired where they stand and the loop run again on it,
    # loop_ends -- whole_route's repair_ends. Its round is the one that passed, and what the repair moved is told)
    S.loop_name, S.ends_again = 'loop', None
    if passed is None and os.path.isfile(os.path.join(rd, 'loop_ends.log')):
        r2_, p2_ = loop_rounds(rd, 'loop_ends')
        if p2_ is not None:
            stop_ = next((ln for r_ in rounds.values() for ln in r_['lines'] if re.match(r'=== round \d+: ENDS CROWDED', ln)),
                         None)
            moved_ = [ln.strip() for f in sorted(os.listdir(rd)) if re.match(r'ends\d+\.log$', f)
                      for ln in _read(os.path.join(rd, f)).splitlines()
                      if re.match(r'(ends_nudge|ends_reescape|ends_passive): .*(moved|escaped)', ln)]
            static_ = [ln.strip() for r_ in rounds.values() for ln in r_['lines'] if re.match(r'\s+STATIC ', ln)]
            S.ends_again = {'stop': stop_, 'moved': moved_, 'static': static_, 'rounds': rounds}
            rounds, passed = r2_, p2_
            S.loop_name, S.loop = 'loop_ends', os.path.join(rd, 'loop_ends')
    if passed is None:
        raise SystemExit(f'whole_movie: no plan of this bus passed ({rd}/loop.log): its copper was laid from the plan its loop held, '
                         'short in places, and the film shows only a plan that passed')
    S.rounds, S.lr, S.by_lay = rounds, passed, passed_by_lay(rounds, passed)
    R = rounds[passed]
    # (the routing layers, F.Cu and B.Cu first: the step's ROUTE_LAYERS -- on more than two the solve names each run's
    # layer -- else the two)
    S.layers = [L_.strip() for L_ in (((step or {}).get('settings') or {}).get('ROUTE_LAYERS') or 'F.Cu,B.Cu').split(',')
                if L_.strip()]
    for L_ in sorted({L_ for v in (json.load(open(R['solve'])).get('layers') or {}).values() for L_ in v}):
        if L_ not in S.layers:
            S.layers.append(L_)
    # (a NEGOTIATED bus's round, route_bus JOINT_DIR: its first plan is the coupled solve's, written over the one it
    # solved alone -- the trace re-runs the bus's own solve, and the coupled plan is read from its file)
    sj_ = json.load(open(os.path.join(rd, 'solve.json')))
    S.coupled = sj_ if sj_.get('joint') and solo_ref(rd) != os.path.join(rd, 'solve.json') else None
    S.joint_lines = []
    if S.coupled:
        # (...and what the coupled solve said of its round: its couplings, the buses' own plans side by side, its search)
        jd_ = ((step or {}).get('settings') or {}).get('JOINT_DIR') or ''
        S.joint_lines = [ln.strip() for ln in _read(os.path.join(jd_, f'r{S.coupled["joint"].get("round", 1)}',
                                                                  'joint.log')).splitlines()
                         if re.match(r'\s*(couplings|the buses\' own plans side by side|coupled search):', ln)]
    # ---- the traces (observed re-runs), cached beside the run
    mv = os.path.join(rd, 'movie')
    os.makedirs(mv, exist_ok=True)
    # (the round's first solve on the fanout's own bench; the passing round's geometry on the bench it stood on)
    env, genv = _chain_env(rd, S.dest), _chain_env(rd, S.dest, round_bench(rd, passed, S.loop_name))
    genv.update(_round_pins(rd, S.loop_name, passed, genv))
    if genv.get('JOINT_FOREIGN') and not genv.get('JOINT_PINS'):
        # (the other buses' lanes are read as they stand NOW: a bus that published after the passing round's geometry
        # ran gives the re-run other copper than the chain's stage had, and it may not reproduce the chain's file)
        ld_ = os.path.join(genv['JOINT_DIR'], 'lanes')
        late = [f[:-len('.json')] for f in sorted(os.listdir(ld_)) if os.path.isdir(ld_) and f.endswith('.json')
                and not f.startswith('.') and f != f'{genv["JOINT_BUS"]}.json'
                and os.path.getmtime(os.path.join(ld_, f)) > os.path.getmtime(R['solve'])] if os.path.isdir(ld_) else []
        if late:
            print(f'whole_movie: NOTE -- {", ".join(late)} published lanes after round {passed}\'s solve was written: the '
                  f're-run of its geometry reads them as they stand now')
    tag_ = '' if S.loop_name == 'loop' else '_ends'          # (the loop run again on repaired ends: traces of its own)
    ts, tg = os.path.join(mv, 'trace_solve.json'), os.path.join(mv, f'trace_geo{tag_}{passed}.json')
    te = os.path.join(mv, f'trace_embed{tag_}{passed}.json')
    if not a.force:
        # (a kept trace whose re-run did not reproduce the chain is not the round's: run again, not refused for good --
        # a solve stopped early, by its bound met, can find one plan more or fewer from one run to the next)
        for t_ in (ts, tg, te):
            if os.path.isfile(t_) and not json.load(open(t_)).get('identical'):
                os.remove(t_)
    if not os.path.isfile(ts):
        subprocess.run([sys.executable, os.path.abspath(__file__), '--_trace', 'solve', rd, ts], env=env, check=True)
    if os.path.isfile(tg) and 'relax' not in json.load(open(tg)):
        os.remove(tg)                                      # (a trace from before the film drew the taut strings)
    if not os.path.isfile(tg):
        subprocess.run([sys.executable, os.path.abspath(__file__), '--_trace', 'geo', rd, R['solve'], ','.join(R['flips']),
                        os.path.join(S.loop, f'g{passed}.json'), tg], env=genv, check=True)
    S.T = json.load(open(ts))
    S.Gt = json.load(open(tg))
    # the round's 2-D geometry, where its loop ran one (eN.json beside gN.json: the frame geometry is then only its
    # start, and the round's geometry is this one's)
    S.Et = None
    eref = os.path.join(S.loop, f'e{passed}.json')
    if os.path.isfile(eref):
        if os.path.isfile(te) and 'barrel' not in (json.load(open(te)).get('start') or {}):
            os.remove(te)                                  # (a trace from before the film drew a pair's barrels)
        if not os.path.isfile(te):
            subprocess.run([sys.executable, os.path.abspath(__file__), '--_trace', 'embed', rd, R['solve'],
                            os.path.join(S.loop, f'g{passed}.json'), eref, te], env=genv, check=True)
        S.Et = json.load(open(te))
    same = {'solve': S.T['identical'], 'geometry': S.Gt['identical']}
    if S.Et:
        same['2-D geometry'] = S.Et['identical']
    S.identical = all(same.values())
    if a.check:
        print(f'whole_movie: round {passed} of {rd} run again -- ' + ', '.join(
            f'{k} {"identical to the chain" if v else "NOT what the chain wrote"}' for k, v in same.items())
            + ('' if not S.Et or S.Et['seen'] else '; a round of the 2-D geometry counted cell changes the hook did not all see'))
        # (...and the search of a bus step's group's ends, run again from its recorded inputs)
        G_ = load_group(rdir, step, rec)
        lt_ = lattice_search(G_, mv) if G_ is not None else None
        if lt_ is not None:
            print('whole_movie: the group\'s ends run again through group_ends.py -- '
                  + ', '.join(f'{k} {"identical" if v else "NOT what the run wrote"}' for k, v in lt_['same'].items()))
        raise SystemExit(0 if S.identical and (lt_ is None or lt_['identical']) else 1)
    if not S.identical and not a.force:
        raise SystemExit('whole_movie: a re-run did not reproduce the chain ('
                         + ', '.join(f'{k} {v}' for k, v in same.items())
                         + ') -- the film would show another run; --force films it anyway')
    if S.Et and not S.Et['seen']:
        print('whole_movie: NOTE -- a round of the 2-D geometry counted cell changes the film\'s hook did not all see; '
              'the counts drawn are the stage\'s own')
    # ---- the stages' outputs (the passing round)
    i = passed
    L = S.loop
    ld = lambda f: json.load(open(os.path.join(L, f))) if os.path.isfile(os.path.join(L, f)) else None
    S.geo, S.pol, S.snapd = ld(f'g{i}.json'), ld(f'p{i}.json'), ld('plan.json')
    S.emb = ld(f'e{i}.json') if S.Et else None
    S.qfile = f'q{i}.json'
    if os.path.isfile(os.path.join(L, f'qk{i}.json')):
        g = subprocess.run([sys.executable, os.path.join(HERE, 'whole_gate.py'), os.path.join(L, f'qk{i}.json'),
                            os.path.join(L, f'qk{i}.audit')], cwd=HERE, env=genv, capture_output=True)
        if g.returncode == 0:
            S.qfile = f'qk{i}.json'
    S.pairsd = ld(f'pairs{i}k.json' if S.qfile.startswith('qk') else f'pairs{i}.json')
    S.held = ld(S.qfile)
    S.solve_round = json.load(open(R['solve']))            # the solve the passing round's geometry was laid on
    S.failed = [rounds[r] for r in sorted(rounds) if r < passed]
    # ---- the logs' numbers
    fo = _read(os.path.join(rd, 'fo.log'))
    llog_ = _read(os.path.join(rd, f'{S.loop_name}.log'))
    S.gate = {k: v for k, v in re.findall(r'^\s+(smooth|pairs held|snapped): (.*)$', llog_, re.M)
              if v.startswith('audit')}          # (not its lint, nor the line of a plan laid as it stood)
    S.lint = re.findall(r'^\s+snapped: (LINT.*)$', llog_, re.M)
    # (the lay that stands: its lanes in the order they were laid, `again` the ones planned again by themselves on the board of the others)
    log = lambda what, lay: _read(os.path.join(lay[0], f'{what}{lay[1]}.log'))               # noqa: E731
    rl = ''.join(log('route_seq', q) for q in lays[S.rn])
    in_band = lambda text: [ln for ln in text.splitlines() if re.match(r'^\S+\s+(pair|page)\s+IN BAND', ln)]      # noqa: E731
    S.route_lines = in_band(rl)
    S.route_order = [ln.split()[0] for ln in S.route_lines]
    S.again = [ln.split()[0] for q in lays[S.rn][1:] for ln in in_band(log('route_seq', q))]
    S.route_summary = next((ln for ln in rl.splitlines() if ln.startswith('SUMMARY')), '')
    S.walled = [ln.strip() for ln in rl.splitlines() if 'WALLED IN' in ln]     # (the lay's wall guard, route_lanes)
    S.connected = 'ALL NETS FULLY CONNECTED' in log('conn', lays[S.rn][-1])
    S.drc_clean = 'NO DRC VIOLATIONS' in log('drc', lays[S.rn][-1])
    # ---- the lanes and their nets
    Gt = S.Gt
    S.M = list(Gt['M'])
    S.pairs = Gt['pairs']
    S.legs = {n: (S.pairs[n] if n in S.pairs else [n]) for n in S.M}
    S.nets = sorted({leg for n in S.M for leg in S.legs[n]})
    S.lane_of = {leg: n for n in S.M for leg in S.legs[n]}
    S.src, S.dst = Gt['src'], Gt['dst']
    S.called = S.name if goes_on(S.buses, S.name) else f'{S.src} to {bus_name(S.dest)}'
    # ---- the boards
    S.base = _parse(S.base_path)
    S.fo = _parse(os.path.join(rd, 'fo.kicad_pcb'))
    S.seq = _parse(os.path.join(lays[S.rn][-1][0], f'seq{lays[S.rn][-1][1]}.kicad_pcb'))
    S.human = None
    hp = a.human
    if hp and os.path.isfile(hp):
        h = _parse(hp)
        same = all(r in h.footprints and abs(h.footprints[r].x - S.fo.footprints[r].x) < 1e-3 and
                   abs(h.footprints[r].y - S.fo.footprints[r].y) < 1e-3 for r in (S.src, S.dst))
        S.human = h if same else None
        if not same:
            print(f'whole_movie: {hp} does not place {S.src} and {S.dst} where the bench does -- no human comparison')
    S.G = load_group(rdir, step, rec)
    if S.G is not None:
        # (of a net another bus of the group lays too, what is that bus's lane's is no copper of this one's lanes: a stranger, as every stage of the run read it)
        import group_ends
        import joint_lanes
        two = group_ends.whose(S.G.dir, S.name)
        for b_ in (S.base, S.fo, S.seq):
            joint_lanes.apart(b_, two, {n.name.split('/')[-1]: i for i, n in b_.nets.items() if n.name})
    # (clean as the run counted it: its lay's own grade, of its lanes' violations -- the checker's log also lists what
    # the lanes' nets touch on the board as it came)
    laid_ = [e for e in (S.G.ev if S.G else ()) if e['stage'] == 'lay' and e['kind'] == 'end' and e.get('drc') is not None
             and e.get('bus') == f'{step.get("src")}:{step.get("dest")}']
    if laid_:
        S.drc_clean = not laid_[-1]['drc']
    S.Lt = lattice_search(S.G, mv) if S.G is not None else None
    if S.Lt is not None and not S.Lt['identical'] and not a.force:
        raise SystemExit('whole_movie: the group\'s ends run again did not reproduce the run ('
                         + ', '.join(f'{k} {v}' for k, v in S.Lt['same'].items())
                         + ') -- the film would show another search; --force films it anyway')
    S.N = load_negotiation(S, step)
    S.last = load_last(S) if S.G is not None else None
    return S


def load_group(rdir, step, rec):
    """THE GROUP'S ENDS (lattice_group.solve) as the bus step recorded them, or None (a run that is no bus step's: the
    film then starts at the bus's own ends): their log (group.log: each start's worth, the start chosen, each round the
    field was laid, the pads the field walled in, the supply balls served, the field drawn), each start's worth as its
    own process wrote it (starts/<i>.json), the result (group.json: every bus's plan), the boards the field was laid on
    and laid (prepared.kicad_pcb, shared_field.kicad_pcb) and the step's events. The search's states are not recorded:
    they come from the search run again, watched (lattice_search). Every point turned into the bench's frame
    (BUS_TURN, the quarter turn route_bus gave the bus: G.tb)"""
    gdir = ((step or {}).get('settings') or {}).get('GROUP_ENDS')
    if not gdir or not os.path.isfile(os.path.join(gdir, 'group.json')):
        return None
    G = Story()
    G.dir = gdir
    G.work = os.path.dirname(gdir)
    G.out = os.path.dirname(G.work)
    sys.path.insert(0, HERE)
    import flow_frame as ff
    import group_ends
    t_ = (((rec or {}).get('settings') or {}).get('BUS_TURN') or '0,0,0').split(',')
    q_, cx_, cy_ = int(float(t_[0])), float(t_[1]), float(t_[2])

    def tb(p):
        dx_, dy_ = ff._q(float(p[0]) - cx_, float(p[1]) - cy_, q_)
        return (cx_ + dx_, cy_ + dy_)
    G.tb = tb
    G.log = _read(os.path.join(G.work, 'group.log'))
    G.ev = []
    ep = os.path.join(G.out, 'events.jsonl')
    if os.path.isfile(ep):
        for ln in open(ep):
            try:
                G.ev.append(json.loads(ln))
            except ValueError:
                pass
    G.buses = group_buses(step)
    G.src = next(iter(G.buses.values()))[0]
    # (each bus's nets -- and those more than one of them lay, each a lane of its own: lines that go on from chip to chip --, and how many lanes there are past one a net)
    its = json.load(open(os.path.join(gdir, 'group.json'))).get('buses') or {}
    G.nets = {b: set(((its.get(group_ends.bus_key(b)) or {}).get('plan') or {}).get('nets') or ()) for b in G.buses}
    lay = collections.Counter(n for ns in G.nets.values() for n in ns)
    G.on, G.more = {n for n, k in lay.items() if k > 1}, sum(k - 1 for k in lay.values())
    G.ev = [e for e in G.ev if e.get('group') in (None, G.src)]
    ev1 = lambda st_, kd_: next((e for e in G.ev if e['stage'] == st_ and e['kind'] == kd_), None)    # noqa: E731
    G.plan = [b for b in (ev1('step', 'plan') or {}).get('buses') or [] if (b['src'], b['dest']) in G.buses.values()]
    for b in G.plan:
        e = next((e for e in G.ev if e['stage'] == 'bus' and e['kind'] == 'start'
                  and e.get('bus') == f'{b["src"]}:{b["dest"]}' and e.get('bus_nets')), None)
        b['routed'] = e['bus_nets'] if e else b['nets']
    G.step_start = ev1('step', 'start') or {}
    G.group_end = ev1('group', 'end')
    # (every start's worth as its own process wrote it)
    G.starts = {}
    sd_ = os.path.join(gdir, 'starts')
    if os.path.isdir(sd_):
        for f in sorted(os.listdir(sd_)):
            m = re.match(r'(\d+)\.json$', f)
            if m:
                for k, v in json.load(open(os.path.join(sd_, f))).items():
                    G.starts[int(k)] = v
    # (the log's own lines: each start, the one chosen, the rounds of the field, what was drawn and read back)
    lines = G.log.splitlines()
    G.start_names = {}
    for ln in lines:
        m = re.match(r'\s+START (\d+) \((.*?)\): ', ln)
        if m:
            G.start_names.setdefault(int(m.group(1)), m.group(2))
    m = next((m for ln in lines for m in [re.match(r'\s+the best of (\d+) starts, searched (\d+) at once: (\d+) \(.*?\)\s+\[([\d.]+) s\]', ln)] if m), None)
    G.n_starts, G.at_once, G.chosen, G.starts_secs = ((int(m.group(1)), int(m.group(2)), int(m.group(3)), float(m.group(4)))
                                                     if m else (len(G.starts), 1, None, None))
    # (the pads a field laid walled in)
    G.walled = []
    for ln in lines:
        s_ = ln.strip()
        if s_.startswith('the field walls in ') and ' -- ' in s_:
            for part in s_.split(' -- ', 1)[1].split('; '):
                m = re.match(r'(\S+)\.(\S+) \((.*?)\): (.*?)(?:\s+\[[\d.]+ s\])?$', part)
                if m:
                    sites = [(float(a), float(b)) for a, b in re.findall(r'\((-?[\d.]+), (-?[\d.]+)\)', m.group(4))]
                    G.walled.append({'ref': m.group(1), 'pad': m.group(2), 'net': m.group(3), 'what': m.group(4),
                                     'sites': sites})
    G.bus_lines = {}
    for ln in lines:
        m = re.match(r'\s+(\S+): (\d+) of (\d+) nets with both ends; teeth by layer (\{.*?\}), berths (\{.*?\}), ends on two layers (\d+)', ln)
        if m:
            import ast
            G.bus_lines[m.group(1)] = {'with': int(m.group(2)), 'of': int(m.group(3)), 'teeth': ast.literal_eval(m.group(4)),
                                       'berths': ast.literal_eval(m.group(5)), 'two': int(m.group(6))}
    m = [m for ln in lines for m in [re.search(r'drawn: (\d+) tracks, (\d+) vias', ln)] if m]
    G.drawn = (int(m[-1].group(1)), int(m[-1].group(2))) if m else None
    m = [m for ln in lines for m in [re.search(r'EVERY OTHER BALL READ BACK OFF THE DRAWN COPPER: (\d+) of (\d+) joined', ln)] if m]
    G.read_back = (int(m[-1].group(1)), int(m[-1].group(2))) if m else None
    G.prep = _parse(os.path.join(gdir, 'prepared.kicad_pcb')) if os.path.isfile(os.path.join(gdir, 'prepared.kicad_pcb')) else None
    fp_ = os.path.join(gdir, 'shared_field.kicad_pcb')
    G.field = _parse(fp_) if os.path.isfile(fp_) else None
    sp_ = os.path.join(G.out, 'summary.json')
    G.summary = json.load(open(sp_)) if os.path.isfile(sp_) else {}
    return G


def lattice_search(G, mv, force=False):
    """the group's ends run again from its recorded inputs, watched (_trace_lattice), under the settings it
    ran under: kept in the bus's movie directory beside its own traces (trace_ends.json, and its events beside it),
    run again where a kept one did not reproduce the run; None where the group's run.json is not kept"""
    tl = os.path.join(mv, 'trace_ends.json')
    rj = os.path.join(G.dir, 'run.json')
    if os.path.isfile(tl) and not force:
        t_ = json.load(open(tl))
        if not t_.get('identical') or not all(os.path.isfile(os.path.join(mv, f)) for f in t_['start_files']):
            os.remove(tl)
    if not os.path.isfile(tl):
        if not os.path.isfile(rj):
            return None
        subprocess.run([sys.executable, os.path.abspath(__file__), '--_trace', 'lattice', G.dir, tl],
                       env=_lattice_env(json.load(open(rj))), check=True)
    t_ = json.load(open(tl))
    t_['dir'] = mv
    return t_


def load_negotiation(S, step):
    """THE NEGOTIATION of a bus step's negotiated group (route_bus JOINT_DIR: the buses off one shared array, each its
    own whole route in a process of its own, their first plans one COUPLED solve), or None: as the step recorded it,
    never run again -- its events (each bus's start, fanout, first solve, its wait for the coupled solve, its loop and the
    loop's re-solves, its lay, its grade and its end, on one clock from the negotiated route's start), the coupled solve's
    report (JOINT_DIR/r1/joint.json: every coupling of two buses' lanes, the ones their own plans broke side by side, the
    ones the coupled plan still breaks), the couplings each bus held through its loop (BUS.cuts.json), the polish steps
    the buses took in step (spolish.*/BUS.done), each bus's summary and its loop's rounds, and the merged board: each
    bus's copper on it, in the bench's frame (the group's turn, G.tb) -- of a net two of them lay, each its own lane's"""
    import ast
    import group_ends
    import negotiated_buses
    G = S.G
    st_ = (step or {}).get('settings') or {}
    jd = st_.get('JOINT_DIR')
    if G is None or not jd or not os.path.isdir(jd):
        return None
    r0 = next((e for e in G.ev if e['stage'] == 'route' and e['kind'] == 'start' and e.get('negotiated')), None)
    if r0 is None:
        return None
    N = Story()
    N.dir, N.t0, N.me = jd, r0['t'], S.name
    N.order = [b for b in (st_.get('JOINT_ORDER') or '').split(',') if b]
    peers = [b for b in (st_.get('JOINT_PEERS') or '').split(',') if b]
    N.buses = [b for b in N.order if b in peers] + [b for b in peers if b not in N.order]
    rel = lambda e: (e['t'] - N.t0) if e else None                         # noqa: E731
    N.ph = {}
    for b in N.buses:
        mine = [e for e in G.ev if e.get('bus') == ':'.join(G.buses[b]) and e['t'] >= N.t0 - 1]
        first = lambda st, kd: next((e for e in mine if e['stage'] == st and e['kind'] == kd), None)   # noqa: E731
        solves = [e for e in mine if e['stage'] == 'solve' and e['kind'] == 'end']
        lp0 = first('loop', 'start')
        N.ph[b] = dict(start=first('bus', 'start'), fanout=(rel(first('fanout', 'start')), rel(first('fanout', 'end'))),
                       solve=(rel(first('solve', 'start')), rel(solves[0]) if solves else None),
                       solve_ev=solves[0] if solves else None,
                       wait=(rel(first('coupled', 'start')), rel(first('coupled', 'end'))),
                       coupled=first('coupled', 'end'), loop=(rel(lp0), rel(first('loop', 'end'))),
                       resolves=[rel(e) for e in solves if lp0 and e['t'] > lp0['t']],
                       lay=(rel(first('lay', 'start')), rel(first('lay', 'end'))), laid=first('lay', 'end'),
                       graded=first('bus', 'graded'), end=rel(first('bus', 'end')), end_ev=first('bus', 'end'))
    ev1 = lambda st, kd: next((e for e in G.ev if e['stage'] == st and e['kind'] == kd and e['t'] >= N.t0), None)  # noqa
    N.search, N.merge, N.grade = ev1('coupled', 'search'), ev1('merge', 'end'), ev1('grade', 'end')
    N.t_end = max([rel(e) for e in G.ev if e['t'] >= N.t0 and e.get('bus') in {':'.join(G.buses[b]) for b in N.buses}] + [1.0])
    # the coupled solve's report, its couplings put in the bench's frame
    try:
        J = json.load(open(os.path.join(jd, 'r1', 'joint.json')))
    except (OSError, ValueError):
        J = {}
    pt = lambda c: G.tb(c[6])                                               # noqa: E731
    key = lambda c: tuple(c[:6])                                           # noqa: E731
    N.couplings = [pt(c) for c in J.get('all') or []]
    N.broken_alone = [pt(c) for c in J.get('broken_alone') or []]
    N.broken = [pt(c) for c in J.get('broken') or []]
    # (the couplings the buses' own plans broke and the coupled plan settled: broken alone, not broken coupled)
    still = {key(c) for c in J.get('broken') or []}
    N.settled = [pt(c) for c in J.get('broken_alone') or [] if key(c) not in still]
    # (and the couplings the coupled plan breaks that the buses' own plans kept)
    alone_ = {key(c) for c in J.get('broken_alone') or []}
    N.new_broken = [pt(c) for c in J.get('broken') or [] if key(c) not in alone_]
    N.joint_secs = J.get('secs')
    N.held, N.mine_broken = {}, {}
    for b in N.buses:
        try:
            N.held[b] = len(json.load(open(os.path.join(jd, 'r1', f'{b}.cuts.json'))).get('lcuts') or [])
        except (OSError, ValueError):
            N.held[b] = 0
        N.mine_broken[b] = sum(1 for c in J.get('broken') or [] if b in (c[0], c[3]))
    # (the steps the buses' loops took in step: each bus's polished plan published, said in spolish.R.L.I/BUS.done)
    N.syncs = {b: [] for b in N.buses}
    for d in sorted(os.listdir(jd)):
        if d.startswith('spolish.') and os.path.isdir(os.path.join(jd, d)):
            for f in os.listdir(os.path.join(jd, d)):
                if f.endswith('.done') and f[:-5] in N.syncs:
                    N.syncs[f[:-5]].append(os.path.getmtime(os.path.join(jd, d, f)) - N.t0)
    # each bus's summary, its loop's rounds, and its copper on the merged board
    gname = os.path.basename(G.work)[:-len('.bus')] if G.work.endswith('.bus') else os.path.basename(G.work)
    gs = {}
    try:
        gs = json.load(open(os.path.join(G.out, f'{gname}.summary.json')))
    except (OSError, ValueError):
        pass
    lit = lambda v: ast.literal_eval(v) if isinstance(v, str) else v       # noqa: E731
    N.group_grade, N.conflicts = lit(gs.get('grade') or {}) or {}, gs.get('conflicts')
    N.sum, N.rounds, nets = {}, {}, {}
    for b in N.buses:
        sp = os.path.join(G.work, 'neg', b, 'bus.bus', negotiated_buses._summary_of(G.buses[b]))
        try:
            N.sum[b] = json.load(open(sp))
        except (OSError, ValueError):
            N.sum[b] = {}
        nets[b] = set(N.sum[b].get('routed') or [])
        lg = _read(os.path.join(G.work, 'neg', b, 'bus.bus', 'run', 'r1', 'loop.log'))
        N.rounds[b] = max([int(m) for m in re.findall(r'^=== round (\d+): geometry', lg, re.M)] or [0])
    # (whose a piece of a net two of the buses lay is: on the field as the group's ends say, group_ends.whose; laid after it, the bus's on whose own board alone it is)
    whose = {b: group_ends.whose(G.dir, b) for b in N.buses}
    on = {b: set(re.findall(r'\(uuid "([^"]+)"\)', _read(os.path.join(G.work, 'neg', b, 'bus.kicad_pcb'))))
          for b in N.buses if any(w.nets for w in whose.values())}
    N.theirs = {b: w.theirs.union(*(on[c] - on[b] for c in N.buses if c != b)) if w.nets else set() for b, w in whose.items()}
    N.copper = {}
    mp_ = gs.get('out')
    if mp_ and os.path.isfile(mp_):
        M = _parse(mp_)
        for b in N.buses:
            segs, vias = copper(M, nets[b], N.theirs[b])
            N.copper[b] = ([(*G.tb(q_[:2]), *G.tb(q_[2:4]), q_[4], q_[5], q_[6]) for q_ in segs],
                           [(*G.tb(v_[:2]), v_[2], v_[3]) for v_ in vias])
    N.nets = nets
    return N


def load_last(S):
    """WHAT THE STEP LAYS LAST, and the board it hands on: the step's OUT beside its work folder (OUT.bus) against the
    board its group's buses were merged on -- the nets its own router joined, the pads beside its parts tied, the starts of
    pairs no bus routes, the pairs' legs drawn as wide as their net class asks --, told apart by the step's summary and
    by comparing the two boards (route_movie.step_changes). In the bench's frame (G.tb): `segs`, `vias` the whole of
    OUT's copper as copper() gives it, `new` the keys of the pieces that changed, `rows` [(how many, what)]. None, and
    said, where the step kept no OUT or no merged board"""
    G = S.G
    out, merged = G.out[:-len('.bus')] + '.kicad_pcb', G.work[:-len('.bus')] + '.kicad_pcb'
    gone = [p_ for p_ in (out, merged) if not os.path.isfile(p_)]
    if gone:
        print(f'whole_movie: NOTE -- no {" and no ".join(gone)}: what the step laid after its buses were merged is not shown')
        return None
    sys.path.insert(0, PYR)
    from route_movie import _board_copper, _S, step_changes
    A, B = _parse(merged), _parse(out)
    ch = step_changes(*_board_copper(A), *_board_copper(B))
    L = Story()
    nm = {i: n.name for i, n in B.nets.items()}
    short = lambda i: (nm.get(i) or '').split('/')[-1]                                   # noqa: E731
    tb = G.tb
    seg = lambda q: (*tb((q.start_x, q.start_y)), *tb((q.end_x, q.end_y)), q.width, q.layer, short(q.net_id))   # noqa: E731
    via = lambda v: (*tb((v.x, v.y)), v.size, short(v.net_id))                           # noqa: E731
    sg, vs = _board_copper(B)
    L.segs, L.vias = [seg(q) for q in sg.values()], [via(v) for v in vs.values()]
    came = [o for k in ('wider', 'laid', 'again') for o in ch[k][1]]
    L.new_segs, L.new_vias = [seg(o) for o in came if isinstance(o, _S)], [via(o) for o in came if not isinstance(o, _S)]
    # (whose each changed net is: the step's router's, a pair's start, a pair's width, another array's bus, a tie)
    sm = G.summary
    routed = {n_ for r_ in sm.get('router') or () for b_ in r_.get('buses') or () for n_ in b_.get('nets') or ()} \
        - {n_ for r_ in sm.get('router') or () for n_ in r_.get('open') or ()}
    starts = [set(t_['legs']) for t_ in sm.get('pair_teeth') or ()]
    legs = {n_ for t_ in starts for n_ in t_}
    others = set()
    for b_ in sm.get('buses') or ():
        if (b_.get('src'), b_.get('dest')) not in G.buses.values():
            try:
                others |= set(json.load(open(b_['summary'])).get('routed') or ())
            except (OSError, ValueError, KeyError, TypeError):
                pass
    by = collections.defaultdict(set)
    for o in ch['wider'][1]:
        by['wider'].add(nm.get(o.net_id))
    for k in ('off', 'laid', 'again'):
        for o in (*ch[k][0], *ch[k][1]):
            n_, s_ = nm.get(o.net_id) or '', short(o.net_id)
            by['router' if {n_, s_} & routed else 'other' if {n_, s_} & others else 'start' if n_ in legs else 'tie'].add(n_)
    # (the pads its tie step says it tied: read off the group's record of it)
    tied = set()
    for f_ in sorted(os.listdir(G.out)):
        if f_.startswith(os.path.basename(G.work)[:-len('.bus')]) and f_.endswith('.ties.summary.json'):
            tied |= set((json.load(open(os.path.join(G.out, f_))).get('supply_ties') or {}).get('tied') or ())
    ends = lambda n_: re.sub(r'(_?[PN]|[+-])$', '', n_ or '')                             # noqa: E731
    L.rows = [(len(v), one if len(v) == 1 else many) for v, one, many in (
        (by['router'], 'net its lanes left open, joined by its own router', 'nets its lanes left open, joined by its own router'),
        (tied if by['tie'] else (), 'pad beside its parts tied to its net', 'pads beside its parts tied to their nets'),
        (() if tied else by['tie'], 'other net joined or tidied', 'other nets joined or tidied'),
        ([t_ for t_ in starts if t_ & by['start']], 'pair no bus routes, given its start', 'pairs no bus routes, given their starts'),
        ({ends(n_) for n_ in by['wider']}, 'pair drawn as wide as its net class asks', 'pairs drawn as wide as their net class asks'),
        (by['other'], 'net of another array\'s buses', 'nets of the other arrays\' buses')) if v]
    L.tracks, L.vias_n = sum(1 for q in B.segments if not getattr(q, 'graphic', False)), len(B.vias)
    L.mine_changed = sorted(n_ for n_ in S.nets if any(n_ == short(o.net_id) for k in ('off', 'again') for o in (*ch[k][0], *ch[k][1])))
    return L


def copper(pcb, names, less=()):
    """(segments, vias) of the nets `names` (short names): segments (x0, y0, x1, y1, width, layer, net), vias
    (x, y, size, net) -- without the pieces of the uuids `less`"""
    ids = {i: n.name.split('/')[-1] for i, n in pcb.nets.items() if n.name.split('/')[-1] in names}
    segs = [(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, ids[s.net_id]) for s in pcb.segments if s.net_id in ids and s.uuid not in less]
    vias = [(v.x, v.y, v.size, ids[v.net_id]) for v in pcb.vias if v.net_id in ids and v.uuid not in less]
    return segs, vias


def _skey(s):
    a, b = (round(s[0] * 1000), round(s[1] * 1000)), (round(s[2] * 1000), round(s[3] * 1000))
    return (min(a, b), max(a, b), s[5], s[6])


def minus(A, B, key):
    """the items of A not in B, as multisets under key"""
    c = collections.Counter(key(x) for x in B)
    out = []
    for x in A:
        k = key(x)
        if c[k]:
            c[k] -= 1
        else:
            out.append(x)
    return out


def copper_len(segs):
    return sum(math.hypot(s[2] - s[0], s[3] - s[1]) for s in segs)


# =============================================================================== geometry of the drawing
import numpy as np            # noqa: E402


class Mapper:
    """the plan's frame to the board's: identity, or (a pair chirality of -1) braid.setup's turn back (ctx.M, the
    layers swapped: F.Cu and B.Cu, an inner layer its own)"""

    def __init__(self, Gt):
        self.aff = Gt.get('aff') if Gt.get('chi', 1) < 0 else None

    def layer(self, name):
        """a layer of the plan's frame by its board name"""
        if not self.aff:
            return name
        return {'F.Cu': 'B.Cu', 'B.Cu': 'F.Cu'}.get(name, name)

    def pt(self, x, y):
        if not self.aff:
            return (x, y)
        o, ex, ey = self.aff
        return (o[0] + x * ex[0] + y * ey[0], o[1] + x * ex[1] + y * ey[1])

    def vec(self, dx, dy):
        if not self.aff:
            return (dx, dy)
        _o, ex, ey = self.aff
        return (dx * ex[0] + dy * ey[0], dx * ex[1] + dy * ey[1])

    def bit(self, b):
        return (1 - b) if self.aff else b


def resample(pts, bits, n):
    """a polyline (its per-segment layer bits) resampled to n points by arc length: (n x 2 points, n bits)"""
    P = np.asarray(pts, float)
    if len(P) < 2:
        P = np.vstack([P, P])
        bits = [bits[0] if len(bits) else 0]
    seg = np.hypot(*(P[1:] - P[:-1]).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.linspace(0.0, cum[-1], n)
    i = np.clip(np.searchsorted(cum, t, side='right') - 1, 0, len(seg) - 1)
    f = np.where(seg[i] > 1e-12, (t - cum[i]) / np.where(seg[i] > 1e-12, seg[i], 1.0), 0.0)
    return P[i] + (P[i + 1] - P[i]) * f[:, None], np.asarray(bits, int)[i]


def plen(pts):
    P = np.asarray(pts, float)
    return float(np.hypot(*(P[1:] - P[:-1]).T).sum()) if len(P) > 1 else 0.0


def along(pts, us, u):
    """the point at route coordinate u of a polyline whose vertices carry route coordinates us"""
    for j in range(len(us) - 1):
        if us[j] <= u <= us[j + 1] and us[j + 1] > us[j]:
            f = (u - us[j]) / (us[j + 1] - us[j])
            return (pts[j][0] + (pts[j + 1][0] - pts[j][0]) * f, pts[j][1] + (pts[j + 1][1] - pts[j][1]) * f)
    return tuple(pts[0]) if u < us[0] else tuple(pts[-1])


def simplify(P, eps):
    """a polyline's points with the ones within eps of the chord between their neighbours dropped (Douglas-Peucker)"""
    P = np.asarray(P, float)
    if len(P) < 3:
        return P
    keep = np.zeros(len(P), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(P) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = P[i], P[j]
        ab = b - a
        L = math.hypot(*ab)
        seg = P[i + 1:j] - a
        d = np.abs(seg[:, 0] * ab[1] - seg[:, 1] * ab[0]) / L if L > 1e-12 else np.hypot(seg[:, 0], seg[:, 1])
        k = int(np.argmax(d))
        if d[k] > eps:
            keep[i + 1 + k] = True
            stack += [(i, i + 1 + k), (i + 1 + k, j)]
    return P[keep]


def nearest(P, p):
    """the point of the (dense) polyline P nearest p"""
    P = np.asarray(P, float)
    return tuple(P[int(np.argmin(((P - np.asarray(p)) ** 2).sum(axis=1)))])


def force_marks(film, rows, st, vs):
    """each priced rule of an LP pass as a mark on the lanes as they are drawn: (row, kind, points). A rule between
    two lanes is drawn ACROSS, lane to lane: the LP's row runs along its column, which a steep lane crosses at a
    slant, so the offsets it separates can stand several bars apart along the column"""
    mp = film.mp
    vias = collections.defaultdict(list)
    for v in vs:
        vias[v[0]].append((v[1], v[2]))
    out = []
    for r in rows:
        pts = [mp.pt(*q) for q in r['pts']]
        ln = r['lanes']
        if r['kind'] in ('pitch', 'via', 'viavia') and len(ln) == 2 and ln[0] in st and ln[1] in st:
            if r['kind'] == 'pitch':
                p0 = nearest(st[ln[0]][0], pts[0])
            else:
                p0 = min(vias[ln[0]], key=lambda v: (v[0] - pts[0][0]) ** 2 + (v[1] - pts[0][1]) ** 2) if vias[ln[0]] else pts[0]
            if r['kind'] == 'viavia' and vias[ln[1]]:
                p1 = min(vias[ln[1]], key=lambda v: (v[0] - p0[0]) ** 2 + (v[1] - p0[1]) ** 2)
            else:
                p1 = nearest(st[ln[1]][0], p0)
            out.append((r, 'strut', [p0, p1]))
        elif r['wall']:
            out.append((r, 'wall', [nearest(st[ln[0]][0], pts[0]) if ln[0] in st else pts[0]]))
        else:
            out.append((r, 'dot', [nearest(st[ln[0]][0], pts[0]) if ln[0] in st else pts[0]]))
    return out


def pl(n, one, many=None):
    """'1 via', '2 vias'"""
    return f'{n} {one if n == 1 else (many or one + "s")}'


def ease(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


def span(t, a, b):
    return min(1.0, max(0.0, (t - a) / (b - a))) if b > a else float(t >= a)


def lerp(a, b, t):
    return a + (b - a) * t


def mix(c1, c2, t):
    return tuple(int(round(lerp(x, y, t))) for x, y in zip(c1, c2))


class Plan:
    """one CP-SAT plan: crossings (frozenset -> u), changes (lane -> [u]), and its braid -- on more layers than two each
    lane's run layers between its changes (lane -> [layer name, in the plan's frame], as the solve writes 'layers')"""

    def __init__(self, cross, changes, S, layers=None):
        # (a solve file's crossing is {'u', 'ring'}, a traced plan's its u alone)
        self.cross = {frozenset(k.split('|')): float(v['u'] if isinstance(v, dict) else v) for k, v in cross.items()}
        self.changes = {n: sorted(map(float, v)) for n, v in changes.items()}
        self.layers = dict(layers or {})
        self.S = S

    def below(self, a, b, u):
        li = self.S.li
        k = frozenset((a, b))
        return (li[a] < li[b]) ^ (k in self.cross and self.cross[k] <= u + 1e-9)

    def run_layers(self, n):
        """lane n's runs' layers, the film's layer indices in the board's frame (None: a two-layer plan's bit)"""
        ls = self.layers.get(n)
        return [self.S.lidx(self.S.mp.layer(L)) for L in ls] if ls else None

    def layer(self, n, u):
        k = sum(1 for c in self.changes.get(n, ()) if c < u)
        rl = self.run_layers(n)
        return rl[min(k, len(rl) - 1)] if rl else self.S.tl[n] ^ (k & 1)


def lerp_plan(A, B, t):
    """the braid between two plans: every crossing and change at its interpolated u (a change the other plan has not
    kept is dropped at the half; a lane's runs' layers are the nearer plan's)"""
    P = Plan({}, {}, A.S)
    P.cross = {k: lerp(A.cross[k], B.cross.get(k, A.cross[k]), t) for k in A.cross}
    for n in set(A.changes) | set(B.changes):
        ca, cb = A.changes.get(n, []), B.changes.get(n, [])
        P.changes[n] = [lerp(x, y, t) for x, y in zip(ca, cb)] if len(ca) == len(cb) else (ca if t < 0.5 else cb)
    P.layers = dict(A.layers if t < 0.5 else B.layers)
    return P


# =============================================================================== colours and fonts
BG = (10, 11, 13)
PANEL = (20, 23, 28)
BODY = (26, 34, 28)
TEXT = (228, 232, 238)
DIM = (140, 148, 160)
ACCENT = (255, 210, 90)
F_COL = (240, 84, 66)
B_COL = (60, 120, 235)
# an INNER layer's colour, In1.Cu on. COLOUR IS FOR LAYERS ONLY: the eight copper colours stand apart by LIGHTNESS as
# well as hue -- F.Cu red (CIELAB L 57), B.Cu blue (52), In1 pale yellow (95), In2 teal (65), In3 mauve (59), In4
# orange (75), In5 pale sky (87), In6 violet (37) -- every two of them at least dE 20 apart as seen and under a
# deuteranopia and a protanopia simulation (Machado 2009, severity 1). Every other meaning a frame draws is in greys,
# outlines and shapes (a via's white ring, a ball's class, a mark, a phase)
INNER_COL = ((250, 245, 150), (0, 180, 135), (205, 110, 175), (255, 165, 70), (175, 225, 255), (110, 60, 170))
OBST_C = (205, 209, 216)        # another net's copper, an obstacle whatever its layer: one grey, faint


def _inner_k(name):
    m = re.match(r'In(\d+)\.Cu$', name or '')
    return int(m.group(1)) if m else 0


_DRAWN = set()      # (the copper layers the frame being made has drawn in their colours: the legend greys the rest)


def layer_col(name):
    """a copper layer's colour: F.Cu red, B.Cu blue, an inner layer its INNER_COL (and the layer marked drawn)"""
    _DRAWN.add(name)
    if name == 'F.Cu':
        return F_COL
    if name == 'B.Cu':
        return B_COL
    k = _inner_k(name)
    return INNER_COL[(k - 1) % len(INNER_COL)] if k else (170, 170, 178)


def draw_order(names):
    """layers bottom to top, as the film draws them one over another: B.Cu, the inner layers from the deepest up, F.Cu"""
    inner = sorted((n for n in names if n not in ('F.Cu', 'B.Cu')), key=lambda n: (-_inner_k(n), n))
    return (['B.Cu'] if 'B.Cu' in names else []) + inner + (['F.Cu'] if 'F.Cu' in names else [])


def stack_order(names):
    """layers top to bottom, as the board stacks them: F.Cu, the inner layers, B.Cu"""
    return draw_order(names)[::-1]


_LAYERS = ['B.Cu', 'F.Cu']      # (the run's layers in draw_order: Film sets it -- the copper of every scene drawn so)
VIA_COL = (245, 245, 245)
PAIR_COL = (168, 173, 183)      # (a differential pair's name, its strand, its string: a grey, not a layer's colour)
PAIR_RIB = (66, 70, 80)         # (a pair's ribbon under its lane)
FORCE = {'pitch': (245, 245, 245), 'via': (185, 189, 198), 'viavia': (185, 189, 198), 'bound': (135, 140, 150),
         'static': (135, 140, 150), 'turn': (100, 105, 115), 'pturn': (100, 105, 115), 'pdive': (100, 105, 115),
         'slope': (100, 105, 115), 'approach': (100, 105, 115)}
PAID_C = (255, 255, 255)        # (a rule the program had to pay: white, drawn thicker)


class _LayerCols(list):
    """the film's layer colours by layer index; reading one marks its layer drawn in this frame (_DRAWN)"""

    def __init__(self, names):
        super().__init__(layer_col(L) for L in names)
        self.names = list(names)

    def __getitem__(self, i):
        _DRAWN.add(self.names[i])
        return list.__getitem__(self, i)
_FONTS = {}


def font(px, bold=False, mono=False):
    from PIL import ImageFont
    key = (px, bold, mono)
    if key not in _FONTS:
        paths = (['/System/Library/Fonts/Menlo.ttc', '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'] if mono else
                 ['/System/Library/Fonts/Supplemental/Arial Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf']
                 if bold else ['/System/Library/Fonts/Supplemental/Arial.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'])
        f = None
        for p in paths:
            if os.path.isfile(p):
                f = ImageFont.truetype(p, px)
                break
        _FONTS[key] = f or ImageFont.load_default(size=px)
    return _FONTS[key]


# =============================================================================== the film's frame
W, H, SS = 1920, 1080, 2
HEAD = (20, 8, W - 20, 58)
CAP = (20, 62, W - 20, 122)
BOARD = (20, 126, W - 20, 700)
BRAID = (20, 750, W - 20, 1006)
FOOT = (20, 1014, W - 20, 1070)
STAGES = ['ends', 'strings', 'frame', 'solve', 'geometry', 'polish', 'snap', 'audit', 'lay']


class Film:
    """the story prepared for drawing: the board's camera, the braid's axes, every state of every lane"""

    def __init__(self, S, speed=1.0):
        self.S = S
        Gt, T = S.Gt, S.T
        self.mp = Mapper(Gt)
        mp = self.mp
        # ---- the routing layers, each a colour: a lane's layer is its index here (on two, F.Cu 0 and B.Cu 1 -- the
        # solve's own bit), drawn bottom to top in `order`
        self.LN = list(getattr(S, 'layers', None) or ['F.Cu', 'B.Cu'])
        self._layers_drawn()
        self.li = {n: i for i, n in enumerate(T['launch'])}
        self.fi = {n: i for i, n in enumerate(T['final_order'])}
        if T.get('layn'):
            # (more layers than two: each lane's tooth's and berth's layer by name)
            self.tl = {n: self.lidx(mp.layer(L)) for n, L in T['tooth_layer'].items()}
            self.dl = {n: self.lidx(mp.layer(L)) for n, L in T['dest_layer'].items()}
        else:
            self.tl = {n: mp.bit(int(v)) for n, v in T['tl'].items()}     # (the layer bits of the board's own frame)
            self.dl = {n: mp.bit(int(v)) for n, v in T['dl'].items()}
        self.M = S.M
        self.N = len(self.M)
        self.rules = Gt['rules']
        # ---- plans: CP-SAT's, in the order it found them; the one the passing round was laid on. (Not the plane
        # tie's, on more layers than two: it chooses the found plan's layers again by the planes they split -- its
        # crossings and changes held -- and its plan is the solve's, its final)
        runs_ = [r for r in T['runs'] if r.get('who') != '_plane_tie']
        self.plans = [Plan(p['cross'], p['changes'], self, p.get('layers')) for r in runs_ for p in r['plans']]
        self.plan_meta = [dict(p, workers=r['workers']) for r in runs_ for p in r['plans']]
        # (a long search finds plans by the hundred: the braid and the board draw a dozen, the first and the last
        # among them; the search's chart has every one)
        n_ = len(self.plans)
        self.pshow = sorted({int(round(j * (n_ - 1) / 11)) for j in range(12)}) if n_ > 12 else list(range(n_))
        self.root = Plan(T['final']['cross'], T['final']['changes'], self, T['final'].get('layers'))
        self.final = Plan(S.solve_round['cross'], S.solve_round['changes'], self, S.solve_round.get('layers'))
        # (a negotiated bus: the coupled solve's plan for it, the one its loop starts from)
        cp_ = getattr(S, 'coupled', None)
        self.coupled = Plan(cp_['cross'], cp_['changes'], self, cp_.get('layers')) if cp_ else None
        # ---- columns (the LP's own), their route coordinate and board point / normal
        self.cols = {}
        for c in Gt['cols']:
            b = mp.pt(*c['b'])
            nv = mp.vec(*c['n'])
            self.cols[(c['f'], c['k'])] = (c['u'], b, nv)
        self.ends = {n: (mp.pt(*Gt['tooth'][n]), mp.pt(*Gt['start'][n]), mp.pt(*Gt['land'][n]), mp.pt(*Gt['berth'][n]))
                     for n in self.M}
        self._camera()
        self._states()
        self._copper()
        # (the group's ends: their search as the trace replays it)
        self.lat = lattice_prep(self) if S.G is not None and getattr(S, 'Lt', None) else None
        self.neg = getattr(S, 'N', None)
        if self.neg:
            neg_prepare(self)
        self._via_layers()
        # the layers the run's lanes stand on (the legend's, on more than two): their plans' and their copper's
        used = {self.LN[b] for st in self.st.values() for _P, bits in st.values() for b in set(bits.tolist())}
        used |= {s[5] for s in self.seq_c[0]} & set(self.LN)
        self.used = stack_order(used)

    def ref_state(self, plan):
        """each lane's TAUT STRING from its tooth to its berth, on the layers `plan` gives it along u, and a via where
        its layer changes: the solve's own choices (its layers and changes along u) on the lane's own way, the order of
        its lanes aside. A string's u is read where its reference meets each of the frame's columns (the string's
        point nearest the reference's), and between them along the string. ({n: resampled}, vias)"""
        Gt = self.S.Gt
        st, vs = {}, []
        for n, Ps in self.strings.items():
            P = np.asarray(Ps, float).reshape(-1, 2)
            anc = []
            for f_, k_, o_ in Gt['refs'].get(n) or []:
                if (f_, k_) not in self.cols:
                    continue
                u_, b_, nv_ = self.cols[(f_, k_)]
                q = (b_[0] + o_ * nv_[0], b_[1] + o_ * nv_[1])
                anc.append((u_, int(np.argmin(((P - q) ** 2).sum(axis=1)))))
            if len(P) < 2 or len(anc) < 2:
                continue
            anc.sort()
            js = np.maximum.accumulate([a_[1] for a_ in anc])
            keep = [0] + [m for m in range(1, len(js)) if js[m] > js[m - 1]]
            ju, uu = np.asarray([js[m] for m in keep], float), np.asarray([anc[m][0] for m in keep], float)
            U = np.interp(np.arange(len(P)), ju, uu) if len(ju) > 1 else np.full(len(P), uu[0])
            bits = [plan.layer(n, (U[m] + U[m + 1]) / 2) for m in range(len(P) - 1)]
            for m in range(1, len(bits)):
                if bits[m] != bits[m - 1]:
                    vs.append((n, float(P[m][0]), float(P[m][1])))
            st[n] = resample([tuple(q) for q in P], bits, self.nres[n])
        return st, vs

    def _via_layers(self):
        """each via's two layers, for its split ring: a plan's via (its lane's layer either side of it), keyed by its
        lane and place; a via of copper (the top and the bottom of the layers its net's tracks end at it on), keyed by
        its place"""
        self.vpair = {}
        for key, vs in self.vias.items():
            st = self.raw.get(key) or {}
            for n, x, y in vs:
                if n not in st:
                    continue
                P, bits = np.asarray(st[n][0], float).reshape(-1, 2), list(st[n][1])
                if len(P) < 2 or not len(bits):
                    continue
                j = int(np.argmin(((P - (x, y)) ** 2).sum(axis=1)))
                la, lb = bits[max(0, min(len(bits) - 1, j - 1))], bits[min(len(bits) - 1, j)]
                if la != lb:
                    pr = [L for L in stack_order([self.LN[la], self.LN[lb]])]
                    self.vpair[(n, round(float(x), 2), round(float(y), 2))] = (pr[0], pr[-1])
        ends = collections.defaultdict(set)
        pools = [self.base_c, self.fo_c, self.seq_c, self.other_c] + ([self.human_c] if self.human_c else []) \
            + [v for v in self.routed.values()]
        if self.lat is not None:
            pools.append((self.lat.field_segs, []))
        if getattr(self.S, 'N', None) is not None:
            pools += list(self.S.N.copper.values())
        for segs, _v in pools:
            for q in segs:
                ends[(round(q[0], 3), round(q[1], 3))].add(q[5])
                ends[(round(q[2], 3), round(q[3], 3))].add(q[5])
        self.cvpair = {}
        for k, ls in ends.items():
            ls = [L for L in ls if L in self.LN]
            if len(ls) >= 2:
                so = stack_order(ls)
                self.cvpair[k] = (so[0], so[-1])

    def _layers_drawn(self):
        global _LAYERS
        self.col = _LayerCols(self.LN)
        self.order = [self.LN.index(L) for L in draw_order(self.LN)]
        _LAYERS = draw_order(self.LN)

    def lidx(self, name):
        """a layer's index among the film's (one the run did not name is added, its colour its own)"""
        if name not in self.LN:
            self.LN.append(name)
            self._layers_drawn()
        return self.LN.index(name)

    # -------------------------------------------------------------- camera
    def _camera(self):
        S, Gt, mp = self.S, self.S.Gt, self.mp
        pts = []
        for ref in (S.src, S.dst):
            fp = S.fo.footprints[ref]
            pts += [(p.global_x, p.global_y) for p in fp.pads]
        for st in (S.snapd, S.geo, S.emb):
            for n, v in (st['lanes'] if st else {}).items():
                pts += [mp.pt(*p) for p in v['xy']]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        # the braid's u, from the first entry to the last end, on the trunk's line: the board shows it all
        T = S.T
        self.u0 = min(T['entry'].values()) - 0.6
        self.u1 = max(T['end'].values()) + 0.6
        sp = [mp.pt(*p) for p in Gt['spine']]
        d = np.subtract(sp[-1], sp[0])
        d = d / np.hypot(*d)
        self.sp0, self.spd = np.array(sp[0], float), d
        for u in (self.u0, self.u1):
            q = self.sp0 + d * u
            xs.append(q[0])
        m = 0.7
        self.view = (min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m)
        bw, bh = BOARD[2] - BOARD[0], BOARD[3] - BOARD[1]
        wx, wy = self.view[2] - self.view[0], self.view[3] - self.view[1]
        # (the board itself is drawn by route_render's BoardRenderer on a canvas the panel's size, which keeps a
        # margin of the canvas's short side round the view: the camera is the same fit -- base_image checks the two)
        sys.path.insert(0, PYR)
        from route_render import CANVAS_MARGIN_FRAC
        mg = CANVAS_MARGIN_FRAC * min(bw, bh)
        self.sc = min((bw - 2 * mg) / wx, (bh - 2 * mg) / wy)   # px per mm (1x)
        self.ox = BOARD[0] + mg + (bw - 2 * mg - wx * self.sc) / 2 - self.view[0] * self.sc
        self.oy = BOARD[1] + mg + (bh - 2 * mg - wy * self.sc) / 2 - self.view[1] * self.sc
        # (the view slid along the board where the panel would show past the board's edge: as little of the panel off
        # the board as its size allows -- the bus's own region where it was, its scale the same)
        bb = S.fo.board_info.board_bounds
        if bb:
            for ax in (0, 1):
                lo_px, hi_px = (BOARD[0], BOARD[2]) if ax == 0 else (BOARD[1], BOARD[3])
                o_ = self.ox if ax == 0 else self.oy
                v0, v1 = (lo_px - o_) / self.sc, (hi_px - o_) / self.sc
                off_lo, off_hi = (bb[ax] - 0.5) - v0, v1 - (bb[ax + 2] + 0.5)
                d_ = -min(off_hi, (off_hi - off_lo) / 2) if off_hi > 0 and off_hi > off_lo else \
                    min(off_lo, (off_lo - off_hi) / 2) if off_lo > 0 and off_lo > off_hi else 0.0
                if d_:
                    v_ = list(self.view)
                    v_[ax] += d_
                    v_[ax + 2] += d_
                    self.view = tuple(v_)
                    if ax == 0:
                        self.ox -= d_ * self.sc
                    else:
                        self.oy -= d_ * self.sc
        # the braid: x of u where the trunk's point at u lands on the board; y of a rank
        # the board's x of u (the trunk's point at u)
        self.board_x = lambda u: self.X(*(self.sp0 + self.spd * u))[0] / SS
        # ...and the braid's: piecewise, the TRUNK between the arrays magnified -- every crossing and change is
        # there, a few millimetres of it -- the run-in along the source's face and the rings compressed; the funnel
        # between the two panels shows which stretch is which
        T = S.T
        h1 = max(T['Hn'].values()) if T['Hn'] else S.Gt['H0']
        self.ku = [self.u0, T['S_FACE'], h1 + 0.4, self.u1]
        xl, xr = BRAID[0] + 120, BRAID[2] - 30
        fr = np.cumsum([0.0, 0.16, 0.54, 0.30])
        self.kx = [xl + (xr - xl) * f for f in fr]
        self.bx = lambda u: float(np.interp(u, self.ku, self.kx))
        self.mag = (self.kx[2] - self.kx[1]) / max(1e-9, self.board_x(self.ku[2]) - self.board_x(self.ku[1]))
        self.down = S.Gt.get('chi', 1) >= 0
        top, bot = BRAID[1] + 22, BRAID[3] - 14
        self.rank_y = lambda r: (top + r * (bot - top) / max(1, self.N - 1)) if self.down else (bot - r * (bot - top) / max(1, self.N - 1))
        self.rstep = (bot - top) / max(1, self.N - 1)

    def X(self, x, y):
        """a board point in supersampled canvas pixels"""
        return ((self.ox + x * self.sc) * SS, (self.oy + y * self.sc) * SS)

    # -------------------------------------------------------------- lane states
    def _column_lane(self, n, keys, o_of, plan):
        """lane n through its columns keys [(f, k)], at offsets o_of(f, k): (points, per-segment bits, route u per
        point) -- from its tooth (and a pair's start past its end run) to its landing and berth"""
        tooth, start, land, berth = self.ends[n]
        pts, us = [], []
        for (f, k) in keys:
            u, b, nv = self.cols[(f, k)]
            o = o_of(f, k)
            pts.append((b[0] + o * nv[0], b[1] + o * nv[1]))
            us.append(u)
        head = [tooth] + ([start] if start != tooth else [])
        tail = [land] + ([berth] if berth != land else [])
        P = head + pts + tail
        U = [us[0]] * len(head) + us + [us[-1]] * len(tail)
        bits = [plan.layer(n, (U[j] + U[j + 1]) / 2 if U[j + 1] > U[j] else (U[j] + (1e-6 if j < len(head) else -1e-6)))
                for j in range(len(P) - 1)]
        return P, bits, U

    def slots(self, plan):
        """a plan drawn in the references' slots: at every column the present lanes' reference offsets, sorted, handed
        out in the plan's order there -- the solve's order and layers, no geometry"""
        Gt = self.S.Gt
        ref = {n: {(f, k): o for f, k, o in Gt['refs'][n]} for n in Gt['refs']}
        keys = {n: [(f, k) for f, k, _o in Gt['passes'][0]['lanes'][n]] for n in self.M}
        at = collections.defaultdict(list)
        for n in self.M:
            for fk in keys[n]:
                at[fk].append(n)
        slot = {}
        for fk, ns in at.items():
            u = self.cols[fk][0]
            od = sorted(ns, key=functools.cmp_to_key(lambda a, b: -1 if plan.below(a, b, u) else 1))
            # (the LP's own convention, every frame: a lane earlier in the order stands at the smaller offset --
            # whole_geo's pitch rows hold o_a + bar <= o_b for a before b)
            offs = sorted(ref[n][fk] for n in ns)
            for n, o in zip(od, offs):
                slot[(n,) + fk] = o
        return {n: self._column_lane(n, keys[n], lambda f, k, n=n: slot[(n, f, k)], plan) for n in self.M}

    def pass_lanes(self, p, plan):
        L = self.S.Gt['passes'][p]['lanes']
        out = {}
        for n in self.M:
            o = {(f, k): v for f, k, v in L[n]}
            out[n] = self._column_lane(n, [(f, k) for f, k, _v in L[n]], lambda f, k, o=o: o[(f, k)], plan)
        return out

    def json_lanes(self, J):
        """a plan file's lanes (geometry, polish, snap): (points, bits, None)"""
        mp = self.mp
        out = {}
        for n in self.M:
            v = J['lanes'].get(n)
            if not v or not v['pieces']:
                continue
            pts, bits = [mp.pt(*v['pieces'][0][:2])], []
            for x0, y0, x1, y1, L in v['pieces']:
                if math.hypot(x0 - pts[-1][0], y0 - pts[-1][1]) > 1e-6:
                    pts.append(mp.pt(x0, y0))
                    bits.append(self.lidx(mp.layer(L)))
                pts.append(mp.pt(x1, y1))
                bits.append(self.lidx(mp.layer(L)))
            out[n] = (pts, bits, None)
        return out

    def json_vias(self, J):
        return [(n, *self.mp.pt(x, y)) for n, x, y in J.get('vias', [])]

    def col_vias(self, lanes, plan):
        out = []
        for n, (P, _b, U) in lanes.items():
            for c in plan.changes.get(n, []):
                out.append((n, *along(P, U, c)))
        return out

    def _states(self):
        S = self.S
        raw = {}
        for i in self.pshow:
            raw[f'plan{i}'] = self.slots(self.plans[i])
        raw['root'] = self.slots(self.root)
        if self.coupled:
            raw['coupled'] = self.slots(self.coupled)
        raw['slots'] = self.slots(self.final)
        raw['p1'] = self.pass_lanes(0, self.final)
        raw['p2'] = self.pass_lanes(len(S.Gt['passes']) - 1, self.final)
        vias = {k: self.col_vias(v, self.plans[int(k[4:])] if k.startswith('plan') else
                                 {'root': self.root, 'coupled': self.coupled}.get(k, self.final)) for k, v in raw.items()}
        for key, J in (('geo', S.geo), ('emb', S.emb), ('pol', S.pol), ('pairs', S.pairsd), ('held', S.held),
                       ('snap', S.snapd)):
            if J:
                raw[key] = self.json_lanes(J)
                vias[key] = self.json_vias(J)
        # the taut strings (each from its tooth to its berth), and each one's chord -- what its relaxation starts from
        mp = self.mp
        self.strings = {n: [mp.pt(*p) for p in S.Gt['strings'][n]] for n in self.M if n in S.Gt['strings']}
        raw['string'] = {n: (P, [self.tl[n]] * (len(P) - 1), None) for n, P in self.strings.items()}
        raw['chord'] = {n: ([P[0], P[-1]], [self.tl[n]], None) for n, P in self.strings.items()}
        # ...and the relaxation itself, where the trace has it: every string's line after each recorded round -- its
        # chord first, the string as the stages read it last -- each at one count of points along its length
        self.relax, self.relax_at = None, []
        if S.Gt.get('relax'):
            rs = lambda P: resample(P, [0] * (len(P) - 1), 240)[0]
            cur = {n: rs([P[0], P[-1]]) for n, P in self.strings.items()}
            self.relax = [dict(cur)]
            for step, k, d in S.Gt['relax']:
                cur.update({n: rs([mp.pt(*q) for q in pts]) for n, pts in d.items() if n in cur})
                self.relax.append(dict(cur))
                self.relax_at.append((step, k, len(d)))
            self.relax.append({n: rs(P) for n, P in self.strings.items()})
            # (the film's time for each: by how many strings still move in it, the last few a beat between them)
            w = [0.15 + n_ / max(1, len(cur)) for _s, _k, n_ in self.relax_at] + [0.5]
            self.relax_t = np.concatenate([[0.0], np.cumsum(w)]) / sum(w)
        if S.Et:
            self._embed(raw, vias)
        for r in S.failed:
            J = json.load(open(os.path.join(S.loop, f'p{r["i"]}.json')))
            raw[f'fail{r["i"]}'] = self.json_lanes(J)
            vias[f'fail{r["i"]}'] = self.json_vias(J)
        # every state of a lane resampled to ONE count, from its longest: a morph is a point-for-point blend
        self.nres = {}
        for n in self.M:
            Lmax = max(plen(st[n][0]) for st in raw.values() if n in st)
            self.nres[n] = int(min(1600, max(120, Lmax / 0.03)))
        self.st = {}
        for key, st in raw.items():
            self.st[key] = {n: resample(P, bits, self.nres[n]) for n, (P, bits, _U) in st.items()}
        self.vias = vias
        self.raw = raw

    def _embed(self, raw, vias):
        """the 2-D geometry's record made ready for drawing, in the board's frame: its cells, its fixed copper, and
        its STANDS in turn -- the layout it starts from, the layout after each round, and after each slide -- each
        also as lanes (a lane's runs joined from tooth to berth) for the board's view"""
        E, mp = self.S.Et, self.mp
        P = lambda p: mp.pt(p[0], p[1])
        self.ebit = [self.lidx(mp.layer(name)) for name in E['layers']]     # (each of its layers, the film's index)
        self.erun = {k: (v['L'], P(v['lead']) if v['lead'] else None, P(v['tail']) if v['tail'] else None)
                     for k, v in E['runs'].items()}
        self.emesh = [(np.array([P(p) for p in m['V']], float).reshape(-1, 2), np.array(m['T'], int).reshape(-1, 3))
                      for m in E['mesh'] + [E['vmesh']]]              # (each layer's cells, then the vias' own)
        self.efixed = []
        for x0, y0, x1, y1, ls, lab in E['fixed']:
            (a0, b0), (a1, b1) = P((x0, y0)), P((x1, y1))
            self.efixed.append((min(a0, a1), min(b0, b1), max(a0, a1), max(b0, b1), ls, lab))

        def board(st):
            return {'xy': {k: [P(p) for p in v] for k, v in st['xy'].items()}, 'kind': st['kind'],
                    'via': {k: P(p) for k, p in st['via'].items()}, 'cell': st['cell'],
                    'barrel': {k: [P(p) for p in v] for k, v in st['barrel'].items()}}

        def lanes_of(st):
            out = {}
            for n in self.M:
                pts, bits, k = [], [], 0
                while f'{n}|{k}' in st['xy']:
                    L, lead, tail = self.erun[f'{n}|{k}']
                    xy = list(st['xy'][f'{n}|{k}'])
                    if k == 0 and lead:
                        xy = [lead] + xy
                    if tail and f'{n}|{k + 1}' not in st['xy']:
                        xy = xy + [tail]
                    if pts:
                        xy = xy[1:]                  # (a later run starts at the via the one before ends at)
                        bits += [self.ebit[L]] * len(xy)
                    else:
                        bits += [self.ebit[L]] * (len(xy) - 1)
                    pts += xy
                    k += 1
                if len(pts) > 1:
                    out[n] = (pts, bits, None)
            return out
        # the stands in turn: (state key, 'start' | 'round' | 'slide', its record, the stand)
        slides = {s['after']: s for s in E['slides']}
        self.eseq = [('e0', 'start', None, board(E['start']))]
        for j, r in enumerate(E['rounds']):
            if j in slides:
                self.eseq.append((f'es{j}', 'slide', slides[j], board(slides[j]['now'])))
            self.eseq.append((f'e{j + 1}', 'round', r, board(r['after'])))
        if len(E['rounds']) in slides:
            j = len(E['rounds'])
            self.eseq.append((f'es{j}', 'slide', slides[j], board(slides[j]['now'])))
        for key, _kind, _rec, st in self.eseq:
            raw[key] = lanes_of(st)
            vias[key] = [(k.split('|')[0], x, y) for k, (x, y) in st['via'].items()]
        self.elast = self.eseq[-1][0]

    def _copper(self):
        S = self.S
        run = set(S.nets)
        self.base_c = copper(S.base, run)
        self.fo_c = copper(S.fo, run)
        self.seq_c = copper(S.seq, run)
        self.human_c = copper(S.human, run) if S.human is not None else None
        # the fanout's changes: stubs moved away (in the round's input, not on its field) and laid
        self.stub_gone = minus(self.base_c[0], self.fo_c[0], _skey)
        self.stub_new = minus(self.fo_c[0], self.base_c[0], _skey)
        vkey = lambda v: (round(v[0] * 1000), round(v[1] * 1000), v[3])
        self.via_gone = minus(self.base_c[1], self.fo_c[1], vkey)
        self.via_new = minus(self.fo_c[1], self.base_c[1], vkey)
        self.stub_kept = minus(self.fo_c[0], self.stub_new, _skey)
        self.via_kept = minus(self.fo_c[1], self.via_new, vkey)
        # the routed copper: what the route added to the fanout, per lane
        rs = minus(self.seq_c[0], self.fo_c[0], _skey)
        rv = minus(self.seq_c[1], self.fo_c[1], vkey)
        self.routed = {n: ([s for s in rs if S.lane_of.get(s[6]) == n], [v for v in rv if S.lane_of.get(v[3]) == n])
                       for n in self.M}
        others = set(n.name.split('/')[-1] for n in S.fo.nets.values()) - run
        # (every other net's copper -- less what lies wholly off the canvas, which no frame draws)
        x0_, y0_ = -self.ox / self.sc - 1, -self.oy / self.sc - 1
        x1_, y1_ = (W - self.ox) / self.sc + 1, (H - self.oy) / self.sc + 1
        os_, ov_ = copper(S.fo, others)
        self.other_c = ([s for s in os_ if not (max(s[0], s[2]) < x0_ or min(s[0], s[2]) > x1_ or max(s[1], s[3]) < y0_
                                                or min(s[1], s[3]) > y1_)],
                        [v for v in ov_ if x0_ <= v[0] <= x1_ and y0_ <= v[1] <= y1_])
        # the source-side and destination-side halves of the new stubs
        DB = S.Gt['DB']
        near_dst = lambda x, y: DB[0] - 1.5 <= x <= DB[2] + 1.5 and DB[1] - 1.5 <= y <= DB[3] + 1.5
        self.teeth_new = [s for s in self.stub_new if not near_dst(s[0], s[1])]
        self.berths_new = [s for s in self.stub_new if near_dst(s[0], s[1])]
        self.tvia_new = [v for v in self.via_new if not near_dst(v[0], v[1])]
        self.bvia_new = [v for v in self.via_new if near_dst(v[0], v[1])]
        moved = sorted({s[6] for s in self.stub_gone} | {s[6] for s in self.teeth_new})
        self.moved_teeth = sorted({S.lane_of.get(m, m) for m in moved})
        # the numbers of the result, counted as whole_route.py counts them
        self.vias_ours = len(self.seq_c[1])
        self.mm_ours = copper_len(self.seq_c[0])
        if self.human_c:
            self.vias_human = len(self.human_c[1])
            self.mm_human = copper_len(self.human_c[0])

    # -------------------------------------------------------------- the group's ends
# =============================================================================== drawing
class Canvas:
    def __init__(self, film, base):
        from PIL import ImageDraw
        self.f = film
        self.img = base.copy()
        self.d = ImageDraw.Draw(self.img)
        self.clipped = False

    def clip(self):
        """the board's overlays end at its panel: everything outside it painted over, once a frame, before the
        panels and cards are drawn"""
        if self.clipped:
            return
        self.clipped = True
        for box in ((0, 0, W, BOARD[1]), (0, BOARD[3], W, H), (0, 0, BOARD[0], H), (BOARD[2], 0, W, H)):
            self.d.rectangle([v * SS for v in box], fill=BG)

    # ---------------------------------------------------------------- primitives (1x coordinates in, SS drawn)
    def text(self, x, y, s, px=20, col=TEXT, bold=False, mono=False, anchor='la'):
        self.d.text((x * SS, y * SS), s, font=font(px * SS, bold, mono), fill=col, anchor=anchor)

    def tlen(self, s, px=20, bold=False, mono=False):
        return font(px * SS, bold, mono).getlength(s) / SS

    def wrap(self, s, px, width, bold=False):
        out, cur = [], ''
        for w in s.split(' '):
            t = (cur + ' ' + w).strip()
            if self.tlen(t, px, bold) > width and cur:
                out.append(cur)
                cur = w
            else:
                cur = t
        return out + ([cur] if cur else [])

    def rect(self, box, fill=None, outline=None, width=1, r=0):
        b = [v * SS for v in box]
        if r:
            self.d.rounded_rectangle(b, radius=r * SS, fill=fill, outline=outline, width=int(width * SS))
        else:
            self.d.rectangle(b, fill=fill, outline=outline, width=int(width * SS))

    def card(self, box, alpha=0.86, border=(70, 78, 92)):
        from PIL import Image
        self.clip()
        b = tuple(int(v * SS) for v in box)
        reg = self.img.crop(b)
        self.img.paste(Image.blend(reg, Image.new('RGB', reg.size, PANEL), alpha), b[:2])
        self.rect(box, outline=border, width=1, r=8)

    def line(self, pts, col, w=1.0):
        self.d.line([(x * SS, y * SS) for x, y in pts], fill=col, width=max(1, int(round(w * SS))), joint='curve')

    # ---------------------------------------------------------------- board-space primitives
    def wline(self, pts, col, w_px, joint=True):
        f = self.f
        P = [f.X(x, y) for x, y in pts]
        if len(P) >= 2:
            self.d.line(P, fill=col, width=max(1, int(round(w_px * SS))), joint='curve' if joint else None)

    def wring(self, x, y, r_mm, col, w_px=1.5, fill=None):
        cx, cy = self.f.X(x, y)
        r = max(1.5 * SS, r_mm * self.f.sc * SS)
        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=col, width=max(1, int(w_px * SS)), fill=fill)

    def wdot(self, x, y, r_px, col):
        cx, cy = self.f.X(x, y)
        r = r_px * SS
        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=col)

    def wtext(self, x, y, s, px=12, col=TEXT, anchor='la', bold=False):
        cx, cy = self.f.X(x, y)
        self.d.text((cx, cy), s, font=font(px * SS, bold), fill=col, anchor=anchor)

    def lanes(self, st, alpha=1.0, w=2.6, only=None, dim=0.0, ribbon=False, hl=None):
        """lanes of a state {n: (points, bits)} -- B under F, pairs on a ribbon; `only` lanes at full strength,
        the rest at `dim`"""
        f = self.f
        prs = f.S.pairs
        order = [n for n in f.M if n in st]
        a_of = lambda n: alpha * (1.0 if only is None or n in only else dim)
        if ribbon:
            for n in order:
                if n in prs and a_of(n) > 0.02:
                    P = st[n][0]
                    wr = (f.rules['PP'] + f.rules['TW']) * f.sc
                    self.d.line([f.X(x, y) for x, y in P], fill=mix(BODY, PAIR_RIB, a_of(n)),
                                width=max(1, int(wr * SS)), joint='curve')
        for layer in f.order:
            for n in order:
                a = a_of(n)
                if a <= 0.02:
                    continue
                P, bits = st[n]
                if layer not in bits:
                    continue
                col = mix(BODY, f.col[layer], a)
                ww = w * (1.6 if hl and n in hl else 1.0)
                j0 = None
                for j in range(len(bits) + 1):
                    on = j < len(bits) and bits[j] == layer
                    if on and j0 is None:
                        j0 = j
                    elif not on and j0 is not None:
                        self.wline(P[j0:j + 1], col, ww)
                        j0 = None

    def vias(self, vs, alpha=1.0, only=None, dim=0.0, r_mm=None):
        """a plan's vias: each a ring split in the two layers it joins where the scale allows (at a plan's own
        place), else white"""
        f = self.f
        r = (r_mm if r_mm is not None else f.rules['via'] / 2)
        vp = getattr(f, 'vpair', {})
        for n, x, y in vs:
            a = alpha * (1.0 if only is None or n in only else dim)
            if a > 0.02:
                lp = vp.get((n, round(float(x), 2), round(float(y), 2)))
                if lp and r * f.sc >= 3:
                    cx, cy = f.X(x, y)
                    R = r * f.sc * SS
                    bb = [cx - R, cy - R, cx + R, cy + R]
                    self.d.arc(bb, 90, 270, fill=mix(BODY, layer_col(lp[0]), a), width=int(2.2 * SS))
                    self.d.arc(bb, 270, 450, fill=mix(BODY, layer_col(lp[1]), a), width=int(2.2 * SS))
                else:
                    self.wring(x, y, r, mix(BODY, VIA_COL, a), 1.6)

    def segs(self, segs, alpha=1.0, true_width=True, w_px=2.0, col=None):
        f = self.f
        for layer in _LAYERS:
            mine = [s for s in segs if s[5] == layer]
            if not mine:
                continue
            c = mix(BODY, col or layer_col(layer), alpha)
            for s in mine:
                w = s[4] * f.sc if true_width else w_px
                self.d.line([f.X(s[0], s[1]), f.X(s[2], s[3])], fill=c, width=max(1, int(round(w * SS))))
                if true_width:
                    for (x, y) in ((s[0], s[1]), (s[2], s[3])):
                        cx, cy = f.X(x, y)
                        r = w * SS / 2
                        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=c)

    def cvias(self, vias, alpha=1.0, plain=False):
        """vias of copper: each a ring split in the two layers it joins (the top and the bottom of those its net's
        copper meets it on) where the scale allows, else grey; `plain` grey always"""
        f = self.f
        for x, y, size, _n in vias:
            cx, cy = f.X(x, y)
            r = size / 2 * f.sc * SS
            r2 = r * 0.55
            lp = None if plain else getattr(f, 'cvpair', {}).get((round(x, 3), round(y, 3)))
            if lp and r >= 4 * SS:
                bb = [cx - r, cy - r, cx + r, cy + r]
                self.d.arc(bb, 90, 270, fill=mix(BODY, layer_col(lp[0]), alpha), width=max(1, int(r - r2)))
                self.d.arc(bb, 270, 450, fill=mix(BODY, layer_col(lp[1]), alpha), width=max(1, int(r - r2)))
            else:
                self.d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=mix(BODY, (200, 200, 200), alpha))
            self.d.ellipse([cx - r2, cy - r2, cx + r2, cy + r2], fill=mix(BODY, (30, 30, 30), alpha))

    def obst(self, segs, alpha=0.15):
        """another net's copper: an obstacle, whatever its layer -- one grey, faint"""
        self.segs(segs, alpha=alpha, col=OBST_C)


def morph(A, B, t):
    """two resampled states, blended point for point (the layer of the nearer end)"""
    out = {}
    for n in A:
        if n not in B:
            continue
        (PA, bA), (PB, bB) = A[n], B[n]
        out[n] = (PA + (PB - PA) * t, bA if t < 0.5 else bB)
    return out


def morph_vias(VA, VB, t):
    """two via lists blended: each lane's vias matched in order along x; the unmatched fade (alpha returned)"""
    ga, gb = collections.defaultdict(list), collections.defaultdict(list)
    for n, x, y in VA:
        ga[n].append((x, y))
    for n, x, y in VB:
        gb[n].append((x, y))
    out = []
    for n in set(ga) | set(gb):
        a, b = sorted(ga[n]), sorted(gb[n])
        for j in range(max(len(a), len(b))):
            if j < len(a) and j < len(b):
                out.append((n, lerp(a[j][0], b[j][0], t), lerp(a[j][1], b[j][1], t), 1.0))
            elif j < len(a):
                out.append((n, a[j][0], a[j][1], 1.0 - t))
            else:
                out.append((n, b[j][0], b[j][1], t))
    return out


# =============================================================================== the braid panel
_STRANDS = {}


def braid_strands(film, plan, w=0.11):
    key = id(plan)
    if key in _STRANDS and _STRANDS[key][0] is plan:
        return _STRANDS[key][1]
    out = _braid_strands(film, plan, w)
    if plan in film.plans or plan is film.final or plan is film.root:
        _STRANDS[key] = (plan, out)
    return out


def _braid_strands(film, plan, w=0.11):
    """every lane's strand: u samples, y (rank) at each, layer bit at each -- a strand's rank is its launch rank
    plus a ramp of one rank at each of its crossings (down past a lane launched south of it, up past one launched
    north), so the strands are a consistent permutation everywhere"""
    T = film.S.T
    per = collections.defaultdict(list)
    li = film.li
    for k, u in plan.cross.items():
        a, b = tuple(k)
        per[a].append((u, 1 if li[a] < li[b] else -1))
        per[b].append((u, 1 if li[b] < li[a] else -1))
    out = {}
    for n in film.M:
        u0, u1 = T['entry'][n], T['end'][n]
        us = np.arange(u0, u1 + 1e-9, 0.025)
        if us[-1] < u1:
            us = np.append(us, u1)
        y = np.full(len(us), float(li[n]))
        for (ux, sg) in per[n]:
            y += sg * np.clip((us - ux) / (2 * w) + 0.5, 0.0, 1.0)
        ch = np.array(plan.changes.get(n, []), float)
        rl = plan.run_layers(n)
        if rl:
            # (more layers than two: the run's own layer, between the changes)
            bits = np.asarray(rl, int)[np.minimum(np.searchsorted(ch, us, side='left'), len(rl) - 1)]
        else:
            bits = film.tl[n] ^ (np.searchsorted(ch, us, side='left') & 1) if len(ch) else np.full(len(us), film.tl[n])
        out[n] = (us, y, bits)
    return out


def magnify_view(box, view, title):
    """the magnifier's world view: `view`'s centre and width, its height the box's own aspect"""
    bx0, by0, bx1, by1 = box[0] + 6, box[1] + (26 if title else 6), box[2] - 6, box[3] - 6
    cx, cy, hw = (view[0] + view[2]) / 2, (view[1] + view[3]) / 2, (view[2] - view[0]) / 2
    hh = hw * (by1 - by0) / (bx1 - bx0)
    return (cx - hw, cy - hh, cx + hw, cy + hh)


def magnify(C, film, box, view, draw_fn, title=None, frame=True):
    """a magnifier: a region of the board drawn into `box` on an image of its own (so it clips itself) -- its pads,
    then draw_fn(draw, Z, s): Z maps board mm to the magnifier's pixels, s its pixels per mm (both supersampled)"""
    from PIL import Image, ImageDraw
    C.card(box, alpha=0.95)
    view = magnify_view(box, view, title)
    bx0, by0, bx1, by1 = box[0] + 6, box[1] + (26 if title else 6), box[2] - 6, box[3] - 6
    wpx, hpx = int((bx1 - bx0) * SS), int((by1 - by0) * SS)
    s = wpx / (view[2] - view[0])
    img = Image.new('RGB', (wpx, hpx), BODY)
    d = ImageDraw.Draw(img)
    Z = lambda x, y: ((x - view[0]) * s, (y - view[1]) * s)
    for fp in film.S.fo.footprints.values():
        for p in fp.pads:
            if view[0] - 1 < p.global_x < view[2] + 1 and view[1] - 1 < p.global_y < view[3] + 1 and p.pad_type != 'np_thru_hole':
                (x0, y0), (x1, y1) = Z(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2), Z(p.global_x + p.size_x / 2, p.global_y + p.size_y / 2)
                if (p.shape or '').lower() == 'circle':
                    d.ellipse([x0, y0, x1, y1], fill=(150, 131, 75))
                else:
                    d.rounded_rectangle([x0, y0, x1, y1], radius=min(x1 - x0, y1 - y0) * 0.25, fill=(150, 131, 75))
    draw_fn(d, Z, s)
    C.img.paste(img, (int(bx0 * SS), int(by0 * SS)))
    if title:
        C.text(box[0] + 12, box[1] + 6, title, 13, TEXT)
    if frame:
        (a0, b0), (a1, b1) = film.X(view[0], view[1]), film.X(view[2], view[3])
        if BOARD[0] * SS <= a0 and a1 <= BOARD[2] * SS:
            C.d.rectangle([a0, b0, a1, b1], outline=(200, 204, 212), width=2 * SS)
    return view


def funnel(C, film, a=1.0):
    """the braid's u against the board's: the magnified trunk as a funnel from the board's panel to the braid's"""
    f = film
    y0, y1 = BOARD[3], BRAID[1]
    bx0, bx1 = f.board_x(f.ku[1]), f.board_x(f.ku[2])
    C.d.polygon([(bx0 * SS, y0 * SS), (bx1 * SS, y0 * SS), (f.kx[2] * SS, y1 * SS), (f.kx[1] * SS, y1 * SS)],
                fill=mix(BG, (40, 44, 34), a))
    for u, x in zip(f.ku, f.kx):
        C.line([(f.board_x(u), y0), (x, y1)], mix(BG, (110, 104, 70), a), 1)
    C.line([(bx0, y0 - 3), (bx0, y0), (bx1, y0), (bx1, y0 - 3)], mix(BG, (200, 204, 212), a), 1.5)
    C.text((f.kx[1] + f.kx[2]) / 2, (y0 + y1) / 2, f'the trunk between the arrays, magnified x{f.mag:.1f}', 12,
           mix(BG, (200, 190, 130), a), anchor='mm')


def draw_braid(C, film, plan, alpha=1.0, cursor=None, cuts=None, labels=True, hl=None, marks=True, vias_alpha=1.0):
    f = film
    T = f.S.T
    C.card(BRAID, alpha=0.92)
    funnel(C, f)
    st = braid_strands(f, plan)
    X = f.bx
    # the face band: no crossing and no change there
    xb0, xb1 = X(T['S_FACE']), X(T['BAND'])
    C.rect((xb0, BRAID[1] + 4, xb1, BRAID[3] - 4), fill=(34, 38, 46))
    C.text((xb0 + xb1) / 2, BRAID[1] + 6, 'face band', 11, DIM, anchor='ma')
    xh = X(T['Hn'][next(iter(T['Hn']))]) if T['Hn'] else X(f.S.Gt['H0'])
    C.line([(xh, BRAID[1] + 16), (xh, BRAID[3] - 4)], (70, 76, 88), 1)
    C.text(xh + 4, BRAID[1] + 6, 'rings (handoff)', 11, DIM)
    # u ticks
    for u in range(int(math.ceil(f.u0)), int(f.u1) + 1):
        x = X(u)
        C.line([(x, BRAID[3] - 6), (x, BRAID[3] - 2)], (90, 96, 108), 1)
        if u % 5 == 0:
            C.text(x, BRAID[3] - 7, f'u = {u} mm', 10, DIM, anchor='mb')
    if cuts:
        for (n, ulo, uhi, kind) in cuts:
            if n not in st:
                continue
            y = f.rank_y(float(np.interp((ulo + uhi) / 2, st[n][0], st[n][1])))
            col = (200, 204, 212) if kind == 'island' else (140, 145, 155)
            C.rect((X(ulo), y - 4, X(uhi), y + 4), outline=col, width=1.5)
    for layer in f.order:
        for n in f.M:
            us, y, bits = st[n]
            if layer not in list(bits):
                continue
            a = alpha * (1.0 if not hl or n in hl else 0.25)
            col = mix(PANEL, f.col[layer], a)
            pts = [(X(u), f.rank_y(r)) for u, r in zip(us, y)]
            j0 = None
            for j in range(len(bits) + 1):
                on = j < len(bits) and bits[j] == layer
                if on and j0 is None:
                    j0 = j
                elif not on and j0 is not None:
                    C.line(pts[max(0, j0 - 1):j + 1] if j0 else pts[j0:j + 1], col, 1.8 if n not in f.S.pairs else 3.2)
                    j0 = None
    # ends, labels, vias
    for n in f.M:
        us, y, _b = st[n]
        x0, y0 = X(us[0]), f.rank_y(y[0])
        C.d.ellipse([(x0 - 2.5) * SS, (y0 - 2.5) * SS, (x0 + 2.5) * SS, (y0 + 2.5) * SS], fill=mix(PANEL, TEXT, alpha))
        x1, y1 = X(us[-1]), f.rank_y(y[-1])
        C.d.ellipse([(x1 - 2.5) * SS, (y1 - 2.5) * SS, (x1 + 2.5) * SS, (y1 + 2.5) * SS], fill=mix(PANEL, TEXT, alpha))
        if labels:
            C.text(x0 - 5, y0, n, 10, mix(PANEL, PAIR_COL if n in f.S.pairs else DIM, alpha), anchor='rm')
    if marks:
        for n in f.M:
            us, y, _b = st[n]
            for c in plan.changes.get(n, []):
                r = float(np.interp(c, us, y))
                x, yy = X(c), f.rank_y(r)
                R = 4.2
                C.d.ellipse([(x - R) * SS, (yy - R) * SS, (x + R) * SS, (yy + R) * SS],
                            outline=mix(PANEL, VIA_COL, alpha * vias_alpha), width=int(1.6 * SS))
    if cursor is not None:
        x = X(cursor)
        C.line([(x, BRAID[1] + 14), (x, BRAID[3] - 8)], MOVED_C, 1.2)
    return st


# =============================================================================== the scenes
class Scene:
    def __init__(self, key, stage, secs, fn, captions, says=(), cues=()):
        self.key, self.stage, self.secs, self.fn, self.captions = key, stage, secs, fn, captions
        # (the sound, --sound: the scene's narration [(t, words[, t_end])], each line spoken from its moment t of the
        # scene and done by its t_end where what it speaks of leaves the screen there, and its cues [(t, effect[, x[,
        # t_end]])], each a thing the scene draws at t -- whole_movie_sound.py)
        self.says, self.cues = list(says), list(cues)
        self.knots = None           # (film seconds into the scene, t) where the narration's pace was fitted

    @property
    def span(self):
        """the scene's length on film: its own, or with the narration fitted (whole_movie_sound.fit) the longer"""
        return self.knots[-1][0] if self.knots else self.secs

    def at(self, s):
        """the scene's moment t (0 to 1) s seconds into it on film"""
        if not self.knots:
            return min(1.0, s / self.secs)
        return float(np.interp(s, [k[0] for k in self.knots], [k[1] for k in self.knots]))


_SAID = {}          # (each name as the narration has said it: how it is written -- None where two are said alike)


def _said(words, name):
    """`words`, noted as the way `name` is said (written)"""
    _SAID[words] = name if _SAID.get(words, name) == name else None
    return words


def spoken(name):
    """a part's or a net's name as the narration says it: letter by letter, its numbers whole (AB12: A B 12)"""
    return _said(' '.join(re.findall(r'\d+|[A-Za-z]', name)) or name, name)


def written(line):
    """a line of the narration as its caption: every name in it as the board writes it, not letter by letter"""
    for w in sorted(_SAID, key=len, reverse=True):
        if _SAID[w] and _SAID[w] != w:
            line = re.sub(rf'(?<![A-Za-z0-9]){re.escape(w)}(?![A-Za-z0-9])', lambda _m, w=w: _SAID[w], line)
    return line


# a part's kind by its reference's letters, as a person names a list of parts
PART_KINDS = {'C': 'capacitor', 'R': 'resistor', 'RN': 'resistor pack', 'RP': 'resistor pack', 'L': 'inductor',
              'U': 'chip', 'J': 'connector', 'P': 'connector', 'D': 'diode', 'Q': 'transistor', 'TP': 'test point',
              'Y': 'crystal', 'X': 'crystal', 'FB': 'ferrite bead'}
PART_NAMED = ('chip', 'connector')     # (kinds named first, where names are spoken at all: what a bus is known by)


def part_kind(ref):
    """the kind of the part REF by its letters (C12: capacitor); one of no kind known: part"""
    m = re.match(r'[A-Za-z]+', ref or '')
    return PART_KINDS.get(m.group(0).upper(), 'part') if m else 'part'


def spoken_parts(refs, most=2, rest=None):
    """a list of parts as a person says it, never reading more than MOST references aloud: the parts by kind, a kind
    by its count and name (16 capacitors, a resistor). References are said only for a list of MOST parts or fewer (R 1
    and C 3), for a chip or a connector kind of one or two (U 3 and U 4: what a bus is known by), and for a list of one
    kind of one or two -- MOST named in all, chips and connectors first. The named first, then the kinds in the order
    they first come, joined as speech joins them (8 diodes; J 1 and 16 capacitors; 6 capacitors and 2 resistors) --
    or, given REST, the named and the counted joined by it (J 1 with 16 capacitors)"""
    by = {}
    for r_ in refs:
        if r_ and r_ not in by.get(part_kind(r_), []):
            by.setdefault(part_kind(r_), []).append(r_)
    n_all = sum(len(v) for v in by.values())
    left, named = most, set()
    for k in sorted(by, key=lambda k: (k not in PART_NAMED, list(by).index(k))):
        if len(by[k]) <= min(2, left) and (n_all <= most or k in PART_NAMED or len(by) == 1):
            named.add(k)
            left -= len(by[k])
    def joined(xs):
        return xs[0] if len(xs) == 1 else ', '.join(xs[:-1]) + ' and ' + xs[-1] if xs else ''
    nm_ = [spoken(r_) for k in by if k in named for r_ in by[k]]
    ct_ = [(f'{"an" if k[0] in "aeiou" else "a"} {k}' if len(by[k]) == 1 else f'{len(by[k]):,} {k}s')
           for k in by if k not in named]
    return f'{joined(nm_)}{rest}{joined(ct_)}' if rest and nm_ and ct_ else joined(nm_ + ct_)


def spoken_bus(name):
    """a bus as the narration says it: by its parts (a bus named for them, J1+C5+C6+...: J 1 with 16 capacitors)"""
    return (_said(spoken_parts(re.split(r'[+_,\s]+', name.strip()), rest=' with '), bus_name(name))
            if re.search(r'[+_,\s]', name.strip()) else spoken(name))


def say_bus(buses, name):
    """the bus `name` of the group `buses` (group_buses) as the narration says it: one from chip to chip by both its parts"""
    return _said(' to '.join(spoken_bus(r_) for r_ in buses[name]), name) if goes_on(buses, name) else spoken_bus(name)


def bus_name(name):
    """a bus as a picture names it, by its destination: a part by its reference, a row of small parts by its first and
    its last (J1+C5+C6+C7: J1, C5-C7)"""
    by = {}
    for r_ in re.split(r'[+_,\s]+', name.strip()):
        by.setdefault(re.match(r'[A-Za-z]*', r_).group(0), []).append(r_)
    out = []
    for refs in by.values():
        refs = sorted(dict.fromkeys(refs), key=lambda r_: [int(q) if q.isdigit() else q for q in re.split(r'(\d+)', r_)])
        out += refs if len(refs) <= 2 else [f'{refs[0]}-{refs[-1]}']
    return ', '.join(out)


# ------------------------------------------------------------------------------- the 2-D geometry's scenes
EVC = {'vhop': (240, 240, 240), 'bulge': (175, 180, 190), 'pull': (125, 130, 140)}   # an event's grey, by its kind
SHORT_C, TIGHT_C = (255, 255, 255), (175, 180, 190)


def embed_scenes(film, sc, draw_fanout, forces, P2):
    """the scenes of the round's 2-D geometry (whole_embed), appended to sc: the frame geometry's layout it starts
    from, its cells, the lanes' own points, the rounds, a closer look at one event of each kind the rounds had, and
    what stands at the end. Every number, place and layout drawn is the stage's own (_trace_embed); a move between two
    of its layouts is drawn as a blend of the two"""
    S, E, Gt = film.S, film.S.Et, film.S.Gt
    ER, rl, seq = E['rounds'], E['rules'], film.eseq
    NR = len(ER)
    sidx = {s[0]: i for i, s in enumerate(seq)}
    nlay = len(E['layers'])
    BP = lambda p: film.mp.pt(p[0], p[1])                  # a recorded point in the board's frame
    bname = lambda L: film.LN[film.ebit[L]]                # a layer of the record as the board names it
    lane_of = lambda key: key.split('|')[0]
    CELLC = [mix(BODY, film.col[b], 0.6) for b in film.ebit] + [(170, 170, 178)]
    VL = len(film.emesh) - 1                               # (the vias' own cells: the last mesh)
    prs = set(S.pairs)
    boxA = (BRAID[0], BRAID[1], BRAID[0] + 620, BRAID[3])
    boxB = (BRAID[0] + 640, BRAID[1], BRAID[0] + 1260, BRAID[3])
    boxT = (BRAID[0] + 1280, BRAID[1], BRAID[2], BRAID[3])
    asp = (boxA[3] - boxA[1] - 32) / (boxA[2] - boxA[0] - 12)          # a titled magnifier's height over its width
    win = lambda c, w: (c[0] - w / 2, c[1] - w * asp / 2, c[0] + w / 2, c[1] + w * asp / 2)
    mesh_px = [np.array([film.X(x, y) for x, y in V], float).reshape(-1, 2) for V, _T in film.emesh]

    def draw_cells(C, L, a, upto=1.0):
        """mesh L's cells on the board (each layer's, then the vias' own): the ones left of `upto` of the panel"""
        if a <= 0.02 or upto <= 0:
            return
        px, T_ = mesh_px[L], film.emesh[L][1]
        col = mix(BODY, CELLC[L], a)
        lim = (BOARD[0] + (BOARD[2] - BOARD[0]) * upto) * SS
        for i, j, k in T_:
            if (px[i][0] + px[j][0] + px[k][0]) / 3 <= lim:
                C.d.line([tuple(px[i]), tuple(px[j]), tuple(px[k]), tuple(px[i])], fill=col, width=SS)

    def facts(C, box, title, lines, a=1.0):
        C.card(box, alpha=0.95)
        C.text(box[0] + 14, box[1] + 10, title, 17, mix(PANEL, ACCENT, a), bold=True)
        y = box[1] + 40
        for ln, col in lines:
            for w_ in C.wrap(ln, 14, box[2] - box[0] - 28):
                if nlay > 2 and y > box[3] - 20:
                    return                  # (more layers than two, more lines: the card holds what fits)
                C.text(box[0] + 14, y, w_, 14, mix(PANEL, col, a))
                y += 19
            y += 4

    def busiest(pts, w, h):
        """the middle of the w x h window that holds the most of pts"""
        P = np.asarray(pts, float).reshape(-1, 2)
        if not len(P):
            return ((film.view[0] + film.view[2]) / 2, (film.view[1] + film.view[3]) / 2)
        keys, cnt = np.unique(np.round(P / 0.5).astype(int), axis=0, return_counts=True)
        inside = lambda c: (np.abs(P[:, 0] - c[0]) < w / 2) & (np.abs(P[:, 1] - c[1]) < h / 2)
        best = max((tuple(k * 0.5) for k in keys[np.argsort(-cnt)[:40]]), key=lambda c: int(inside(c).sum()))
        near = P[inside(best)]
        return (float(near[:, 0].mean()), float(near[:, 1].mean()))

    def close(C, box, view, st, title, L=None, vcells=False, hl=None, hlv=(), pts=True, marks=None, dim=0.6):
        """the 2-D geometry up close in `box`: mesh L's cells (the vias' own with `vcells`), every run of the stand
        `st` at its copper's width and the vias at theirs; the runs `hl` (None: every run) and the vias `hlv` lit, the
        runs of `hl` with their own points (white squares on cell edges, yellow dots free); then marks(d, Z, s, st)"""
        TW_, PP_ = rl['TW'], rl['PP']
        view_ = magnify_view(box, view, bool(title))

        def draw(d, Z, s):
            v = view_
            for Lc in ([L] if L is not None else []) + ([VL] if vcells else []):
                V, T_ = film.emesh[Lc]
                tri = V[T_]
                lo, hi = tri.min(axis=1), tri.max(axis=1)
                keep = ~((hi[:, 0] < v[0]) | (lo[:, 0] > v[2]) | (hi[:, 1] < v[1]) | (lo[:, 1] > v[3]))
                col = mix(BODY, CELLC[Lc], 0.95)
                for t3 in tri[keep]:
                    q = [Z(*p) for p in t3]
                    d.line(q + [q[0]], fill=col, width=int(1.5 * SS))
            for bit in film.order:
                for key, xy in st['xy'].items():
                    Lr, lead, tail = film.erun[key]
                    if film.ebit[Lr] != bit:
                        continue
                    A = np.asarray(xy, float)
                    if A[:, 0].max() < v[0] - 1 or A[:, 0].min() > v[2] + 1 or A[:, 1].max() < v[1] - 1 \
                            or A[:, 1].min() > v[3] + 1:
                        continue
                    n = lane_of(key)
                    line = ([lead] if lead and key.endswith('|0') else []) + list(xy) \
                        + ([tail] if tail and f'{n}|{int(key.split("|")[1]) + 1}' not in st['xy'] else [])
                    a_ = (1.0 if (hl is None or key in hl) else dim) * (0.62 if n in prs else 1.0)
                    d.line([Z(*p) for p in line], fill=mix(BODY, film.col[bit], a_),
                           width=max(1, int((PP_ + TW_ if n in prs else TW_) * s)), joint='curve')
            if pts:
                r = max(3.0 * SS, 0.022 * s)
                for key in hl or ():
                    for (x, y), k in zip(st['xy'].get(key, [])[1:-1], st['kind'].get(key, '')):
                        if not (v[0] < x < v[2] and v[1] < y < v[3]):
                            continue
                        cx, cy = Z(x, y)
                        if k == 'P':
                            d.rectangle([cx - r, cy - r, cx + r, cy + r], fill=(250, 250, 250), outline=(20, 20, 20))
                        elif k == 'F':
                            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(150, 156, 166), outline=(20, 20, 20))
                        elif k == 'D':                      # (the end of a pair's dive: a diamond)
                            d.polygon([(cx, cy - 1.4 * r), (cx + 1.4 * r, cy), (cx, cy + 1.4 * r), (cx - 1.4 * r, cy)],
                                      fill=PAIR_COL, outline=(20, 20, 20))
                        else:
                            d.line([cx - 2 * r, cy - 2 * r, cx + 2 * r, cy + 2 * r], fill=SHORT_C, width=2 * SS)
                            d.line([cx - 2 * r, cy + 2 * r, cx + 2 * r, cy - 2 * r], fill=SHORT_C, width=2 * SS)
            rv = E['via_size'] / 2 * s
            for key, (x, y) in st['via'].items():
                if v[0] - 0.5 < x < v[2] + 0.5 and v[1] - 0.5 < y < v[3] + 0.5:
                    on = key in hlv
                    # (a pair's via is its barrels, one a leg, either side of the pair's line; a crossover's two stand
                    # on one side of the pair, and the stage keeps room for them on either: both sides hollow)
                    bl = st['barrel'].get(key) or [(x, y)]
                    for bx, by in bl:
                        cx, cy = Z(bx, by)
                        d.ellipse([cx - rv, cy - rv, cx + rv, cy + rv], fill=None if len(bl) > 2 else (58, 58, 62),
                                  outline=(255, 255, 255) if on else (200, 204, 212), width=int((3 if on else 1.5) * SS))
            if marks:
                marks(d, Z, s, st)
        magnify(C, film, box, view, draw, title)

    def blend(A, B, t, view):
        """the stand between two, for the runs near `view`: each run's line blended point for point along its
        length, each via likewise (its points' kinds left out: they are one stand's or the other's)"""
        if t <= 0:
            return A
        if t >= 1:
            return B
        xy = {}
        for k, a in A['xy'].items():
            b = B['xy'].get(k, a)
            pa = np.asarray(a, float)
            if pa[:, 0].max() < view[0] - 2 or pa[:, 0].min() > view[2] + 2 or pa[:, 1].max() < view[1] - 2 \
                    or pa[:, 1].min() > view[3] + 2:
                continue
            n = 6 * max(len(a), len(b), 2)
            qa, _ = resample(a, [0] * (len(a) - 1), n)
            qb, _ = resample(b, [0] * (len(b) - 1), n)
            xy[k] = [tuple(q) for q in qa + (qb - qa) * t]
        via = {k: (lerp(a[0], B['via'][k][0], t), lerp(a[1], B['via'][k][1], t)) for k, a in A['via'].items()}
        # (a pair's barrels move with its via; where its heading turns between the two stands, they turn at the half)
        bar = {k: [(q[0] - A['via'][k][0] + via[k][0], q[1] - A['via'][k][1] + via[k][1]) for q in a] if t < 0.5 else
                  [(q[0] - B['via'][k][0] + via[k][0], q[1] - B['via'][k][1] + via[k][1]) for q in B['barrel'].get(k, a)]
               for k, a in A['barrel'].items()}
        return {'xy': xy, 'kind': {}, 'via': via, 'cell': A['cell'], 'barrel': bar}

    # ------------------------------------------------------------------ the start: the frame geometry's layout
    npaid = sum(P2.get('paid', {}).values())

    def start(C, t, T_):
        draw_fanout(C, 0.5)
        m = ease(span(t, 0.04, 0.42))
        st = morph(film.st['slots'], film.st['p2'], m)
        vs = morph_vias(film.vias['slots'], film.vias['p2'], m)
        C.lanes(st, w=2.2)
        C.vias([(n, x, y) for n, x, y, al in vs])
        a_f = ease(span(t, 0.52, 0.62))
        if a_f > 0:
            forces(C, [mk for mk in force_marks(film, P2['rows'], st, vs) if mk[0]['paid'] > 1e-4], a_f)
        draw_braid(C, film, film.final, alpha=0.9)
        box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 440, BOARD[1] + 190)
        C.card(box)
        C.text(box[0] + 16, box[1] + 12, 'the start: a layout in the frame', 19, ACCENT, bold=True)
        lines = [f'{P2["nvar"]} offsets: one for each lane at each', f'   column, every {Gt["G"]:.2f} mm along its route',
                 'each via at the place along the route', '   the solve gave it', f'one linear program, {P2["nrow"]} rows',
                 f'{pl(npaid, "rule")} it could not meet (white)' if npaid else 'every rule of its own met']
        for j, ln in enumerate(lines):
            C.text(box[0] + 16, box[1] + 44 + j * 21, ln, 14, TEXT)
    sc.append(Scene('start', 'geometry', 10, start, [
        (0, f'The geometry starts in the frame. ONE linear program gives every lane an offset at every column '
            f'({Gt["G"]:.2f} mm apart) along the trunk and its ring, in the solve\'s order, on its solved layers: the '
            f'order becomes millimetres.'),
        (0.48, 'But there a lane can only shift sideways at its columns, and every via stays at the place along the '
               'route the solve gave it.' + (f' Where that does not fit the board, the program pays ({pl(npaid, "rule")}, '
                                             f'white).' if npaid else '')
               + ' This layout is now only the START of the geometry.')],
        says=[(0, 'The geometry begins in the frame: one linear program turns the order into millimetres.'),
              (0.48, ('But lanes can only shift sideways here, so some rules go unmet, in white.' if npaid else
                      'But lanes can only shift sideways here, and every via stays put.') + ' It is only a start.')],
        cues=[(0.04, 'glide', 0.4, 0.42)] + ([(0.52, 'alert', 0.4)] if npaid else [])))   # (the layout; its paid rules)

    # ------------------------------------------------------------------ the cells
    e0 = seq[0][3]
    L_main = max(range(nlay), key=lambda L: (sum(1 for k_ in e0['xy'] if film.erun[k_][0] == L), -L))
    hots = [BP(q) for r in ER[1:] for q in r['hot']] or [BP(q) for r in ER for q in r['hot']] or list(e0['via'].values())
    cwin = win(busiest(hots, 2.8, 2.8 * asp), 2.8)
    # (...and a wider one for the cells: about the pad of another part the most of the start's lanes pass by)
    part = [((x0 + x1) / 2, (y0 + y1) / 2) for (x0, y0, x1, y1, _ls, lab) in film.efixed if ' ' not in lab]
    lane_xy = np.array([q for xy in e0['xy'].values() for q in xy], float).reshape(-1, 2)
    by = lambda c: int(((np.abs(lane_xy[:, 0] - c[0]) < 3.0) & (np.abs(lane_xy[:, 1] - c[1]) < 3.0 * asp)).sum())
    cwide = win(max(part, key=by) if part else busiest(hots, 6.0, 6.0 * asp), 6.0)
    ncell = [len(T_) for _V, T_ in film.emesh]
    nmesh = len(film.emesh)
    m_ = re.search(r'fixed copper: (\d+) piece', ' '.join(E['log'][:3]))
    nfix = int(m_.group(1)) if m_ else len(E['fixed'])
    slot = 0.86 / nmesh

    def cells(C, t, T_):
        draw_fanout(C, 0.5)
        C.lanes(film.st['e0'], alpha=0.45, w=1.6)
        for L in range(nmesh):
            t0 = 0.06 + L * slot
            later = ease(span(t, t0 + slot, t0 + slot + 0.05)) if L < nmesh - 1 else 0.0
            draw_cells(C, L, 0.95 * (1 - later), upto=span(t, t0, t0 + 0.6 * slot))      # (one layer's at a time)
        # (the layers up close two at a time, as the sweep reaches them: the pair of the last layer it has begun)
        p_ = max([L for L in range(nlay) if t >= 0.06 + L * slot] or [0]) // 2
        for box, L in ((boxA, 2 * p_), (boxB, min(2 * p_ + 1, nlay - 1))):
            if t >= 0.06 + L * slot:
                close(C, box, cwide, e0, f'{bname(L)} up close: its free space, cut into cells', L=L, dim=0.3, pts=False,
                      hl=set())
            else:
                C.card(box, alpha=0.95)
        if t >= 0.06 + VL * slot:
            close(C, boxT, cwide, e0, 'the vias\' own free space, up close', vcells=True, dim=0.3, pts=False, hl=set())
        else:
            facts(C, boxT, 'cells', [(f'{nfix} pieces of fixed copper: pads, vias, tracks, the end of every stub', TEXT)]
                  + [(f'{bname(L)}: {ncell[L]} cells', film.col[film.ebit[L]]) for L in range(nlay)
                     if t >= 0.06 + L * slot + 0.6 * slot]
                  + ([('every corner of a cell is a corner of the copper\'s margin: no point stands where nothing is',
                       DIM)] if nlay <= 2 else []))
    # (each layer its share of the sweep: on more layers than two the scene is longer)
    sc.append(Scene('cells', 'geometry', 12 if nmesh <= 3 else 12 + 1.5 * (nmesh - 3), cells, [
        (0, 'The 2-D geometry works in board xy, not in the frame. A lane\'s centre keeps a margin off every piece '
            'of fixed copper: half a track, the clearance, half a grid step. What is left of a layer inside the board '
            'is its FREE SPACE.'),
        (0.06 + 0.3 * slot, 'Each layer\'s free space is cut into triangles whose corners are corners of that margin: '
                            'CELLS (' + ', '.join(f'{bname(L)} {ncell[L]}' for L in range(nlay)) + '). The cells a lane '
                            'passes say which side of each piece of copper it goes -- and nothing more.'),
        (0.06 + VL * slot, f'A via needs its room on every layer at once, so the vias have a free space of their own, '
                           f'cut the same way ({ncell[VL]} cells).')],
        says=[(0, 'Now the geometry works on the board itself. Each layer\'s free space is cut into triangles: cells.'),
              (0.06 + VL * slot, 'Vias need room on every layer at once, so they get cells of their own.')],
        cues=[(0.06 + L * slot, 'sweep', L / max(1, nmesh - 1), 0.06 + L * slot + 0.6 * slot) for L in range(nmesh)]))

    # ------------------------------------------------------------------ the lanes' own points
    kinds0 = ''.join(e0['kind'].values())
    nP, nF, nD = kinds0.count('P'), kinds0.count('F'), kinds0.count('D')
    KINDC = {'P': (250, 250, 250), 'F': (150, 156, 166), 'D': PAIR_COL}
    dots0 = [(k, x, y) for key, xy in e0['xy'].items() for (x, y), k in zip(xy[1:-1], e0['kind'][key])]
    on_layer = [{key for key in e0['xy'] if film.erun[key][0] == L} for L in range(nlay)]
    # (up close, the two layers that carry the most runs -- on two layers, the two)
    two_ = sorted(sorted(range(nlay), key=lambda L: (-len(on_layer[L]), L))[:2]) if nlay > 2 else [0, min(1, nlay - 1)]

    def points(C, t, T_):
        draw_fanout(C, 0.5)
        m = ease(span(t, 0.03, 0.22))
        draw_cells(C, L_main, 0.3)
        C.lanes(morph(film.st['geo'], film.st['e0'], m), w=2.0)
        C.vias(film.vias['e0'] if m > 0.5 else film.vias['geo'])
        a_p = ease(span(t, 0.28, 0.4))
        if a_p > 0:
            for k, x, y in dots0:
                C.wdot(x, y, 1.3, mix(BODY, KINDC.get(k, SHORT_C), a_p))
        for box, L in ((boxA, two_[0]), (boxB, two_[-1])):
            close(C, box, cwin, e0, f'{bname(L)} up close: each run\'s own points', L=L, hl=on_layer[L], pts=a_p > 0.5)
        facts(C, boxT, 'the lanes\' own points', [
            (f'{len(e0["xy"])} runs of {len(film.M)} lanes, {len(e0["via"])} vias', TEXT),
            (f'{nP} points on cell edges (squares): each slides along its edge', TEXT),
            (f'{nF} free points (round): each moves across its lane, inside its cell', TEXT)]
            + ([(f'{nD} ends of a pair\'s dive (diamonds): each a fixed step from the pair\'s via, and moves with it',
                 TEXT)]
               if nD else [])
            + ([('a pair\'s via is two barrels, one a leg; where the pair crosses over, room is kept for them on either '
                 'side of it (hollow)', DIM)] if any(len(v) > 2 for v in e0['barrel'].values()) else []) + [
            (f'{E["nmouth"]} of {2 * len(film.M)} lane ends leave straight through their own stub', DIM)]
            + ([(f'{pl(len(E["breach"]), "breach", "breaches")}: the start crosses copper no free cells lead round', SHORT_C)]
               if E['breach'] else []))
    sc.append(Scene('points', 'geometry', 12, points, [
        (0, 'The start is read onto the cells. A RUN is a lane\'s stretch on one layer, between its ends and its vias. '
            'The chain of cells it crosses says which side of each piece of copper it passes; inside them it is free.'),
        (0.28, f'Each run carries its own points: one where it crosses each cell edge (white, {nP} of them), sliding '
               f'along the edge, and free points between (yellow, {nF}), moving across the lane inside their cell. A '
               f'via is a free point too, in a cell of the vias\' space.'),
        (0.7, 'Where the start stood inside the margin of some copper its line is read out to the free space, the '
              'runs kept in the order they had. And a lane leaves its tooth, and reaches its berth, straight along its '
              'stub.')],
        says=[(0, 'The starting layout is read onto the cells.'),
              (0.28, 'White points slide along cell edges; yellow points move freely inside their cells.'),
              (0.7, 'And each lane leaves and arrives straight along its stub.')],
        cues=[(0.03, 'glide', 0.3, 0.22), (0.28, 'shimmer', 0.7)]))          # (the start read on; its points)

    # ------------------------------------------------------------------ the rounds
    # the film's time for each stand: the first rounds slow (they move the most), a slide a beat of its own
    wts = [6.0 if kind == 'slide' else 4.0 if rec_['it'] <= 3 else 2.0 if rec_['it'] <= 10 else 1.0
           for (_k, kind, rec_, _st) in seq[1:]]
    cumw = np.concatenate([[0.0], np.cumsum(wts)])
    top = max([r['nlive'] for r in ER] + [1])
    slide_at = {s['after']: s for s in E['slides']}
    slid_txt = lambda n: f'{pl(n, "via")} slid along ' + ('its lane' if n == 1 else 'their lanes')
    tot = {k: sum(r[k] for r in ER) for k in ('hops', 'nexc', 'npull')}
    rwin = cwin
    boxR = (BRAID[0] + 1340, BRAID[1], BRAID[2], BRAID[3])
    px_of = lambda pts: [film.X(*BP(q)) for q in pts]
    lit_px = {r['it']: px_of(r['lit']) for r in ER}
    hot_px = {r['it']: px_of(r['hot']) for r in ER}

    def chart(C, done, x0, x1):
        """the rounds as bars, `done` of them run (a fraction: the round under way): the points each round's program
        held and the places that moved in it, and beneath them its events"""
        y0, y1 = BRAID[1] + 50, BRAID[3] - 62
        bw_ = (x1 - x0) / max(1, NR)
        C.rect((x0, BRAID[1] + 12, x0 + 12, BRAID[1] + 24), fill=(96, 104, 118))
        C.text(x0 + 18, BRAID[1] + 10, 'the points a round\'s program holds', 12, DIM)
        C.rect((x0 + 270, BRAID[1] + 12, x0 + 282, BRAID[1] + 24), fill=(200, 204, 212))
        C.text(x0 + 288, BRAID[1] + 10, 'the places that moved in it', 12, DIM)
        C.text(x0 - 8, y0, str(top), 11, DIM, anchor='rm')
        C.text(x0 - 8, y1, '0', 11, DIM, anchor='rm')
        C.line([(x0, y0), (x0, y1), (x1, y1)], (70, 76, 88), 1)
        for row, (kind, lab) in enumerate((('vhop', 'a via changes cell'), ('bulge', 'a point into the next cell'),
                                           ('pull', 'a run pulled taut'))):
            C.text(x0 - 8, y1 + 10 + row * 14, lab, 11, EVC[kind], anchor='rm')
        for j, r in enumerate(ER):
            f = min(1.0, max(0.0, done - j))
            if f <= 0:
                break
            xa, xb = x0 + j * bw_ + 1, x0 + (j + 1) * bw_ - 1
            C.rect((xa, y1 - (y1 - y0) * r['nlive'] / top * f, xb, y1), fill=(96, 104, 118))
            h2 = (y1 - y0) * min(top, len(r['hot'])) / top * f
            if h2 >= 0.5:
                C.rect((xa + (xb - xa) * 0.25, y1 - h2, xb - (xb - xa) * 0.25, y1), fill=(200, 204, 212))
            for row, (kind, cnt) in enumerate((('vhop', r['hops']), ('bulge', r['nexc']), ('pull', r['npull']))):
                if cnt and f >= 1:
                    hh = min(12.0, 2.0 + 2.4 * math.log2(1 + cnt))
                    yb = y1 + 16 + row * 14
                    C.rect((xa, yb - hh, xb, yb), fill=EVC[kind])
        for j in range(0, NR, 10 if NR > 30 else 5 if NR > 10 else 1):
            C.text(x0 + (j + 0.5) * bw_, BRAID[3] - 6, f'round {j + 1}', 10, DIM, anchor='mb')
        for after, s in slide_at.items():
            if done >= after:
                x = x0 + after * bw_
                C.line([(x, y0 - 6), (x, y1 + 46)], MOVED_C, 1.5)
                C.text(x + 5 if after < NR * 0.6 else x - 5, y0 - 2, slid_txt(len(s['vias'])), 12,
                       TEXT, anchor='lt' if after < NR * 0.6 else 'rt')

    def rounds(C, t, T_):
        draw_fanout(C, 0.5)
        u = span(t, 0.04, 0.92)
        if u < 1:
            x = u * cumw[-1]
            i = int(min(len(wts) - 1, np.searchsorted(cumw, x, side='right') - 1))
            f = (x - cumw[i]) / wts[i]
        else:
            i, f = len(wts) - 1, 1.0
        (ka, _ka, _ra, sa), (kb, kind, rec_, sb) = seq[i], seq[i + 1]
        m = ease(span(f, 0.2, 0.8))
        draw_cells(C, L_main, 0.26)
        C.lanes(morph(film.st[ka], film.st[kb], m), w=2.0)
        C.vias([(n, x_, y_) for n, x_, y_, al in morph_vias(film.vias[ka], film.vias[kb], m)])
        done = sum(1 for s_ in seq[1:i + 1] if s_[1] == 'round')
        if kind == 'round':
            a_l = 1 - ease(span(f, 0.55, 1.0))
            c1 = mix(BODY, (235, 238, 245), a_l)
            for (x_, y_) in lit_px[rec_['it']]:
                C.d.rectangle([x_ - SS / 2, y_ - SS / 2, x_ + SS / 2, y_ + SS / 2], fill=c1)
            a_h = ease(span(f, 0.25, 0.5)) * (1 - ease(span(f, 0.85, 1.0)))
            c2 = mix(BODY, (175, 180, 190), a_h)
            if a_h > 0.02:
                for (x_, y_) in hot_px[rec_['it']]:
                    C.d.ellipse([x_ - 1.6 * SS, y_ - 1.6 * SS, x_ + 1.6 * SS, y_ + 1.6 * SS], fill=c2)
                for h in rec_['vhop']:
                    C.wring(*BP(h['to']), 0.22, mix(BODY, EVC['vhop'], a_h), 1.6)
                for b in rec_['bulge']:
                    C.wring(*BP(b['xy']), 0.14, mix(BODY, EVC['bulge'], a_h), 1.4)
                for q in rec_['pulled']:
                    C.wring(*BP(q), 0.14, mix(BODY, EVC['pull'], a_h), 1.4)
            done += f
        else:
            a_s = math.sin(math.pi * span(f, 0.0, 1.0))
            for vk in rec_['vias']:
                p0, p1 = sa['via'][vk], sb['via'][vk]
                C.wline([p0, p1], mix(BODY, MOVED_C, a_s), 2.0)
                C.wring(*p1, 0.4, mix(BODY, MOVED_C, a_s), 2.5)
        C.card((BRAID[0], BRAID[1], boxR[0] - 10, BRAID[3]), alpha=0.95)
        chart(C, done if u < 1 else NR, BRAID[0] + 180, BRAID[0] + 960)
        x0 = BRAID[0] + 990
        if kind == 'round':
            sd = rec_['standing']
            C.text(x0, BRAID[1] + 12, f'round {rec_["it"]} of {NR}', 20, ACCENT, bold=True)
            lines = [f'{rec_["nlive"]} points and {rec_["nvia"]} vias in its program',
                     f'{rec_["nvar"]} variables, {rec_["nrow"]} rows',
                     f'the largest move: {rec_["move"]:.3f} mm',
                     f'{rec_["hops"]} via and {rec_["nexc"]} lane cell changes',
                     f'{pl(rec_["npull"], "run")} pulled taut',
                     f'short of a rule: {sd["pitch"][0]} pitch, {sd["via"][0] + sd["viavia"][0]} via',
                     f'the lanes\' length: {rec_["length"]:.0f} mm']
        else:
            C.text(x0, BRAID[1] + 12, 'between the rounds', 20, ACCENT, bold=True)
            lines = [f'{pl(len(rec_["vias"]), "via")} short of room', 'slid along their own lanes',
                     'to a more open place:', '   ' + ', '.join(lane_of(v) for v in rec_['vias'])[:40],
                     'then the rounds again from there']
        for j, ln in enumerate(lines):
            C.text(x0, BRAID[1] + 46 + j * 22, ln, 14, TEXT if j < 3 else DIM)
        close(C, boxR, rwin, blend(sa, sb, m, magnify_view(boxR, rwin, True)), 'up close', pts=False)
    cap_r = [(0, 'ONE linear program a round places every via and every lane\'s points together: the shortest and '
                 'straightest lanes, two lanes of a layer a pitch apart, every lane a via\'s room from every other '
                 'lane\'s via, the vias their own distance apart.'),
             (0.2, f'Each rule is held as a straight line read off the layout as it stands, so a point moves only so '
                   f'far a round ({rl["TRUST"]:.2f} mm) and the program is run again. A rule may fall short, at a '
                   f'price -- but nothing passes through anything: lanes, vias and copper keep their sides.'),
             (0.45, 'A round\'s program holds only what stands near where the round before moved: it shrinks as the '
                    'layout settles (white, the points it holds; yellow, the places that moved), and the rounds end '
                    'when nothing moves.'),
             (0.72, f'Over the {NR} rounds a via changed cell {tot["hops"]} times, a lane\'s point went on into the '
                    f'next cell {tot["nexc"]} times, {tot["npull"]} stretches were pulled taut'
                    + (f', and {pl(len(E["slid"]), "via")} slid along its lane' if len(E['slid']) == 1 else
                       f', and {len(E["slid"])} vias were slid along their lanes' if E['slid'] else '')
                    + '. A closer look at one of each follows.')]
    did = ([f'vias changed cell {tot["hops"]:,} times'] if tot['hops'] else []) \
        + ([f'{pl(tot["npull"], "stretch", "stretches")} {"was" if tot["npull"] == 1 else "were"} pulled taut']
           if tot['npull'] else []) \
        + ([f'{pl(len(E["slid"]), "via")} slid along ' + ('its lane' if len(E['slid']) == 1 else 'their lanes')]
           if E['slid'] else [])
    say_r = [(0, 'Then, round after round, one linear program moves every via and every point together.'),
             (0.2, 'Each round moves things only a little, and nothing passes through anything: lanes, vias and copper '
                   'keep their sides.'),
             (0.45, 'Each round holds only what is near the last round\'s moves, so the program shrinks as the layout '
                    'settles.'),
             (0.72, f'Over {NR:,} rounds, ' + (', '.join(did[:-1]) + ' and ' + did[-1] if len(did) > 1 else did[0])
              + '.' if did else f'{pl(NR, "round")} in all.')]
    # (each stand in turn, at its share of the scene: a round of the program -- the louder, the more points it holds
    # -- and its via cell changes lit; or a via slid along its lane)
    cue_r = []
    for i, (_k, kind, rec_, _st) in enumerate(seq[1:]):
        t_i = 0.04 + 0.88 * cumw[i] / cumw[-1]
        if kind == 'round':
            cue_r.append((t_i, 'round', rec_['nlive'] / top))
            if rec_['hops']:
                cue_r.append((0.04 + 0.88 * (cumw[i] + 0.25 * wts[i]) / cumw[-1], 'blip', min(1.0, rec_['hops'] / 12)))
        else:
            cue_r.append((t_i, 'slide', 0.5, 0.04 + 0.88 * cumw[i + 1] / cumw[-1]))
    sc.append(Scene('rounds', 'geometry', 24, rounds, cap_r, says=say_r, cues=cue_r))

    # ------------------------------------------------------------------ one event of each kind, up close
    def closeup(key, secs, board_key, view, sA, sB, ta, tb, kw_a, kw_b, title, lines, caps, sC=None, tc=None, says=(),
                cues=()):
        """a scene of one event: the board, and beneath it the stand before (left) and the move to the stand after
        (right, from t 0.38 to 0.62) -- then, with sC, on to a third (the layout the rounds that follow reach, from
        0.76 to 0.92)"""
        def fn(C, t, T_):
            draw_fanout(C, 0.5)
            draw_cells(C, L_main, 0.2)
            C.lanes(film.st[board_key], w=2.0)
            C.vias(film.vias[board_key])
            vb = magnify_view(boxB, view, True)
            m = ease(span(t, 0.38, 0.62))
            m2 = ease(span(t, 0.76, 0.92)) if sC is not None else 0.0
            close(C, boxA, view, sA, ta, **kw_a)
            if m2 > 0:
                close(C, boxB, view, sC if m2 >= 1 else blend(sB, sC, m2, vb), tc if m2 >= 1 else tb, **dict(kw_b, pts=False))
            else:
                close(C, boxB, view, sB if m >= 1 else blend(sA, sB, m, vb), tb if m >= 1 else 'the move',
                      **(kw_b if m >= 1 else dict(kw_b, pts=False)))
            facts(C, boxT, title, lines)
        sc.append(Scene(key, 'geometry', secs, fn, caps, says=says, cues=cues))

    def tri_marks(Lm, was, now):
        """a cell left (dim) and the cell gone into (bright), outlined"""
        V, T_ = film.emesh[Lm]

        def f(d, Z, s, st, both=True):
            if both and now is not None:
                q = [Z(*p) for p in V[T_[now]]]
                d.line(q + [q[0]], fill=ACCENT, width=3 * SS)
            q = [Z(*p) for p in V[T_[was]]]
            d.line(q + [q[0]], fill=ACCENT if not both else (150, 130, 70), width=(3 if not both else 2) * SS)
        return f

    def fat(Lm, t):
        """a cell's width: twice its area over its longest side (a sliver's is next to nothing)"""
        a, b, c = film.emesh[Lm][0][film.emesh[Lm][1][t]]
        return abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) \
            / max(math.hypot(*(b - a)), math.hypot(*(c - b)), math.hypot(*(a - c)), 1e-9)

    def tri_view(Lm, ts, c, lo, hi):
        """a window about c that takes in the cells ts of mesh Lm, between lo and hi wide"""
        V, T_ = film.emesh[Lm]
        P = np.concatenate([V[T_[t]] for t in ts])
        ext = max(2 * np.abs(P[:, 0] - c[0]).max(), 2 * np.abs(P[:, 1] - c[1]).max() / asp)
        return win(c, min(hi, max(lo, 1.15 * ext)))
    before_of = lambda j: seq[sidx[f'e{j + 1}'] - 1]                    # the stand round j (from 0) starts from
    dist = lambda a, b: math.hypot(b[0] - a[0], b[1] - a[1])
    # (the event drawn of each kind is one the eye can follow: the largest move between two cells wide enough to see)
    plain = lambda Lm, t0, t1, d: min(fat(Lm, t0), fat(Lm, t1), 1.0) * d

    # ---- a via changes cell
    hops = [(plain(VL, h['was'][0], h['now'][0], dist(h['from'], h['to'])), j, h)
            for j, r in enumerate(ER) for h in r['vhop'] if h['was'][0] != h['now'][0] and not h['own']]
    if hops:
        _d, j, h = max(hops, key=lambda e: e[0])
        r = ER[j]
        sA, sB = before_of(j)[3], seq[sidx[f'e{j + 1}']][3]
        vk = h['via']
        pa, pb = sA['via'][vk], sB['via'][vk]
        tm = tri_marks(VL, h['was'][0], h['now'][0])
        hl = {vk, f'{lane_of(vk)}|{int(vk.split("|")[1]) + 1}'}
        closeup('hop', 8, f'e{j + 1}',
                tri_view(VL, (h['was'][0], h['now'][0]), ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2), 1.7, 4.5),
                sA, sB, f'before round {r["it"]}: {lane_of(vk)}\'s via in its cell (outlined)',
                f'after round {r["it"]}: in the next cell',
                dict(vcells=True, hl=hl, hlv={vk}, pts=False, marks=lambda d, Z, s, st, tm=tm: tm(d, Z, s, st, False)),
                dict(vcells=True, hl=hl, hlv={vk}, pts=False, marks=tm),
                'a via changes cell', [
                    (f'round {r["it"]}: {lane_of(vk)}\'s via', TEXT),
                    (f'moved {dist(pa, pb):.3f} mm, out of the cell it stood in and into its neighbour', TEXT),
                    (f'{pl(r["hops"], "such change")} in this round, {tot["hops"]} over all {NR}', DIM),
                    ('grey lines: the cells of the vias\' own free space', (170, 170, 178))],
                [(0, 'A via changes cell. A via is held inside its cell of the vias\' free space: that keeps it out of '
                     'the copper\'s margin with straight-line rules alone.'),
                 (0.38, 'When the program presses it on an edge of that cell, with free space beyond, it goes on into the '
                        'next cell. So a via is not tied to the cell it starts in: it moves on, cell by cell, wherever '
                        'there is room for it.')],
                says=[(0, 'A via changes cell. It is held inside its cell.'),
                      (0.38, 'Pressed against an edge, with free space beyond, it moves on into the next cell.')],
                cues=[(0.38, 'blip', 0.6)])

    # ---- a lane's point goes on into the next cell
    bul = [(plain(b['L'], b['from'], b['to'], dist(b['was'], b['xy'])), j, b) for j, r in enumerate(ER) for b in r['bulge']]
    if bul:
        _d, j, b = max(bul, key=lambda e: e[0])
        r = ER[j]
        sA, sB = before_of(j)[3], seq[sidx[f'e{j + 1}']][3]
        tm = tri_marks(b['L'], b['from'], b['to'])
        closeup('bulge', 8, f'e{j + 1}', tri_view(b['L'], (b['from'], b['to']), BP(b['xy']), 1.3, 4.0), sA, sB,
                f'before round {r["it"]}: {lane_of(b["run"])} on {bname(b["L"])}, and the cell one of its points is in',
                f'after round {r["it"]}: that point in the next cell',
                dict(L=b['L'], hl={b['run']}, marks=lambda d, Z, s, st, tm=tm: tm(d, Z, s, st, False)),
                dict(L=b['L'], hl={b['run']}, marks=tm),
                'a lane bulges into the next cell', [
                    (f'round {r["it"]}: a free point of {lane_of(b["run"])} on {bname(b["L"])}', TEXT),
                    (f'moved {dist(b["was"], b["xy"]):.3f} mm, pressed on an edge of its cell (outlined) with free space '
                     f'beyond', TEXT),
                    ('the run now crosses that edge and comes back, or its crossing of it moves past the point', TEXT),
                    (f'{r["nexc"]} such in this round, {tot["nexc"]} over all {NR}', DIM)],
                [(0, 'A lane bulges into the next cell. A free point moves only inside its cell: that is what keeps a '
                     'run in the free space. Pushed aside by a neighbour or a via, it comes to press on an edge of the '
                     'cell.'),
                 (0.38, 'With free space beyond that edge, the point goes on into the cell beyond, and the run with it. '
                        'The chain of cells a run crosses is not fixed: only the copper is.')],
                says=[(0, 'A lane bulges. Its free points are held inside their cells too.'),
                      (0.38, 'Pushed to an edge, a point crosses into the next cell, and the lane goes with it.')],
                cues=[(0.38, 'boing', 0.5)])

    # ---- a run pulled taut
    pulls = [(plen(p['before']) - plen(p['after']), j, p) for j, r in enumerate(ER) for p in r['pull']]
    if pulls:
        saved, j, p = max(pulls, key=lambda e: e[0])
        r = ER[j]
        sB = seq[sidx[f'e{j + 1}']][3]
        sA = dict(sB, xy=dict(sB['xy'], **{p['run']: [BP(q) for q in p['before']]}), kind=dict(sB['kind'], **{p['run']: ''}))
        aft = {tuple(q) for q in p['after']}
        gone = np.array([BP(q) for q in p['before'] if tuple(q) not in aft] or [BP(q) for q in p['before']], float)
        ext = max(np.ptp(gone[:, 0]), np.ptp(gone[:, 1]) / asp)
        closeup('pull', 8, f'e{j + 1}', win((float(gone[:, 0].mean()), float(gone[:, 1].mean())), max(1.3, 1.9 * ext)),
                sA, sB, f'round {r["it"]}, after its program: {lane_of(p["run"])} on {bname(p["L"])} doubles back',
                f'round {r["it"]}: pulled taut',
                dict(L=p['L'], hl={p['run']}, pts=False), dict(L=p['L'], hl={p['run']}),
                'a run pulled taut', [
                    (f'round {r["it"]}: {lane_of(p["run"])} on {bname(p["L"])}', TEXT),
                    (f'{saved:.2f} mm shorter', TEXT),
                    ('a stretch half as long again as the straight line between its ends, with nothing inside the loop '
                     '-- no copper, no other run of its layer, no via -- becomes that straight line', TEXT),
                    (f'{r["npull"]} pulled in this round, {tot["npull"]} over all {NR}', DIM)],
                [(0, 'A run pulled taut. A via that moves drags its run behind it along the way it came, and a lane that '
                     'bulged into a cell and came back keeps the bulge: loops with nothing in them, which small moves '
                     'never undo.'),
                 (0.38, 'After each round\'s program every run is looked at for such a stretch, and where nothing stands '
                        'inside the loop -- and the straight line comes no nearer anything than its rule -- it is pulled '
                        'straight.')],
                says=[(0, 'A run pulled taut. Moving vias and bulges leave empty loops behind.'),
                      (0.38, 'After each round, a loop with nothing inside it is pulled straight.')],
                cues=[(0.38, 'zip', 0.5)])

    # ---- a via slid along its lane
    if E['slides'] and E['slides'][0]['vias']:
        s = E['slides'][0]
        si = sidx[f'es{s["after"]}']
        sA, sB = seq[si - 1][3], seq[si][3]
        vk = s['vias'][0]
        n, kv = lane_of(vk), int(vk.split('|')[1])
        pa, pb = sA['via'][vk], sB['via'][vk]
        lg = next((re.search(r'slid (on|back) along its lane from .*?: ([\d.]+) -> ([\d.]+) off', ln) for ln in E['log']
                   if ln.strip().startswith(f"{n}'s via {kv} slid")), None)
        still_short = any(x['kind'] != 'pitch' and vk in x['what'] for x in E['short'])

        def room(d, Z, s_, st, vk=vk):
            x, y = st['via'][vk]
            cx, cy = Z(x, y)
            rr = rl['VIA_R'] * s_
            d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], outline=EVC['vhop'], width=int(1.5 * SS))
        hl = {vk, f'{n}|{kv + 1}'}
        # (the circle is a single's via's room; a pair's via is two barrels, each with a room of its own: none drawn)
        own = bool(sA['barrel'].get(vk))
        mk = None if own else room
        closeup('slide', 12, seq[si][0], win(((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2), max(1.8, 2.6 * dist(pa, pb))),
                sA, sB, f'after round {s["after"]}: {n}\'s via, short of its room' + ('' if own else ' (the circle)'),
                'slid along its own lane',
                dict(hl=hl, hlv={vk}, pts=False, marks=mk), dict(hl=hl, hlv={vk}, pts=False, marks=mk),
                'a via slid along its lane', [
                    (f'{n}\'s via: {dist(pa, pb):.2f} mm along its own lane', TEXT)]
                + ([(f'off the nearest copper\'s margin: {float(lg.group(2)):.2f} mm before, {float(lg.group(3)):.2f} mm '
                     f'after', TEXT)] if lg else [])
                + [('the stretch between changes layer with it (its colour)', TEXT)]
                + ([('a pair\'s via: its two barrels, one a leg', PAIR_COL)] if own else
                   [('circle: the room a via needs from the middle of every other lane', EVC['vhop'])])
                + [('last, the layout after the rounds that follow' + ('' if still_short else ': its room clear'), TEXT),
                   (f'{pl(len(E["slid"]), "via")} slid in all: ' + ', '.join(lane_of(v) for v in E['slid']), DIM)],
                [(0, 'A via slid along its lane. In a corridor too narrow for a via and the lane that must pass it, no '
                     'small step gains anything: the rounds leave that via short of its room. So it is moved the one '
                     'way the program cannot move it.'),
                 (0.38, 'It slides along its own lane to the most open place within reach, the stretch between changing '
                        'layer with it -- allowed wherever that stretch lies in the other layer\'s free space and crosses '
                        'no lane there.'),
                 (0.74, 'Then the rounds again, from there: the lanes round the via move off it'
                        + ('.' if still_short else ', and it has its room.'))],
                sC=seq[-1][3], tc=f'after round {NR}',
                says=[(0, 'A via slides. In a corridor too narrow, small steps cannot give it its room.'),
                      (0.38, 'So it slides along its own lane, to the most open place within reach.'),
                      (0.74, 'Then the rounds run again, from there' + ('.' if still_short else ', and it has its room.'))],
                cues=[(0.38, 'slide', 0.5, 0.62), (0.76, 'glide', 0.6, 0.92)])

    # ---- a breach
    if E['breach']:
        b = E['breach'][0]
        pa, pb = BP(b['from']), BP(b['to'])

        def wall(d, Z, s_, st, pa=pa, pb=pb):
            d.line([Z(*pa), Z(*pb)], fill=SHORT_C, width=3 * SS)
        kw = dict(L=b['L'], hl={b['run']}, marks=wall)
        closeup('breach', 8, 'e0', win(((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2), max(1.6, 3 * dist(pa, pb))),
                e0, seq[-1][3], f'the start: {lane_of(b["run"])} on {bname(b["L"])} crosses copper', 'after the rounds',
                kw, kw, 'a breach', [
                    (f'{lane_of(b["run"])} on {bname(b["L"])}: across ' + (', '.join(b['copper'][:3]) or 'fixed copper'), TEXT),
                    ('no free cells of that layer lead round it: the run is read as it stands, two fixed points either '
                     'side (white)', TEXT),
                    (f'{pl(len(E["breach"]), "breach", "breaches")} in this plan, each a layer cut for the solve', DIM)],
                [(0, 'A breach. Here the plan asks a lane to pass copper on a layer whose free space does not lead '
                     'round it -- the two sides are two separate pieces of that layer.'),
                 (0.38, 'No geometry can lay that lane on that layer there. The run is kept as it stands and the place '
                        'goes back to the solve: that lane off that layer across that copper.')],
                says=[(0, 'A breach: no free space on this layer leads around the copper.'),
                      (0.38, 'No geometry can lay that lane there, so the place goes back to the solve.')],
                cues=[(0.05, 'alert', 0.6), (0.38, 'glide', 0.3, 0.62)])

    # ------------------------------------------------------------------ what stands at the end
    len0 = sum(plen(xy) for xy in e0['xy'].values())
    nsh = collections.Counter(x['kind'] for x in E['short'])
    vcuts, lcuts = S.emb.get('vcuts', []), S.emb.get('lcuts', [])
    shp = E['shape']
    short_txt = ', '.join(lab for k, lab in (('pitch', pl(nsh['pitch'], 'pair') + ' of lanes under their pitch'),
                                            ('via', pl(nsh['via'], 'via') + ' short of room'),
                                            ('viavia', pl(nsh['viavia'], 'pair') + ' of vias too near')) if nsh[k])
    cuts_txt = f'{pl(len(vcuts), "via cut")} and {pl(len(lcuts), "layer cut")}'
    ncross = sum(1 for r in ER if r['crossings'])            # (the rounds two same-layer lanes crossed after)
    folds = f'{E["faults"]} fold{"" if E["faults"] == 1 else "s"} or notch{"" if E["faults"] == 1 else "es"}'

    def settled(C, t, T_):
        draw_fanout(C, 0.5)
        m = ease(span(t, 0.5, 0.68))
        C.lanes(morph(film.st[film.elast], film.st['emb'], m), w=2.2)
        C.vias(film.vias['emb'] if m > 0.5 else film.vias[film.elast])
        a = ease(span(t, 0.08, 0.2))
        for x in E['tight']:
            C.wring(*BP(x['at']), 0.2, mix(BODY, TIGHT_C, a), 1.8)
        for x in E['short']:
            q = BP(x['at'])
            C.wring(*q, 0.32, mix(BODY, SHORT_C, a), 2.5)
            C.wtext(q[0] + 0.4, q[1], f'{x["mm"]:.3f} mm', 12, mix(BODY, SHORT_C, a), anchor='lm', bold=True)
        a_g = ease(span(t, 0.5, 0.6))
        for p in shp.get('gone', []):
            C.wring(*BP(p), 0.16, mix(BODY, EVC['pull'], a_g), 1.8)
        C.card((BRAID[0], BRAID[1], BRAID[0] + 1010, BRAID[3]), alpha=0.95)
        chart(C, NR, BRAID[0] + 180, BRAID[0] + 990)
        facts(C, (BRAID[0] + 1020, BRAID[1], BRAID[2], BRAID[3]), 'after the rounds', [
            (f'{NR} rounds' + (': nothing moves any more' if E['settled'] else ': the most it runs; a few places still move')
             + (f'; {slid_txt(len(E["slid"]))}' if E['slid'] else ''), TEXT),
            (f'the lanes\' length: {len0:.0f} mm at the start, {ER[-1]["length"]:.0f} mm now' if ER else '', TEXT),
            ((f'short of a rule (white): {short_txt}' if E['short'] else 'nothing stands short of a rule'),
             SHORT_C if E['short'] else EVC['pull']),
            (('no two lanes of a layer cross, after any round' if not ncross else
              f'two lanes of a layer cross after {pl(ncross, "round")}'), EVC['pull'] if not ncross else SHORT_C),
            (f'the comfortable margin given up at {pl(len(E["tight"]), "place")} (pale)', TIGHT_C),
            (f'the written lines: {folds}; {pl(shp.get("out", 0), "point")} left out (grey), '
             f'{shp.get("left", 0)} stay', DIM),
            ((f'to the solve: {cuts_txt}' if vcuts or lcuts else 'no cut goes back to the solve'), TEXT)])
    sc.append(Scene('settled', 'geometry', 10, settled, [
        (0, (f'After {NR} rounds nothing moves any more. ' if E['settled'] else
             f'The rounds end after {NR}, the most the stage runs: a few places still move. ')
            + 'What stands short is measured on the lines themselves: '
            + (f'{short_txt} (white)' if E['short'] else 'nothing -- every lane has its pitch and every via its room')
            + f'. The comfortable margin beyond the rules was given up at {pl(len(E["tight"]), "place")} (pale).'),
        (0.5, f'The lines are then written for the stages after, cleared of the folds and notches no router lays '
              f'({folds} found, {pl(shp.get("out", 0), "point")} left out where nothing stands in the way). '
              + (f'A via still short of its room, and each breach, go back to the solve as cuts: {cuts_txt}.'
                 if vcuts or lcuts else 'Nothing goes back to the solve from here.'))],
        says=[(0, (f'After {NR:,} rounds, nothing moves.' if E['settled'] else
                   f'The rounds stop after {NR:,}, the most they run; a few places still move.')
               + (f' Short of a rule: {short_txt}, in white.' if E['short'] else
                  ' Every lane has its pitch, and every via its room.')),
              (0.5, 'The lines are cleaned of folds and notches' + (', and what is still short goes back to the solve.'
                                                                    if vcuts or lcuts else
                                                                    ', and nothing goes back to the solve.'))],
        # (what stands short, and the margin given up; the written lines)
        cues=([(0.08, 'alert' if E['short'] else 'shimmer', 0.4)] if E['short'] or E['tight'] else [])
        + [(0.5, 'glide', 0.5, 0.68)]))


# ------------------------------------------------------------------------------- the group's ends' scenes
GBALL = {'bus': (240, 242, 246), 'other': (120, 126, 136), 'plane': (150, 156, 166)}   # (by shape too: _ballmark)
LESSON_C, MOVED_C = (250, 250, 250), (255, 255, 255)


def fit_view(box, view, title=True):
    """a view holding all of `view` in a magnifier `box` (magnify_view keeps a view's width: here the width is widened
    where the box is wider than the view, so its height fits too)"""
    bx0, by0, bx1, by1 = box[0] + 6, box[1] + (26 if title else 6), box[2] - 6, box[3] - 6
    asp = (bx1 - bx0) / (by1 - by0)
    w, h = view[2] - view[0], view[3] - view[1]
    w = max(w, h * asp)
    cx = (view[0] + view[2]) / 2
    return (cx - w / 2, view[1], cx + w / 2, view[3])


def _mdraw(d, Z, s, segs=(), vias=(), alpha=1.0, col=None, w_px=None, via_d=0.25, via_col=None):
    """pieces of copper in a magnifier: segments (x0, y0, x1, y1, width, layer, ..) B under F, vias as rings"""
    for layer in _LAYERS:
        mine = [q for q in segs if q[5] == layer]
        if not mine:
            continue
        c = mix(BODY, col or layer_col(layer), alpha)
        for q in mine:
            w = max(2, int(w_px * SS)) if w_px else max(2, int(q[4] * s))
            (a, b), (e, f_) = Z(q[0], q[1]), Z(q[2], q[3])
            d.line([(a, b), (e, f_)], fill=c, width=w)
            r = w / 2
            for (x, y) in ((a, b), (e, f_)):
                d.ellipse([x - r, y - r, x + r, y + r], fill=c)
    for (x, y) in vias:
        cx, cy = Z(x, y)
        r = max(3, via_d / 2 * s)
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=mix(BODY, via_col or (220, 220, 220), alpha))
        r2 = r * 0.5
        d.ellipse([cx - r2, cy - r2, cx + r2, cy + r2], fill=mix(BODY, (30, 30, 30), alpha))


def _ballmark(d, Z, s, x, y, kind, col, r_mm=0.36):
    """a ball's class by its shape: a bus ball a ring, another signal's a thin ring, a plane ball a dot"""
    cx, cy = Z(x, y)
    if kind == 'plane':
        r = r_mm * 0.45 * s
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=col)
    else:
        r = r_mm * s
        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=col, width=int((2 if kind == 'bus' else 1) * SS))


def big_numbers(C, box, items, a=1.0, px=54, card=True, bg=PANEL):
    """at most three large numbers across `box`, each with its meaning beneath it -- what a panel says where a log
    was listed"""
    if card:
        C.card(box, alpha=0.95)
    n = len(items)
    w = (box[2] - box[0]) / max(1, n)
    yc = (box[1] + box[3]) / 2
    for j, (val, lab) in enumerate(items):
        x = box[0] + w * j + w / 2
        if val:
            C.text(x, yc - 4, val, px, mix(bg, TEXT, a), bold=True, anchor='mb')
        for k, ln in enumerate(C.wrap(lab, 20, w - 40)[:2]):
            C.text(x, yc + 8 + k * 26, ln, 20, mix(bg, DIM, a), anchor='ma')


def side_table(C, box, title, rows, a=1.0, px=20, widths=None, bold_first=None):
    """a table on the four-bus views' side: its title, then its rows of cells (each cell a string), the column widths
    `widths` (a share of the box each), the row named `bold_first` bold"""
    C.card(box, alpha=0.95)
    C.text(box[0] + 20, box[1] + 16, title, 22, mix(PANEL, TEXT, a), bold=True)
    wid = widths or [1.0 / max(1, max(len(r) for r in rows))] * max(len(r) for r in rows) if rows else []
    y = box[1] + 60
    for r in rows:
        x = box[0] + 20
        for k, cell in enumerate(r):
            C.text(x, y, cell, px, mix(PANEL, TEXT if k == 0 or r[0] == bold_first else DIM, a),
                   bold=(k == 0 and r[0] == bold_first))
            x += (box[2] - box[0] - 40) * wid[k]
        y += px + 14


# ------------------------------------------------------------------------------- the negotiation's scenes
PHASE_C = {'fanout': (96, 102, 114), 'solve': (205, 209, 216), 'wait': (46, 50, 60), 'loop': (150, 155, 165),
           'lay': (245, 245, 245)}          # (a phase's grey on the negotiation's clock)
NEG_BOARD = (20, 126, 950, 1006)            # (the group's board, portrait, in the left half at its full height)
NEG_SIDE = (970, 126, 1900, 1006)           # (its table, cards and clock on the right)
NEG_CLOCK = (970, 646, 1900, 1006)


def neg_prepare(film):
    """the negotiation made ready for drawing: each bus's tint (the filmed bus's lanes the wider), the view that holds
    every bus's copper and arrays, and the other buses' copper, drawn faint where the focus is the filmed bus"""
    S, N = film.S, film.S.N
    pts = [(q[0], q[1]) for segs, _v in N.copper.values() for q in segs] + \
          [(q[2], q[3]) for segs, _v in N.copper.values() for q in segs]
    for ref in [S.G.src] + [r_ for b in N.buses for r_ in S.buses[b] if r_ != S.G.src]:
        fp = S.fo.footprints.get(ref)
        if fp is not None:
            pts += [(p.global_x, p.global_y) for p in fp.pads]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    N.view = fit_view(NEG_BOARD, (min(xs) - 1.5, min(ys) - 1.5, max(xs) + 1.5, max(ys) + 1.5))
    N.peer_segs = [q for b in N.buses if b != N.me for q in N.copper.get(b, ([], []))[0]]
    N.peer_vias = [q for b in N.buses if b != N.me for q in N.copper.get(b, ([], []))[1]]
    N.field = {b: field_copper(S.G, N.nets.get(b, ()), N.theirs[b])[0] if film.lat else [] for b in N.buses}


def neg_view(C, film, draw, title, show=None, field=1.0):
    """the whole group, every bus where it runs, in the left half at its full height: its pads, each bus's field ends
    (`field`), each bus's copper as `show` {bus: alpha} has it in its layers' colours -- the followed bus's 3.5 px
    wide, the others' at their copper's width -- then draw(d, Z, s); each bus named by its destination"""
    N = film.S.N
    C.rect((0, BOARD[1] - 2, W, BRAID[3] + 4), fill=BG)

    def fn(d, Z, s):
        for b in N.buses:
            if field > 0.02:
                _mdraw(d, Z, s, N.field[b], (), field * (1.0 if b == N.me else 0.6))
        for b, a in sorted((show or {}).items(), key=lambda kv: kv[0] == N.me):
            segs, vias = N.copper.get(b, ([], []))
            if a <= 0.02:
                continue
            _mdraw(d, Z, s, segs, [v_[:2] for v_ in vias], a, via_d=film.rules['via'],
                   w_px=3.5 if b == N.me else None)
        for b in N.buses:
            on = goes_on(film.S.buses, b)                       # (one from chip to chip: named beside the two)
            pads = [p for r_ in (film.S.buses[b] if on else re.split(r'[+_,\s]+', b)) if r_ in film.S.fo.footprints for p in film.S.fo.footprints[r_].pads]
            if pads:
                xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
                x, y = Z((min(xs) + max(xs)) / 2, min(ys))
                y1 = Z(0, max(ys))[1]
                up = y - 30 * SS > (NEG_BOARD[1] + 26) * SS     # (its name above it, or below where the panel ends)
                at, f_, an = (x, y - 6 * SS if up else y1 + 6 * SS), font((18 if b == N.me else 15) * SS, True), 'mb' if up else 'mt'
                if on and max(ys) - min(ys) > max(xs) - min(xs):
                    at, an = (Z(max(xs), 0)[0] + 6 * SS, (y + y1) / 2), 'lm'
                bb = d.textbbox(at, bus_name(b), font=f_, anchor=an)
                d.rectangle([bb[0] - 4 * SS, bb[1] - 2 * SS, bb[2] + 4 * SS, bb[3] + 2 * SS], fill=PANEL)
                d.text(at, bus_name(b), font=f_, fill=TEXT if b == N.me else DIM, anchor=an)
        draw(d, Z, s)
    magnify(C, film, NEG_BOARD, N.view, fn, title, frame=False)


def neg_timeline(C, film, box, now, a=1.0):
    """the negotiation on its clock: a row for each bus in the standing order, its phases as the step's events have
    them -- its fanout, its first solve, its wait for the coupled solve, its loop (each re-solve a tick, each polish
    taken in step a dot), its lay, its end -- drawn up to `now` (seconds from the negotiated route's start)"""
    N = film.S.N
    C.card(box, alpha=0.95)
    nw = max([40.0] + [C.tlen(bus_name(b), 15, bold=b == N.me) for b in N.buses])
    gx0, gx1 = box[0] + 14 + nw + 90, box[2] - 30
    top, bot = box[1] + 34, box[3] - 46
    rh = (bot - top) / max(1, len(N.buses))
    X = lambda ts: gx0 + min(ts, N.t_end) / N.t_end * (gx1 - gx0)          # noqa: E731
    step_ = next((q for q in (5, 10, 20, 30, 60, 120, 300, 600) if N.t_end / q <= 8), 1200)
    for m in range(0, int(N.t_end // step_) + 1):
        x = X(m * step_)
        C.line([(x, top - 6), (x, bot + 4)], mix(PANEL, (44, 48, 58), a), 1)
        C.text(x, bot + 8, f'{m * step_} s' if step_ < 60 else f'{m * step_ // 60} min', 11, mix(PANEL, DIM, a), anchor='ma')
    cs = N.search
    if cs:
        t1 = cs['t'] - N.t0
        x0, x1 = X(max(0.0, t1 - cs['secs'])), X(min(t1, now))
        if x1 > x0:
            C.rect((x0, top - 4, x1, bot), outline=mix(PANEL, (200, 204, 212), a), width=1.5)
            C.text(x0 + 4, top - 18, 'the coupled solve', 13, mix(PANEL, TEXT, a))
    for i, b in enumerate(N.buses):
        P = N.ph[b]
        y = top + (i + 0.5) * rh
        C.text(box[0] + 14, y, bus_name(b), 15, mix(PANEL, TEXT if b == N.me else DIM, a), bold=b == N.me, anchor='lm')
        C.text(box[0] + 14 + nw + 12, y, f'{(P["start"] or {}).get("nets", "?")} nets', 12, mix(PANEL, DIM, a), anchor='lm')
        for k in ('fanout', 'solve', 'wait', 'loop', 'lay'):
            t0_, t1_ = P[k]
            if t0_ is None or t0_ > now:
                continue
            t1_ = min(t1_ if t1_ is not None else now, now)
            C.rect((X(t0_), y - rh * 0.28, max(X(t0_) + 1, X(t1_)), y + rh * 0.28), fill=mix(PANEL, PHASE_C[k], a),
                   outline=mix(PANEL, (110, 116, 128), a) if k == 'wait' else None)
        for tr in P['resolves']:
            if tr is not None and tr <= now:
                C.line([(X(tr), y - rh * 0.4), (X(tr), y + rh * 0.4)], mix(PANEL, TEXT, a), 1.5)
        for ts in N.syncs.get(b, []):
            if ts <= now:
                C.d.ellipse([(X(ts) - 3) * SS, (y - rh * 0.4 - 3) * SS, (X(ts) + 3) * SS, (y - rh * 0.4 + 3) * SS],
                            fill=mix(PANEL, TEXT, a))
        if P['end'] is not None and P['end'] <= now:
            x = X(P['end'])
            C.d.ellipse([(x - 6) * SS, (y - 6) * SS, (x + 6) * SS, (y + 6) * SS], outline=mix(PANEL, TEXT, a),
                        width=2 * SS)
    x = X(min(now, N.t_end))
    C.line([(x, top - 8), (x, bot + 4)], mix(PANEL, ACCENT, a), 1.2)
    lx = box[0] + 14
    for k, lab in (('fanout', 'fanout'), ('solve', 'first solve, alone'), ('wait', 'waiting for the coupled solve'),
                   ('loop', 'loop (| a re-solve, · a polish taken in step)'), ('lay', 'lay')):
        C.rect((lx, box[3] - 22, lx + 12, box[3] - 12), fill=mix(PANEL, PHASE_C[k], a),
               outline=mix(PANEL, (110, 116, 128), a) if k == 'wait' else None)
        C.text(lx + 18, box[3] - 24, lab, 12, mix(PANEL, DIM, a))
        lx += 30 + C.tlen(lab, 12)
    C.text(lx + 10, box[3] - 24, 'o its end', 12, mix(PANEL, TEXT, a))


def neg_mins(ts):
    """a time on the clock, as a table writes it: seconds up to three minutes, then minutes"""
    return f'{ts:.0f} s' if ts < 180 else f'{ts / 60:.0f} min'


def said_time(ts):
    """...and as a sentence does"""
    n, u = (round(ts), 'second') if ts < 180 else (round(ts / 60), 'minute')
    return f'{n:,} {u}{"" if n == 1 else "s"}'


def neg_scene_start(film, sc):
    """THE NEGOTIATION, before the filmed bus's own run: every bus of the group routed by a whole route of its own, all
    at once, in a standing order; each one's first solve alone, and the wait for the coupled solve"""
    S, N = film.S, film.S.N
    me = N.ph[N.me]
    t_hi = me['wait'][0] or N.t_end * 0.3
    solved = [(b, N.ph[b]['solve_ev']) for b in N.buses if N.ph[b]['solve_ev']]

    def fn(C, t, T_):
        now = ease(span(t, 0.08, 0.9)) * t_hi
        neg_view(C, film, lambda d, Z, s: None, f'the group: {len(N.buses)} buses off {S.G.src}', field=1.0)
        side_table(C, (NEG_SIDE[0], NEG_SIDE[1], NEG_SIDE[2], NEG_CLOCK[1] - 16), 'in their standing order',
                   [(bus_name(b), f'{(N.ph[b]["start"] or {}).get("nets", "?")} nets',
                     ('first plan alone in under a second' if (N.ph[b]['solve_ev'].get('secs') or 0) < 1 else
                      f'first plan alone in {N.ph[b]["solve_ev"]["secs"]:,.0f} s') if N.ph[b]['solve_ev'] and
                     N.ph[b]['solve'][1] is not None and N.ph[b]['solve'][1] <= now else '') for b in N.order],
                   widths=[0.25, 0.2, 0.55], bold_first=bus_name(N.me))
        neg_timeline(C, film, NEG_CLOCK, now)
    order_ = ', '.join(N.order)
    sv = '; '.join(f'{b} in {e["secs"]} s' + ('' if e.get('proved') else ', kept unproved') for b, e in solved)
    at_ = lambda ts: 0.08 + 0.82 * min(1.0, ts / t_hi)                    # noqa: E731
    sc.append(Scene('negotiate', 'negotiation', 18, fn, [
        (0, f'THE NEGOTIATION. The {len(N.buses)} buses off {S.G.src} are routed together, each by a whole route of its '
            f'own in a process of its own, all at once: ' + ', '.join(f'{b} ({(N.ph[b]["start"] or {}).get("nets", "?")} '
                                                                     f'nets)' for b in N.buses) + '.'),
        (0.3, f'They stand in an order, {order_}: a bus plans round the lanes the buses before it publish, and every bus '
              f'round the copper any bus has laid. {N.order[-1] if N.order else N.me} plans last, round all of them.'),
        (0.6, f'Each solves its first plan alone ({sv}), publishes it, and waits: the first plans are solved again '
              f'together, in one coupled solve.')],
        says=[(0, f'The {len(N.buses)} buses off this array are routed together, each by a whole route of its own, all '
                  f'at once.'),
              (0.3, f'They stand in an order: {", then ".join(S.say(b) for b in N.order)}. A bus plans around the lanes '
                    f'of the buses before it, and every bus around the copper any of them has laid.'),
              (0.6, 'Each solves its first plan alone, publishes it, and waits for the others.')],
        cues=[(0.02, 'swell', 0.4)] + [(at_(N.ph[b]['solve'][1]), 'ping', 0.3 + 0.7 * j / max(1, len(solved) - 1))
                                       for j, (b, _e) in enumerate(solved) if N.ph[b]['solve'][1] is not None
                                       and N.ph[b]['solve'][1] <= t_hi]
        + [(at_(N.ph[b]['wait'][0]), 'mark', 0.4) for b in N.buses if N.ph[b]['wait'][0] is not None
           and N.ph[b]['wait'][0] <= t_hi]))


def neg_scene_couplings(film, sc):
    """THE COUPLED SOLVE, for the whole group: where two buses' plans cross or pass near (its couplings, at their places),
    the ones the buses' own plans broke side by side, and the ones the coupled plan still breaks"""
    S, N = film.S, film.S.N
    cs = N.search or {}
    t_lo = min([N.ph[b]['wait'][0] for b in N.buses if N.ph[b]['wait'][0] is not None] or [0.0])
    t_hi = max([N.ph[b]['wait'][1] for b in N.buses if N.ph[b]['wait'][1] is not None] or [N.t_end])
    settled = len(N.settled)
    waits = ', '.join(f'{b} {neg_mins(N.ph[b]["wait"][1] - N.ph[b]["wait"][0])}' for b in N.buses
                      if N.ph[b]['wait'][0] is not None and N.ph[b]['wait'][1] is not None)

    def fn(C, t, T_):
        a_all = ease(span(t, 0.08, 0.25))
        a_al = ease(span(t, 0.35, 0.45)) * (1 - ease(span(t, 0.62, 0.7)))
        a_cp = ease(span(t, 0.62, 0.72))

        def marks(d, Z, s):
            r = max(1.5 * SS, 0.06 * s)
            if a_all > 0.02:
                for x, y in N.couplings:
                    cx, cy = Z(x, y)
                    d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=mix(BODY, (200, 204, 214), 0.55 * a_all))
            R = max(3 * SS, 0.16 * s)
            for (x, y) in (N.broken_alone if a_al > 0.02 else []):
                cx, cy = Z(x, y)
                d.line([(cx - R, cy - R), (cx + R, cy + R)], fill=mix(BODY, LESSON_C, a_al), width=2 * SS)
                d.line([(cx - R, cy + R), (cx + R, cy - R)], fill=mix(BODY, LESSON_C, a_al), width=2 * SS)
            if a_cp > 0.02:
                for (x, y) in N.settled:
                    cx, cy = Z(x, y)
                    d.ellipse([cx - R, cy - R, cx + R, cy + R], outline=mix(BODY, (150, 155, 165), a_cp), width=2 * SS)
                for (x, y) in N.broken:
                    cx, cy = Z(x, y)
                    d.line([(cx - R, cy - R), (cx + R, cy + R)], fill=mix(BODY, LESSON_C, a_cp), width=3 * SS)
                    d.line([(cx - R, cy + R), (cx + R, cy - R)], fill=mix(BODY, LESSON_C, a_cp), width=3 * SS)
                for (x, y) in N.new_broken:
                    cx, cy = Z(x, y)
                    d.ellipse([cx - 1.6 * R, cy - 1.6 * R, cx + 1.6 * R, cy + 1.6 * R], outline=mix(BODY, LESSON_C, a_cp),
                              width=2 * SS)
        neg_view(C, film, marks, 'the coupled solve: where two buses\' lanes cross or pass near', field=0.6)
        neg_timeline(C, film, NEG_CLOCK, t_lo + ease(span(t, 0.05, 0.9)) * (t_hi - t_lo))
        kept_ = len(N.broken) - len(N.new_broken)
        rows = [(f'{len(N.couplings):,}', 'couplings: a lane of one bus crossing or passing near another\'s')]
        if t >= 0.35:
            rows.append((f'{len(N.broken_alone):,}', 'broken by the plans solved alone (X)'))
        if t >= 0.62:
            rows += [(f'{settled:,}', 'of those settled by the coupled plan (ring)'),
                     (f'{kept_:,}', 'of those still broken'),
                     (f'{len(N.new_broken):,}', 'broken anew, kept by the plans alone (X ringed)'),
                     (f'{len(N.broken):,}', f'broken in all, after {cs.get("secs", "?")} s of coupled search')]
        side_table(C, (NEG_SIDE[0], NEG_SIDE[1], NEG_SIDE[2], NEG_CLOCK[1] - 16), 'the coupled solve', rows,
                   widths=[0.2, 0.8], px=20)
    sc.append(Scene('couplings', 'negotiation', 16, fn, [
        (0, f'THE COUPLED SOLVE. Every bus\'s model is built again into one, and the buses are COUPLED where their lanes '
            f'cross or pass near: {len(N.couplings):,} couplings, each settled by putting the two lanes on different '
            f'layers there, or broken at a price.'),
        (0.35, f'Side by side, the buses\' own plans break {len(N.broken_alone):,} of them (X).'),
        (0.62, f'The coupled search ran {cs.get("secs", "?")} s: {len(N.broken):,} still broken, {settled:,} settled '
               f'(ringed). Each bus takes the coupled plan, and holds its couplings through its loop. The buses that '
               f'solved alone fastest waited the longest: {waits}.')],
        says=[(0, f'Then the coupled solve: every bus\'s model built into one, coupled wherever two buses\' lanes cross '
                  f'or pass near; {len(N.couplings):,} couplings.'),
              (0.35, f'Side by side, the buses\' own plans break {len(N.broken_alone):,} of them, crossed out.'),
              (0.62, f'After {cs.get("secs", "?")} seconds of coupled search, {len(N.broken):,} are still broken, and '
                     f'{settled:,} are settled, ringed.')],
        cues=[(0.05, 'swell', 0.4), (0.1, 'shimmer', 0.6), (0.36, 'alert', 0.5), (0.63, 'chord', 1.0)]))


def neg_scene_others(film, sc):
    """THE OTHER BUSES FINISH, while the filmed bus's loop runs: each one's laid copper on the group's board as it ends,
    its rounds and its time; from there on the filmed bus plans round it"""
    S, N = film.S, film.S.N
    me = N.ph[N.me]
    fin = {b: N.ph[b]['laid']['t'] - N.t0 if N.ph[b]['laid'] else None for b in N.buses}
    others = [b for b in N.buses if b != N.me]
    t_lo = min([N.ph[b]['loop'][0] for b in N.buses if N.ph[b]['loop'][0] is not None] or [0.0])
    t_hi = max([v for b in N.buses for v in (fin[b], N.ph[b]['end']) if v is not None] or [N.t_end])

    def fn(C, t, T_):
        now = t_lo + ease(span(t, 0.05, 0.9)) * (t_hi - t_lo)
        show = {b: ease(min(1.0, max(0.0, (now - fin[b]) / max(1.0, 0.04 * (t_hi - t_lo))))) for b in N.buses
                if fin[b] is not None}
        neg_view(C, film, lambda d, Z, s: None, 'each bus lays its copper as its loop ends', show=show, field=0.8)
        side_table(C, (NEG_SIDE[0], NEG_SIDE[1], NEG_SIDE[2], NEG_CLOCK[1] - 16), 'each bus\'s loop, laid and done',
                   [(bus_name(b), f'{(N.ph[b]["laid"] or {}).get("lanes", "?")} lanes', f'done after {neg_mins(N.ph[b]["end"])}')
                    for b in sorted(N.buses, key=lambda b: N.ph[b]['end'] or 0.0)
                    if N.ph[b]['end'] is not None and N.ph[b]['end'] <= now],
                   widths=[0.25, 0.25, 0.5], bold_first=bus_name(N.me))
        neg_timeline(C, film, NEG_CLOCK, now)

    def done(b):
        lv, P = N.ph[b]['laid'] or {}, N.ph[b]
        return (f'{b} at {neg_mins(fin[b])}: {lv.get("lanes", "?")} lanes, {lv.get("vias", "?")} vias, '
                f'{lv.get("copper_mm", "?")} mm, loop rounds {N.rounds.get(b, "?")}')
    nres = len(me['resolves'])
    at_ = lambda ts: 0.05 + 0.85 * min(1.0, max(0.0, (ts - t_lo) / max(1.0, t_hi - t_lo)))   # noqa: E731
    sc.append(Scene('others', 'negotiation', 14, fn, [
        (0, f'Meanwhile the others: each bus\'s loop runs on its own, the first polish of every loop taken in step (each '
            f'bus\'s polished plan published before any audits it), then each at its own pace.'),
        (0.3, 'They finish one after another, each publishing the copper it laid: ' + '; '.join(done(b) for b in others
                                                                                                if fin[b] is not None)
         + '.'),
        (0.7, f'{N.me}, last in the order, plans round all of it: its loop solved again {pl(nres, "time")}, on a board '
              f'with their copper on it -- faint from here on -- and ended at {neg_mins(me["end"] or t_hi)}.')],
        says=[(0, 'Meanwhile, each of the other buses runs its own loop.'),
              (0.3, 'They finish one after another: ' + ', '.join(f'{S.say(b)} after {said_time(fin[b])}'
                                                                  for b in others if fin[b] is not None)
               + '. Each publishes the copper it laid.'),
              (0.7, f'This bus, last in the order, plans around all of it: its loop solves again {pl(nres, "time")}, '
                    f'and ends after {said_time(me["end"] or t_hi)}.')],
        cues=[(at_(fin[b]), 'chord', 0.0) for b in N.buses if fin[b] is not None]
        + [(at_(tr), 'tick', 0.5) for tr in me['resolves'] if tr is not None]))


def neg_scene_together(film, sc):
    """ALL TOGETHER: every bus's copper on the merged board, each with its tint and its numbers"""
    S, N = film.S, film.S.N
    gg = N.group_grade or {}
    g_open = len(gg.get('open') or []) if isinstance(gg.get('open'), list) else gg.get('open')
    g_drc = (gg.get('drc') or {}).get('n') if isinstance(gg.get('drc'), dict) else gg.get('drc')

    def row(b):
        # (each bus AS LAID: its lay's own record, the numbers the film's closing and its lay give)
        lv, P = N.ph[b]['laid'] or {}, N.ph[b]
        return (bus_name(b), f'{(P["start"] or {}).get("nets", "?")}', f'{lv.get("vias", "?")}', f'{lv.get("copper_mm", "?")} mm',
                f'{lv.get("open", "?")}', f'{lv.get("drc", "?")}', neg_mins(P['end']) if P['end'] is not None else '?')

    def fn(C, t, T_):
        a = {b: ease(span(t, 0.05 + 0.08 * j, 0.2 + 0.08 * j)) for j, b in enumerate(N.buses)}
        neg_view(C, film, lambda d, Z, s: None, 'all together: every bus\'s copper on the merged board', show=a,
                 field=0.0)
        rows = [('', 'nets', 'vias', 'copper', 'open', 'DRC', 'done')] + [row(b) for b in N.buses]
        side_table(C, (NEG_SIDE[0], NEG_SIDE[1], NEG_SIDE[2], NEG_SIDE[1] + 330), 'each bus as laid', rows,
                   widths=[0.21, 0.1, 0.1, 0.19, 0.12, 0.12, 0.16], bold_first=bus_name(N.me))
        a2 = ease(span(t, 0.5, 0.6))
        big_numbers(C, (NEG_SIDE[0], NEG_SIDE[1] + 350, NEG_SIDE[2], NEG_SIDE[3]),
                    [(f'{N.conflicts if N.conflicts is not None else "?"}', 'conflicts between the buses, merged'),
                     (f'{g_open}', 'open nets in the group'), (f'{g_drc}', 'design rule violations')], a2)
    tot_v = sum((N.ph[b]['graded'] or {}).get('vias', 0) for b in N.buses)
    sc.append(Scene('together', 'negotiation', 14, fn, [
        (0, f'ALL TOGETHER: the {len(N.buses)} buses\' copper merged onto one board, each in its own tint, the layers in '
            f'their colours. {N.me} is the one this film follows.'),
        (0.5, f'The merge found {N.conflicts if N.conflicts is not None else "no record of"} conflicts between them, '
              f'and the group\'s grade is {g_open} open, {g_drc} violations: {tot_v} vias over the {len(N.buses)} buses.')],
        says=[(0, f'All together: the {len(N.buses)} buses\' copper, merged onto one board.'),
              (0.5, f'{N.conflicts if N.conflicts is not None else "No"} conflicts between them; the group has '
                    f'{g_open} open nets and {g_drc} design rule violations.')],
        cues=[(0.05 + 0.08 * j, 'pluck', j / max(1, len(N.buses) - 1)) for j in range(len(N.buses))]
        + [(0.5, 'chord', 1.0)]))


def last_view(C, film, lit=0.0, title=None):
    """the board the step hands on, in the left half: all its copper; at `lit` the pieces laid after the merge stand
    out, the rest fading"""
    S, L = film.S, film.S.last
    v = L.view

    def fn(d, Z, s):
        _mdraw(d, Z, s, [q for q in L.segs], [q[:2] for q in L.vias], 1.0 - 0.7 * lit, via_d=film.rules['via'])
        if lit > 0.02:
            _mdraw(d, Z, s, L.new_segs, [q[:2] for q in L.new_vias], lit, via_d=film.rules['via'] * 1.2, w_px=3.0)
    magnify(C, film, NEG_BOARD, v, fn, title, frame=False)


def last_scene(film, sc):
    """WHAT THE STEP LAYS LAST: what it adds to the merged board (load_last), lit on the board it hands on, then that
    board whole"""
    S, L = film.S, film.S.last
    P = [(q[0], q[1]) for q in L.segs] + [(q[2], q[3]) for q in L.segs]
    for r_ in [S.src] + re.split(r'[+_,\s]+', S.dest):
        P += [(p.global_x, p.global_y) for p in (S.fo.footprints[r_].pads if r_ in S.fo.footprints else ())]
    L.view = fit_view(NEG_BOARD, (min(p[0] for p in P) - 1.0, min(p[1] for p in P) - 1.0,
                                  max(p[0] for p in P) + 1.0, max(p[1] for p in P) + 1.0))

    def fn(C, t, T_):
        C.rect((0, BOARD[1] - 2, W, BRAID[3] + 4), fill=BG)
        last_view(C, film, ease(span(t, 0.05, 0.2)) * (1.0 - ease(span(t, 0.72, 0.86))) if L.rows else 0.0,
                  'the board the step hands on')
        side_table(C, (NEG_SIDE[0], NEG_SIDE[1], NEG_SIDE[2], NEG_SIDE[1] + 330), 'laid last, after its bus' + ('es' if S.N else ''),
                   [(f'{n:,}', what) for n, what in L.rows] or [('0', 'nothing: the merged board is the board')],
                   ease(span(t, 0.05, 0.2)), widths=[0.12, 0.88])
        big_numbers(C, (NEG_SIDE[0], NEG_SIDE[1] + 350, NEG_SIDE[2], NEG_SIDE[3]),
                    [(f'{L.tracks:,}', 'tracks on the board, every net\'s'), (f'{L.vias_n:,}', 'vias')], ease(span(t, 0.72, 0.86)))
    say = [(0, 'Last, what only the finished lanes leave room for' + (': ' + '; '.join(f'{n:,} {what}' for n, what in L.rows) + '.'
                                                                      if L.rows else ': nothing here.')),
           (0.72, f'This is the board the step hands on: {L.tracks:,} tracks and {L.vias_n:,} vias.')]
    sc.append(Scene('last', 'finish', 11, fn, [(t_, ln) for t_, ln in say], says=say,
                    cues=[(0.05, 'shimmer', 0.5), (0.72, 'chord', 1.0)]))


def with_peers(film, fn):
    """a scene of the filmed bus with the other buses' copper under it, faint: what its stages planned round"""
    N = film.S.N

    def fn2(C, t, T_):
        C.obst(N.peer_segs)
        C.cvias(N.peer_vias, 0.15, plain=True)
        fn(C, t, T_)
        C.clip()                    # (their copper runs on past the panel, where the scene drew no card)
    return fn2


# =============================================================================== the group's ends
LAT_SAMPLES = 420           # the shown search's states drawn: sampled evenly over the ways its parties took
LAT_START_SAMPLES = 48      # each start's states, in the starts' scene
# the search's parts in the order they ran, each its share of the scene: everybody at once, one owner a place, the whole
# made cheaper, and -- where it had to -- a few laid again once the rest stood (the turns a second time)
LAT_PARTS = (('rounds', 0.4), ('turns', 0.3), ('cheaper', 0.3), ('late', 0.12))
LAT_PART_OF = {'rounds': 'rounds', 'turns': 'turns', 'go_on': 'turns', 'again': 'cheaper', 'better': 'cheaper', 'apart': 'cheaper'}
LAT_STAGE = {'rounds': 'each takes its cheapest way; what is shared grows dearer',
             'turns': 'one owner a place: who is put off waits its turn',
             'again': 'each lane laid again as things stand', 'better': 'the whole made cheaper, the dearest lane first',
             'apart': 'a via of its own for each that hangs on another\'s copper'}


class _SearchPlay:
    """one traced process's events (_SearchTrace) replayed: every part's lattice as prepared, every way's copper by its
    serial, and the state -- the way each party stands on -- event by event"""

    def __init__(self, path):
        self.path = path
        self.ev = [json.loads(ln) for ln in open(path)]
        # (a way's copper is written with the first event that names it, a part's lattice once: read whole, here)
        self.body = {e[2]: e[3] for e in self.ev if e[0] == 'P' and len(e) > 3}
        self.static = {}
        self.m, self.i = {}, 0

    def to(self, j):
        """the state just before event j (the events replayed up to it)"""
        if j < self.i:
            self.m, self.i = {}, 0
        for e in self.ev[self.i:j]:
            if e[0] == 'P':
                self.m[e[1]] = e[2]
            elif e[0] == 'R':
                self.m.pop(e[1], None)
            elif e[0] == 'B':
                self.m = {}
        self.i = max(self.i, j)
        return dict(self.m)

    def segments(self):
        """each search these events hold: {start, i0, i1, laid, buses, static {part's number: its lattice}} -- `laid`:
        its state another process's, put on the parts and measured, not searched"""
        out = []
        for i, e in enumerate(self.ev):
            if e[0] == 'B':
                out.append({'start': e[1], 'i0': i, 'i1': len(self.ev) - 1, 'laid': e[2], 'buses': e[3], 'static': {}})
            elif e[0] == 'A' and out:
                out[-1]['static'][e[1]] = e[2]
            elif e[0] == 'Z' and out:
                out[-1]['i1'] = i
        return out


def _lat_boxes(ext):
    """a magnifier for each part (`ext`: its width and height as drawn) in the board's panel: the first (the source) on
    the left half, the rest on the right in the columns that draw them largest"""
    x0, y0, x1, y1 = BOARD
    n = len(ext)
    if n == 1:
        return [(x0, y0, x1, y1)]
    half = (x0 + x1) / 2
    if n == 2:
        return [(x0, y0, half - 5, y1), (half + 5, y0, x1, y1)]
    rest = ext[1:]
    best = None
    for cols in range(1, len(rest) + 1):
        rows = math.ceil(len(rest) / cols)
        w, h = (x1 - half - 5) / cols, (y1 - y0) / rows
        sc_ = min(min((w - 12) / a, (h - 32) / b) for a, b in rest)
        if best is None or sc_ > best[0]:
            best = (sc_, cols, rows, w, h)
    _sc, cols, rows, w, h = best
    out = [(x0, y0, half - 5, y1)]
    for k in range(len(rest)):
        c, r = k % cols, k // cols
        out.append((half + 5 + c * w + (5 if c else 0), y0 + r * h + (5 if r else 0), half + 5 + (c + 1) * w, y0 + (r + 1) * h))
    return out


def read_search(ev, i0, i1):
    """The events i0..i1 of one search (_SearchTrace), read for its scene: `marks` {part of LAT_PARTS: the moments one has just
    taken a way}, the parts as they RAN -- turns after the whole was made cheaper are its `late` part, never its turns --;
    `how` {moment: its stage, who, the counts as they stood (None before the first), the least the whole has cost so far (a
    try reads the cost too, and is kept only where that falls), the placings so far, the round}; and in all: `n_place`,
    `n_off` times one was put off, `hardest` (who, how often placed), `costs` the least so far at each reading while it is
    made cheaper, `ends_v` the lanes' vias before that and after, `pocket` the balls let out by a via at last, `stand`
    and `cost` at the end"""
    marks, how, stage, stand, cost = collections.defaultdict(list), {}, 'rounds', None, None
    n_place, n_off, times = 0, 0, collections.Counter()
    costs, rnd, ends_v, part, pocket = [], 0, [], 'rounds', 0
    for j in range(i0, i1 + 1):
        e = ev[j]
        if e[0] == 'C':
            stage = e[1] if e[1] in LAT_STAGE else stage
            rnd = 1 if stage == 'rounds' else 0
            if part == 'cheaper' and LAT_PART_OF[stage] == 'turns':
                part, cost = 'late', None
            elif part != 'late':
                part = LAT_PART_OF[stage]
        elif e[0] == 'N':
            # (a round counts as it ends: the ways taken after are the next one's)
            stand, rnd = e[1:], rnd + (stage == 'rounds')
            if part == 'cheaper':
                ends_v[1:] = [e[2]]
            elif part != 'late':
                ends_v[:] = [e[2]]
        elif e[0] == 'V':
            # (read for every try, kept or not: a try stands only where the whole then costs less)
            cost = e[1] if cost is None else min(cost, e[1])
            if part == 'cheaper':
                costs.append(cost)
        elif e[0] == 'L':
            m = re.search(r'let out flat into a pocket between the lanes: (.*?) -- by a via now', e[1])
            pocket += len(m.group(1).split(', ')) if m else 0
        elif e[0] == 'D':
            n_place, n_off = n_place + 1, n_off + len(e[2])
            times[e[1]] += 1
        # (in the turns a placing: what stands put on again as they begin is no way taken)
        if e[0] == ('D' if LAT_PART_OF[stage] == 'turns' else 'P'):
            marks[part].append(j + 1)
            how[j + 1] = {'stage': stage, 'party': e[1], 'stand': stand, 'cost': cost, 'placings': n_place, 'round': rnd}
    return {'marks': marks, 'how': how, 'n_place': n_place, 'n_off': n_off, 'hardest': times.most_common(1)[0] if times else None,
            'costs': costs, 'ends_v': ends_v, 'pocket': pocket, 'stand': stand, 'cost': cost}


def lattice_prep(film):
    """the group's ends made ready for drawing, in the bench's frame: each part's lattice, the search the film follows
    (the chosen start's, in its own process: the state the field was laid from, or laid again from) sampled part by
    part, every start's search sampled for the starts' scene, one placing that put others off, and the field as laid
    -- the states all the search's own (the re-run's trace, which reproduced the run's group.json, its field's copper
    and its starts' worths), the numbers the run's own record's"""
    G, Lt = film.S.G, film.S.Lt
    lat = Story()
    lat.G = G
    tb = G.tb
    lat.TW = float(film.rules.get('TW', 0.1))
    lat.VD = float(film.rules.get('via', 0.25))

    def pt(st, i, j):
        return tb((st['X'][i], st['Y'][j]))
    lat.pt = pt
    geo_ = {}

    def geo(play, seg, rid, a):
        """[(leg, its pieces (x0, y0, x1, y1, width, layer), its via, its points (layer, (x, y)))] of way `rid` on
        part a: a lane's points in turn from its ball; any other party's joined where they are neighbours"""
        k = (id(play), rid, a)
        if k not in geo_:
            st, got = seg['static'][a], []
            lay = st['layers']
            for a_, leg, P, via in play.body[rid]:
                if a_ != a:
                    continue
                q = [(lay[P[n]] if P[n] >= 0 else None, P[n + 1], P[n + 2]) for n in range(0, len(P), 3)]
                own = not leg.startswith('#')
                segs = []
                for (L1, i1, j1), (L2, i2, j2) in zip(q, q[1:]):
                    if L1 == L2 and L1 and (i1, j1) != (i2, j2) and (own or max(abs(i1 - i2), abs(j1 - j2)) <= 1):
                        segs.append((*pt(st, i1, j1), *pt(st, i2, j2), lat.TW, L1))
                got.append((leg, segs, pt(st, *via) if via else None, [(L, pt(st, i, j)) for L, i, j in q]))
            geo_[k] = got
        return geo_[k]
    lat.geo = geo
    # ---- every start's search, in the process that searched it
    lat.starts = {}
    for f in Lt['start_files']:
        play = _SearchPlay(os.path.join(Lt['dir'], f))
        for s_ in play.segments():
            if not s_['laid']:
                lat.starts[s_['start']] = (play, s_)
    if not lat.starts:
        return None
    lat.chosen = chosen = G.chosen if G.chosen in lat.starts else min(lat.starts)
    play, seg = lat.play, lat.seg = lat.starts[chosen]
    ev, i0, i1 = play.ev, seg['i0'], seg['i1']
    lat.static = seg['static']
    lat.aids = list(lat.static)
    # (the bus the film follows -- the group's featured bus, featured_bus -- among the group's. And the nets of its
    # lanes its ends make cross another, each with how many: the film's own solve's crossing pairs)
    bus_of = {l_: b for b, ls in seg['buses'].items() for l_ in ls}
    import group_ends
    bkey = group_ends.bus_key(film.S.name)
    lat.lanes = set(bus_of)
    lat.mine = lambda leg: leg in bus_of and (len(seg['buses']) == 1 or bus_of[leg] == bkey)               # noqa: E731
    # (a line's second lane is called by its bus too, lattice_ends.lane_names: its net, and how it is said beside the first)
    net_of = lambda leg: leg[len(f'{bus_of[leg]}:'):] if leg.startswith(f'{bus_of.get(leg)}:') else leg    # noqa: E731
    lanes_of = collections.Counter(map(net_of, bus_of))
    lat.say = lambda leg: spoken(net_of(leg)) if lat.mine(leg) or lanes_of[net_of(leg)] < 2 else \
        f'{film.S.say(bus_of[leg])}\'s {spoken(net_of(leg))}'                                               # noqa: E731
    lat.src = next((a for a in lat.aids if lat.static[a]['ref'] == film.S.src), lat.aids[0])
    lat.crossing = collections.Counter(n_ for pr in (film.S.T.get('windows') or {}) for ln_ in str(pr).split('|')
                                       for n_ in film.S.legs.get(ln_, [ln_]))
    # ---- the search followed: the moments a party has just taken a way, part by part, each part its share of them
    rd = read_search(ev, i0, i1)
    marks, how, stand, cost, costs, n_place, n_off = (rd[k] for k in ('marks', 'how', 'stand', 'cost', 'costs', 'n_place', 'n_off'))
    lat.n_place, lat.n_off, lat.costs, lat.ends_v, lat.pocket, lat.hardest = n_place, n_off, costs, rd['ends_v'], rd['pocket'], rd['hardest']
    # (before its first count nothing is known: the numbers wait for it)
    lat.samples, lat.parts, at = [], [], 0.0
    whole = sum(w_ for nm, w_ in LAT_PARTS if marks[nm])
    for nm, w_ in LAT_PARTS:
        mk = marks[nm]
        if not mk:
            continue
        n_ = max(2, int(LAT_SAMPLES * w_ / whole))
        pick = sorted({mk[int(round(q * (len(mk) - 1) / (n_ - 1)))] for q in range(n_)}) if len(mk) > n_ else mk
        k0 = len(lat.samples)
        for j in pick:
            h = how[j]
            lat.samples.append(dict(h, state=play.to(j), stand=h['stand']))
        lat.parts.append((nm, at, at + w_ / whole, k0, len(lat.samples)))
        at += w_ / whole
    lat.final = play.to(i1)
    last = next((e[1:] for e in reversed(ev[i0:i1]) if e[0] == 'N'), stand) or [0, 0, 0]
    if lat.samples:
        lat.samples.append({'stage': lat.samples[-1]['stage'], 'party': None, 'state': lat.final, 'stand': last,
                            'cost': cost, 'placings': n_place, 'round': 0})
        nm, t0, t1, k0, _k1 = lat.parts[-1]
        lat.parts[-1] = (nm, t0, t1, k0, len(lat.samples))
    lat.worth_end = G.starts.get(chosen)
    # ---- the views: each part's lattice and a margin, in a magnifier of its own
    corners = lambda st: [pt(st, i, j) for i in (0, -1) for j in (0, -1)]                    # noqa: E731
    lat.boxes = _lat_boxes([tuple(max(v) - min(v) for v in zip(*corners(lat.static[a]))) for a in lat.aids])

    def view(st, box):
        c = corners(st)
        mg = 0.6 * max(st['ptx'], st['pty'])
        return fit_view(box, (min(q[0] for q in c) - mg, min(q[1] for q in c) - mg, max(q[0] for q in c) + mg,
                              max(q[1] for q in c) + mg))
    lat.view = view
    lat.views = {a: view(lat.static[a], box) for a, box in zip(lat.aids, lat.boxes)}
    # ---- the starts: each one's search sampled, its source's states
    lat.start_samples = {}
    for s_, (pl_, sg_) in sorted(lat.starts.items()):
        mk = [j + 1 for j in range(sg_['i0'], sg_['i1']) if pl_.ev[j][0] == 'P'] or [sg_['i1']]
        pk_ = sorted({mk[int(round(q * (len(mk) - 1) / (LAT_START_SAMPLES - 1)))] for q in range(LAT_START_SAMPLES)}) \
            if len(mk) > LAT_START_SAMPLES else mk
        lat.start_samples[s_] = {'aid': next(iter(sg_['static'])), 'seg': sg_, 'play': pl_,
                                 'states': [pl_.to(j) for j in pk_] + [pl_.to(sg_['i1'])]}
    # ---- a placing that put others off: the lane that took its way, the lanes it put off, the state before, and the
    # first in which each of them has a way again -- the followed bus's own where there is one, few put off, near the
    # middle of the turns
    lat.turn = None
    ds = [j for j in range(i0, i1) if ev[j][0] == 'D' and ev[j][1] in lat.lanes and ev[j][2]]
    best = None
    for n_, j in enumerate(ds):
        k, put = ev[j][1], [o for o in ev[j][2] if o in lat.lanes]
        if not put or len(put) < len(ev[j][2]):
            continue
        c_ = (not all(map(lat.mine, [k] + put)), len(put), abs(n_ - len(ds) / 2))
        if best is None or c_ < best[0]:
            best = (c_, j, k, put)
    if best is not None:
        _c, j, k, put = best
        # (back over the events of this placing alone: its own way, and the ones it put off)
        j0 = j
        while j0 > i0 and ev[j0 - 1][0] in 'PR' and ev[j0 - 1][1] in {k, *put}:
            j0 -= 1
        again = next((q for q in range(j + 1, i1) if all(o in play.to(q) for o in put)), None)
        before, after = play.to(j0), play.to(j + 1)
        if again is not None and all(o in before for o in put):
            lat.turn = {'lane': k, 'put': put, 'before': before, 'after': after, 'again': play.to(again)}
    # ---- the worked example: a lane of the followed bus, in the search's last state, that leaves the source through a
    # via onto another layer -- one its ends make cross another lane, where any does
    a_s = lat.src
    st_s = lat.static[a_s]
    cand = []
    for k, rid in lat.final.items():
        for leg, segs, via, pts in geo(play, seg, rid, a_s):
            if not lat.mine(leg) or via is None or not pts or pts[-1][0] in (None, st_s['pad_layer']):
                continue
            n_top, n_in = sum(1 for L_, _p in pts if L_ == st_s['pad_layer']), sum(1 for L_, _p in pts if L_ == pts[-1][0])
            cand.append((-lat.crossing.get(net_of(leg), 0), not (n_top >= 3 and n_in >= 4), len(pts), leg, rid))
    lat.example = None
    if cand:
        cand.sort()
        cand = [c for c in cand if c[:2] == cand[0][:2]]
        leg, rid = cand[(3 * len(cand)) // 4][3:]

        def end_on(a, rid_, leg_):
            """a lane's way out on part a: {its pieces, via, points, the layer it leaves on, the side it leaves by}"""
            st = lat.static[a]
            for g_, segs, via, pts in geo(play, seg, rid_, a):
                if g_ == leg_ and pts:
                    return {'aid': a, 'segs': segs, 'via': via, 'pts': pts, 'layer': pts[-1][0],
                            'face': _lat_side(lat, st, pts[-1][1]), 'ref': st['ref']}
            return None
        other = next((e_ for a in lat.aids if a != a_s for e_ in [end_on(a, rid, leg)] if e_), None)
        # (...and the lanes its ends make it cross, as the search left them at each part: drawn thin beside it)
        lane_of = {n_: ln_ for ln_, legs_ in film.S.legs.items() for n_ in legs_}
        me_ = lane_of.get(net_of(leg), leg)
        xl_ = sorted({o_ for pr in (film.S.T.get('windows') or {}) for o_ in str(pr).split('|')
                      if me_ in str(pr).split('|') and o_ != me_})
        rid_of = {net_of(g_[0]): (rid_, g_[0]) for rid_ in lat.final.values() for a in lat.aids for g_ in geo(play, seg, rid_, a) if lat.mine(g_[0])}
        across = [e_ for o_ in xl_[:3] for n_ in film.S.legs.get(o_, [o_]) if n_ in rid_of
                  for a in lat.aids for e_ in [end_on(a, *rid_of[n_])] if e_]
        ex = end_on(a_s, rid, leg)
        lat.example = dict(ex, leg=leg, layer0=ex['pts'][0][0], crosses=len(xl_), across=across, other=other)
    lat.field_segs, lat.field_vias = field_copper(G)
    print(f'whole_movie: the ends\' search followed -- start {chosen}, {len(lat.samples)} states drawn of '
          f'{sum(map(len, marks.values())):,} ways taken; {n_place:,} placings, {n_off:,} put off; the whole '
          + (f'{costs[0]:.1f} -> {costs[-1]:.1f}' if costs else 'not read') + f'; its worth {(lat.worth_end or [])[:3]}; '
          f'example lane {(lat.example or {}).get("leg")}, placing {(lat.turn or {}).get("lane")}')
    return lat


def field_copper(G, nets=None, less=()):
    """(segments, vias) of the group's field as laid (shared_field.kicad_pcb over prepared.kicad_pcb), in the bench's frame, as copper() gives them: of the nets `nets`, or of
    every net -- without the pieces `less`"""
    if G.field is None or G.prep is None:
        return [], []
    of = lambda pcb: nets if nets is not None else {n.name.split('/')[-1] for n in pcb.nets.values() if n.name}      # noqa: E731
    (fs, fv), (ps, pv) = copper(G.field, of(G.field), less), copper(G.prep, of(G.prep))
    vkey = lambda v: (round(v[0] * 1000), round(v[1] * 1000), v[3])                          # noqa: E731
    return ([(*G.tb(s[:2]), *G.tb(s[2:4]), *s[4:]) for s in minus(fs, ps, _skey)], [(*G.tb(v[:2]), *v[2:]) for v in minus(fv, pv, vkey)])


def _lat_side(lat, st, p):
    """the side of a part's lattice, as the film draws it (its frame may be the board's turned), a point of its edge is
    on"""
    c = [lat.pt(st, i, j) for i in (0, -1) for j in (0, -1)]
    x0, x1, y0, y1 = min(q[0] for q in c), max(q[0] for q in c), min(q[1] for q in c), max(q[1] for q in c)
    dx, dy = (2 * p[0] - x0 - x1) / ((x1 - x0) or 1.0), (2 * p[1] - y0 - y1) / ((y1 - y0) or 1.0)
    return ('right' if dx > 0 else 'left') if abs(dx) >= abs(dy) else ('bottom' if dy > 0 else 'top')


def _lat_balls(d, Z, s, st, lat, a=1.0, kinds=('bus', 'supply', 'plane', 'other')):
    """a part's balls by their kind's shape: a bus ball a ring, another signal's a thin ring, a supply ball a dot"""
    r = 0.45 * min(st['ptx'], st['pty'])
    for _pad, i, j, _n, kind in st['balls']:
        if kind not in kinds or a < 0.02:
            continue
        x, y = lat.pt(st, i, j)
        k = 'plane' if kind in ('supply', 'plane') else kind
        _ballmark(d, Z, s, x, y, k, mix(BODY, GBALL[k], a), r)


def _lat_state(d, Z, s, lat, play, seg, aid, state, a=1.0, others=0.45, hl=(), dim=None):
    """a state on part `aid`: every other party's copper, faint and thin, then every lane in its layers' colours, its
    via a ring; the parties `hl` drawn wider, the rest at `dim`"""
    ob, ov, bs, bv, hs, hv = [], [], [], [], [], []
    for k, rid in state.items():
        for leg, segs, via, _p in lat.geo(play, seg, rid, aid):
            to = (hs, hv) if k in hl else (ob, ov) if leg.startswith('#') else (bs, bv)
            to[0].extend(segs)
            to[1].extend([via] if via else [])
    w_ = max(1.0, lat.TW * s / SS)
    if others:
        _mdraw(d, Z, s, ob, ov, a * others, w_px=max(1.0, 0.6 * w_), via_d=lat.VD * 0.8)
    _mdraw(d, Z, s, bs, bv, a * (dim if dim is not None else 1.0), via_d=lat.VD)
    if hs or hv:
        _mdraw(d, Z, s, hs, hv, a, w_px=1.8 * w_, via_d=lat.VD * 1.1, via_col=(255, 255, 255))


def _lat_view(C, film, lat, draw_fn, title=lambda st: st['ref'], views=None):
    """each part of the search followed in its magnifier: draw_fn(d, Z, s, aid, static) -- at its whole lattice, or
    at views[aid]"""
    C.rect(BOARD, fill=BG)
    for a, box in zip(lat.aids, lat.boxes):
        st = lat.static[a]
        magnify(C, film, box, (views or {}).get(a, lat.views[a]),
                lambda d, Z, s, a=a, st=st: draw_fn(d, Z, s, a, st), title(st), frame=False)


def _lat_zoom(lat, a, pts, f):
    """array a's view a share f of the way from its whole lattice to the box round `pts` (board points) and two of its
    pitches more, at least six of its pitches across"""
    v0 = lat.views[a]
    if not pts or f <= 0:
        return v0
    st = lat.static[a]
    m_ = 2 * max(st['ptx'], st['pty'])
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    hw, hh = max((max(xs) - min(xs)) / 2 + m_, 1.5 * m_), max((max(ys) - min(ys)) / 2 + m_, 1.5 * m_)
    v1 = fit_view(lat.boxes[lat.aids.index(a)], (cx - hw, cy - hh, cx + hw, cy + hh))
    return tuple(p + (q - p) * f for p, q in zip(v0, v1))


def lattice_scenes(film, sc):
    """THE GROUP'S ENDS (group_ends.py, lattice_group.solve), appended to sc, before the bus's own run: what the lattice
    is, the starts searched side by side and the best chosen, the chosen start's search as it ran, one placing of it
    that put another lane off, and the field it hands on. Every state drawn is the search's own -- the re-run's trace
    (_trace_lattice, its outputs compared with the run's) -- and every number is read from the run's record (group.log,
    starts/, group.json) or that trace; what neither holds is not drawn"""
    G, lat = film.S.G, film.lat
    play, seg = lat.play, lat.seg
    a_s = lat.src
    st_s = lat.static[a_s]
    plw = lambda n, one, many=None: f'{n:,} {one if n == 1 else (many or one + "s")}'      # noqa: E731
    fmt = lambda v: f'{v:,.1f}'.rstrip('0').rstrip('.') if isinstance(v, float) else f'{v:,}'  # noqa: E731
    pts_n = len(st_s['X']) * len(st_s['Y'])
    free_n = len(st_s['free'].get(st_s['pad_layer'], ()))
    sites_n = len(st_s['site_ok'])
    pitch = st_s['ptx']
    # (the lattice's lines to a ball pitch: the ones between two balls)
    steps_ = sorted(b - a for a, b in zip(st_s['X'], st_s['X'][1:]))
    between_ = max(1, int(round(pitch / steps_[len(steps_) // 2])) - 1) if steps_ else 1
    ex = lat.example
    W_C = (255, 255, 255)

    def ring(d, x, y, rr, w=3):
        d.ellipse([x - rr, y - rr, x + rr, y + rr], outline=W_C, width=w * SS)

    # ------------------------------------------------------------------ the lattice
    def lattice(C, t, T_):
        a1, a2, a3, a4 = ease(span(t, 0.03, 0.15)), ease(span(t, 0.2, 0.3)), ease(span(t, 0.3, 0.4)), ease(span(t, 0.42, 0.5))
        a5 = span(t, 0.52, 0.8)

        def draw(d, Z, s, a, st):
            pl_, h_ = st['pad_layer'], min(st['ptx'], st['pty']) / 2
            dim_ = 1.0 - 0.65 * ease(span(t, 0.5, 0.56))
            if a2 > 0.02:
                # (the points a track's centre may stand on, on the pads' layer: a dot each, in its colour)
                col = mix(BODY, layer_col(pl_), 0.75 * a2 * dim_)
                r = max(1.2 * SS, 0.045 * s * h_ / 0.25)
                for i, j in st['free'].get(pl_, ()):
                    x, y = Z(*lat.pt(st, i, j))
                    d.ellipse([x - r, y - r, x + r, y + r], fill=col)
            if a3 > 0.02:
                # (the places a via fits on: a small white square each)
                col = mix(BODY, (235, 235, 235), a3 * dim_)
                r = max(1.5 * SS, 0.06 * s * h_ / 0.25)
                for i, j in st['site_ok']:
                    x, y = Z(*lat.pt(st, i, j))
                    d.rectangle([x - r, y - r, x + r, y + r], outline=col, width=max(1, SS))
            _lat_balls(d, Z, s, st, lat, a1 * (0.45 if a5 > 0 else 1.0))
            if a4 > 0.02:
                # (the edge: a lane's way out ends on it, by one of the four faces)
                c0, c1 = Z(*lat.pt(st, 0, 0)), Z(*lat.pt(st, -1, -1))
                d.rectangle([min(c0[0], c1[0]), min(c0[1], c1[1]), max(c0[0], c1[0]), max(c0[1], c1[1])],
                            outline=mix(BODY, (200, 204, 212), a4 * (0.5 + 0.5 * dim_)), width=2 * SS)
            if ex and a5 > 0:
                for x_ in ex['across']:
                    if x_['aid'] == a:
                        _mdraw(d, Z, s, x_['segs'], [x_['via']] if x_['via'] else [], ease(span(t, 0.62, 0.7)),
                               w_px=max(1.4, 0.55 * lat.TW * s / SS), via_d=lat.VD * 0.9, via_col=(200, 204, 212))
                for e_ in ([ex] if a == a_s else []) + ([ex['other']] if ex['other'] and ex['other']['aid'] == a else []):
                    P = e_['pts']
                    n_ = max(1, int(round(a5 * (len(P) - 1) * 1.15)))
                    segs = [(p[0], p[1], q[0], q[1], lat.TW, L1) for (L1, p), (L2, q) in zip(P[:n_], P[1:n_ + 1]) if L1 == L2]
                    _mdraw(d, Z, s, segs, [e_['via']] if e_['via'] and n_ >= len(P) * 0.5 else [], 1.0,
                           w_px=max(2.4, lat.TW * s / SS), via_d=lat.VD * 1.2, via_col=W_C)
                    rr = 0.42 * s * h_ / 0.4
                    ring(d, *Z(*P[0][1]), rr)
                    if n_ >= len(P) - 1:
                        qx, qy = Z(*P[-1][1])
                        ring(d, qx, qy, rr)
                        lab = 'its tooth' if a == a_s else 'its berth'
                        # (the label outside the part, by the side the end is on)
                        g_ = 2 * rr + 8 * SS
                        ox, oy, h_a = {'right': (g_, 0, 'l'), 'left': (-g_, 0, 'r'), 'top': (0, -g_ - 22 * SS, 'm'),
                                       'bottom': (0, g_ + 22 * SS, 'm')}[e_['face']]
                        d.text((qx + ox, qy + oy - 2 * SS), lab, font=font(20 * SS, True), fill=W_C, anchor=h_a + 'b')
                        d.text((qx + ox, qy + oy + 2 * SS), f'on {e_["layer"]}', font=font(18 * SS, True),
                               fill=layer_col(e_['layer']), anchor=h_a + 't')
        # (the example: each part's magnifier closes in on the lane's way out there, and back out at the rule)
        zf = ease(span(t, 0.5, 0.58)) * (1.0 - ease(span(t, 0.8, 0.86)))
        zv = {}
        if ex and zf > 0:
            for e_ in (ex, ex['other']):
                if e_:
                    a = e_['aid']
                    zv[a] = _lat_zoom(lat, a, [p[1] for x_ in (e_, *ex['across']) if x_['aid'] == a for p in x_['pts']], zf)
        _lat_view(C, film, lat, draw, title=lambda st: f'{st["ref"]}: {len(st["X"])} x {len(st["Y"])} points, {st["ptx"]:.2f} mm pitch',
                  views=zv)
        big_numbers(C, BRAID, [(f'{pitch:.2f} mm', f'{st_s["ref"]}\'s pitch: a point on every ball, {between_} between two'),
                               (f'{free_n:,}', f'points a track may stand on, of {pts_n:,}, on {st_s["pad_layer"]}'),
                               (f'{sites_n:,}', 'places a via fits')], ease(span(t, 0.03, 0.15)))
    ex_say = []
    if ex:
        ex_say = [(0.5, f'Take {lat.say(ex["leg"])}: from its ball on {ex["layer0"]}, one via onto {ex["layer"]}, out '
                        f'the {ex["face"]} edge: its tooth.'
                        + (f' At {spoken(ex["other"]["ref"])}, its berth is on {ex["other"]["layer"]}.' if ex['other']
                           else '')
                        + (f' Its ends put it across {plw(ex["crosses"], "other lane")}, drawn thin.' if ex['across']
                           else ''), 0.8)]
    sc.append(Scene('lat_lattice', 'lattice', 16, lattice, [], says=[
        (0, f'{spoken(st_s["ref"])}\'s ends are found on a lattice, a point on every ball and {between_} between: small dots '
            'are free to a track, squares fit a via.', 0.5)] + ex_say + [
        (0.82, 'So every lane\'s end: from its ball, at most one via, to the edge.')],
        cues=[(0.03, 'shimmer', 0.6), (0.2, 'shimmer', 0.4), (0.3, 'tick', 0.5), (0.42, 'swell', 0.4), (0.52, 'zip', 0.6),
              (0.82, 'chord', 0.5)]))

    # ------------------------------------------------------------------ the starts, side by side
    starts_ = sorted(lat.start_samples)
    wv = {s_: G.starts.get(s_) for s_ in starts_}
    best = lat.chosen
    cols = len(starts_)
    sbox = [(BOARD[0] + k * (BOARD[2] - BOARD[0]) / cols + (4 if k else 0), BOARD[1],
             BOARD[0] + (k + 1) * (BOARD[2] - BOARD[0]) / cols - (4 if k < cols - 1 else 0), BOARD[3])
            for k in range(cols)]
    sv = {s_: lat.view(lat.start_samples[s_]['seg']['static'][lat.start_samples[s_]['aid']], sbox[k])
          for k, s_ in enumerate(starts_)}

    def starts(C, t, T_):
        C.rect(BOARD, fill=BG)
        a_end = ease(span(t, 0.74, 0.84))
        f = span(t, 0.08, 0.7)
        for k, s_ in enumerate(starts_):
            d_ = lat.start_samples[s_]
            sts = d_['states']
            state = sts[min(len(sts) - 1, int(f * (len(sts) - 1) + 0.5))] if f > 0 else {}
            dim_ = 1.0 - 0.6 * a_end if s_ != best else 1.0

            def draw(d, Z, s, d_=d_, state=state, dim_=dim_):
                _lat_balls(d, Z, s, d_['seg']['static'][d_['aid']], lat, 0.5 * dim_, kinds=('bus',))
                _lat_state(d, Z, s, lat, d_['play'], d_['seg'], d_['aid'], state, a=dim_, others=0.3)
            magnify(C, film, sbox[k], sv[s_], draw, f'start {s_}', frame=False)
            if s_ == best and a_end > 0.02:
                C.rect(sbox[k], outline=mix(BG, (255, 255, 255), a_end), width=3, r=8)
        rows = []
        for s_ in starts_:
            w_ = (wv.get(s_) or []) if f >= 1.0 else []
            rows.append([f'start {s_}' + ('  (the best)' if s_ == best and a_end > 0.5 else ''),
                         G.start_names.get(s_, ''), fmt(int(w_[0])) if w_ else '...',
                         fmt(round(w_[1], 1)) if w_ else '...', fmt(int(w_[2])) if w_ else '...',
                         f'{w_[3]:,.0f} mm' if len(w_) > 3 else '...'])
        side_table(C, BRAID, 'the least wins, read from left to right: left without a way; vias, the ones its lanes will need between '
                   'the parts too; lanes out of order; length', rows, px=17, widths=[0.18, 0.4, 0.1, 0.1, 0.1, 0.12],
                   bold_first=f'start {best}  (the best)')
    w_b = wv.get(best) or [0, 0, 0]
    sc.append(Scene('lat_starts', 'starts', 12, starts, [], says=[
        (0, f'The order the lanes are taken in matters, so the search starts {len(starts_)} ways, side by side'
            + (f'; all took {G.starts_secs:.0f} seconds.' if G.starts_secs else '.'), 0.6),
        (0.62, f'The least wins: nothing left without a way, then vias, crossings, length. Start {best}: '
               f'{fmt(round(w_b[1], 1))} vias, {plw(int(w_b[2]), "crossing")}.')],
        cues=[(0.08, 'swell', 0.4), (0.7, 'tick', 0.6), (0.76, 'chord', 0.8)]))

    # ------------------------------------------------------------------ the search followed
    smp = lat.samples
    LEFT = {'rounds': 'lanes, balls and pads that still share a place, or have none',
            'turns': 'lanes, balls and pads waiting for a place',
            'cheaper': 'the least it all has cost so far, length too, in vias'}

    def search(C, t, T_):
        f = span(t, 0.02, 0.97)
        nm, t0, t1, k0, k1 = next((p for p in lat.parts if f < p[2]), lat.parts[-1])
        k = min(k1 - 1, k0 + int(span(f, t0, t1) * (k1 - 1 - k0) + 0.5))
        s_ = smp[k]

        def draw(d, Z, s, a, st):
            _lat_balls(d, Z, s, st, lat, 0.45)
            _lat_state(d, Z, s, lat, play, seg, a, s_['state'], others=0.4)
            if s_['party'] in lat.lanes:
                for _leg, _s, _v, P in lat.geo(play, seg, s_['state'].get(s_['party']), a) if s_['party'] in s_['state'] else ():
                    if P:
                        ring(d, *Z(*P[0][1]), 0.6 * s * min(st['ptx'], st['pty']), 2)
        _lat_view(C, film, lat, draw)
        left, vias, crossed = s_['stand'] or ('...',) * 3
        num = lambda v: v if isinstance(v, str) else fmt(v)                                  # noqa: E731
        # (the whole's cost is read once every lane has been laid again)
        dear = nm == 'cheaper' and s_['cost'] is not None
        big_numbers(C, (BRAID[0], BRAID[1], BRAID[2], BRAID[3] - 40),
                    [(f'{s_["cost"]:,.1f}' if dear else num(left), LEFT[nm if dear or nm == 'rounds' else 'turns']), (num(vias), 'vias at the lanes\' ends'),
                     (num(crossed), 'pairs of lanes out of order on one layer')], 1.0)
        C.text(BRAID[0] + 20, BRAID[3] - 30, LAT_STAGE[s_['stage']]
               + (f'   ·   round {s_["round"]}' if s_['round'] else '')
               + (f'   ·   {plw(s_["placings"], "placing")}' if s_['placings'] else ''), 17, DIM)
    at = {nm: 0.02 + 0.95 * t0 for nm, t0, _t1, _k0, _k1 in lat.parts}
    say_s = [(0, f'Start {best}\'s search, as it ran. Every lane, supply ball and pad takes its cheapest way; a shared place grows '
                 'dearer, round after round.')]
    rd_ = next((smp[k1 - 1] for nm, _t0, _t1, _k0, k1 in lat.parts if nm == 'turns'), None)
    if 'turns' in at and rd_:
        say_s.append((at['turns'], ('Then one owner a place: whoever needs a taken place puts its holder off, and that one waits '
                                    f'its turn. {plw(rd_["placings"], "placing")}' if lat.n_off else
                                    f'Then one owner a place, one after another: {plw(rd_["placings"], "placing")}, nobody put off')
                      + (', and each has a way.' if not lat.samples[-1]['stand'][0] else
                         f', and {lat.samples[-1]["stand"][0]:,} left without a way.')))
    if 'cheaper' in at and lat.costs:
        c0, c1, v0, v1 = lat.costs[0], lat.costs[-1], (lat.ends_v or [0])[0], (lat.ends_v or [0])[-1]
        say_s.append((at['cheaper'], 'Then the whole is made cheaper, the dearest lane first'
                      + (f': the {v0:,} vias at the lanes\' ends become {v1:,}.' if v1 < v0 else
                         ': no try costs less.' if abs(c1 - c0) < 1e-6 else ': shorter ways, as many vias.' if v1 == v0 else '.')))
    if 'late' in at:
        say_s.append((at['late'], f'Last, {plw(lat.pocket, "ball")} in a pocket between the lanes {"gets" if lat.pocket == 1 else "get"} a via '
                                  'instead.' if lat.pocket else
                      'Last, a few are laid again round what the rest decided.'))
    sc.append(Scene('lat_search', 'search', 20, search, [], says=say_s,
                    cues=[(0.0, 'shimmer', 0.4)] + [(0.02 + 0.95 * q / 10, 'tick', 0.3) for q in range(1, 10)]
                    + [(0.97, 'chord', 0.7)]))

    # ------------------------------------------------------------------ one placing: who is put off waits its turn
    tn = lat.turn
    if tn:
        many = len(tn['put']) > 1
        who = f'{len(tn["put"])} other lanes' if many else lat.say(tn['put'][0])

        def turn(C, t, T_):
            ph = 0 if t < 0.3 else 1 if t < 0.62 else 2
            state, hl = ((tn['before'], tn['put']), (tn['after'], [tn['lane']]), (tn['again'], tn['put']))[ph]

            def draw(d, Z, s, a, st):
                _lat_balls(d, Z, s, st, lat, 0.4)
                _lat_state(d, Z, s, lat, play, seg, a, state, others=0.3, hl=hl, dim=0.35)
                for k in hl:
                    for _leg, _s, _v, P in lat.geo(play, seg, state[k], a) if k in state else ():
                        if P:
                            ring(d, *Z(*P[0][1]), 0.6 * s * min(st['ptx'], st['pty']))
            # (each part's magnifier closes in on the lanes it is about)
            zf, zv = ease(span(t, 0.0, 0.12)), {}
            for a in lat.aids:
                P_ = [q[1] for k, st_ in [(k, st_) for st_ in (tn['before'], tn['after'], tn['again']) for k in (tn['lane'], *tn['put'])]
                      if k in st_ for _leg, _s, _v, P in lat.geo(play, seg, st_[k], a) for q in P]
                if P_:
                    zv[a] = _lat_zoom(lat, a, P_, zf)
            _lat_view(C, film, lat, draw, views=zv)
            big_numbers(C, BRAID, [(fmt(lat.n_place), 'placings in the turns'), (fmt(lat.n_off), 'times one was put off'),
                                   (fmt(lat.hardest[1]) if lat.hardest else '0', 'placings of the one placed most often')], 1.0)
        sc.append(Scene('lat_turn', 'search', 10, turn, [], says=[
            (0, f'One placing. Here {who} {"stand" if many else "stands"} where {lat.say(tn["lane"])} wants to go.'),
            (0.3, f'It takes its cheapest way, and {who} {"are" if many else "is"} put off.'),
            (0.62, f'{who[0].upper() + who[1:]} {"find" if many else "finds"} another way. Each time one has to be placed it '
                   'counts for more, so one with few ways comes to keep its place.')],
            cues=[(0.04, 'mark', 0.4), (0.3, 'alert', 0.4), (0.62, 'chord', 0.6)]))

    # ------------------------------------------------------------------ the field handed on
    fs_ = lat.field_segs
    fv_ = lat.field_vias
    dr_ = G.drawn or (len(fs_), len(fv_))

    def field(C, t, T_):
        a_ = ease(span(t, 0.05, 0.4))

        def draw(d, Z, s, a, st):
            _lat_balls(d, Z, s, st, lat, 0.4)
            _mdraw(d, Z, s, [q[:6] for q in fs_], [v[:2] for v in fv_], a_, via_d=lat.VD)
        _lat_view(C, film, lat, draw)
        rb_ = G.read_back
        big_numbers(C, BRAID, [(f'{dr_[0]:,}', 'tracks drawn: the lanes\' ends, the supply balls\' stubs and straps'),
                               (f'{dr_[1]:,}', 'vias'),
                               (f'{rb_[0]:,} of {rb_[1]:,}' if rb_ else '', 'other balls read back joined to a via')],
                    ease(span(t, 0.3, 0.45)))
    nb_ = sum(v['with'] for v in G.bus_lines.values())
    w0 = G.walled[0] if G.walled else None
    sc.append(Scene('lat_field', 'field', 9, field, [], says=[
        (0, f'What it found is laid, the shared field: {dr_[0]:,} tracks and {dr_[1]:,} vias, both ends of {nb_ - G.more:,} nets'
            + (f'; {len(G.on):,} of them go on from chip to chip and have two more' if G.on else '') + '. The buses '
            'are routed on it.')] + ([
        (0.55, f'The first field laid walled in {plw(len(G.walled), "pad")}, {spoken(w0["ref"])} pad {spoken(w0["pad"])}'
               f'{" among them" if len(G.walled) > 1 else ""}: a place is kept for its via, and the field is laid again.')]
            if w0 else []),
        cues=[(0.05, 'swell', 0.6), (0.45, 'shimmer', 0.6)]))
    # (each scene's caption its narration)
    for s_ in sc:
        if s_.key.startswith('lat_'):
            s_.captions = [(ln[0], written(ln[1])) for ln in s_.says]


def cut_film(film, sc):
    """THE FILM'S CUT, five minutes at most: a cold open on the copper, the group's ends -- the
    lattice they are found on and one lane's (a tooth, a berth), the search as it ran, the field -- then ONE bus end to end (its ends, strings,
    frame, solve, geometry, snap, audit and lay), its loop told plainly, the negotiation with the other buses, every
    bus together, and a closing. The scenes kept, in that order, with their lengths and their narration: every number
    read from the run's record, each line its caption too"""
    S, T = film.S, film.S.T
    G, N = getattr(S, 'G', None), film.neg
    by = {s_.key: s_ for s_ in sc}
    nl, nn = len(film.M), len(S.nets)
    n_cross = len(T['windows'])
    plans = film.plan_meta
    plw = lambda n, one, many=None: f'{n:,} {one if n == 1 else (many or one + "s")}'      # noqa: E731

    def say(key, lines, secs=None, stage=None):
        s_ = by.get(key)
        if s_ is None:
            return
        s_.says = [ln for ln in lines if ln and ln[1]]
        s_.captions = [(ln[0], written(ln[1])) for ln in s_.says]
        if secs is not None:
            s_.secs = secs
        if stage is not None:
            s_.stage = stage

    # ------------------------------------------------------------------ the cold open, on the copper
    nets_all = nn if not G else sum(b['routed'] for b in G.plan) - G.more if G.plan else len(set().union(*G.nets.values()))
    on_ = f', {len(G.on):,} of them on from chip to chip' if G and G.on else ''
    if N:
        def opening(C, t, T_):
            a = ease(span(t, 0.0, 0.25))
            neg_view(C, film, lambda d, Z, s: None, None, show={b: a for b in N.buses}, field=0.0)
            a2 = ease(span(t, 0.1, 0.35))
            x = (NEG_SIDE[0] + NEG_SIDE[2]) / 2
            C.text(x, 470, film.title, 64, mix(BG, TEXT, a2), bold=True, anchor='mm')
            C.text(x, 545, f'{len(N.buses)} buses, {nets_all} nets, off one array{on_}', 28, mix(BG, DIM, a2), anchor='mm')
            C.text(x, 590, f'one of them, {S.called}, followed end to end', 24, mix(BG, DIM, a2), anchor='mm')
        by['open'] = Scene('open', None, 7, opening, [], cues=[(0, 'swell', 0.6)])
        say('open', [(0, f'{len(N.buses)} buses, {nets_all} nets, routed off one array{on_}, every lane planned whole '
                         f'before any copper is laid.')])
    # ------------------------------------------------------------------ one bus, end to end
    # (of the nets another bus lays too, that bus's lane is copper in the way here, joint_lanes.apart: said where it is first seen)
    mine = G.nets.get(S.name, set()) if G else set()
    also = [b for b in (G.nets if G else ()) if b != S.name and G.nets[b] & mine]
    two = len(set().union(*(G.nets[b] for b in also)) & mine)
    say('ends', [(0, f'Now one bus, {spoken_bus(S.src)} to {spoken_bus(S.dest)}, end to end: {nl} lanes, from their teeth to '
                     'their berths.'),
                 (0.3, (f'All {two:,}' if two == nn else f'{two:,}') + f' of its nets are lanes of {" or of ".join(map(S.say, also))} too. Those lanes stand in the way here '
                       'like any other net\'s copper, and are drawn so, faint.' if two else ''),
                 (0.72, f'Their two orders fix every crossing: {n_cross:,} pairs of lanes must cross.')], secs=14 if two else 9)
    bent = sum(1 for n, P in film.strings.items() if plen(P) > math.hypot(P[-1][0] - P[0][0], P[-1][1] - P[0][1]) + 0.01)
    say('strings', [(0, 'Each lane starts as a string from tooth to berth, pulled taut round the copper in its way.'),
                    (0.66, f'{"None bends" if not bent else "One bends" if bent == 1 else f"{bent:,} bend"}. A string has no width '
                           'and no layer yet.')], secs=7)
    say('frame', [(0, 'The frame: a trunk from source to destination, and rings round the destination. Each string '
                      'becomes a reference along it.')], secs=7)
    last = plans[-1] if plans else {'vias': 0}
    proved = T['final'].get('proved', True)
    v0, v1 = plans[0]['vias'] if plans else 0, last['vias']
    fewer = (f'from {v0:,} changes of layer down to {v1:,}' if v1 < v0 else
             f'each with {v1:,} changes of layer' if all(p_['vias'] == v1 for p_ in plans) else
             f'the last with {v1:,} changes of layer')
    say('solve', [(0, 'The solve places every crossing and every change of layer, for all lanes at once.'),
                  (0.14, f'Below, the plan as a braid: a strand a lane in its layer\'s colour, white rings for vias; '
                         f'{len(film.used)} of the {len(film.LN)} layers carry lanes.'),
                  (0.3, (f'It finds {len(plans):,} plans, {fewer}' if len(plans) > 1 else
                         f'It finds its plan, with {v1:,} changes of layer')
                   + ('. None is cheaper by a via: proved.' if proved else ', and stops after a fixed amount of work.')),
                  (0.72, 'What goes on is the plan that passed the loop, after the negotiation: both come later.'
                   if N and S.failed else
                         'The plan that goes on is the one that passed the loop, which comes later.' if S.failed else
                         'Its plan goes on to the geometry.')], secs=18)
    if 'geometry' in by:
        say('geometry', [(0, 'The geometry: one linear program turns the order into millimetres, an offset for every '
                             'lane at every column.'),
                         (0.68, 'Its second pass holds each lane to one side of every island of another part\'s '
                                'pads.')], secs=20)
    say('start', [(0, 'The geometry turns the order into millimetres. A first linear program, in the frame, gives it a '
                      'start.')], secs=6)
    say('cells', [(0, 'Then it works on the board itself: each layer\'s free space is cut into triangles, called cells.'),
                  (0.86, 'Vias get cells of their own.')], secs=8)
    say('points', [(0, 'The start is read onto the cells.'),
                   (0.28, 'Square points slide along the cell edges; round points move freely inside them.')], secs=6)
    Et = S.Et or {}
    hops = sum(r['hops'] for r in Et.get('rounds', []))
    say('rounds', [(0, 'Round after round, one linear program moves every via and every point a little, and nothing '
                       'passes through anything.'),
                   (0.72, f'Over {len(Et.get("rounds", [])):,} rounds, vias changed cell {"once" if hops == 1 else f"{hops:,} times"}.' if hops else
                          f'It runs {len(Et.get("rounds", [])):,} rounds.')], secs=12)
    say('hop', [(0, 'A via pressed against its cell\'s edge moves on into the next.')], secs=4)
    say('slide', [(0, 'A via with no room slides along its own lane, to the most open place within reach.')], secs=6)
    say('snap', [(0, 'The snap puts the plan on the router\'s grid: the differential pairs first, with forty-five '
                     'degree turns,' if S.pairs else 'The snap puts the plan on the router\'s grid,'),
                 (0.6, 'then every single lane.')], secs=9)
    ea_ = []
    if S.ends_again:
        # (its first loop stopped at crowded ends, and the loop ran again on the fanout repaired where they stood)
        st_ = [m for ln in S.ends_again['static'] for m in [re.match(r'STATIC (\S+) at the (teeth|berths)', ln)] if m]
        mv_ = [m for ln in S.ends_again['moved'] for m in [re.match(r'ends_\w+: (.+?) moved by \([^)]*\) \(([\d.]+) mm\)', ln)]
               if m]
        what_ = (f'{spoken(st_[0].group(1))} stood too close at its {st_[0].group(2)}' if len(st_) == 1 else
                 f'{len(st_)} lanes stood too close at their ends' if st_ else 'its ends were crowded')
        fix_ = (f'a {mv_[0].group(1)} was moved {float(mv_[0].group(2)):g} millimetres' if len(mv_) == 1 else
                f'{len(mv_)} pieces of the fanout were moved' if mv_ else 'the fanout was repaired there')
        ea_ = [(0.5, f'Its first loop stopped here: {what_}. {fix_[0].upper() + fix_[1:]}, the loop ran again, and this '
                     'plan passed.')]
    say('audit', [(0, 'The audit checks the plan exactly as the router will get it.' + ('' if S.by_lay else
                      ' It passes only complete and clean.'))]
        + ([(0.42, 'This one was still a little short, so it was laid as it stood: no net open, no design rule error, and that '
                   'passes it.')] if S.by_lay else []) + ea_, secs=9 if ea_ or S.by_lay else 5)
    say('route', [(0, 'The lay: the router lays the copper, each lane held to its band' + (', the pairs first.' if S.pairs
                                                                                         else '.')),
                  (0.45, '' if not S.again else f'{spoken(S.again[0])} was left open at first: planned again by itself, round the copper of the rest, it is laid last.'
                   if len(S.again) == 1 else f'{len(S.again)} lanes were left open at first: planned again by themselves, round the copper of the rest, they are laid last.'),
                  (0.85, ('All connected' if S.connected else 'Not all connected')
                         + (', no design rule errors: ' if S.drc_clean else ', with design rule errors: ')
                         + f'{film.vias_ours:,} vias and {film.mm_ours:,.0f} millimetres, as laid.')], secs=12,
        stage='lay')
    if S.failed:
        nf = len(S.failed)
        fd = []
        for r in S.failed:
            m_ = 0
            for line in _read(os.path.join(S.loop, f'p{r["i"]}.audit')).splitlines():
                if re.match(r'^(PITCH|STATIC|DIVE|SHAPE) [A-Z]', line) and (
                        re.search(r'at \((-?\d+\.\d+),\s*(-?\d+\.\d+)\)', line)
                        or re.search(r'^DIVE \S+\s+\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)', line)):
                    m_ += 1
            fd.append((r['i'], m_))
        if len(fd) > 2 and len({m_ for _i, m_ in fd[1:]}) == 1:
            rest_ = (', '.join(f'{i}' for i, _m in fd[1:-1]) + f' and {fd[-1][0]}')
            rest_ = f'Rounds {rest_} were {plw(fd[1][1], "place")} short each.'
        else:
            rest_ = ', '.join(f'round {i} {plw(m_, "place")} short' for i, m_ in fd[1:])
            rest_ = (f'Then {rest_}.' if rest_ else '')
        say('loop', [(0, f'That was loop round {S.lr}. Round {fd[0][0]}\'s audit had found {plw(fd[0][1], "place")} '
                         'short; what it found went back to the solve and the geometry, and the round ran again.'),
                     (1.0 / nf, (f'{rest_} ' if rest_ else '') + f'Round {S.lr} passed.')],
            secs=max(9.0, 4.5 * nf))
    # ------------------------------------------------------------------ the negotiation
    if N:
        fin_ = lambda b: N.ph[b]['end']                                                      # noqa: E731
        say('negotiate', [(0, f'The {len(N.buses)} buses were routed at once, each by its own whole route, in a '
                              f'standing order: {", then ".join(S.say(b) for b in N.order)}.'),
                          (0.6, 'Each solved a first plan alone, published it, and waited.')], secs=9)
        kept_ = len(N.broken) - len(N.new_broken)
        if N.couplings:
            say('couplings', [(0, f'Then one coupled solve: all the buses\' models in one, coupled where their lanes cross '
                                  f'or pass near: {len(N.couplings):,} couplings.'),
                              (0.35, f'The plans solved alone break {len(N.broken_alone):,} of them.'),
                              (0.62, f'The coupled plan settles {len(N.settled):,}, leaves {kept_:,}, and breaks '
                                     f'{len(N.new_broken):,} new ones: {len(N.broken):,} in all.')], secs=13)
        else:
            # (nothing to couple: no scene of zeros)
            by.pop('couplings', None)
            say('negotiate', [*by['negotiate'].says, (0.82, 'No lane of one crosses or passes near another\'s here: each keeps '
                                                            'its own plan.')], secs=11)
        if film.coupled:
            v_own, v_cp = (sum(len(v) for v in P_.changes.values()) for P_ in (film.root, film.coupled))
            say('coupled', [(0, 'This bus\'s part of the coupled plan: '
                                + (f'{v_cp:,} changes of layer, as many as alone' if v_cp == v_own else
                                   f'{v_cp:,} changes of layer, where alone it had {v_own:,}')
                                + '. Its loop started from it.')], secs=7, stage='negotiation')
        ends_ = sorted((b for b in N.buses if fin_(b) is not None), key=fin_)
        done_ = [f'{"this bus" if b == N.me else S.say(b)}{" finished" if j == 0 else ""} after {said_time(fin_(b))}'
                 for j, b in enumerate(ends_)]
        say('others', [(0, 'Each bus then runs its own loop and lays its copper'
                        + (f': {", ".join(done_[:-1])} and {done_[-1]}.' if len(done_) > 1 else '.'))], secs=10)
        gg = N.group_grade or {}
        g_open = len(gg.get('open') or []) if isinstance(gg.get('open'), list) else gg.get('open')
        g_drc = (gg.get('drc') or {}).get('n') if isinstance(gg.get('drc'), dict) else gg.get('drc')
        say('together', [(0, f'All together, the {len(N.buses)} buses merged onto one board: '
                             f'{N.conflicts if N.conflicts is not None else "no record of"} conflicts, '
                             f'{plw(g_open or 0, "open net")}, {plw(g_drc or 0, "design rule violation")}.')], secs=8)
    # ------------------------------------------------------------------ the closing
    dr_ = ((G.summary.get('design_rules') or {}) if G else {}) or {}
    narrowed = dr_.get('narrowed') or []
    nar_ = collections.defaultdict(set)
    sz_ = {}
    for x_ in narrowed:
        nar_[x_['kind']].add(x_['net'])
        sz_.setdefault(x_['kind'], (x_['requested'], x_['delivered']))
    what_ = {'via_diameter': 'via', 'track_width': 'track', 'clearance': 'clearance', 'via_drill': 'drill', 'hole_size': 'drill'}
    what2_ = {'via_diameter': 'smaller vias', 'track_width': 'narrower tracks', 'clearance': 'less clearance',
              'via_drill': 'smaller drills', 'hole_size': 'smaller drills'}
    n_nar = len({x_['net'] for x_ in narrowed})
    below = (f'{n_nar:,} of the group\'s nets {"is" if n_nar == 1 else "are"} drawn below the sizes asked for: ')
    kinds_ = sorted(nar_.items(), key=lambda kv: -len(kv[1]))
    nar_txt = (below + ', '.join(f'{len(v)} with a {sz_[k][1]:.2g} mm {what_.get(k, k)} for {sz_[k][0]:.2g}' for k, v in kinds_)
               + '.') if narrowed else ''
    nar_say = below + ', '.join(f'{len(v)} with {what2_.get(k, k)}' for k, v in kinds_) + '.' if narrowed else ''
    lanes_ok = nl if S.connected else None

    def closing(C, t, T_):
        a = ease(span(t, 0, 0.15))
        ge_ = (G.group_end if G else None) or {}               # (the group as handed on: after its router's nets too)
        nums = [(f'{lanes_ok}/{nl}' if lanes_ok is not None else f'?/{nl}',
                 'lanes connected' + (', no design rule error' if S.drc_clean else '')),
                (f'{film.vias_ours:,}', f'vias, {film.vias_ours / nl:.1f} a lane'),
                (f'{film.mm_ours:,.0f} mm', f'of copper, {film.mm_ours / nl:.0f} mm a lane')]
        # (the film ends on the board the step hands on, its numbers beside it; a run that kept none on its numbers)
        x0, x1, y = (NEG_SIDE[0], NEG_SIDE[2], 150) if S.last else (160, W - 160, 210)
        if S.last:
            C.rect((0, BOARD[1] - 2, W, BRAID[3] + 4), fill=BG)
            last_view(C, film, title='the board the step hands on')
        else:
            C.d.rectangle([0, 0, W * SS, H * SS], fill=BG)
        x = (x0 + x1) / 2
        C.text(x, y, 'the whole route', 52, mix(BG, TEXT, a), bold=True, anchor='mm')
        C.text(x, y + 60, f'{S.called}, as laid', 26, mix(BG, DIM, a), anchor='mm')
        big_numbers(C, (x0, y + 120, x1, y + 350), nums, a, px=52 if S.last else 64, card=False, bg=BG)
        if ge_.get('open') is not None:
            C.text(x, y + 450, (f'the {len(N.buses)} buses' if N else 'the bus') + f' as handed on: {plw(ge_["open"], "open net")}, '
                   f'{plw(ge_.get("drc") or 0, "design rule violation")}', 26, mix(BG, TEXT, ease(span(t, 0.15, 0.3))), anchor='mm')
        if ge_.get('walled'):
            C.text(x, y + 488, f'{plw(ge_["walled"], "pad")} the lanes walled in, left to the steps after it', 22,
                   mix(BG, DIM, ease(span(t, 0.15, 0.3))), anchor='mm')
        if nar_txt:
            a3 = ease(span(t, 0.45, 0.55))
            for k, ln in enumerate(C.wrap(nar_txt, 22, x1 - x0 - 80)):
                C.text(x, y + 530 + k * 32, ln, 22, mix(BG, DIM, a3), anchor='mm')
    by['closing'] = Scene('closing', None, 12, closing, [], cues=[(0, 'swell', 0.5), (0.45, 'chord', 1.0)])
    say('closing', [(0, 'Each stage measured the one before; copper was laid only when the router\'s rules allowed it.'),
                    (0.45, nar_say)])
    by['closing'].captions = []                 # (its words are on its card)
    # ------------------------------------------------------------------ the order
    order = (['open'] if 'open' in by else ['title', 'bench']) \
        + ['lat_lattice', 'lat_starts', 'lat_search', 'lat_turn', 'lat_field',
           'ends', 'strings', 'frame', 'solve', 'geometry', 'start', 'cells', 'points',
           'rounds', 'hop', 'slide', 'snap', 'audit', 'route', 'loop', 'negotiate', 'couplings', 'coupled', 'others',
           'together', 'last', 'closing']
    out = [by[k] for k in order if k in by]
    if N:
        # (the followed bus's scenes: the other buses' copper under them, an obstacle like any other net's)
        for s_ in out:
            if s_.key in ('ends', 'strings', 'frame', 'solve', 'geometry', 'start', 'cells', 'points', 'rounds', 'hop',
                          'slide', 'snap', 'audit', 'route', 'loop', 'coupled'):
                s_.fn = with_peers(film, s_.fn)
    return out


def build_scenes(film, speed=1.0):
    S, T, Gt = film.S, film.S.T, film.S.Gt
    nl, npairs = len(film.M), len(S.pairs)
    nn = len(S.nets)
    plans = film.plan_meta
    W_OVER, W_V = T['W_OVER'], T['W_V']
    xo = T['xo']
    n_cross = len(T['windows'])
    cls = Gt['cls']
    nN = sum(1 for n in film.M if cls.get(n) == 'N')
    nS = sum(1 for n in film.M if cls.get(n) == 'S')
    nW = nl - nN - nS
    P1, P2 = Gt['passes'][0], Gt['passes'][-1]
    sc = []

    # ------------------------------------------------------------------ title
    def title(C, t, T_):
        C.d.rectangle([0, 0, W * SS, H * SS], fill=BG)
        a = ease(span(t, 0, 0.3))
        C.text(W / 2, 400, film.title, 64, mix(BG, TEXT, a), bold=True, anchor='mm')
        C.text(W / 2, 480, f'{nl} lanes ({nn} nets' + (f': {nl - npairs} single-ended, {pl(npairs, "differential pair")}' if npairs else '')
               + f') from {S.src} to {bus_name(S.dest)}', 28, mix(BG, DIM, a), anchor='mm')
        C.text(W / 2, 530, 'every lane\'s whole path planned before anything is routed -- then routed all at once',
               24, mix(BG, DIM, a), anchor='mm')
        C.text(W / 2, 600, os.path.basename((S.G.step_start.get('board') if S.G else None) or S.base_path)
               + (f'  ·  its plan passed in round {S.lr} of its loop' if S.lr > 1 else ''), 18, mix(BG, (110, 116, 128), a), anchor='mm')
        if not S.identical:
            C.text(W / 2, 660, 'NOTE: a re-run did not reproduce the chain\'s files (filmed with --force)', 20,
                   (255, 90, 90), anchor='mm')
    sc.append(Scene('title', None, 5, title, [],
                    says=[(0, f'{film.title}. {nl:,} lanes, each one\'s whole path planned before anything is routed.')],
                    cues=[(0, 'swell', 0.3)]))

    # ------------------------------------------------------------------ the bench
    def bench(C, t, T_):
        a = ease(span(t, 0.1, 0.5))
        for ref in (S.src, S.dst):
            for p in S.fo.footprints[ref].pads:
                if (p.net_name or '').split('/')[-1] in S.nets:
                    C.wring(p.global_x, p.global_y, 0.22, mix(BODY, MOVED_C, a), 1.6)
        C.obst(film.other_c[0])
        for ref, lab in ((S.src, 'source'), (S.dst, 'destination')):
            fp = S.fo.footprints[ref]
            xs = [p.global_x for p in fp.pads]
            ys = [p.global_y for p in fp.pads]
            C.wtext((min(xs) + max(xs)) / 2, min(ys) - 0.35, f'{ref} ({lab})', 18, mix(BODY, TEXT, a), anchor='mb', bold=True)
    sc.append(Scene('bench', None, 5, bench, [
        (0, f'{nl} lanes to route from {S.src} to {bus_name(S.dest)}: the lit balls ({nn} nets'
            + (f', {npairs} of the lanes differential pairs' if npairs else '')
            + '). Every other net and part on the board is an obstacle.')],
        says=[(0, f'{nl:,} lanes to route, from {spoken_bus(S.src)} to {spoken_bus(S.dest)}. Everything else is an obstacle.')],
        cues=[(0.1, 'shimmer', 0.5)]))                    # (the balls lit)

    # ------------------------------------------------------------------ the group's ends (a bus step's run)
    if film.lat:
        lattice_scenes(film, sc)
    if film.neg:
        neg_scene_start(film, sc)

    # ------------------------------------------------------------------ the ends
    # the wiring diagram's crossings: where each pair of lanes whose two orders disagree cross, straight from launch
    # rank to final rank (the k-th drawn from t = 0.8 + 0.16 k / n_cross)
    xa_, xb_ = film.bx(T['S_FACE']), film.bx(max(T['end'].values()))
    rk = {n: ((xa_, film.rank_y(film.li[n])), (xb_, film.rank_y(film.fi[n]))) for n in film.M}
    xdots = []
    for key in T['windows']:
        a_, b_ = key.split('|')
        (p0, p1), (q0, q1) = rk[a_], rk[b_]
        d1, d2 = (p1[0] - p0[0], p1[1] - p0[1]), (q1[0] - q0[0], q1[1] - q0[1])
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9:
            continue
        s_ = ((q0[0] - p0[0]) * d2[1] - (q0[1] - p0[1]) * d2[0]) / den
        xdots.append((p0[0] + d1[0] * s_, p0[1] + d1[1] * s_))

    def ends(C, t, T_):
        a_old = 1.0 - ease(span(t, 0.28, 0.45))
        a_new = ease(span(t, 0.30, 0.48))
        a_b = ease(span(t, 0.52, 0.66))
        C.obst(film.other_c[0])
        C.segs(film.stub_kept, alpha=0.95)
        C.cvias(film.via_kept)
        if a_old > 0:
            C.segs(film.stub_gone, alpha=a_old)
            C.cvias(film.via_gone, a_old)
        if a_new > 0:
            C.segs(film.teeth_new, alpha=a_new)
            C.cvias(film.tvia_new, a_new)
            hl = 1.0 - ease(span(t, 0.5, 0.7))
            for s in film.teeth_new:
                C.wring(s[0], s[1], 0.18, mix(BODY, MOVED_C, hl * a_new), 1.4)
        if a_b > 0:
            C.segs(film.berths_new, alpha=a_b)
            C.cvias(film.bvia_new, a_b)
        # the two orders, numbered
        a_o = ease(span(t, 0.7, 0.82))
        if a_o > 0:
            for n in film.M:
                tooth, _s, _l, berth = film.ends[n]
                C.wdot(*tooth, 3.2, mix(BODY, TEXT, a_o))
                C.wdot(*berth, 3.2, mix(BODY, TEXT, a_o))
        # the wiring diagram: each lane from its launch rank to its final rank, straight -- every crossing is a pair
        # of lanes whose two orders disagree
        a_w = ease(span(t, 0.74, 0.88))
        if a_w > 0:
            C.card(BRAID, alpha=0.92)
            funnel(C, film, a_w)
            xa, xb = film.bx(T['S_FACE']), film.bx(max(T['end'].values()))
            C.text(xa - 6, BRAID[1] + 8, 'teeth (launch order)', 12, DIM, anchor='ra')
            C.text(min(xb + 6, BRAID[2] - 8 - C.tlen('berths (final order)', 12)), BRAID[1] + 8, 'berths (final order)',
                   12, DIM, anchor='la')
            for n in film.M:
                (_, ya), (_, yb) = rk[n]
                C.line([(xa, ya), (xb, yb)], mix(PANEL, PAIR_COL if n in S.pairs else (170, 178, 190), a_w), 1.4)
                C.text(xa - 6, ya, n, 10, mix(PANEL, DIM, a_w), anchor='rm')
                C.text(xb + 6, yb, n, 10, mix(PANEL, DIM, a_w), anchor='lm')
            for k, (x, y) in enumerate(xdots, 1):
                if k / n_cross <= span(t, 0.8, 0.96):
                    C.d.ellipse([(x - 2.6) * SS, (y - 2.6) * SS, (x + 2.6) * SS, (y + 2.6) * SS], fill=ACCENT)
            C.text((xa + xb) / 2, BRAID[3] - 8, f'{n_cross} pairs of lanes disagree between the two orders: '
                   f'{n_cross} crossings the route must make', 14, mix(PANEL, ACCENT, ease(span(t, 0.9, 1.0))), anchor='mb')
    cap_e = [(0, f'The ends. Each net leaves {S.src} through a short stub (its TOOTH) and arrives at {S.dst} through '
                 f'another (its BERTH). ' + ('Here are the teeth as this round started.' if film.stub_kept
                                             else 'Here is the board before any of them is laid.'))]
    if film.lat:
        cap_e = [(0, f'ON THE FIELD: {S.dst}\'s own whole route. Its teeth at {S.src} and its berths at {S.dst} are the '
                     'group\'s, as the field laid them: this run fans nothing out and chooses no end again.')]
    else:
        cap_e.append((0.26, 'These ends were chosen before this step, by one search for the ends of every bus on these '
                            'arrays together, and laid: this step fans nothing out and chooses no end again.'))
    cap_e.append((0.72, 'The ends decide the braid: the teeth\'s order round the source and the berths\' order round '
                        'the destination fix every crossing -- two lanes whose orders disagree must cross once.'))
    if film.lat:
        say_e = [(0, f'On the field, {spoken_bus(S.dst)}\'s own whole route begins. Its teeth and berths are the group\'s, as the '
                     'field laid them; this run chooses no end again.')]
    else:
        say_e = [(0, 'Each lane leaves by a short stub, its tooth, and arrives by another, its berth.')]
        say_e.append((0.26, 'These ends were chosen earlier, by one search for every bus on these arrays together. '
                            'This step keeps them.'))
    say_e.append((0.72, f'The two orders, round the source and round the destination, fix every crossing: {n_cross:,} '
                        'pairs of lanes must cross.'))
    # (the stubs moved away fade, the new teeth and berths come in, the orders are numbered, the wiring diagram, and
    # its crossings one by one)
    cue_e = ([(0.28, 'glide', 0.3)] if film.stub_gone or film.via_gone else []) \
        + ([(0.30, 'shimmer', 0.6)] if film.teeth_new or film.tvia_new else []) \
        + ([(0.52, 'shimmer', 0.75)] if film.berths_new or film.bvia_new else []) \
        + [(0.7, 'shimmer', 0.4), (0.74, 'swell', 0.5)] \
        + [(0.8 + 0.16 * k / n_cross, 'tick', k / len(xdots)) for k in range(1, len(xdots) + 1)]
    # (on the group's field nothing of the ends changes in this run: the scene is the orders and their crossings)
    sc.append(Scene('ends', 'ends', 11 if film.lat else 16, ends, cap_e, says=say_e, cues=cue_e))

    def draw_fanout(C, alpha=0.9):
        C.obst(film.other_c[0])
        C.segs(film.fo_c[0], alpha=alpha)
        C.cvias(film.fo_c[1], alpha)

    # ------------------------------------------------------------------ the taut strings
    # each lane's string as every stage reads it, and its chord (the straight line its relaxation starts from).
    # Between the two: the relaxation's own rounds where the geometry's re-run ran it (film.relax: no memo of the
    # strings on disk), each string as it stood after them -- else a blend of the two, and the scene says so
    STRC = (225, 228, 234)
    rsteps = collections.OrderedDict()                       # the relaxation's rounds at each spacing
    for step_, k_, _n in film.relax_at:
        rsteps[step_] = max(rsteps.get(step_, 0), k_)
    slen = {n: plen(P) for n, P in film.strings.items()}
    schord = {n: math.hypot(P[-1][0] - P[0][0], P[-1][1] - P[0][1]) for n, P in film.strings.items()}
    bent = sorted((n for n in slen if slen[n] > schord[n] + 0.01), key=lambda n: schord[n] - slen[n])
    swin = None
    if bent:
        # up close: where the most bent string stands farthest off its chord
        P = np.asarray(film.strings[bent[0]], float)
        ab = P[-1] - P[0]
        off = np.abs((P[:, 0] - P[0, 0]) * ab[1] - (P[:, 1] - P[0, 1]) * ab[0]) / max(1e-9, math.hypot(*ab))
        cx, cy = P[int(np.argmax(off))]
        swin = (cx - 3.4, cy - 1.0, cx + 3.4, cy + 1.0)

    def strings(C, t, T_):
        draw_fanout(C, 0.7)
        a = ease(span(t, 0.03, 0.14))
        m = ease(span(t, 0.24, 0.62))
        at = None
        if film.relax:
            u_ = span(t, 0.24, 0.66)
            j_ = int(min(len(film.relax) - 2, max(0, np.searchsorted(film.relax_t, u_, side='right') - 1)))
            f_ = span(u_, film.relax_t[j_], film.relax_t[j_ + 1])
            st = {n: (A + (film.relax[j_ + 1][n] - A) * ease(f_), None) for n, A in film.relax[j_].items()}
            at = film.relax_at[min(j_, len(film.relax_at) - 1)] if t >= 0.24 else None
        else:
            st = morph(film.st['chord'], film.st['string'], m)
        for n, (P, _b) in st.items():
            C.wline([tuple(q) for q in P], mix(BODY, PAIR_COL if n in S.pairs else STRC, a), 1.3)
        for n in film.strings:
            tooth, _s, _l, berth = film.ends[n]
            C.wdot(*tooth, 2.6, mix(BODY, TEXT, a))
            C.wdot(*berth, 2.6, mix(BODY, TEXT, a))
        box = (BRAID[0], BRAID[1], BRAID[0] + 1260, BRAID[3])
        if swin:
            def draw(d, Z, s):
                for n, (P, _b) in st.items():
                    d.line([Z(*q) for q in simplify(P, 0.3 / s * SS)], fill=PAIR_COL if n in S.pairs else STRC,
                           width=max(1, int(1.4 * SS)), joint='curve')
            magnify(C, film, box, swin, draw,
                    f'up close, where {bent[0]}\'s string bends most: straight, then taut round the pads')
        else:
            C.card(box, alpha=0.95)
        box3 = (BRAID[0] + 1280, BRAID[1], BRAID[2], BRAID[3])
        C.card(box3, alpha=0.95)
        lines = [(f'{len(film.strings)} strings, one a lane: {len(bent)} bend round copper, '
                  f'{len(film.strings) - len(bent)} stay straight', TEXT)]
        if bent:
            lines += [(f'the most bent, {bent[0]}: {slen[bent[0]]:.1f} mm, its straight line {schord[bent[0]]:.1f} mm', DIM)]
        lines += [('a string has no width and no layer', ACCENT)]
        if film.relax:
            lines += [('pulled taut in ' + ', then '.join(f'up to {k_} rounds with a point every {st_:.2f} mm'
                                                          for st_, k_ in rsteps.items()), DIM),
                      ('now: straight, to begin with' if t < 0.24 else
                       f'now: round {at[1]}, a point every {at[0]:.2f} mm; {pl(at[2], "string")} still moving'
                       if at and t < 0.66 else 'now: taut', TEXT),
                      ('(each string drawn as it stood after rounds 1, 2, 3, 4, 8, 16, 25, 32, 50 ..; between them, a '
                       'blend)', (110, 116, 128))]
        else:
            lines += [('(drawn: the straight line and the taut string; the frames between are a blend)', (110, 116, 128))]
        y_ = box3[1] + 14
        for ln, col in lines:
            for w_ in C.wrap(ln, 15, box3[2] - box3[0] - 28):
                C.text(box3[0] + 14, y_, w_, 15, mix(PANEL, col, a))
                y_ += 21
            y_ += 6
    sc.append(Scene('strings', 'strings', 12, strings, [
        (0, 'The taut strings. Each lane is first a STRING from its tooth to its berth -- a straight line across the '
            'board, through whatever stands between.'),
        (0.22, ('Each string is then pulled TAUT, round after round: every point moves toward the middle of its two '
                'neighbours and is put back outside any copper it has entered, the two ends held.' if film.relax else
                'Each string is then pulled TAUT: it shortens wherever it can and is pushed off the other nets\' copper, '
                'its two ends held.')
               + ' What is left is the lane\'s way round the obstacles -- which side of each it passes.'),
        (0.66, f'{len(bent)} of the {len(film.strings)} strings bend round something. A string has no width and no '
               f'layer yet: the frame, the solve and the geometry are all built on these.')],
        says=[(0, 'Each lane starts as a straight string.'),
              (0.22, 'Pulled taut, round after round, it finds its way around the copper in its path.'),
              (0.66, f'{len(bent):,} of them bend. A string has no width, and no layer, yet.')],
        # (the strings drawn; each recorded round of their relaxation -- the higher, the fewer still moving -- or the
        # blend where there is none; taut)
        cues=[(0.03, 'shimmer', 0.3)]
        + ([(0.24 + 0.42 * film.relax_t[j], 'tick', 1 - n_ / max(1, len(film.strings)))
            for j, (_s, _k, n_) in enumerate(film.relax_at)] if film.relax else [(0.24, 'glide', 0.5, 0.62)])
        + [(0.66, 'pluck', 0.2)]))

    # ------------------------------------------------------------------ the frame

    def draw_frame(C, a, ticks=True, refs=0.0):
        mp = film.mp
        FRC = (210, 214, 226)
        nrm = np.array([-film.spd[1], film.spd[0]])
        # the face band: no crossing and no change there
        q = [film.sp0 + film.spd * u for u in (T['S_FACE'], T['BAND'])]
        band = [tuple(q[0] - nrm * 7), tuple(q[1] - nrm * 7), tuple(q[1] + nrm * 7), tuple(q[0] + nrm * 7)]
        C.d.polygon([film.X(*b_) for b_ in band], fill=mix(BODY, (60, 64, 76), a * 0.8))
        sp = [mp.pt(*p) for p in Gt['spine']]
        C.wline(sp, mix(BODY, FRC, a), 2.0)
        pm = film.sp0 + film.spd * ((T['BAND'] + Gt['H0']) / 2)
        C.wtext(*(pm + nrm * 0.3), 'trunk', 16, mix(BODY, FRC, a), anchor='mt', bold=True)
        for k, ring in Gt['rings'].items():
            R = [mp.pt(*p) for p in ring]
            C.wline(R, mix(BODY, FRC, a * 0.9), 2.0)
            far = max(R, key=lambda p_: p_[0])
            C.wtext(far[0] + 0.3, far[1], f'ring {k}', 16, mix(BODY, FRC, a), anchor='lm', bold=True)
        if ticks:
            for u in range(int(math.ceil(film.u0)), int(Gt['H0']) + 1):
                p = film.sp0 + film.spd * u
                nrm = np.array([-film.spd[1], film.spd[0]])
                q0, q1 = p - nrm * 0.12, p + nrm * 0.12
                C.wline([tuple(q0), tuple(q1)], mix(BODY, (190, 196, 210), a), 1.2)
                if u % 5 == 0:
                    C.wtext(*(p - nrm * 0.25), f'u={u}', 11, mix(BODY, (190, 196, 210), a), anchor='mb')
        if refs > 0:
            for n in film.M:
                pts = []
                for f_, k_, o_ in Gt['refs'][n]:
                    u_, b_, nv_ = film.cols[(f_, k_)]
                    pts.append((b_[0] + o_ * nv_[0], b_[1] + o_ * nv_[1]))
                C.wline(pts, mix(BODY, (190, 194, 202), refs * 0.6), 1.0)

    def frame(C, t, T_):
        draw_fanout(C)
        a = ease(span(t, 0.0, 0.3))
        a_s = 0.55 * (1 - ease(span(t, 0.45, 0.6)))             # the strings, until the frame's reading of them
        if a_s > 0.02:
            for n, (P, _b) in film.st['string'].items():
                C.wline([tuple(q) for q in P], mix(BODY, PAIR_COL if n in S.pairs else STRC, a_s), 1.0)
        draw_frame(C, a, refs=ease(span(t, 0.45, 0.65)) * (1 - ease(span(t, 0.9, 1.0))))
        C.card(BRAID, alpha=0.92)
        ab = ease(span(t, 0.2, 0.5))
        funnel(C, film, ab)
        X = film.bx
        for u in range(int(math.ceil(film.u0)), int(film.u1) + 1):
            x = X(u)
            C.line([(x, BRAID[1] + 16), (x, BRAID[3] - 10)], mix(PANEL, (40, 44, 52), ab), 1)
            if u % 5 == 0:
                C.text(x, BRAID[3] - 8, f'u = {u} mm', 10, mix(PANEL, DIM, ab), anchor='mb')
        xb0, xb1 = X(T['S_FACE']), X(T['BAND'])
        C.rect((xb0, BRAID[1] + 4, xb1, BRAID[3] - 18), fill=mix(PANEL, (34, 38, 46), ab))
        for n in film.M:
            x0, x1 = X(T['entry'][n]), X(T['end'][n])
            y0, y1 = film.rank_y(film.li[n]), film.rank_y(film.fi[n])
            C.line([(x0, y0), (x0 + 30, y0)], mix(PANEL, DIM, ab), 1.4)
            C.line([(x1 - 30, y1), (x1, y1)], mix(PANEL, DIM, ab), 1.4)
            C.text(x0 - 5, y0, n, 10, mix(PANEL, PAIR_COL if n in S.pairs else DIM, ab), anchor='rm')
        C.text(W / 2, BRAID[1] + 8, 'the solve\'s plane: u along the route (the trunk, then a ring) -- '
               'the lanes in ORDER, north to south', 13, mix(PANEL, TEXT, ab), anchor='ma')
    sc.append(Scene('frame', 'frame', 10, frame, [
        (0, f'The frame, read off the board alone: a straight TRUNK from the source\'s box through the destination\'s, '
            f'and a RING round the destination for each of its faces ({nN} lanes north, {nS} south, {nW} end on its '
            f'near face).'),
        (0.3, 'Every lane\'s route is ONE coordinate u: along the trunk, then round its ring. On the trunk u is '
              'distance along the board -- so the plane below shares the board\'s x axis.'),
        (0.45, 'The frame reads each lane\'s taut string in these coordinates: its REFERENCE (pale), an offset from '
               'the trunk or ring at every u. Inside an array\'s pad box, where a string threads between balls no track '
               'fits, the reference takes the box\'s edge.')],
        says=[(0, 'The frame: a straight trunk from source to destination, and rings around the destination.'),
              (0.45, 'Every route is now one coordinate along it, and each string becomes a reference.')],
        cues=[(0.2, 'swell', 0.4), (0.45, 'shimmer', 0.55)]))       # (the solve's plane; the references)

    # ------------------------------------------------------------------ the solve
    np_ = len(plans)
    rdr = lambda p: (f'{pl(p["over"], "via")} past two on a net, ' if p['over'] else '') + f'{p["vias"]} layer changes'
    log = [ln for r in T['runs'] for ln in r['log']]
    mdl = next((ln for ln in log if ln.startswith('#Model')), '')
    mv = re.search(r'var:(\d+)/(\d+)\s+constraints:(\d+)/(\d+)', mdl)
    # the search's events, in its log's order: each plan it found (#1, #2, ..) and each rise of its lower bound
    # (#Bound), with the best and the bound after it -- a plan with nothing left between best and bound is proved.
    # (A search of several runs -- the workers that raise the bound, then the ones that find plans: each run's clock
    # starts at zero, and the times drawn are since the first began; a later run starts from the bound so far). Not the
    # plane tie's run: it chooses the found plan's layers again, on a measure of its own, and is no plan of the search
    events, t_off, lb_so_far = [], 0.0, 0.0
    for r_ in T['runs']:
        if r_.get('who') == '_plane_tie':
            continue
        t_run = 0.0
        for ln in r_['log']:
            m = re.match(r'#(Bound|\d+)\s+([\d.]+)s\s+best:(\S+)\s+next:\[([^\]]*)\]', ln)
            if not m:
                continue
            best = float(m.group(3))
            nx = m.group(4).split(',')
            lb_so_far = max(lb_so_far, float(nx[0]) if nx[0] else best)
            t_run = max(t_run, float(m.group(2)))
            events.append({'plan': m.group(1) != 'Bound', 't': t_off + float(m.group(2)), 'best': best, 'lb': lb_so_far})
        t_off += max([t_run, r_.get('secs', 0.0)] + [p_['t'] for p_ in r_['plans']])
    t_end = max(t_off, 0.05)
    last = plans[-1]
    proved = T['final'].get('proved', True)
    if proved and all(p_['over'] == last['over'] for p_ in plans):
        fl = lambda v: (v - last['over'] * W_OVER) / W_V      # objective in layer changes, the over-two count held
        ylab = 'a plan\'s cost in vias: 1 a change of layer, more for ground to keep off'
    else:
        fl = lambda v: v / W_V
        ylab = f'a plan\'s cost in vias: 1 a change of layer, {W_OVER / W_V:.0f} each past two on a net, more for ground to keep off'
    # the plans' slots: plan i holds from k_in + i seg_. Each event's moment in the film: a plan at its slot, a bound
    # raised just before the next plan
    k_in = 0.14
    seg_ = (0.62 - k_in) / max(1, np_)
    when, jp = [], 0
    for e in events:
        if e['plan']:
            when.append(k_in + jp * seg_)
            jp += 1
        else:
            when.append(k_in - 0.05 if jp == 0 else k_in + (jp - 1) * seg_ + 0.7 * seg_)

    def solve(C, t, T_):
        draw_fanout(C, 0.55)
        # which plan: plan i holds from its slot; the morphs between
        pi = min(np_ - 1, max(0, int((t - k_in) / seg_))) if t >= k_in else 0
        # the plan drawn: the last of the ones drawn (film.pshow) found by now, moved to from the one drawn before it
        ps = film.pshow
        d = max(j for j, q in enumerate(ps) if q <= pi)
        t_d = k_in + ps[d] * seg_
        t_n = k_in + ps[d + 1] * seg_ if d + 1 < len(ps) else 0.62
        mt = ease(span(t, t_d, t_d + 0.3 * (t_n - t_d))) if d > 0 else 1.0
        ia, ib = ps[max(d - 1, 0)], ps[d]
        cur = lerp_plan(film.plans[ia], film.plans[ib], mt)
        a_in = ease(span(t, 0.08, k_in + 0.02))
        st = morph(film.st[f'plan{ia}'], film.st[f'plan{ib}'], mt)
        C.lanes(st, alpha=a_in, w=2.2)
        C.vias([(n, x, y) for n, x, y, al in morph_vias(film.vias[f'plan{ia}'], film.vias[f'plan{ib}'], mt)
                if al > 0.5], alpha=a_in)
        # the rule, shown once proved: one crossing and one change, lit on the braid and on the board
        a_r = ease(span(t, 0.7, 0.76)) * (1 - ease(span(t, 0.97, 1.0)))
        draw_braid(C, film, cur, alpha=max(0.15, a_in))
        # the search card
        a_c = ease(span(t, 0.0, 0.08))
        box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 400, BOARD[1] + 300)
        C.card(box)
        x0, y0 = box[0] + 16, box[1] + 14
        C.text(x0, y0, 'CP-SAT', 20, ACCENT, bold=True)
        rows = [f'{n_cross} crossing positions t (u along the route)',
                f'{T["KMAX"]} layer-change slots c per lane',
                f'{T["triples"]} braid triples: every three lanes cross',
                '   in one consistent order',
                'crossing lanes on different layers',
                'each lane ends on its berth\'s layer',
                'crossings and changes keep their room',
                'no crossing or change in the face band']
        if mv:
            rows.append(f'{mv.group(2)} variables, {mv.group(4)} constraints')
        for j, r in enumerate(rows):
            C.text(x0, y0 + 32 + j * 19, r, 14, mix(PANEL, TEXT if j < 3 else DIM, a_c))
        C.text(x0, y0 + 32 + len(rows) * 19 + 6, 'least: vias past two on a net, then vias and', 14, mix(PANEL, ACCENT, a_c))
        C.text(x0, y0 + 32 + len(rows) * 19 + 24, 'runs on a pour\'s layer or through tight places', 14, mix(PANEL, ACCENT, a_c))
        # the search chart, event by event (CP-SAT's plans came within hundredths of a second of each other)
        a_g = ease(span(t, k_in - 0.06, k_in))
        box2 = (BOARD[2] - 440, BOARD[1] + 6, BOARD[2] - 6, BOARD[1] + 310)
        C.card(box2)
        gx0, gy0, gx1, gy1 = box2[0] + 58, box2[1] + 68, box2[2] - 24, box2[3] - 64
        C.text(box2[0] + 16, box2[1] + 12, f'the search: {t_end:.2f} s of real time' if t_end < 10
               else f'the search: {t_end:.0f} s of real time', 16, mix(PANEL, TEXT, a_g), bold=True)
        C.text(box2[0] + 16, box2[1] + 32, ylab, 11, mix(PANEL, DIM, a_g))
        vals = [fl(e['best']) for e in events if e['best'] < math.inf] + [fl(e['lb']) for e in events]
        vmax, vmin = max(vals) + 1, max(0, min(vals) - 2)
        gy = lambda v: gy1 - (v - vmin) / (vmax - vmin) * (gy1 - gy0)
        E = max(1, len(events))
        gxx = lambda j: gx0 + (j + 0.5) / E * (gx1 - gx0)
        C.line([(gx0, gy0), (gx0, gy1), (gx1, gy1)], mix(PANEL, DIM, a_g), 1)
        for v in range(int(math.ceil(vmin)), int(vmax) + 1, max(1, int((vmax - vmin) / 5))):
            C.text(gx0 - 6, gy(v), str(v), 11, mix(PANEL, DIM, a_g), anchor='rm')
        shown = [j for j, w in enumerate(when) if t >= w]
        pb, pl = [], []
        for j in shown:
            e = events[j]
            if e['best'] < math.inf:
                if pb:
                    pb.append((gxx(j), pb[-1][1]))
                pb.append((gxx(j), gy(fl(e['best']))))
            if pl:
                pl.append((gxx(j), pl[-1][1]))
            pl.append((gxx(j), gy(max(vmin, fl(e['lb'])))))
        if pl:
            C.line(pl + [(gxx(shown[-1]) + 0.4 * (gx1 - gx0) / E, pl[-1][1])], mix(PANEL, (90, 230, 255), a_g), 2)
        if pb:
            C.line(pb + [(gxx(shown[-1]) + 0.4 * (gx1 - gx0) / E, pb[-1][1])], mix(PANEL, TEXT, a_g), 2)
        k_ = 0
        every = max(1, int(math.ceil(E / 7)))                  # (a long search: a time and a label for some only)
        for j in shown:
            e = events[j]
            x = gxx(j)
            if j % every == 0 or j == E - 1:
                C.text(x, gy1 + 6, f'{e["t"]:.2f}s' if t_end < 10 else f'{e["t"]:.0f}s', 10, mix(PANEL, DIM, a_g), anchor='ma')
            if e['plan']:
                y = gy(fl(e['best']))
                r_ = 4 if np_ <= 8 else 2.5
                C.d.ellipse([(x - r_) * SS, (y - r_) * SS, (x + r_) * SS, (y + r_) * SS], fill=TEXT)
                if np_ <= 8 or k_ in (0, np_ - 1):
                    C.text(x + 7, y - 3, f'plan {k_ + 1}: {fl(e["best"]):.0f}', 12, TEXT,
                           anchor='lb' if k_ < np_ - 1 or np_ <= 8 else 'rb')
                k_ += 1
        C.text(gx1, gy1 + 22, 'white: the best plan   cyan: the lower bound', 11, mix(PANEL, DIM, a_g), anchor='ra')
        if len(film.pshow) < np_:
            C.text(gx0, gy1 + 22, f'drawn: {len(film.pshow)} of its {np_} plans', 11, mix(PANEL, DIM, a_g))
        if t >= 0.62:
            ap = ease(span(t, 0.62, 0.66))
            C.text((box2[0] + box2[2]) / 2, box2[3] - 20, f'{last["vias"]} changes; none cheaper by a via: proved' if proved
                   else f'the best found: {last["vias"]} changes -- not proved the fewest', 15,
                   mix(PANEL, ACCENT, ap), bold=True, anchor='mm')
        # the rules, lit on one crossing and one change
        if a_r > 0:
            fin = film.plans[-1]
            mid_u = (T['BAND'] + Gt['H0']) / 2
            trunk = [(k, u) for k, u in fin.cross.items() if not any(Gt['cls'].get(n) and u > T['Hn'].get(n, 1e9) for n in k)]
            if trunk:
                kx, ux = min(trunk, key=lambda e: abs(e[1] - mid_u))
                a_, b_ = sorted(kx)
                stb = braid_strands(film, fin)
                ys = [float(np.interp(ux, stb[n][0], stb[n][1])) for n in (a_, b_)]
                x, y = film.bx(ux), film.rank_y(sum(ys) / 2)
                R = 11
                C.d.ellipse([(x - R) * SS, (y - R) * SS, (x + R) * SS, (y + R) * SS], outline=mix(PANEL, ACCENT, a_r), width=2 * SS)
                la, lb = (film.LN[fin.layer(n_, ux)].split('.')[0] for n_ in (a_, b_))
                C.text(x + 14, y - 14, f'{a_} on {la} crosses {b_} on {lb}', 13, mix(PANEL, ACCENT, a_r), anchor='lb')
                # ...and on the board: where the slots swap
                Pa, _ba, Ua = film.raw[f'plan{np_ - 1}'][a_]
                Pb, _bb, Ub = film.raw[f'plan{np_ - 1}'][b_]
                qa, qb = along(Pa, Ua, ux), along(Pb, Ub, ux)
                C.wring((qa[0] + qb[0]) / 2, (qa[1] + qb[1]) / 2, 0.45, mix(BODY, MOVED_C, a_r), 2)
            chs = [(n, c) for n in film.M for c in fin.changes.get(n, [])]
            if chs:
                n, c = min(chs, key=lambda e: abs(e[1] - mid_u - 0.8))
                stb = braid_strands(film, fin)
                x, y = film.bx(c), film.rank_y(float(np.interp(c, stb[n][0], stb[n][1])))
                R = 11
                C.d.ellipse([(x - R) * SS, (y - R) * SS, (x + R) * SS, (y + R) * SS], outline=mix(PANEL, TEXT, a_r), width=2 * SS)
                C.text(x + 14, y + 14, f'{n} changes layer: a via', 13, mix(PANEL, TEXT, a_r), anchor='lt')
                P, _b, U = film.raw[f'plan{np_ - 1}'][n]
                q = along(P, U, c)
                C.wring(q[0], q[1], 0.45, mix(BODY, MOVED_C, a_r), 2)
    cap_s = [(0, f'The solve (CP-SAT) decides every crossing and every layer change, all lanes at once. Its variables '
                 f'are positions along u: where each of the {n_cross} crossings happens, and where each lane changes '
                 f'layer.'),
             (0.14, ('Below, each plan it finds as a braid: red F, blue B, a white ring is a via.' if len(film.LN) <= 2
                     else f'Below, each plan it finds as a braid: its colour the layer ({len(film.used)} of the '
                          f'{len(film.LN)} routing layers carry lanes), a white ring a via.')
                    + ' Above, the same plan on the board, each lane in its references\' slot in that order -- the solve '
                      'knows ORDER and LAYERS, not millimetres.'),
             (0.3, 'The search: ' + (' -> '.join(rdr(p) for p in plans) if np_ <= 4 else
                                      f'{np_} plans, from {rdr(plans[0])} to {rdr(last)}')
                   + '. The lower bound rises as it goes.'),
             (0.62, f'Best meets bound: {last["vias"]} layer changes, proved optimal. Only a plan proved optimal in '
                    f'its vias goes on to the geometry.' if proved else
                    f'The search stops at a count of its own work, not at a clock, so it gives the same plan each time. '
                    f'Its best has {rdr(last)}: not proved the fewest, and kept all the same -- a round\'s first plan '
                    f'goes on to the geometry, and is laid.'),
             (0.72, 'The rules can be seen: two strands that cross are on different layers (a via lets a lane cross '
                    'lanes on its own layer), and each lane ends on its berth\'s layer.')]
    say_s = [(0, 'The solve places every crossing and every layer change, all lanes at once.'),
             (0.14, 'Below, each plan as a braid: red front, blue back, white rings for vias.' if len(film.LN) <= 2 else
                    f'Below, each plan as a braid: each colour one of its {len(film.used):,} layers, white rings for '
                    f'vias.'),
             (0.3, (f'It finds {np_:,} plans, from {plans[0]["vias"]:,} layer changes down to {last["vias"]:,}, while its '
                    f'lower bound rises.' if np_ > 1 and plans[0]['vias'] != last['vias'] else
                    f'It finds {pl(np_, "plan")}, with {last["vias"]:,} layer changes, while its lower bound rises.')),
             (0.62, 'Best meets bound: proved the fewest.' if proved else
                    'It stops after a fixed amount of work: its best is kept, though not proved the fewest.'),
             (0.72, 'Where two strands cross, they are on different layers, and each lane ends on its berth\'s layer.')]
    # (the plans' braid comes in; every plan found -- higher, the fewer its layer changes -- and every bound raised, at
    # its moment in the chart; each plan the board and the braid move to; best meets bound, or a best kept unproved;
    # the rules lit on one crossing and one change)
    o0, o1 = fl(plans[0]['obj']), fl(last['obj'])
    better = lambda v: min(1.0, max(0.0, (o0 - fl(v)) / (o0 - o1))) if o0 > o1 else 1.0
    cue_s = [(0.08, 'swell', 0.3)] \
        + [(w, 'ping', better(e['best'])) if e['plan'] else (w, 'thump', 0.5) for w, e in zip(when, events)] \
        + [(k_in + q * seg_, 'bell', better(plans[q]['obj'])) for q in film.pshow[1:]] \
        + [(0.62, 'chord', 1.0 if proved else 0.0), (0.7, 'mark', 0.5)]
    sc.append(Scene('solve', 'solve', 26, solve, cap_s, says=say_s, cues=cue_s))

    # ------------------------------------------------------------------ the coupled solve (a negotiated bus's round)
    if film.neg:
        neg_scene_couplings(film, sc)
    if film.coupled:
        jn = S.coupled['joint']
        v_own, v_cp = (sum(len(v) for v in P_.changes.values()) for P_ in (film.root, film.coupled))
        moved_ = sum(1 for k in film.root.cross if abs(film.root.cross[k] - film.coupled.cross.get(k, film.root.cross[k]))
                     > 1e-6)
        chm_ = sum(1 for n in film.M if film.root.changes.get(n, []) != film.coupled.changes.get(n, [])
                   or film.root.layers.get(n) != film.coupled.layers.get(n))
        nbr = len(jn.get('broken') or [])

        def coupled(C, t, T_):
            draw_fanout(C, 0.55)
            m = ease(span(t, 0.3, 0.7))
            C.lanes(morph(film.st['root'], film.st['coupled'], m), w=2.2)
            C.vias([(n, x, y) for n, x, y, al in morph_vias(film.vias['root'], film.vias['coupled'], m) if al > 0.5])
            draw_braid(C, film, lerp_plan(film.root, film.coupled, m))
            a = ease(span(t, 0.0, 0.08))
            big_numbers(C, (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 760, BOARD[1] + 190),
                        [(f'{v_own}', 'changes of layer, this bus alone'), (f'{v_cp}', 'with the coupled plan'),
                         (f'{moved_}', 'crossings moved')], a, px=44)
        # (where the film has shown the group's coupled solve just before -- a negotiation -- this scene is its plan for
        # this bus alone)
        sc.append(Scene('coupled', 'solve', 10, coupled, [
            (0, f'The coupled solve\'s plan for {S.dst}, on the board and in the braid, from the plan it solved alone.'
             if film.neg else
             f'THE COUPLED SOLVE. The buses off one array each solved their first plan alone; then every bus\'s model '
             f'is built again into ONE, coupled wherever two buses\' lanes cross or pass near: on different layers '
             f'there, or the coupling broken at a price.'),
            (0.3, f'Its plan for {S.dst}: {v_cp} layer changes, where alone it had {v_own}, {moved_} crossings moved. This '
                  f'plan, not its own, is the one its loop lays out.')],
            says=[(0, 'Here is the coupled plan for this bus, moving from the plan it solved alone.' if film.neg else
                      'Then the coupled solve: every bus off this array is solved again together, so that where their lanes '
                      'cross, they stand on different layers.'),
                  (0.3, f'For this bus, {v_cp:,} layer changes, where alone it had {v_own:,}. Its loop starts from this '
                        f'plan.')],
            cues=[(0.02, 'swell', 0.4), (0.3, 'glide', 0.5, 0.7), (0.72, 'chord', 1.0)]))

    # ------------------------------------------------------------------ the loop's failed rounds (when any)
    if S.failed:
        # each failed round: its smooth plan and what its audit found, what went back (side flips to the geometry;
        # island and via cuts and history to the solve), and the solve again -- the braid from the round's solve to
        # the next round's
        fails = []
        for r in S.failed:
            i = r['i']
            ld_ = lambda f: json.load(open(os.path.join(S.loop, f))) if os.path.isfile(os.path.join(S.loop, f)) else {}
            nxt = S.rounds.get(i + 1)
            gi, pi_ = ld_(f'g{i}.json'), ld_(f'p{i}.json')
            flips = sorted({tuple(x) for x in pi_.get('flips', [])} - {tuple(x) for x in gi.get('flips', [])})
            cuts, hot, slog = [], [], ''
            if nxt and re.match(r's\d+\.json$', os.path.basename(nxt['solve'])):
                j = re.match(r's(\d+)\.json', os.path.basename(nxt['solve'])).group(1)
                cj = ld_(f'cuts{j}.json')
                cuts = [(c['lane'], c['u_lo'], c['u_hi'], 'island') for c in cj.get('cuts', [])] + \
                       [(c['lane'], c['u'] - c['w'], c['u'] + c['w'], 'via') for c in cj.get('vcuts', [])]
                slog = _read(os.path.join(S.loop, f's{j}.log'))
            for f in (f'hp{i}.json', f'hq{i}.json', f'hs{i}.json'):
                hot += [film.mp.pt(h[0], h[1]) for h in ld_(f).get('hot', [])]
            finds = []
            for line in _read(os.path.join(S.loop, f'p{i}.audit')).splitlines():
                m = re.search(r'at \((-?\d+\.\d+),\s*(-?\d+\.\d+)\)', line) or re.search(r'^DIVE \S+\s+\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)', line)
                if m and re.match(r'^(PITCH|STATIC|DIVE|SHAPE) [A-Z]', line):
                    finds.append(film.mp.pt(float(m.group(1)), float(m.group(2))))
            A_ = json.load(open(r['solve']))
            B_ = json.load(open(nxt['solve'])) if nxt else A_
            pa, pb = (Plan(J_['cross'], J_['changes'], film, J_.get('layers')) for J_ in (A_, B_))
            moved = sum(1 for k in pa.cross if abs(pa.cross[k] - pb.cross.get(k, pa.cross[k])) > 1e-6)
            chm = sum(1 for n in film.M if pa.changes.get(n, []) != pb.changes.get(n, []))
            st_ = re.search(r'\[(OPTIMAL|FEASIBLE)\] (\d+)s(?: \([^)]*\))? vias (\d+)', slog)
            fails.append(dict(i=i, flips=flips, cuts=cuts, hot=hot, finds=finds, pa=pa, pb=pb, moved=moved, chm=chm,
                              solved=st_.groups() if st_ else None, nhist=len(hot),
                              va=sum(len(v) for v in pa.changes.values()), vb=sum(len(v) for v in pb.changes.values())))

        def loop_back(C, t, T_):
            draw_fanout(C, 0.5)
            nf = len(fails)
            j = min(nf - 1, int(t * nf))
            F_ = fails[j]
            loc = t * nf - j
            key = f'fail{F_["i"]}'
            flipped = {n for n, _isl in F_['flips']}
            C.lanes(film.st[key], alpha=ease(span(loc, 0, 0.1)), w=2.0, hl=flipped)
            C.vias(film.vias[key])
            a_f = ease(span(loc, 0.08, 0.16))
            for x, y in F_['finds']:
                C.wring(x, y, 0.32, mix(BODY, MOVED_C, a_f), 2.5)
            for isl in Gt['islands']:
                if any(isl['label'] == il for _n, il in F_['flips']):
                    x0, y0 = film.mp.pt(isl['box'][0], isl['box'][1])
                    x1, y1 = film.mp.pt(isl['box'][2], isl['box'][3])
                    C.d.rectangle([film.X(min(x0, x1) - 0.1, min(y0, y1) - 0.1), film.X(max(x0, x1) + 0.1, max(y0, y1) + 0.1)],
                                  outline=mix(BODY, (175, 180, 190), a_f), width=2 * SS)
            a_h = ease(span(loc, 0.35, 0.45))
            for x, y in F_['hot']:
                C.wring(x, y, 0.62, mix(BODY, (135, 140, 150), a_h), 2)
            m = ease(span(loc, 0.6, 0.85))
            cur = lerp_plan(F_['pa'], F_['pb'], m) if m > 0 else F_['pa']
            draw_braid(C, film, cur, alpha=1.0, cuts=F_['cuts'] if a_h > 0 else None, hl=flipped if loc < 0.35 else None)
            box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 430, BOARD[1] + 210)
            C.card(box)
            x0, y0 = box[0] + 18, box[1] + 14
            C.text(x0, y0, f'loop round {F_["i"]}: not yet', 22, TEXT, bold=True)
            C.text(x0, y0 + 98, f'{len(F_["finds"])}', 60, mix(PANEL, TEXT, a_f), bold=True, anchor='lb')
            C.text(x0 + C.tlen(f'{len(F_["finds"])}', 60, bold=True) + 14, y0 + 92,
                   ('place' if len(F_['finds']) == 1 else 'places') + ' short (ringed)', 20,
                   mix(PANEL, DIM, a_f), anchor='lb')
            C.text(x0, y0 + 122, 'sent back: side flips to the geometry,', 18, mix(PANEL, DIM, a_h))
            C.text(x0, y0 + 148, 'cuts and history to the solve', 18, mix(PANEL, DIM, a_h))
        f0 = fails[0]
        sc.append(Scene('loop', 'loop', 12 * len(fails), loop_back, [
            (0, f'Loop round {f0["i"]} did not pass. Its smooth plan\'s audit found {len(f0["finds"])} place(s) short '
                f'(ringed), and the polish found {len(f0["flips"])} lane(s) with no room on their side of an island (drawn wider).'),
            (0.35 / len(fails), 'What goes back: the side flips to the geometry; to the solve, the islands and vias the geometry '
                                'could not give room (cuts: no crossing or change of that lane in those spans) and the places '
                                'found short, priced (history).'),
            (0.6 / len(fails), 'The solve again, warm' + (', floored by the root\'s proof' if T['final'].get('proved', True) else '')
                               + (f': the same number of vias ({f0["vb"]})' if f0['va'] == f0['vb'] else
                                  f': {f0["vb"]} vias where it had {f0["va"]}')
                               + ', the crossings and changes moved out of the places that were short -- and the geometry '
                                 'again, with the flips.')],
            says=[(0, f'Loop round {f0["i"]} does not pass: its audit finds {pl(len(f0["finds"]), "place")} short.'),
                  (0.35 / len(fails), 'What it found goes back: side flips to the geometry, and cuts and history to the '
                                      'solve.'),
                  (0.6 / len(fails), 'The solve runs again, warm, and moves its crossings out of the places that were '
                                     'short.')],
            # (each failed round in turn: its card, the places short, the side flips, the cuts and the history, the
            # braid moving to the next round's solve)
            cues=[c for j, F_ in enumerate(fails) for c in
                  ([(j / len(fails), 'mark', 0.4)] if j else [])
                  + ([((j + 0.08) / len(fails), 'alert', 0.5)] if F_['finds'] else [])
                  + ([((j + 0.16) / len(fails), 'shimmer', 0.6)] if F_['flips'] else [])
                  + ([((j + 0.35) / len(fails), 'mark', 0.6)] if F_['cuts'] or F_['hot'] else [])
                  + [((j + 0.6) / len(fails), 'glide', 0.5, (j + 0.85) / len(fails))]]))

    # ------------------------------------------------------------------ the other buses finish (a negotiated group)
    n_peers = None
    if film.neg:
        neg_scene_others(film, sc)
        n_peers = len(sc)

    # ------------------------------------------------------------------ the geometry
    def forces(C, marks, a, wmax=5.0):
        for r, how, pts in sorted(marks, key=lambda m: m[0]['price']):
            col = mix(BODY, FORCE.get(r['kind'], (255, 255, 255)) if r['paid'] <= 1e-4 else PAID_C, a)
            w = min(wmax, 1.2 + 1.3 * math.log10(1.0 + r['price']))
            if how == 'strut':
                C.wline(pts, col, w)
            elif how == 'wall':
                # the lane stands at a wall (a pad box, the board edge, an island's side): a stub toward it, the wall
                nv = np.array(film.mp.vec(*r['nv'])) * r['wall']
                p0 = np.array(pts[0])
                q = p0 + nv * 0.22
                t_ = np.array([-nv[1], nv[0]]) * 0.12
                C.wline([tuple(p0), tuple(q)], col, w)
                C.wline([tuple(q - t_), tuple(q + t_)], col, w)
            else:
                C.wring(*pts[0], 0.07 + 0.015 * w, col, 1.4)

    def cross_section(C, u, st_key, pass_i, a):
        """the LP column at u on the trunk: its variables (the present lanes' offsets), its priced rows"""
        k = int(round(u / Gt['G']))
        L = Gt['passes'][pass_i]['lanes']
        pres = [(n, v) for n in film.M for (f, kk, v) in L[n] if f == 'T' and kk == k]
        if not pres:
            return
        u_, b, nv = film.cols[('T', k)]
        box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 330, BOARD[3] - 6)
        C.card(box)
        C.text(box[0] + 14, box[1] + 12, f'one LP column: u = {u_:.2f} mm', 16, mix(PANEL, TEXT, a), bold=True)
        C.text(box[0] + 14, box[1] + 34, f'{len(pres)} variables: these lanes\' offsets', 13, mix(PANEL, DIM, a))
        os_ = [v for _n, v in pres]
        lo, hi = min(os_) - 0.3, max(os_) + 0.3
        y0, y1 = box[1] + 84, box[3] - 40
        sgn = -1 if nv[1] > 0 else 1                # north up
        oy = lambda v: y0 + (hi - v) / (hi - lo) * (y1 - y0) if sgn > 0 else y0 + (v - lo) / (hi - lo) * (y1 - y0)
        # the two layers side by side: the order binds a layer's OWN lanes only, so an F lane and a B lane may stand
        # at one offset (F over B, as a human stacks them); same-layer neighbours stand a bar apart
        lay = {n: film.final.layer(n, u_) for n, _v in pres}
        if len(film.LN) <= 2:
            xL = {0: box[0] + 130, 1: box[0] + 196}
        else:
            # (more layers than two: a column for each layer a lane stands on here, in the board's stack order)
            ks_ = [film.LN.index(L_) for L_ in stack_order([film.LN[v_] for v_ in set(lay.values())])]
            xL = {L_: box[0] + (165 if len(ks_) == 1 else 110 + j_ * 110 / (len(ks_) - 1)) for j_, L_ in enumerate(ks_)}
        first, last = min(xL, key=xL.get), max(xL, key=xL.get)
        for L_, x_ in xL.items():
            C.text(x_, box[1] + 58, film.LN[L_] if len(xL) <= 2 else film.LN[L_].split('.')[0], 13,
                   mix(PANEL, film.col[L_], a), bold=True, anchor='mm')
        for x_ in xL.values():
            C.line([(x_, y0 - 6), (x_, y1 + 6)], mix(PANEL, (70, 76, 88), a), 1)
        at = {n: v for n, v in pres}
        rows = [r for r in Gt['passes'][pass_i]['rows'] if r['f'] == 'T' and r['k'] == k]
        for r in rows:
            col = mix(PANEL, FORCE.get(r['kind'], TEXT), a)
            if r['kind'] in ('pitch', 'via', 'viavia') and len(r['lanes']) == 2 and all(n in at for n in r['lanes']):
                na, nb = r['lanes']
                w = min(5, 1.2 + 1.3 * math.log10(1 + r['price']))
                if r['kind'] == 'pitch':
                    xx = xL[lay[na]] + (8 if lay[na] == first else -8)
                    C.line([(xx, oy(at[na])), (xx, oy(at[nb]))], col, w)
                else:
                    C.line([(xL[lay[na]], oy(at[na])), (xL[lay[nb]], oy(at[nb]))], col, w)
        prs_ = set(S.pairs)
        for L_ in xL:
            ls = sorted([(oy(v), n) for n, v in pres if lay[n] == L_])
            # the labels a line apart at least, each led to its dot
            ys = [y for y, _n in ls]
            for j in range(1, len(ys)):
                ys[j] = max(ys[j], ys[j - 1] + 13)
            over = ys[-1] - (y1 + 10) if ys else 0
            if over > 0:
                ys = [y - over for y in ys]
                for j in range(len(ys) - 2, -1, -1):
                    ys[j] = min(ys[j], ys[j + 1] - 13)
            for (y, n), yl in zip(ls, ys):
                x_ = xL[L_]
                C.d.ellipse([(x_ - 5) * SS, (y - 5) * SS, (x_ + 5) * SS, (y + 5) * SS], fill=mix(PANEL, film.col[L_], a))
                if L_ not in (first, last):
                    continue                # (a middle column's lanes: their dots, the names beside the outer two)
                xt = x_ - 14 if L_ == first else x_ + 14
                C.line([(x_ + (-6 if L_ == first else 6), y), (xt, yl)], mix(PANEL, (90, 96, 108), a), 1)
                C.text(xt - (2 if L_ == first else -2), yl, n, 12, mix(PANEL, PAIR_COL if n in prs_ else TEXT, a),
                       anchor='rm' if L_ == first else 'lm')
        C.text(box[0] + 14, box[3] - 30, 'white: at the bar   pale: a via\'s room', 11, mix(PANEL, DIM, a))
        # the column on the board
        ends_ = [(b[0] + (lo - 0.2) * nv[0], b[1] + (lo - 0.2) * nv[1]), (b[0] + (hi + 0.2) * nv[0], b[1] + (hi + 0.2) * nv[1])]
        C.wline(ends_, mix(BODY, MOVED_C, a), 1.2)

    # up close: the window of the trunk where the most rules bind (both passes), in the force magnifier's aspect
    fbox = (BOARD[2] - 450, BOARD[1] + 6, BOARD[2] - 6, BOARD[3] - 6)
    fw = 2.6
    fh = fw * (fbox[3] - fbox[1] - 32) / (fbox[2] - fbox[0] - 12)
    fpts = [film.mp.pt(*r['pts'][0]) for P_ in (P1, P2) for r in P_['rows']
            if r['kind'] in ('pitch', 'via', 'viavia', 'static', 'bound')]
    fwin = None
    if fpts:
        c_ = max(fpts, key=lambda p: sum(1 for q in fpts if abs(q[0] - p[0]) < fw / 2 and abs(q[1] - p[1]) < fh / 2))
        near = [q for q in fpts if abs(q[0] - c_[0]) < fw / 2 and abs(q[1] - c_[1]) < fh / 2]
        mx, my = sum(q[0] for q in near) / len(near), sum(q[1] for q in near) / len(near)
        fwin = (mx - fw / 2, my - fh / 2, mx + fw / 2, my + fh / 2)

    def force_zoom(C, st, vs, marks, a):
        """the window up close: every lane at its copper's width, the vias at theirs, and the rules that bind"""
        TW_, PP_ = film.rules['TW'], film.rules['PP']
        prs = set(S.pairs)
        top = sorted(marks, key=lambda m: -m[0]['price'])

        def draw(d, Z, s):
            v0, v1 = (fwin[0] - 1, fwin[1] - 1), (fwin[2] + 1, fwin[3] + 1)
            for layer in film.order:
                for n, (P, bits) in st.items():
                    if not ((P[:, 0] > v0[0]) & (P[:, 0] < v1[0]) & (P[:, 1] > v0[1]) & (P[:, 1] < v1[1])).any() \
                            or layer not in list(bits):
                        continue
                    wd = (PP_ + TW_ if n in prs else TW_) * s
                    col = mix(BODY, film.col[layer], 0.55 if n in prs else 0.8)
                    j0 = None
                    for j in range(len(bits) + 1):
                        on = j < len(bits) and bits[j] == layer
                        if on and j0 is None:
                            j0 = j
                        elif not on and j0 is not None:
                            Q = simplify(P[j0:j + 1], 0.3 / s * SS)
                            d.line([Z(*q) for q in Q], fill=col, width=max(1, int(wd)), joint='curve')
                            j0 = None
            for n, x, y, al in vs:
                cx, cy = Z(x, y)
                r = film.rules['via'] / 2 * s
                d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(185, 185, 185), outline=(240, 240, 240), width=SS)
            lab = 0
            for r, how, pts in top:
                col = FORCE.get(r['kind'], TEXT) if r['paid'] <= 1e-4 else PAID_C
                w = SS * min(7.0, 1.5 + 1.8 * math.log10(1.0 + r['price']))
                if not any(fwin[0] - 0.3 < p[0] < fwin[2] + 0.3 and fwin[1] - 0.3 < p[1] < fwin[3] + 0.3 for p in pts):
                    continue
                if how == 'strut':
                    d.line([Z(*pts[0]), Z(*pts[1])], fill=col, width=int(w))
                    for q in pts:
                        cx, cy = Z(*q)
                        d.ellipse([cx - w, cy - w, cx + w, cy + w], fill=col)
                    at = ((pts[0][0] + pts[1][0]) / 2, (pts[0][1] + pts[1][1]) / 2)
                elif how == 'wall':
                    nv = np.array(film.mp.vec(*r['nv'])) * r['wall']
                    p0 = np.array(pts[0])
                    q = p0 + nv * (TW_ / 2 + film.rules['CL'])
                    tt = np.array([-nv[1], nv[0]]) * 0.09
                    d.line([Z(*p0), Z(*q)], fill=col, width=int(w))
                    d.line([Z(*(q - tt)), Z(*(q + tt))], fill=col, width=int(w))
                    at = tuple(q)
                else:
                    cx, cy = Z(*pts[0])
                    R = 0.05 * s + w
                    d.ellipse([cx - R, cy - R, cx + R, cy + R], outline=col, width=int(w * 0.7))
                    at = pts[0]
                if lab < 6 and fwin[0] < at[0] < fwin[2] and fwin[1] < at[1] < fwin[3]:
                    cx, cy = Z(*at)
                    d.text((cx + 8, cy - 8), f'{r["price"]:.3g}', font=font(12 * SS, True), fill=col, anchor='lb')
                    lab += 1
        magnify(C, film, fbox, fwin, draw, 'up close: the rules that bind, and their prices')

    def geometry(C, t, T_):
        draw_fanout(C, 0.5)
        m1 = ease(span(t, 0.02, 0.16))
        m2 = ease(span(t, 0.72, 0.84))
        if t < 0.72:
            st = morph(film.st['slots'], film.st['p1'], m1)
            vs = morph_vias(film.vias['slots'], film.vias['p1'], m1)
            rows = P1['rows']
        else:
            st = morph(film.st['p1'], film.st['p2'], m2)
            vs = morph_vias(film.vias['p1'], film.vias['p2'], m2)
            rows = P2['rows']
        # the islands (another part's pads a lane must pass on one side) in pass 2
        a_i = ease(span(t, 0.68, 0.74))
        if a_i > 0:
            for isl in Gt['islands']:
                if isl['label'].startswith(('end ', 'tooth ', 'stub ', 'svia ')):
                    continue
                x0, y0 = film.mp.pt(isl['box'][0], isl['box'][1])
                x1, y1 = film.mp.pt(isl['box'][2], isl['box'][3])
                P = [film.X(min(x0, x1) - 0.08, min(y0, y1) - 0.08), film.X(max(x0, x1) + 0.08, max(y0, y1) + 0.08)]
                C.d.rectangle([P[0], P[1]], outline=mix(BODY, (175, 180, 190), a_i), width=int(1.5 * SS))
        C.lanes(st, w=2.2)
        C.vias([(n, x, y) for n, x, y, al in vs])
        a_f = ease(span(t, 0.2, 0.26)) * (1 - ease(span(t, 0.68, 0.72))) + ease(span(t, 0.86, 0.92))
        if a_f > 0:
            marks = force_marks(film, rows, st, vs)
            forces(C, marks, a_f)
            if a_f > 0.05 and fwin:
                force_zoom(C, st, vs, marks, a_f)
        # the cursor column
        cur = None
        if 0.42 <= t < 0.68:
            cur = T['BAND'] + (Gt['H0'] - T['BAND'] - 0.2) * ease(span(t, 0.43, 0.67))
            cross_section(C, cur, 'p1', 0, ease(span(t, 0.42, 0.45)) * (1 - ease(span(t, 0.66, 0.68))))
        draw_braid(C, film, film.final, alpha=0.9, cursor=cur)
        # the LP card
        if t < 0.42 or t >= 0.68:
            P_ = P1 if t < 0.72 else P2
            lp = [ln for ln in Gt['log'] if 'joint LP' in ln]
            ln = lp[0 if t < 0.72 else -1] if lp else ''
            m = re.search(r'build (\d+)s solve (\d+)s', ln)
            box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 400, BOARD[1] + 250)
            C.card(box)
            x0, y0 = box[0] + 16, box[1] + 14
            C.text(x0, y0, f'the LP, pass {1 if t < 0.72 else 2}', 20, ACCENT, bold=True)
            lines = [f'{P_["nvar"]} variables: an offset per lane', f'  per column (every {Gt["G"]:.2f} mm)',
                     f'{P_["nrow"]} rows (inequalities)', 'solved as its dual by HiGHS' + (f' in {m.group(2)} s' if m else ''),
                     f'{len(P_["rows"])} rules with a shadow price:']
            cnt = collections.Counter(r['kind'] for r in P_['rows'])
            name = {'pitch': 'neighbours at the bar', 'via': 'a via\'s room', 'viavia': 'via to via', 'bound': 'pad box / edge',
                    'static': 'an island\'s side', 'turn': 'turn limit', 'pturn': 'a pair\'s turn', 'pdive': 'a pair\'s dive run',
                    'slope': 'slope cap', 'approach': 'approach to its end'}
            for j, l_ in enumerate(lines):
                C.text(x0, y0 + 32 + j * 19, l_, 14, TEXT if j < 4 else DIM)
            yy = y0 + 32 + len(lines) * 19
            for kind, c_ in cnt.most_common(6):
                C.d.rectangle([(x0 + 6) * SS, (yy + 4) * SS, (x0 + 22) * SS, (yy + 12) * SS], fill=FORCE.get(kind, TEXT))
                C.text(x0 + 30, yy, f'{c_}  {name.get(kind, kind)}', 13, DIM)
                yy += 18
    paid2 = P2.get('paid', {})
    npaid = sum(paid2.values())
    cap_g = [(0, f'The geometry: ONE joint linear program turns the order into millimetres -- an offset for every '
                 f'lane at every column ({Gt["G"]:.2f} mm apart) along its frame, in the solve\'s order, on its '
                 f'solved layers.'),
             (0.16, f'Hard rules: same-layer neighbours a bar ({Gt["rules"]["P_MIN"]:.3f} mm) apart, a via\'s room '
                    f'round every change, off the pad boxes. Soft: the length a move adds, bends, and a comfortable '
                    f'pitch ({Gt["rules"]["P_COMF"]:.3f} mm) wherever there is room.'),
             (0.22, 'WHY each lane is where it is: the LP\'s dual gives every rule a shadow price. The lit rules are '
                    'the ones holding a lane in place -- thicker pushes harder. Every other rule has room to spare.'),
             (0.42, 'One column of the LP (the cursor): its variables are the offsets of the lanes there -- in the '
                    'braid\'s order at the same u below, now in millimetres, same-layer neighbours held a bar apart.'),
             (0.68, 'Pass 2 holds each lane to ONE side of every island (another part\'s pads): one split per '
                    'island, in the lane order, the side with the room.'),
             (0.86, (f'What the LP had to pay (white) would go back to the solve as cuts: {npaid} rule(s) paid here'
                     + (', none of them a cut.' if not (S.geo.get('cuts') or S.geo.get('vcuts')) else '.'))
              if npaid else 'Nothing paid: every hard rule met, no cut for the solve.')]
    if not S.Et:
        sc.append(Scene('geometry', 'geometry', 30, geometry, cap_g, says=[
            (0, 'The geometry: one linear program turns the order into millimetres, an offset for every lane at every '
                'column.'),
            (0.22, 'Each rule gets a shadow price: the lit rules are the ones holding a lane in place, and the thicker '
                   'push harder.'),
            (0.42, 'The cursor is one column of the program: the lanes there, in millimetres, in the braid\'s order.'),
            (0.68, 'Pass two holds each lane to one side of every island of another part\'s pads.'),
            (0.86, 'What the program had to pay, in white, would go back to the solve.' if npaid else
                   'Nothing is paid: every hard rule is met.')],
            # (pass 1's layout; its priced rules; the cursor along the trunk; the islands; pass 2; its rules again)
            cues=[(0.02, 'glide', 0.4, 0.16), (0.2, 'shimmer', 0.5), (0.43, 'sweep', 0.5, 0.67), (0.68, 'mark', 0.5),
                  (0.72, 'glide', 0.6, 0.84), (0.86, 'alert' if npaid else 'shimmer', 0.5)]))
    else:
        embed_scenes(film, sc, draw_fanout, forces, P2)

    # ------------------------------------------------------------------ the polish
    # the polish's largest move: each polished vertex's distance from the geometry's line (its dense samples)
    dmax = 0.0
    gk = 'emb' if S.Et else 'geo'            # the round's geometry: the 2-D geometry's lines where its loop ran one
    if gk in film.st and S.pol:
        for n in film.M:
            if n in film.st[gk] and n in film.raw.get('pol', {}):
                G_ = film.st[gk][n][0]
                for q in film.raw['pol'][n][0]:
                    dmax = max(dmax, float(np.sqrt(((G_ - np.asarray(q)) ** 2).sum(axis=1).min())))

    def polish(C, t, T_):
        draw_fanout(C, 0.5)
        m = ease(span(t, 0.1, 0.6))
        st = film.st[gk] if S.Et else morph(film.st['p2'], film.st['geo'], ease(span(t, 0.0, 0.1)))
        st = morph(st, film.st['pol'], m) if m > 0 else st
        C.lanes(st, w=2.2)
        C.vias([(n, x, y) for n, x, y, al in morph_vias(film.vias[gk], film.vias['pol'], m)])
        draw_braid(C, film, film.final, alpha=0.6)
        if S.gate.get('smooth'):
            box = (BOARD[0] + 6, BOARD[1] + 6, BOARD[0] + 700, BOARD[1] + 60)
            C.card(box)
            C.text(box[0] + 14, box[1] + 12, 'audit of the smooth plan', 13, DIM)
            C.text(box[0] + 14, box[1] + 30, S.gate['smooth'][:88], 14, (150, 245, 120), mono=True)
    sc.append(Scene('polish', 'polish', 7, polish, [
        (0, f'The polish: the audit\'s own measures (pitch, via rooms, clearance to pads as KiCad draws them, turns) '
            f'met in board xy by small vertex moves, one LP per round -- here the largest move is {dmax:.3f} mm.'),
        (0.5, 'A lane with no room on its side of an island would be FLIPPED to the other and the geometry run '
              'again. The smooth plan passes the audit.')],
        says=[(0, 'The polish meets the audit\'s own measures with small moves.'),
              (0.5, 'The smooth plan passes the audit.')],
        cues=[(0.1, 'glide', 0.5, 0.6)]))                  # (the polished lines)

    # ------------------------------------------------------------------ the snap
    pairs_ = set(S.pairs)
    singles = set(film.M) - pairs_
    grid = Gt['rules']['grid']

    def zoom(C, box, view, t_state, show, title):
        """the snap up close: the router's grid, and the lanes of the states `show` [(state, width, alpha)]"""
        def draw(d, Z, s):
            gx = math.ceil(view_[0][0] / grid) * grid
            while gx < view_[0][2]:
                gy = math.ceil(view_[0][1] / grid) * grid
                while gy < view_[0][3]:
                    x, y = Z(gx, gy)
                    d.rectangle([x - 1, y - 1, x + 1, y + 1], fill=(78, 86, 98))
                    gy += grid
                gx += grid
            TW_, PP_ = film.rules['TW'], film.rules['PP']
            for key, wid, al in show:
                st = film.raw[key]
                J = {'pairs': S.pairsd, 'held': S.held, 'snap': S.snapd}.get(key)
                if J and al > 0.5:
                    for n in S.pairs:
                        if n not in t_state or n not in st:
                            continue
                        P, _bits, _U = st[n]
                        d.line([Z(*q) for q in simplify(P, 0.3 / s * SS)], fill=mix(PANEL, PAIR_RIB, al),
                               width=max(1, int((PP_ + TW_) * s)), joint='curve')
                        v = J['lanes'].get(n, {})
                        legs = []
                        for e in v.get('ends', []) or []:
                            legs += [(leg, e['layer']) for leg in e.get('legs', [])]
                        c_ = v.get('cross')
                        if c_:
                            for side in ('P', 'N'):
                                legs += [(pts_, L_) for pts_, L_ in c_['legs'][side]]
                        for pts_, L_ in legs:
                            col = film.col[film.lidx(film.mp.layer(L_))]
                            d.line([Z(*film.mp.pt(*q)) for q in pts_], fill=mix(PANEL, col, al), width=max(1, int(TW_ * s)),
                                   joint='curve')
                        if c_:
                            for x_, y_, _side in c_['vias']:
                                cx, cy = Z(*film.mp.pt(x_, y_))
                                r = film.rules['via'] / 2 * s
                                d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(185, 185, 185), outline=(240, 240, 240), width=SS)
                for layer in film.order:
                    for n, (P, bits, _U) in st.items():
                        if n not in t_state:
                            continue
                        for j, bt in enumerate(bits):
                            if bt == layer:
                                d.line([Z(*P[j]), Z(*P[j + 1])], fill=mix(PANEL, film.col[layer], al),
                                       width=max(1, int(wid * SS)))
                for n, x, y in film.vias[key]:
                    if n in t_state:
                        cx, cy = Z(x, y)
                        r = film.rules['via'] / 2 * s
                        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=mix(PANEL, VIA_COL, al), width=2 * SS)
        view_ = [magnify_view(box, view, True)]
        magnify(C, film, box, view, draw, title)

    # where to look closely: the crossover (an opposite-hands pair), else the first pair's dive, else a via
    focus = None
    for n in S.pairs:
        c = S.snapd['lanes'].get(n, {}).get('cross') if S.snapd else None
        if c:
            # the crossover's whole shape: its legs and its barrels
            q = [pt for side in ('P', 'N') for pts_, _L in c['legs'][side] for pt in pts_] + [v[:2] for v in c['vias']]
            xs, ys = [pt[0] for pt in q], [pt[1] for pt in q]
            focus = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, n)
            break
    if focus is None and S.snapd and S.snapd.get('vias'):
        n, x, y = S.snapd['vias'][0]
        focus = (x, y, n)
    if focus:
        focus = film.mp.pt(focus[0], focus[1]) + (focus[2],)

    def snap(C, t, T_):
        draw_fanout(C, 0.5)
        mp_ = ease(span(t, 0.05, 0.28))
        mq = ease(span(t, 0.4, 0.55))
        ms = ease(span(t, 0.62, 0.85))
        pr = morph(film.st['pol'], film.st['pairs'], mp_)
        si = morph(film.st['pol'], film.st['held'], mq)
        si = morph(si, film.st['snap'], ms) if ms > 0 else si
        pr = morph(pr, film.st['snap'], ms) if ms > 0 else pr
        st = {n: (pr[n] if n in pairs_ else si[n]) for n in film.M if n in pr and n in si}
        dim = 0.25 if t < 0.36 else 1.0
        C.lanes(st, w=2.2, only=pairs_ if t < 0.36 else None, dim=dim, hl=pairs_ if t < 0.36 else None, ribbon=t >= 0.12)
        vs = film.vias['snap'] if t >= 0.62 else film.vias['pairs'] if t >= 0.2 else film.vias['pol']
        C.vias(vs, only=pairs_ if t < 0.36 else None, dim=dim)
        if focus:
            v = (focus[0] - 1.25, focus[1] - 0.5, focus[0] + 1.25, focus[1] + 0.5)
            box = (BRAID[0], BRAID[1], BRAID[0] + 620, BRAID[3])
            if t < 0.36:
                zoom(C, box, v, pairs_, [('pol', 1.2, 0.35), ('pairs', 2.4, 1.0)],
                     f'{focus[2]}: laid as the pair router moves (the dots: its {grid} mm grid)')
            else:
                zoom(C, box, v, set(film.M), [('held', 1.2, 0.35), ('snap', 2.4, 1.0)] if t >= 0.62 else
                     [('pol', 1.2, 0.35), ('held', 2.2, 1.0)], 'the lanes: smooth (faint) and on the router\'s grid')
            # a second magnifier: a single's via
            sv = [(n, x, y) for n, x, y in film.vias['snap'] if n in singles]
            if sv:
                n, x, y = sv[len(sv) // 2]
                v2 = (x - 1.25, y - 0.5, x + 1.25, y + 0.5)
                box2 = (BRAID[0] + 640, BRAID[1], BRAID[0] + 1260, BRAID[3])
                zoom(C, box2, v2, set(film.M), [('pol', 1.2, 0.35), ('snap' if t >= 0.62 else 'held', 2.4, 1.0)],
                     f'{n}: its via, and its neighbours')
            box3 = (BRAID[0] + 1280, BRAID[1], BRAID[2], BRAID[3])
            nf_ = lambda g_: sum(int(x_) for x_ in re.findall(r'(?:dive|static|shape|swim|pitch) (\d+)', g_ or ''))  # noqa
            big_numbers(C, box3, [(f'{q_}', f'place{"" if q_ == 1 else "s"} short, {what_}') for q_, what_ in (
                (nf_(S.gate.get('pairs held')), 'the pairs laid'), (nf_(S.gate.get('snapped')), 'every lane snapped'))], px=44)
    xo_txt = f' {", ".join(xo)} swap{"s" if len(xo) == 1 else ""} its legs at its dive (a crossover), as a designer does.' if xo else ''
    sc.append(Scene('snap', 'snap', 20, snap, [
        (0, 'The snap makes the smooth plan octilinear on the router\'s grid. The PAIRS go first and alone, moving as '
            'the pair router does: 45-degree turns, a turning radius of straight after each, a dive only on a '
            'straight run.' + xo_txt),
        (0.36, 'The pairs are then HELD while the polish fits the singles round them...'),
        (0.6, f'...and every single is laid on the router\'s {grid} mm grid: a grid search in a band round its smooth '
              f'line, starting and ending where the router will.')],
        says=([(0, 'The snap puts the plan on the router\'s grid. The differential pairs go first, with forty-five degree '
                   'turns.' + ((f' {" and ".join(spoken(n) for n in xo)} ' if len(xo) <= 2 else f' {len(xo)} pairs ')
                               + f'{"swaps its legs" if len(xo) == 1 else "swap their legs"} at a crossover.' if xo else '')),
               (0.36, 'Then the pairs are held, while the singles are fitted round them.')] if pairs_ else
              [(0, 'The snap puts the plan on the router\'s grid, with forty-five degree turns.')])
        + [(0.6, 'Finally, every single lane is snapped onto the grid.')],
        cues=[(0.05, 'snap', 0.4), (0.4, 'snap', 0.6), (0.62, 'snap', 0.8)]))   # (the pairs; the singles held; snapped)

    # ------------------------------------------------------------------ the audit
    def audit(C, t, T_):
        draw_fanout(C, 0.5)
        C.lanes(film.st['snap'], w=2.2, ribbon=True)
        C.vias(film.vias['snap'])
        a = ease(span(t, 0.05, 0.2))
        nf_ = sum(int(x_) for g_ in S.gate.values() for x_ in re.findall(r'(?:dive|static|shape|swim|pitch) (\d+)', g_))
        lint_ = (S.lint[-1] if S.lint else '').replace('LINT ', '')
        big_numbers(C, BRAID, [(f'{nf_}', f'place{"" if nf_ == 1 else "s"} short, over every audit of this plan'),
                               (lint_ or '?', 'the snapped lines, looked over once more'),
                               (f'round {S.lr}', 'of the loop: laid as it stood, all joined and clean' if S.by_lay else
                                'of the loop: the plan passes, nothing waived')], a)
    sc.append(Scene('audit', 'audit', 7, audit, [
        (0, 'The audit installs the plan exactly as the router will get it and runs every check; the gate passes it '
            'only when complete and clean with nothing waived; the lint checks what the snap promised.'),
        (0.55, 'A failing round sends its findings back -- side flips to the geometry, cuts and history (the places '
               'it was short, priced) to the solve, among them a cut for a via the geometry moved across another lane '
               '-- and the loop runs again; ' 'findings that stand at the ENDS stop it.'
               + (f' Here the loop passed in round {S.lr}: nothing went back.' if not S.failed else ''))],
        says=[(0, 'The audit checks the plan exactly as the router will get it, and the gate passes it only when it is '
                  'complete and clean.'),
              (0.55, 'A failing round sends its findings back: side flips to the geometry, cuts and history to the solve. '
                     + (f'Here the loop passed in round {S.lr}, with nothing waived.' if not S.failed else
                        f'This loop passed in round {S.lr}.'))],
        # (the card; its four rows in turn; the plan passes)
        cues=[(0.05, 'swell', 0.4)] + [(0.15 + 0.12 * j, 'tick', 0.5 + 0.15 * j) for j in range(4)]
        + [(0.7, 'chord', 1.0)]))

    # ------------------------------------------------------------------ the route
    order = [n for n in S.route_order if n in film.routed] + [n for n in film.M if n not in S.route_order]

    def route(C, t, T_):
        C.obst(film.other_c[0])
        C.segs(film.fo_c[0], alpha=0.9)
        C.cvias(film.fo_c[1])
        C.lanes(film.st['snap'], alpha=0.28, w=1.6, ribbon=False)
        k_ = t / 0.8 * len(order)
        for j, n in enumerate(order):
            a = min(1.0, max(0.0, k_ - j))
            if a <= 0:
                break
            segs, vias = film.routed[n]
            C.segs(segs, alpha=a)
            C.cvias(vias, a)
        nn_ = len(film.M)
        a_e = ease(span(t, 0.85, 0.92))
        big_numbers(C, BRAID, [(f'{min(nn_, int(k_)) if t < 0.85 else nn_}/{nn_}',
                                'lanes laid, each in its band' if t < 0.85 else
                                ('lanes connected, no design rule error' if S.connected and S.drc_clean else
                                 'lanes laid -- the checks NOT clean')),
                               (f'{film.vias_ours:,}' if a_e > 0 else '',
                                f'vias on these nets as laid, {film.vias_ours / nn_:.1f} a lane' if a_e > 0 else ''),
                               (f'{film.mm_ours:,.0f} mm' if a_e > 0 else '',
                                f'of their copper as laid, {film.mm_ours / nn_:.0f} mm a lane' if a_e > 0 else '')])
    sc.append(Scene('route', 'lay', 16, route, [
        (0, 'The lay: the production router lays the plan\'s copper, each lane held to its band -- the pairs first (their '
            'end connectors and crossover laid as planned), then the singles in the berths\' order.'),
        (0.45, 'The wall guard: another net\'s ball of the arrays the lay walls in has its whole way out kept between the lanes, '
               'the lanes walling it lifted and routed again round it -- '
               + (f'here {pl(len(S.walled), "ball")} (the lay\'s log).' if S.walled else
                  'here the lay walled in none (its log names none).')),
        (0.85, 'A lane the router reports routed is not proof its net connects: the board is checked -- connectivity '
               'and DRC, at the routed clearance.')],
        says=[(0, 'The lay: the production router lays the copper, each lane held to its band. '
                  + ('The pairs go first, then the singles.' if pairs_ else 'The lanes go in the berths\' order.')),
              (0.45, 'Where the lay walls in another net\'s ball, the walling lanes are lifted and routed again round '
                     'its way out. ' + (f'Here, {pl(len(S.walled), "ball")}.' if S.walled else 'Here the lay walled in '
                                                                                                 'none.')),
              (0.85, 'Then the board is checked, for connectivity and the design rules.')],
        # (each lane's copper as it comes in, rising along the order they are laid; the checks)
        cues=[(j * 0.8 / len(order), 'pluck', j / max(1, len(order) - 1)) for j, n in enumerate(order)
              if film.routed[n][0] or film.routed[n][1]]
        + [(0.85, 'chord' if S.connected and S.drc_clean else 'alert', 1.0)]))

    if film.neg:
        neg_scene_together(film, sc)
    if S.last:
        last_scene(film, sc)

    # ------------------------------------------------------------------ the result
    m_ = re.search(r'(\d+/\d+) in band', S.route_summary)
    band_ = m_.group(1) if m_ else '?'
    def result(C, t, T_):
        a_h = ease(span(t, 0.35, 0.45)) * (1 - ease(span(t, 0.75, 0.85))) if film.human_c else 0.0
        C.obst(film.other_c[0])
        if a_h < 1:
            C.segs(film.seq_c[0], alpha=1 - a_h)
            C.cvias(film.seq_c[1], 1 - a_h)
        if a_h > 0:
            C.segs(film.human_c[0], alpha=a_h)
            C.cvias(film.human_c[1], a_h)
        C.card(BRAID, alpha=0.95)
        x0 = BRAID[0] + 40
        C.text(x0, BRAID[1] + 20, 'on these nets, over the whole board (every via and mm of their copper)', 15, DIM)
        C.text(x0, BRAID[1] + 60, f'the whole route:  {film.vias_ours} vias,  {film.mm_ours:.0f} mm', 30,
               mix(PANEL, TEXT, 1 - 0.6 * a_h), bold=True)
        if film.human_c:
            C.text(x0, BRAID[1] + 110, f'the human:        {film.vias_human} vias,  {film.mm_human:.0f} mm', 30,
                   mix(PANEL, TEXT, 0.4 + 0.6 * a_h), bold=True)
        C.text(x0 + 1000, BRAID[1] + 60, 'showing: ' + ('the human\'s board' if a_h > 0.5 else 'the whole route'), 18,
               ACCENT)
    sc.append(Scene('result', 'lay', 10, result, [
        (0, f'{band_} lanes routed in their bands, all at once; check_connected: '
            f'{"every net connected" if S.connected else "NETS OPEN"}; check_drc: {"clean" if S.drc_clean else "VIOLATIONS"}.' + (
            f' The whole route: {film.vias_ours} vias and {film.mm_ours:.0f} mm; the human\'s board on the same nets: '
            f'{film.vias_human} vias and {film.mm_human:.0f} mm (the human\'s copper includes its length-matching meanders).'
            if film.human_c else ''))],
        says=[(0, ('The lanes are routed' if '/' not in band_ else f'All {band_.split("/")[1]} lanes routed'
                   if band_.split('/')[0] == band_.split('/')[1] else f'{band_.replace("/", " of ")} lanes routed')
               + (' and connected' if S.connected else ', some nets open')
               + (', no design rule errors: ' if S.drc_clean else ', with design rule errors: ')
               + f'{film.vias_ours:,} vias, {film.mm_ours:,.0f} millimetres.')]
        + ([(0.35, f'The human\'s board: {film.vias_human:,} vias and {film.mm_human:,.0f} millimetres, meanders '
                   f'included.', 0.75)] if film.human_c else []),      # (said while the human's board is shown)
        cues=[(0.35, 'whoosh', 0.4), (0.75, 'whoosh', 0.6)] if film.human_c else []))   # (to the human's board, back)

    # ------------------------------------------------------------------ the escalation (a bus step's group): what ran
    esc_txt, esc_clean, esc_ge, esc_count = '', False, {}, 0
    if film.lat:
        ge_ = esc_ge = S.G.group_end or {}
        dr_ = (S.G.summary.get('design_rules') or {})
        esc_count = dr_.get('count') or 0
        esc_clean = ge_.get('open') == 0 and ge_.get('drc') == 0 and ge_.get('walled') == 0
        esc_txt = (f'this run: the group\'s grade {ge_.get("open", "?")} open, {ge_.get("drc", "?")} violations, '
                   f'{ge_.get("walled", "?")} walled'
                   + (f', {dr_.get("count", 0)} net(s) delivered below the sizes asked for' if dr_ else '')
                   + (' -- clean at the sizes asked for: no rung was needed' if esc_clean and not dr_.get('count') else ''))
        next(s_ for s_ in sc if s_.key == 'result').captions.append(
            (0.5, 'The group\'s escalation: a group left short of clean is routed again a rung down the fab ladder. '
                  + esc_txt[0].upper() + esc_txt[1:] + '.'))
    # ------------------------------------------------------------------ the loop, summed up
    def coda(C, t, T_):
        C.d.rectangle([0, 0, W * SS, H * SS], fill=BG)
        a = ease(span(t, 0, 0.2))
        boxes = [('ends', 'fanout'), ('strings', 'pulled taut'), ('frame', 'trunk, rings'), ('solve', 'CP-SAT'),
                 ('geometry', 'cells, LP rounds' if S.Et else 'LP'), ('polish', 'LP rounds'), ('snap', 'grid search'),
                 ('audit', 'gate, lint'), ('lay', 'router')]
        if film.lat:
            # (a bus step's: the lattice its group's ends are found on, its starts side by side, the field laid and read)
            boxes = [('lattice', 'the arrays'), ('starts', 'side by side'), ('field', 'laid, read back')] + boxes[1:]
        nb_ = len(boxes)
        gap = 22 if nb_ <= 9 else 14
        bw = min(176, (W - 2 * 40 - (nb_ - 1) * gap) / nb_)
        x0, y0 = (W - nb_ * bw - (nb_ - 1) * gap) / 2, 420
        px_ = 24 if nb_ <= 9 else 19
        for j, (k, sub) in enumerate(boxes):
            x = x0 + j * (bw + gap)
            C.rect((x, y0, x + bw, y0 + 90), fill=PANEL, outline=mix(BG, ACCENT, a), width=2, r=10)
            C.text(x + bw / 2, y0 + 30, k, px_, mix(BG, TEXT, a), bold=True, anchor='mm')
            C.text(x + bw / 2, y0 + 62, sub, 15, mix(BG, DIM, a), anchor='mm')
            if j:
                C.line([(x - gap + 4, y0 + 45), (x - 6, y0 + 45)], mix(BG, DIM, a), 2)
        ix = {k: j for j, (k, _s) in enumerate(boxes)}

        # the arrows back
        def back(j0, j1, lab, dy):
            xa, xb = x0 + j0 * (bw + gap) + bw / 2, x0 + j1 * (bw + gap) + bw / 2
            C.line([(xa, y0 + 90), (xa, y0 + 90 + dy), (xb, y0 + 90 + dy), (xb, y0 + 96)], mix(BG, (255, 110, 60), a), 2)
            C.text((xa + xb) / 2, y0 + 96 + dy, lab, 16, mix(BG, (255, 110, 60), a), anchor='ma')
        back(ix['audit'], ix['solve'], 'cuts + history: the solve again', 50)
        back(ix['polish'], ix['geometry'], 'side flips', 20)
        if film.lat:
            back(ix['field'], ix['starts'], 'a walled pad: banned, the field laid again', 50)
        else:
            back(ix['audit'], ix['ends'], 'ends crowded: the fanout again', 120)
        C.text(W / 2, 250, 'the whole route', 48, mix(BG, TEXT, a), bold=True, anchor='mm')
        C.text(W / 2, 320, 'each stage fed a MEASUREMENT of the one before -- a plan is routed only once the router\'s '
               'own rules say it can be', 22, mix(BG, DIM, a), anchor='mm')
        if film.lat:
            C.text(W / 2, 800, 'a group left short of clean is routed again a rung down the fab ladder -- the lanes\' track, '
                   'the escapes\' track and the via together, the buses that failed alone', 20, mix(BG, DIM, a), anchor='mm')
            C.text(W / 2, 836, esc_txt, 20, mix(BG, (150, 245, 120) if esc_clean else (255, 170, 60), a), anchor='mm')
    sc.append(Scene('coda', None, 6, coda, [],
                    says=[(0, 'Each stage measures the one before, and a plan is routed only when the router\'s own rules '
                              'allow it.')] + ([
                        (0.3, 'A pad the laid field walls in is banned, and the field is laid again.'),
                        (0.6, 'And a group left short of clean is routed again a rung down the fab ladder. '
                              + ('This group was clean at the sizes asked for, so no rung was needed.'
                                 if esc_clean and not esc_count else
                                 f'This group\'s grade: {esc_ge.get("open", "unknown")} open, '
                                 f'{esc_ge.get("drc", "unknown")} violations, {esc_ge.get("walled", "unknown")} walled.'))]
                        if film.lat else []),
                    cues=[(0, 'swell', 0.6)] + ([(0.3, 'shimmer', 0.5), (0.6, 'chord' if esc_clean else 'alert', 1.0)]
                                                if film.lat else [])))
    sc[:] = cut_film(film, sc)
    for s in sc:
        s.secs *= speed
    return sc


# =============================================================================== the short (--short)
SHORT_BPM = 80             # the short's pulse: every cut on a beat, a clip's steps on its beats or half beats
SHORT_SECS = 30.0          # the short's length
SHORT_LAY = 0.3            # the lay's share of the short's beats (5 at least): the last clip
SHORT_MIN = 4              # a clip's beats at the least
SHORT_HOOK = 2             # the hook's beats: the laid copper, first
SHORT_LUFS = -14.0         # the short's loudness (integrated, EBU R128), its true peak held at -1 dBTP


class Clip(Scene):
    """a clip of the short: a scene with no words, `beats` of the music long, drawn at the film's one framing of the
    bus; its stage the film's own (the stage's bell at its cut)"""

    def __init__(self, key, stage, beats, fn, cues=()):
        super().__init__(key, stage, beats * 60.0 / SHORT_BPM, fn, [], cues=cues)
        self.beats = beats


def _quant(t, q):
    """t on the grid q (a step of the music, as a share of the clip)"""
    return round(t / q) * q


def short_clips(film, secs=SHORT_SECS):
    """THE SHORT: about `secs` of the run's moments, each an excerpt of the film cut tighter -- no words, no captions,
    no cards, something moving from its first frame to its last. Every clip is drawn at ONE framing, the film's own of
    the bus (its source array to its destination), and as the film draws its stage: its colours, its line weights, its
    board; a cut changes what is drawn, never where the camera is. The moments are the run's own and so is their choice
    (the same run gives the same short): each stage the run recorded is a candidate --

      search   the search of the group's ends (a bus step's group), as it ran (lattice_prep): every lane's way out at each
               part, the lane that has just taken its way ringed -- its worth the states drawn of it;
      strings  each lane a straight string pulled taut round the copper -- the strings that bend;
      solve    CP-SAT's plans one after another, each lane in its references' slot (a negotiated bus's last, the coupled
               solve's) -- the plans;
      rounds   the 2-D geometry's rounds settling the lanes among the cells -- its rounds and their events;
      snap     the smooth lanes laid on the router's grid, the pairs first -- a constant;
      lay      the router's copper coming in, lane after lane, in the order it was laid, a single-ended lane twice as
               fast as a pair's: always, last --

    and the candidates the beats allow, the most worth first, are played in the run's order, SHORT_MIN beats each and
    the rest of the beats shared by worth. The lay is paced as SHORT_LAY of the beats would bring every lane in at a
    pair's pace, and the beats its singles save go to the search first"""
    S, T = film.S, film.S.T
    beat = 60.0 / SHORT_BPM
    nb = max(SHORT_MIN + 5, int(round(secs / beat)))
    TW, VD = film.rules['TW'], film.rules['via']
    prs = set(S.pairs)
    STRC = (225, 228, 234)

    def fanout(C, a):
        """the film's own ground of a stage: every other net's copper, faint, and the fanout's at `a`"""
        C.obst(film.other_c[0])
        C.segs(film.fo_c[0], alpha=a)
        C.cvias(film.fo_c[1], a)

    def starts(beats, n, per=1):
        """the moments n steps of a clip of `beats` start at, each on the pulse (`per` steps to a beat at most)"""
        G = beats * per
        return [math.ceil(k * G / n - 1e-9) / G for k in range(n)] + [1.0]

    def stepper(t, t0s):
        """(step, the share of it gone) at t, the steps starting at t0s"""
        k = max(0, min(len(t0s) - 2, int(np.searchsorted(t0s, t, side='right')) - 1))
        return k, span(t, t0s[k], t0s[k + 1])

    def thin(seq, n):
        """seq cut to n at the most, evenly, its first and its last kept"""
        return seq if len(seq) <= n else [seq[i] for i in sorted({int(round(j * (len(seq) - 1) / (n - 1)))
                                                                   for j in range(n)})]

    cands = []
    # ------------------------------------------------------------------ the group's search
    if getattr(film, 'lat', None) is not None and len(film.lat.samples) > 1:
        # THE ENDS' SEARCH AS IT RAN (the chosen start's, run again and watched, lattice_prep): its states on the board
        # at the film's framing, every lane in its layers' colours, the lane that has just taken its way ringed
        lat = film.lat

        def c_search(beats):
            idx = thin(list(range(len(lat.samples))), 4 * beats)
            t0s = starts(beats, len(idx), per=4)

            def fn(C, t, T_):
                k, _f = stepper(t, t0s)
                C.obst(film.other_c[0])
                s_ = lat.samples[idx[k]]
                segs, vias = [], []
                for a in lat.aids:
                    for k_, rid in s_['state'].items():
                        for _leg, sg_, v_, P_ in lat.geo(lat.play, lat.seg, rid, a) if k_ in lat.lanes else ():
                            segs += [q + (None,) for q in sg_]
                            vias += [(v_[0], v_[1], VD, None)] if v_ else []
                            if k_ == s_['party'] and P_:
                                C.wring(*P_[0][1], 0.45, MOVED_C, 2)
                C.segs(segs)
                C.cvias(vias)
            return Clip('search', 'search', beats, fn, cues=[(t0s[k], 'tick', 0.4) for k in range(1, len(idx))])
        cands.append((0, 'search', 1 + math.log2(len(lat.samples)), c_search, 1 + math.log2(len(lat.samples))))

    # ------------------------------------------------------------------ the taut strings
    if film.strings:
        slen = {n: plen(P) for n, P in film.strings.items()}
        sch = {n: math.hypot(P[-1][0] - P[0][0], P[-1][1] - P[0][1]) for n, P in film.strings.items()}
        bent = [n for n in slen if slen[n] > sch[n] + 0.01]

        def c_strings(beats):
            def fn(C, t, T_):
                fanout(C, 0.7)
                u_ = span(t, 0.0, 0.9)
                if film.relax:
                    j_ = int(min(len(film.relax) - 2, max(0, np.searchsorted(film.relax_t, u_, side='right') - 1)))
                    f_ = span(u_, film.relax_t[j_], film.relax_t[j_ + 1])
                    st = {n: A + (film.relax[j_ + 1][n] - A) * ease(f_) for n, A in film.relax[j_].items()}
                else:
                    st = {n: P for n, (P, _b) in morph(film.st['chord'], film.st['string'], ease(u_)).items()}
                for n, P in st.items():
                    C.wline([tuple(q) for q in P], PAIR_COL if n in prs else STRC, 1.3)
                for n in film.strings:
                    tooth, _s, _l, berth = film.ends[n]
                    C.wdot(*tooth, 2.6, TEXT)
                    C.wdot(*berth, 2.6, TEXT)
            cues = [(0.0, 'shimmer', 0.3)] + ([(0.9 * film.relax_t[j], 'tick', 1 - n_ / max(1, len(film.strings)))
                                              for j, (_s, _k, n_) in enumerate(film.relax_at)] if film.relax else
                                             [(0.0, 'glide', 0.5, 0.9)]) + [(0.9, 'pluck', 0.2)]
            return Clip('strings', 'strings', beats, fn, cues=cues)
        cands.append((1, 'strings', 1 + math.log2(1 + len(bent)), c_strings, None))

    # ------------------------------------------------------------------ the solve's plans, in the references' slots
    if film.plans:
        o0, o1 = film.plan_meta[0]['obj'], film.plan_meta[-1]['obj']
        better = lambda v: min(1.0, max(0.0, (o0 - v) / (o0 - o1))) if o0 > o1 else 1.0     # noqa: E731
        proved = T['final'].get('proved', True)

        def c_solve(beats):
            # (each plan on the lanes' own taut strings, as the solve chooses them: its layers and its changes along
            # u -- the frame's slots and references, where the film draws its plans over the braid, follow the frame's
            # rings round the destination, and without the braid read here as a shape of their own beyond it)
            ps = thin(list(film.pshow), 2 * beats - (1 if film.coupled else 0))
            pls = [film.plans[i] for i in ps] + ([film.coupled] if film.coupled else [])
            objs = [film.plan_meta[i]['obj'] for i in ps] + ([o1] if film.coupled else [])
            refs = [film.ref_state(P_) for P_ in pls]
            t0s = starts(beats, len(pls), per=2)

            def fn(C, t, T_):
                fanout(C, 0.55)
                k, f = stepper(t, t0s)
                (sa, va), (sb, vb) = refs[max(0, k - 1)], refs[k]
                mt = ease(span(f, 0.0, 0.85)) if k else 1.0
                C.lanes(morph(sa, sb, mt), w=2.2)
                C.vias([(n, x, y) for n, x, y, al in morph_vias(va, vb, mt) if al > 0.5])
            cues = [(t0s[k], 'bell', better(o)) for k, o in enumerate(objs) if k] + \
                [(t0s[len(pls) - 1], 'chord', 1.0 if proved and not film.coupled else 0.0)]
            return Clip('solve', 'solve', beats, fn, cues=cues)
        cands.append((2, 'solve', 2 + math.log2(1 + len(film.plans)), c_solve, None))

    # ------------------------------------------------------------------ the 2-D geometry's rounds
    if S.Et and len(film.eseq) > 2:
        E = S.Et
        seq_e = film.eseq
        BP = lambda p: film.mp.pt(p[0], p[1])                       # noqa: E731
        nlay = len(E['layers'])
        CELLC = [mix(BODY, film.col[b], 0.6) for b in film.ebit]
        mesh_px = [np.array([film.X(x, y) for x, y in V], float).reshape(-1, 2) for V, _T in film.emesh[:nlay]]
        e0_ = seq_e[0][3]
        L_main = max(range(nlay), key=lambda L: (sum(1 for k_ in e0_['xy'] if film.erun[k_][0] == L), -L))
        px_of = lambda pts: [film.X(*BP(q)) for q in pts]           # noqa: E731
        lit_px = {r['it']: px_of(r['lit']) for r in E['rounds']}
        hot_px = {r['it']: px_of(r['hot']) for r in E['rounds']}
        top = max([r['nlive'] for r in E['rounds']] + [1])

        def c_rounds(beats):
            n = len(seq_e)
            idx = sorted({int(round((j / (2 * beats - 1)) ** 1.7 * (n - 1))) for j in range(2 * beats)})
            t0s = starts(beats, len(idx), per=2)

            def fn(C, t, T_):
                fanout(C, 0.5)
                col = mix(BODY, CELLC[L_main], 0.26)            # (one layer's cells: the layer most lanes run on)
                px, T_c = mesh_px[L_main], film.emesh[L_main][1]
                for i_, j_, k_ in T_c:
                    C.d.line([tuple(px[i_]), tuple(px[j_]), tuple(px[k_]), tuple(px[i_])], fill=col, width=SS)
                k, f = stepper(t, t0s)
                (ka, _k, _r, sa), (kb, kind, rec_, sb) = seq_e[idx[max(0, k - 1)]], seq_e[idx[k]]
                m = ease(span(f, 0.2, 0.8)) if k else 1.0
                C.lanes(morph(film.st[ka], film.st[kb], m), w=2.0)
                C.vias([(n_, x, y) for n_, x, y, _al in morph_vias(film.vias[ka], film.vias[kb], m)])
                if kind == 'round':
                    c1 = mix(BODY, (235, 238, 245), 1 - ease(span(f, 0.55, 1.0)))
                    for (x_, y_) in lit_px[rec_['it']]:
                        C.d.rectangle([x_ - SS / 2, y_ - SS / 2, x_ + SS / 2, y_ + SS / 2], fill=c1)
                    a_h = ease(span(f, 0.25, 0.5)) * (1 - ease(span(f, 0.85, 1.0)))
                    if a_h > 0.02:
                        c2 = mix(BODY, (175, 180, 190), a_h)
                        for (x_, y_) in hot_px[rec_['it']]:
                            C.d.ellipse([x_ - 1.6 * SS, y_ - 1.6 * SS, x_ + 1.6 * SS, y_ + 1.6 * SS], fill=c2)
                        for h in rec_['vhop']:
                            C.wring(*BP(h['to']), 0.22, mix(BODY, EVC['vhop'], a_h), 1.6)
                        for b in rec_['bulge']:
                            C.wring(*BP(b['xy']), 0.14, mix(BODY, EVC['bulge'], a_h), 1.4)
                        for q in rec_['pulled']:
                            C.wring(*BP(q), 0.14, mix(BODY, EVC['pull'], a_h), 1.4)
                elif kind == 'slide':
                    a_s = math.sin(math.pi * f)
                    for vk in rec_['vias']:
                        C.wline([sa['via'][vk], sb['via'][vk]], mix(BODY, MOVED_C, a_s), 2.0)
                        C.wring(*sb['via'][vk], 0.4, mix(BODY, MOVED_C, a_s), 2.5)
            cues = []
            for k in range(1, len(idx)):
                kind, rec_ = seq_e[idx[k]][1], seq_e[idx[k]][2]
                if kind == 'round':
                    cues.append((t0s[k], 'round', rec_['nlive'] / top))
                    if rec_['hops']:
                        cues.append((t0s[k] + 0.25 * (t0s[k + 1] - t0s[k]), 'blip', min(1.0, rec_['hops'] / 12)))
                elif kind == 'slide':
                    cues.append((t0s[k], 'slide', 0.5, t0s[k + 1]))
            return Clip('rounds', 'geometry', beats, fn, cues=cues)
        tot_ = sum(r['hops'] + r['nexc'] + r['npull'] for r in E['rounds'])
        cands.append((3, 'rounds', 1 + math.log2(1 + len(E['rounds'])) + 0.5 * math.log10(1 + tot_), c_rounds, None))

    # ------------------------------------------------------------------ the snap
    if all(k in film.st for k in ('pol', 'pairs', 'held', 'snap')):
        def c_snap(beats):
            def fn(C, t, T_):
                fanout(C, 0.5)
                mp_, mq, ms = ease(span(t, 0.0, 0.4)), ease(span(t, 0.4, 0.55)), ease(span(t, 0.55, 1.0))
                pr = morph(film.st['pol'], film.st['pairs'], mp_)
                si = morph(film.st['pol'], film.st['held'], mq)
                si = morph(si, film.st['snap'], ms) if ms > 0 else si
                pr = morph(pr, film.st['snap'], ms) if ms > 0 else pr
                st = {n: (pr[n] if n in prs else si[n]) for n in film.M if n in pr and n in si}
                dim = 0.25 if t < 0.4 else 1.0
                C.lanes(st, w=2.2, only=prs if t < 0.4 else None, dim=dim, hl=prs if t < 0.4 else None,
                        ribbon=t >= 0.12)
                vs = film.vias['snap'] if t >= 0.55 else film.vias['pairs'] if t >= 0.2 else film.vias['pol']
                C.vias(vs, only=prs if t < 0.4 else None, dim=dim)
            return Clip('snap', 'snap', beats, fn, cues=[(0.0, 'snap', 0.4), (0.4, 'snap', 0.6), (0.55, 'snap', 0.8)])
        cands.append((4, 'snap', 1.0, c_snap, None))

    # ------------------------------------------------------------------ the lay, last
    order = [n for n in S.route_order if n in film.routed] + [n for n in film.M if n not in S.route_order]
    order = [n for n in order if film.routed[n][0] or film.routed[n][1]]
    clean = S.connected and S.drc_clean

    # (the lay's pace: a pair's lane at the pace of SHORT_LAY of the beats for every lane, a single's twice as fast)
    wt = {n: (1.0 if n in prs else 0.5) for n in order}
    b_lay0 = max(5, int(round(nb * SHORT_LAY)))
    b_lay = max(3, int(round(b_lay0 * sum(wt.values()) / max(1, len(order)))))

    def c_lay(beats):
        q = 1.0 / (4 * beats)               # (lanes come in on the quarter beats, the last one's done at the end)
        cum = np.concatenate([[0.0], np.cumsum([wt[n] for n in order])])
        t_in = {n: _quant((1 - q) * cum[j] / max(1e-9, cum[-1] - wt[order[-1]]), q) if len(order) > 1 else 0.0
                for j, n in enumerate(order)}

        def fn(C, t, T_):
            C.obst(film.other_c[0])
            C.segs(film.fo_c[0], alpha=0.9)
            C.cvias(film.fo_c[1])
            if 'snap' in film.st:
                C.lanes(film.st['snap'], alpha=0.28, w=1.6, ribbon=False)
            for n in order:
                a = span(t, t_in[n], t_in[n] + q)
                if a <= 0:
                    continue
                segs, vias = film.routed[n]
                C.segs(segs, alpha=a)
                C.cvias(vias, a)
        cues = [(t_in[n], 'pluck', j / max(1, len(order) - 1)) for j, n in enumerate(order)] + \
            [(_quant(0.75, q), 'chord' if clean else 'alert', 1.0)]
        return Clip('lay', 'lay', beats, fn, cues=cues)

    def c_hook(beats):
        # THE HOOK: where the short ends -- the bus's copper as it was laid, every lane sweeping in in its laying order
        # -- for its first beats, then back to the start
        def fn(C, t, T_):
            C.obst(film.other_c[0])
            C.segs(film.fo_c[0], alpha=0.9)
            C.cvias(film.fo_c[1])
            k_ = ease(span(t, 0.0, 0.75)) * len(order)
            for j, n in enumerate(order):
                a = min(1.0, max(0.0, k_ - j))
                if a <= 0:
                    break
                segs, vias = film.routed[n]
                C.segs(segs, alpha=a)
                C.cvias(vias, a)
        return Clip('hook', 'lay', beats, fn, cues=[(0.0, 'whoosh', 0.5)])

    # ---- the clips the beats allow, the most worth first, SHORT_MIN beats each, the rest shared by worth (the search's
    # by its rounds too); and the beats the lay's singles save, to the search first, else shared the same way
    rest = nb - b_lay0 - SHORT_HOOK
    take = sorted(sorted(cands, key=lambda c: (-c[2], c[0]))[:max(0, rest // SHORT_MIN)], key=lambda c: c[0])
    give = {c[1]: SHORT_MIN for c in take}
    wgt = {c[1]: c[4] or c[2] for c in take}

    def share(extra):
        """`extra` beats shared among the clips taken by their weights; what none could take"""
        if not take or extra <= 0:
            return max(0, extra)
        w_ = sum(wgt.values())
        sh = {k: extra * wgt[k] / w_ for k in wgt}
        for k in sh:
            give[k] += int(sh[k])
        for k in sorted(sh, key=lambda k: (-(sh[k] - int(sh[k])), k))[:extra - sum(int(v) for v in sh.values())]:
            give[k] += 1
        return 0
    left = share(rest - SHORT_MIN * len(take))
    saved = b_lay0 - b_lay
    if 'search' in give:
        give['search'] += saved
    else:
        left += share(saved)
    clips = ([c_hook(SHORT_HOOK)] if order else []) + [c[3](give[c[1]]) for c in take] + [c_lay(b_lay + left)]
    if getattr(film, 'neg', None):
        # (a negotiated bus: its clips after the other buses finished drawn with their copper under them, faint -- as
        # the film draws those stages)
        for c_ in clips:
            if c_.key in ('hook', 'rounds', 'snap', 'lay'):
                c_.fn = with_peers(film, c_.fn)
    return clips


# =============================================================================== the frames
_FILM = None


def stack_strip(C, x1, y0, names, drawn, bar=(40, 8), gap=5):
    """the stack-up, a bar a copper layer top to bottom, right-aligned at x1 from y0: a layer the frame draws in its
    colour, the rest a dark grey; the strip's left edge"""
    for j, L in enumerate(names):
        y = y0 + j * (bar[1] + gap)
        C.rect((x1 - bar[0], y, x1, y + bar[1]), fill=layer_col(L) if L in drawn else (52, 56, 64))
    return x1 - bar[0]


def legend(C, x1, y, names, drawn):
    """the layers' legend, right-aligned at x1 on one line: the stack-up strip, small, then each layer's swatch (40 x 8)
    and name (20 px) in stack order, the ones the frame draws in their colours, the rest grey; its left edge"""
    xs = []
    x = x1
    for L in reversed(names):
        on = L in drawn
        x -= C.tlen(L, 20)
        xs.append((x, L, on))
        x -= 66
    for x_, L, on in xs:
        C.text(x_, y + 1, L, 20, TEXT if on else (78, 84, 94))
        C.rect((x_ - 46, y + 10, x_ - 6, y + 18), fill=layer_col(L) if on else (52, 56, 64))
    x -= 18
    hb = max(2.0, min(5.0, 44 / max(1, len(names)) - 1.5))
    for j, L in enumerate(names):
        yy = y - 2 + j * (hb + 1.5)
        C.rect((x - 30, yy, x, yy + hb), fill=layer_col(L) if L in drawn else (52, 56, 64))
    return x - 40


def chrome(C, scene, t, T_total, t_abs, scenes):
    """header, caption, the stage timeline"""
    C.text(HEAD[0], HEAD[1] + 4, 'the whole route', 26, TEXT, bold=True)
    S = C.f.S
    x_t = HEAD[0] + C.tlen('the whole route', 26, bold=True) + 24
    x = HEAD[2]
    if scene.stage:
        C.text(HEAD[2], HEAD[1] + 4, scene.stage, 26, ACCENT, bold=True, anchor='ra')
        x -= C.tlen(scene.stage, 26, bold=True) + 36
    drawn = set(_DRAWN)
    if drawn:
        x = legend(C, x, HEAD[1] + 6, stack_order(list(C.f.LN)), drawn)
    sub = f'{S.called}, {len(C.f.M)} lanes'
    if x - x_t > C.tlen(sub, 18) + 20:
        C.text(x_t, HEAD[1] + 10, sub, 18, DIM)
    cap = None
    for (t0, s) in scene.captions:
        if t >= t0:
            cap = (t0, s)
    if cap:
        a = ease(span(t, cap[0], cap[0] + 0.6 / max(1.0, scene.secs)))
        for j, ln in enumerate(C.wrap(cap[1], 21, CAP[2] - CAP[0])[:2]):
            C.text(CAP[0], CAP[1] + 4 + j * 27, ln, 21, mix(BG, TEXT, a))
    # the timeline
    # (the stages the film's scenes walk, in their order: a bus step's group's ends first, where the run has them)
    stages = list(dict.fromkeys(s_.stage for s_ in scenes if s_.stage)) or STAGES
    x0, x1 = FOOT[0], FOOT[2]
    wch = (x1 - x0) / len(stages)
    for j, st in enumerate(stages):
        on = scene.stage == st
        done = scene.stage in stages and stages.index(scene.stage) > j
        C.rect((x0 + j * wch + 3, FOOT[1] + 4, x0 + (j + 1) * wch - 3, FOOT[3] - 16),
               fill=(60, 52, 20) if on else PANEL, outline=ACCENT if on else (50, 56, 66), width=1, r=6)
        C.text(x0 + j * wch + wch / 2, FOOT[1] + 19, st, 16 if len(stages) <= 10 else 14, ACCENT if on else
               (TEXT if done else DIM), bold=on, anchor='mm')
    C.rect((x0, FOOT[3] - 8, x0 + (x1 - x0) * t_abs / T_total, FOOT[3] - 4), fill=(90, 96, 108))


def base_image(film):
    """the static substrate: the board (outline, pads) in its panel, drawn once"""
    from PIL import Image
    sys.path.insert(0, PYR)
    from route_render import BoardRenderer
    S = film.S
    img = Image.new('RGB', (W * SS, H * SS), BG)
    # (the renderer's DARK theme, whatever its default is: its board body is the BODY every overlay here fades to)
    r = BoardRenderer(S.fo, size=1000, supersample=1, show_zones=False, margin_frac=0.0, theme='dark')
    bw, bh = (BOARD[2] - BOARD[0]) * SS, (BOARD[3] - BOARD[1]) * SS
    r.set_canvas(bw, bh)
    # the renderer's view, the same as the film's camera (its Transform fits and centres as ours does)
    v = film.view
    r.set_view(v)
    img.paste(r._base, (BOARD[0] * SS, BOARD[1] * SS))
    # (check the two transforms agree: the renderer's point for the view's corner and ours)
    px = r.tf.pt(v[0], v[1])
    ox = film.X(v[0], v[1])
    assert abs(px[0] + BOARD[0] * SS - ox[0]) < 2 and abs(px[1] + BOARD[1] * SS - ox[1]) < 2, (px, ox)
    return img


def render_frame(i):
    film, scenes, fps, T_total, base, short = _FILM
    t_abs = i / fps
    acc = 0.0
    for sc in scenes:
        if t_abs < acc + sc.span or sc is scenes[-1]:
            break
        acc += sc.span
    t = sc.at(t_abs - acc)
    C = Canvas(film, base)
    _DRAWN.clear()
    sc.fn(C, t, t_abs)
    if not short:
        chrome(C, sc, t, T_total, t_abs, scenes)       # (the short: no header, caption or timeline)
    elif _DRAWN:
        # (the short's stack-up: no words, a bar a copper layer top to bottom, the ones the frame draws in their colour)
        names = stack_order(list(film.LN))
        h_ = len(names) * 13 - 5
        C.rect((W - 70, H / 2 - h_ / 2 - 12, W - 14, H / 2 + h_ / 2 + 12), fill=(14, 16, 20), r=6)
        stack_strip(C, W - 22, H / 2 - h_ / 2, names, set(_DRAWN))
    return C.img.reduce(SS)


def frame_bytes(i):
    return render_frame(i).tobytes()


def main():
    if len(sys.argv) > 2 and sys.argv[1] == '--_trace':
        if sys.argv[2] == 'solve':
            _trace_solve(sys.argv[3], sys.argv[4])
        elif sys.argv[2] == 'lattice':
            _trace_lattice(sys.argv[3], sys.argv[4])
        elif sys.argv[2] == 'lattice_measure':
            _trace_lattice_measure(sys.argv[3], sys.argv[4], sys.argv[5:])
        elif sys.argv[2] == 'embed':
            _trace_embed(sys.argv[3], sys.argv[4], sys.argv[5], sys.argv[6], sys.argv[7])
        else:
            _trace_geo(sys.argv[3], sys.argv[4], sys.argv[5], sys.argv[6], sys.argv[7])
        return
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('rundir')
    ap.add_argument('out', nargs='?')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument('--stills', help='write PNG stills into this directory (at --at seconds, or one per scene)')
    ap.add_argument('--at', help='comma list of times (s) for --stills')
    ap.add_argument('--human', help='the human\'s board, drawn at the end')
    ap.add_argument('--speed', type=float, default=1.0, help='scale every scene\'s length')
    ap.add_argument('--title', default='The whole route', help='the title card\'s title')
    ap.add_argument('--force', action='store_true', help='film a run whose re-runs do not reproduce the chain\'s files')
    ap.add_argument('--check', action='store_true',
                    help='run the round\'s stages again, say whether each reproduces the chain\'s file, and stop (exit 1 '
                         'when one does not)')
    ap.add_argument('--scenes', action='store_true', help='list the scenes and their start times, and stop (with '
                                                           '--sound: and every line\'s and effect\'s time)')
    from whole_movie_sound import DEFAULT_VOICE
    ap.add_argument('--sound', action='store_true',
                    help='a sound track: every scene narrated, effects on what the scenes draw, and music, mixed by '
                         'ffmpeg (whole_movie_sound.py) -- the film\'s timeline fitted to the narration')
    ap.add_argument('--short', action='store_true',
                    help='a SHORT instead of the film: about 30 s of the run\'s moments, each an excerpt of the film at '
                         'one framing of the bus, cut on the music\'s pulse, with music and effects and no narration '
                         '(short_clips); a bus step\'s group\'s ends search is run again for it, watched, once '
                         '(trace_ends.json); --stills and --scenes work on it as on the film')
    ap.add_argument('--voice', default=DEFAULT_VOICE,
                    help=f'the narration\'s voice (default {DEFAULT_VOICE}): kokoro:NAME, a voice of the neural '
                         'Kokoro-82M, installed on first use into its own venv in the user\'s cache ($XDG_CACHE_HOME or '
                         '~/.cache, krt_tts) and its weights fetched there once; or a macOS `say` voice by name (one '
                         '`say -v ?` lists, e.g. Samantha)')
    a = ap.parse_args()
    if a.short and a.sound:
        raise SystemExit('whole_movie: --short has a sound track of its own (music and effects, no narration) -- '
                         '--sound is the film\'s')
    if not os.path.isdir(a.rundir):
        raise SystemExit(f'whole_movie: no run at {a.rundir} -- a bus step that routed every bus keeps its board and its logs alone: '
                         'run it with --keep-work to film it')
    t0 = time.time()
    stands = standing_lay(a.rundir)
    if stands != a.rundir:
        print(f'whole_movie: the step laid this group more than once, and handed on another lay: filming that, {stands}')
        a.rundir = stands
    # (a bus of a negotiated group: the film follows the group's featured bus, by rule -- featured_bus)
    rows_ = group_bus_rows(a.rundir)
    fb_ = featured_bus(rows_)
    if fb_ is not None:
        print('whole_movie: the bus featured, by rule (the most crossings its ends fix, then lanes, then changes of '
              'layer): ' + '; '.join(f'{r_["bus"]}{" (featured)" if r_ is fb_ else ""} {r_["crossings"]} crossings, '
                                    f'{r_["lanes"]} lanes, {r_["worth"]} changes' + ('' if r_['passed'] else ', no plan of it passed')
                                    for r_ in rows_))
        if os.path.abspath(fb_['run']) != os.path.abspath(a.rundir):
            if not os.path.isdir(fb_['run']):
                raise SystemExit(f'whole_movie: the featured bus {fb_["bus"]}\'s run is not at {fb_["run"]}')
            print(f'whole_movie: filming {fb_["bus"]}\'s run, {fb_["run"]}')
            a.rundir = fb_['run']
    S = load_story(a)
    if a.short:
        # (the short's frame: the board over all of it, and the braid too -- no header, captions or timeline)
        global BOARD, BRAID
        BOARD, BRAID = (0, 0, W, H), (40, 80, W - 40, H - 80)
    film = Film(S)
    film.title = a.title
    scenes = short_clips(film) if a.short else build_scenes(film, a.speed)
    if a.sound:
        # (the narration spoken first, and the scenes fitted to it: the film's timeline is then the sound's)
        import atexit
        import shutil
        import tempfile
        import whole_movie_sound as wms
        work = tempfile.mkdtemp(prefix='whole_movie_sound.')        # (the system's temporary directory, $TMPDIR)
        atexit.register(shutil.rmtree, work, ignore_errors=True)
        wms.narrate(scenes, work, voice=a.voice)
        wms.fit(scenes)
    T_total = sum(s.span for s in scenes)
    acc = 0.0
    for s in scenes:
        print(f'  {acc:6.1f} s  {s.key:9s} {s.span:5.1f} s' + (f'  ({s.beats} beats)' if a.short else ''))
        acc += s.span
    if a.sound:
        wms.report(scenes)
    if a.scenes:
        return
    global _FILM
    base = base_image(film)
    _FILM = (film, scenes, a.fps, T_total, base, bool(a.short))
    print(f'whole_movie: {T_total:.0f} s at {a.fps} fps, prepared in {time.time() - t0:.0f} s')
    if a.stills:
        os.makedirs(a.stills, exist_ok=True)
        if a.at:
            ts = [float(x) for x in a.at.split(',')]
        else:
            ts, acc = [], 0.0
            for s in scenes:
                ts.append(acc + s.span * 0.75)
                acc += s.span
        for tt in ts:
            img = render_frame(int(round(tt * a.fps)))
            p = os.path.join(a.stills, f'still_{tt:06.1f}.png')
            img.save(p)
            print('wrote', p)
        if not a.out:
            return
    if not a.out:
        raise SystemExit('whole_movie: name OUT.mp4 (or --stills DIR)')
    nfr = int(round(T_total * a.fps))
    import shutil
    ffmpeg = shutil.which('ffmpeg') or next((p for p in ('/opt/homebrew/bin/ffmpeg', '/usr/local/bin/ffmpeg')
                                             if os.path.isfile(p)), None)
    if ffmpeg is None:
        raise SystemExit('whole_movie: no ffmpeg found (on the PATH, or under /opt/homebrew or /usr/local) -- the mp4 '
                         'needs it; --stills DIR writes PNGs without it')
    vout = a.out
    if a.sound:
        # (the sound made before the frames, so a sound that cannot be made stops the film before they are drawn; the
        # frames then go to a silent mp4 the sound is mixed onto)
        stems = wms.score(scenes, work)
        vout = os.path.join(work, 'video.mp4')
    elif a.short:
        # (the short's music and effects, on its beat)
        import atexit
        import tempfile
        import whole_movie_sound as wms
        work = tempfile.mkdtemp(prefix='whole_movie_short.')
        atexit.register(shutil.rmtree, work, ignore_errors=True)
        stems = wms.short_score(scenes, work, SHORT_BPM)
        vout = os.path.join(work, 'video.mp4')
    cmd = [ffmpeg, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(a.fps),
           '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', vout]
    ff = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    import multiprocessing as mpr
    t1 = time.time()
    with mpr.get_context('fork').Pool(a.workers) as pool:
        for j, buf in enumerate(pool.imap(frame_bytes, range(nfr), chunksize=4)):
            ff.stdin.write(buf)
            if j % (a.fps * 10) == 0:
                print(f'  frame {j}/{nfr} ({time.time() - t1:.0f} s)', flush=True)
    ff.stdin.close()
    if ff.wait() != 0:
        raise SystemExit('whole_movie: ffmpeg failed')
    if a.sound or a.short:
        wms.mux(ffmpeg, vout, stems, a.out, lufs=SHORT_LUFS if a.short else None)
    print(f'wrote {a.out}: {nfr} frames, {T_total:.0f} s, in {time.time() - t0:.0f} s'
          + (', with sound' if a.sound or a.short else ''))


if __name__ == '__main__':
    main()
