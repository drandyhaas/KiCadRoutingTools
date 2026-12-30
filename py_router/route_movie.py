#!/usr/bin/env python3
"""Make a movie of a routing run: each step's copper, in the order it was laid
(#482).

    python3 py_router/route_movie.py RUNDIR [--final KEPT.kicad_pcb] [-o RUNDIR/routing.mp4]
    python3 py_router/route_movie.py a.kicad_pcb b.kicad_pcb ... -o out.mp4
    python3 py_router/route_movie.py routed.kicad_pcb            # an Autorouter run, from its output board
    python3 py_router/route_movie.py RUNDIR --sound              # narrated, with sound (awx/film_sound.py)

A run dir plays the LINEAGE of its final board, in the order its
redo_commands.sh writes it (#1638): the boards a replay of the chain would
make, without the tries the run went back from or the branches nothing went
on from. The final board is `--final` when given, else the last board the
chain writes whose name says `final`, and what the finishing command
(`autoroute.py .. --finish`) made of it, else the last board it writes -- the
manifest cannot say which board the run kept, so a run whose last try was
rejected names its kept board. Without a manifest, a run dir plays `stepN` in
the name, else the order the boards were written, a `final*` board last. Play
starts from the chain's input board -- the
first board `redo_commands.sh` reads -- when it can be found.

An Autorouter run is played from its work folder (`<output>.autoroute`, or the
output board beside it): the steps that made the board it shipped, read back
from its plan.json, and none of the tries it did not keep. The run's own words
stand under each step: what it is for as it opens, how it ended at its end.
The finishing command of another chain is played by its own steps too.

Where a step left a `<board>_routetrace.json` (route.py / route_diff.py run
with KICAD_ROUTE_TRACE=1), the movie first shows THE PLAN AT WORK, before a net
is laid: every net's way drawn thin in its layers' colours, white the ones that
stand on another's ground, round by round until none do, and then the plan as
it is kept, faint until each way is laid. Its copper then plays one router
event per frame, and
the caption says what it is: a track laid as the step's one plan has it, a net
routed by itself, copper ripped (red and dashed before it goes) and put back
(cyan). New copper flashes white. What the step changed beyond its events (its
closing passes; or all of it, in a step with no trace) then follows, told
apart by comparing the two boards (`step_changes`): copper taken off, nets
drawn again another way, tracks made wider, nets made longer, tracks laid,
pours, parts moved -- until the frame is the board the step wrote. The caption
names the step, what happened and the nets.

Frames are drawn by `route_render`. The movie is an .mp4 through `ffmpeg` when
it is on PATH, else a GIF beside it.
"""
#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'instrument'}

import argparse
import collections
import glob
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

SIZE = 1000         # longest frame side, px
FPS = 12.0          # twice the August movie's 6: the same frames, played at double speed
RIP_HOLD = 2        # frames a rip shows red before it goes
WORDS_HOLD = 8      # frames the run's own words hold: what a step is for, what it did besides tracks, how it ended
ROUND_HOLD = 5      # frames a round of a step's plan holds, and each change its closing passes made
PLAN_FRAMES = 120   # frames the placing of the plan's last routes takes at most (10 s at 12 fps): past this many, several share one
CHUNKS = 6          # frames for a step's untraced copper
END_HOLD = 1.5      # seconds on the last frame
MAX_FRAMES = 2400   # traced events past this share frames (200 s at 12 fps)
WORDS = {'plan': 'laid as planned', 'route': 'routed', 'rip': 'ripped', 'restore': 'put back'}  # an event, said
ZONE_TINT = 0.2     # a pour's share of its layer's colour (the stills' 0.45 hides a track on it)


class MovieWriter:
    """Frames in, a movie out: streamed to `ffmpeg` (H.264 .mp4) when the
    output is .mp4 and ffmpeg is on PATH, else kept and saved as a GIF
    (`<out>.gif`). Every frame is resized to the first one's size."""

    def __init__(self, out, fps=FPS):
        self.out, self.fps, self.size, self.n = out, fps, None, 0
        self.proc, self.frames, self.last = None, [], None
        if out.lower().endswith('.mp4') and shutil.which('ffmpeg'):
            self.proc = 'pending'
        else:
            self.out = os.path.splitext(out)[0] + '.gif'

    def add(self, img, times=1):
        img = img.convert('RGB')
        if self.size is None:
            self.size = img.size
            if self.proc == 'pending':
                w, h = self.size
                self.proc = subprocess.Popen(
                    ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                     '-s', f'{w}x{h}', '-r', f'{self.fps:g}', '-i', '-',
                     '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-c:v', 'libx264',
                     '-pix_fmt', 'yuv420p', '-crf', '23', '-movflags', '+faststart',
                     self.out], stdin=subprocess.PIPE)
        elif img.size != self.size:
            img = img.resize(self.size)
        self.last = img
        for _ in range(times):
            self.n += 1
            if self.proc:
                self.proc.stdin.write(img.tobytes())
            else:
                self.frames.append(img.quantize(colors=255))

    def close(self, hold=END_HOLD):
        """Hold the last frame `hold` seconds, finish the file and return its
        path (None when no frame came)."""
        if self.last is None:
            return None
        self.add(self.last, max(1, int(round(hold * self.fps))))
        if self.proc:
            self.proc.stdin.close()
            if self.proc.wait() != 0:
                raise RuntimeError(f'ffmpeg failed writing {self.out}')
        else:
            self.frames[0].save(self.out, save_all=True, append_images=self.frames[1:],
                                duration=int(round(1000 / self.fps)), loop=0)
        return self.out


class _S:
    __slots__ = ('start_x', 'start_y', 'end_x', 'end_y', 'width', 'layer', 'net_id')

    def __init__(self, x1, y1, x2, y2, w, layer, net=0):
        (self.start_x, self.start_y, self.end_x, self.end_y, self.width,
         self.layer, self.net_id) = x1, y1, x2, y2, w, layer, net


class _V:
    __slots__ = ('x', 'y', 'size', 'drill', 'layers', 'net_id')

    def __init__(self, x, y, size, drill, layers, net=0):
        self.x, self.y, self.size, self.drill, self.layers, self.net_id = x, y, size, drill, layers, net


def _skey(s):
    a, b = (round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))
    return (min(a, b), max(a, b), round(s.width, 3), s.layer)


def _vkey(v):
    return (round(v.x, 3), round(v.y, 3), round(v.size, 3), round(v.drill, 3))


def _board_copper(pcb):
    """{key: drawable} for the board's tracks and vias (footprint and board
    graphic copper is the substrate's, not the router's)."""
    segs, vias = {}, {}
    for s in pcb.segments:
        if not getattr(s, 'graphic', False):
            d = _S(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id)
            segs[_skey(d)] = d
    for v in pcb.vias:
        d = _V(v.x, v.y, v.size, v.drill, list(v.layers or []), v.net_id)
        vias[_vkey(d)] = d
    return segs, vias


def _trace_rows(ev, key, layers):
    segs = [_S(r[0], r[1], r[2], r[3], r[4],
               layers[int(r[5])] if 0 <= int(r[5]) < len(layers) else layers[0], ev.get('net', 0))
            for r in ev.get(key + '_s', ())]
    vias = [_V(r[0], r[1], r[2], r[3], [layers[int(r[4])], layers[int(r[5])]], ev.get('net', 0))
            for r in ev.get(key + '_v', ())
            if 0 <= int(r[4]) < len(layers) and 0 <= int(r[5]) < len(layers)]
    return segs, vias


def _covered(s, rows):
    """How far the track `s` strays from the tracks `rows` (x1, y1, x2, y2,
    width; one net's on one layer), and the width of the one it lies on:
    points along it, each to its nearest track, the farthest of them."""
    import numpy as np
    if rows is None or not len(rows):
        return math.inf, 0.0
    n = min(40, max(3, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.25) + 2))
    t = np.linspace(0.0, 1.0, n)[:, None]
    p = np.array([[s.start_x, s.start_y]]) * (1 - t) + np.array([[s.end_x, s.end_y]]) * t
    a, d = rows[:, :2], rows[:, 2:4] - rows[:, :2]
    ll = np.maximum((d * d).sum(1), 1e-18)
    u = np.clip(((p[:, None, :] - a) * d).sum(2) / ll, 0.0, 1.0)
    dist = np.hypot(*np.moveaxis(p[:, None, :] - (a + u[:, :, None] * d), 2, 0))
    mid = n // 2
    on = dist[mid] <= dist[mid].min() + 1e-6
    return float(dist.min(1).max()), float(rows[on, 4].max())


def _mm(items):
    return sum(math.hypot(o.end_x - o.start_x, o.end_y - o.start_y) for o in items if isinstance(o, _S))


def step_changes(live_s, live_v, want_s, want_v):
    """What became of a step's copper from `live_*` to `want_*` ({key:
    drawable}, `_board_copper`'s), told by comparing the two -- {kind: (what
    went, what came)}:

      off     nets that lost copper and got none
      wider   tracks on the line of one that stood there, and wider
      larger  vias at the place of one that stood there, with a larger ring or hole
      longer  nets with more track between the same ends, partly on the line
              that stood there, no via of them another: drawn out in meanders
      laid    nets that lost none, or have far more now than they had (a net
              routed from its stub, whose end was trimmed)
      again   nets with about as much as before, drawn another way
      same    the same line cut into other pieces, or narrower, and a smaller via
              at its place: nothing a viewer would call a change

    Every piece that differs is in one."""
    import numpy as np
    TOL = 0.005
    gone, new = [s for k, s in live_s.items() if k not in want_s], [s for k, s in want_s.items() if k not in live_s]

    def rows(segs, nets):
        by = {}
        for s in segs:
            if s.net_id in nets:
                by.setdefault((s.net_id, s.layer), []).append((s.start_x, s.start_y, s.end_x, s.end_y, s.width))
        return {k: np.array(v, float) for k, v in by.items()}
    nets = {s.net_id for s in gone} | {s.net_id for s in new}
    was, now = rows(live_s.values(), nets), rows(want_s.values(), nets)
    out = {k: ([], []) for k in ('off', 'same', 'again', 'wider', 'larger', 'longer', 'laid')}
    went, came = [], []
    for s in gone:
        far, _w = _covered(s, now.get((s.net_id, s.layer)))
        (out['same'][0] if far <= TOL else went).append(s)
    for s in new:
        far, w = _covered(s, was.get((s.net_id, s.layer)))
        (came if far > TOL else out['wider'][1] if s.width > w + 1e-3 else out['same'][1]).append(s)
    at = lambda v: (v.net_id, round(v.x, 2), round(v.y, 2))                     # noqa: E731
    gone_v, new_v = [v for k, v in live_v.items() if k not in want_v], [v for k, v in want_v.items() if k not in live_v]
    g_at, n_at = {at(v): v for v in gone_v}, {at(v): v for v in new_v}
    grown = {q for q, v in g_at.items() if q in n_at and (n_at[q].size > v.size + 1e-3 or n_at[q].drill > v.drill + 1e-3)}
    for its, others, k, rest in ((gone_v, n_at, 0, went), (new_v, g_at, 1, came)):
        for v in its:
            (rest if at(v) not in others else out['larger' if at(v) in grown else 'same'][k]).append(v)

    def size(items):
        d = collections.defaultdict(float)
        for o in items:
            d[o.net_id] += 1.0 if isinstance(o, _V) else _mm([o])
        return d
    lost, got = size(went), size(came)
    # (what a net has more: a new piece may lie along an old one, so what came less what went says too much)
    had, has = (size([o for o in [*a.values(), *b.values()] if o.net_id in got]) for a, b in ((live_s, live_v), (want_s, want_v)))

    def loose(segs):
        """{net: the ends of its tracks that no other of them goes on from}"""
        n = collections.Counter((s.net_id, s.layer, round(x, 3), round(y, 3)) for s in segs for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))
        ends = collections.defaultdict(set)
        for (net, *q), k in n.items():
            if k % 2:
                ends[net].add(tuple(q))
        return ends
    ends, more, vias = (loose(gone), loose(new)), (size(gone), size(new)), {v.net_id for v in gone_v + new_v}
    on_it = {s.net_id for s in out['same'][1]}
    kind = {n: 'off' if n not in got else
            'longer' if n in lost and n in on_it - vias and ends[0][n] == ends[1][n] and more[1][n] > more[0][n] + 0.05 else
            'laid' if n not in lost or has[n] - had[n] > got[n] / 2 else 'again'
            for n in {*lost, *got}}
    for o in went:
        out[kind[o.net_id]][0].append(o)
    for o in came:
        out[kind[o.net_id]][1].append(o)
    return out


def names_of(pcb, items, most=3):
    """The nets of `items` for a caption: the first `most`, and how many more."""
    ids = list(dict.fromkeys(o.net_id for o in items))
    names = [pcb.nets[n].name for n in ids if n in pcb.nets and pcb.nets[n].name]
    return ', '.join(names[:most]) + (f" +{len(names) - most}" if len(names) > most else '')


def event_label(step, i, n_batch, n, ev):
    """The caption of one router event (or of the last of `n_batch`)."""
    span = f"{i + 1}" if n_batch == 1 else f"{i + 1}-{i + n_batch}"
    pads = ev.get('pads')
    return (f"{step}: {span}/{n} {WORDS.get(ev.get('event'), ev.get('event', ''))}: "
            + (f"the vias of {_n(pads, 'supply pad')} of " if pads else '') + ev.get('net_name', ''))


def _n(n, one):
    """`n` of a thing named `one`"""
    return f"{n} {one}{'' if n == 1 else 's'}"


def change_frames(step, pcb, ch, traced, chunks=CHUNKS):
    """The frames `ch` (`step_changes`) plays in: (caption, what goes, what
    comes, what of either to show: red before it goes, or lit) each -- what
    was taken off, what was drawn another way, which vias were drawn larger, then what was made wider, what
    was made longer and what was laid, those over a few frames, net by net. A track only cut
    into other pieces changes with the first of them, unsaid. `traced`: the
    step's own events were played before, so this is what its closing passes
    changed. (Taken off is the one frame that shows what goes.)"""
    end = ' at its end' if traced else ''
    out = []
    went, came = ch['off']
    if went:
        v = sum(1 for o in went if isinstance(o, _V))
        out.append((f"{step}: taken off{end}, {_mm(went):.1f} mm" + (f" and {v} via{'' if v == 1 else 's'}" if v else '')
                    + f": {names_of(pcb, went)}", went, came, went))


    def shorter(items):
        """mm less of the nets of `items`: their whole change, for a piece that came may lie along one that stood"""
        ids = {o.net_id for o in items}
        return sum(_mm([o for o in g if o.net_id in ids]) - _mm([o for o in c if o.net_id in ids]) for g, c in ch.values())
    went, came = ch['again']
    if came:
        less = shorter(went)
        by = f", {abs(less):.1f} mm {'shorter' if less > 0 else 'longer'}" if abs(less) >= 0.05 else ''
        out.append((f"{step}: drawn again{end}{by}: "
                    f"{names_of(pcb, came)}", went, came, came))
    went, came = ch['larger']
    if came:
        out.append((f"{step}: {_n(len(came), 'via')} drawn larger{end}: {names_of(pcb, came)}", went, came, came))
    for kind, word, most in (('wider', 'made wider', max(1, chunks // 2)), ('longer', 'made longer', chunks), ('laid', 'laid', chunks)):
        by, gone = {}, {}
        for o in ch[kind][1]:
            by.setdefault(o.net_id, []).append(o)
        for o in ch[kind][0]:
            gone.setdefault(o.net_id, []).append(o)
        nets = list(by)
        size = max(1, math.ceil(len(nets) / most))
        for j in range(0, len(nets), size):
            part = [o for n in nets[j:j + size] for o in by[n]]
            by_mm = f' by {-shorter(part):.1f} mm' if kind == 'longer' else ''
            out.append((f"{step}: {word}{by_mm}{end}, {j // size + 1}/{math.ceil(len(nets) / size)}: {names_of(pcb, part)}",
                        [o for n in nets[j:j + size] for o in gone.get(n, ())], part, part))
    went, came = ch['same']
    if out and (went or came):
        label, w, c, show = out[0]
        out[0] = (label, w + went, c + came, show)
    elif went or came:
        out.append((f"{step}: the same tracks, in fewer pieces" if len(came) <= len(went) else
                    f"{step}: the same tracks, in more pieces", went, came, []))
    return out


def board_shift(a, b):
    """(dx, dy) when board `b` is board `a` moved as a whole -- every part of
    it by the same distance, the way the Autorouter puts a board on the
    routing grid and back -- else None."""
    moves = [(fp.x - a.footprints[r].x, fp.y - a.footprints[r].y) for r, fp in b.footprints.items() if r in a.footprints]
    if len(moves) < 2 or any(max(d) - min(d) > 1e-5 for d in zip(*moves)):
        return None
    d = tuple(round(v, 6) for v in moves[0])            # (a shift is exact to the nanometre: board_frame)
    return d if max(map(abs, d)) > 1e-3 else None


def moved_parts(a, b):
    """The parts that stand elsewhere on board `b` than on `a`."""
    return [r for r, fp in b.footprints.items() if r in a.footprints and (
        math.hypot(fp.x - a.footprints[r].x, fp.y - a.footprints[r].y) > 1e-3
        or abs(((fp.rotation or 0) - (a.footprints[r].rotation or 0) + 180) % 360 - 180) > 1e-3
        or fp.layer != a.footprints[r].layer)]


def shifted(live_s, live_v, dx, dy):
    """`live_*` moved by (dx, dy), keyed again."""
    segs = [_S(s.start_x + dx, s.start_y + dy, s.end_x + dx, s.end_y + dy, s.width, s.layer, s.net_id)
            for s in live_s.values()]
    vias = [_V(v.x + dx, v.y + dy, v.size, v.drill, v.layers, v.net_id) for v in live_v.values()]
    return {_skey(s): s for s in segs}, {_vkey(v): v for v in vias}


def poured(a, b):
    """The pours of a net board `b` has more of on a layer than board `a`."""
    n = [collections.Counter((z.net_id, z.layer) for z in getattr(p, 'zones', None) or ()) for p in (a, b)]
    return [z for z in getattr(b, 'zones', None) or () if n[1][z.net_id, z.layer] > n[0][z.net_id, z.layer]
            and z.net_id in b.nets and b.nets[z.net_id].name]


def step_opening(step, a, b, shift):
    """The caption of what a step did to the board besides its tracks and
    vias -- the board moved, parts moved, nets poured -- or None."""
    said = []
    if shift:
        said.append(f"the whole board moved by ({shift[0]:g}, {shift[1]:g}) mm")
    else:
        mv = moved_parts(a, b)
        if mv:
            said.append(f"{len(mv)} part{'' if len(mv) == 1 else 's'} moved: {', '.join(mv[:4])}"
                        + (f" +{len(mv) - 4}" if len(mv) > 4 else ''))
    on = {}
    for z in poured(a, b):
        on.setdefault(b.nets[z.net_id].name, dict.fromkeys(()))[z.layer] = 1
    if on:
        said.append('poured ' + ', '.join(f"{n} on {' and '.join(la)}" for n, la in list(on.items())[:4])
                    + (f" +{len(on) - 4}" if len(on) > 4 else ''))
    return f"{step}: {'; '.join(said)}" if said else None


def _step_key(path):
    b = os.path.basename(path)
    m = re.search(r'step\s*(\d+)([a-z]*)', b, re.I)
    return (int(m.group(1)) if m else 9999, m.group(2) if m else '', b)


def _manifest_reader():
    """redo_stress_test's manifest reading (parse, check test, prune), the
    one every replay runs; it lives with the replay harness."""
    stress = os.path.join(os.path.dirname(_HERE), 'tests', 'stress')
    if stress not in sys.path:
        sys.path.insert(0, stress)
    import redo_stress_test
    return redo_stress_test


def chain_order(manifest, run_dir, final=None):
    """The boards of the final board's LINEAGE, in the order `manifest` (a
    redo_commands.sh) writes them, that are in `run_dir` (matched by name: a
    manifest may name the recording machine's paths). [] when it names none.

    The lineage is the one a replay runs (`redo_stress_test.
    compute_prune_keep`): a try the run went back from, and a branch nothing
    went on from, are not in it (#1638). The final board is `final` when
    given, else the last board the chain writes whose name says `final`,
    else the last board it writes -- a manifest records which boards were
    written, not which one the run KEPT, so a run whose last try was
    rejected names its kept board with `final` (`--final`, or a `final*`
    copy at the end). A board named `final` that the chain's last commands go
    on from (`finished_from`) is not the end: theirs is."""
    R = _manifest_reader()
    cmds = R.parse_manifest(manifest)
    outs = [R.board_io(argv)[1] for _cwd, argv in cmds
            if not R.is_check_cmd(argv)]
    outs = [o for o in outs if o]
    if final is None:
        final = finished_from(cmds, next((o for o in reversed(outs) if 'final' in o.lower()), None))
    keep, info = R.compute_prune_keep(
        cmds, final_board=os.path.basename(final) if final else None)
    if final and info.get('final_board') != os.path.basename(final):
        raise ValueError(f"no command in {manifest} writes {os.path.basename(final)}")
    out = []
    for i in sorted(keep):
        if R.is_check_cmd(cmds[i][1]):
            continue
        board = R.board_io(cmds[i][1])[1]
        if board:
            path = os.path.join(run_dir, board)
            if os.path.isfile(path) and path not in out:
                out.append(path)
    return out


def finished_from(cmds, board):
    """The board a chain's last commands make of `board`: the finishing one
    (autoroute.py --finish) and the shift of the finished board out of the
    frame it was routed in (board_frame.py)."""
    R = _manifest_reader()
    for _cwd, argv in cmds:
        ins, out = R.board_io(argv)
        if board and out and ins[:1] == [board] and (tool_of(argv) == 'board_frame.py' or '--finish' in argv):
            board = out
    return board


def tool_of(argv):
    """The tool a recorded command runs, by its file's name."""
    return next((os.path.basename(a) for a in argv if a.endswith('.py')), os.path.basename(argv[0]) if argv else '')


def autoroute_plan(run_dir):
    """The plan.json of an Autorouter run's work folder, or None (another
    kind of run dir)."""
    try:
        with open(os.path.join(run_dir, 'plan.json'), encoding='utf-8') as f:
            plan = json.load(f)
    except (OSError, ValueError):
        return None
    return plan if isinstance(plan, dict) and isinstance(plan.get('steps'), list) and 'final' in plan else None


def autoroute_folder(run_dir):
    """Where the steps of the board an Autorouter run shipped stand: its work
    folder, or in it that of the run's second chain, where that one's board
    ships (`ships` in the plan.json; autoroute.WithTheBuses)."""
    return os.path.join(run_dir, (autoroute_plan(run_dir) or {}).get('ships') or '')


def autoroute_boards(run_dir, plan, final=None):
    """The boards of an Autorouter run that led to the one it shipped, in
    order: from `final` (else the plan's own) back through the board each step
    read. A step it ran and did not keep -- a narrower size that joined no
    more, a fanout tried another way -- is in the folder and not in this
    line. A board made between two steps (a decision names it, no step's
    command writes it) stands on the board of the step it belongs to. Boards
    are found by name: the folder may have been moved."""
    name = lambda p: os.path.basename(p) if p else None                          # noqa: E731
    made, out_of = {}, {}
    for s in plan['steps']:
        bs = [name(x) for x in s.get('argv') or () if str(x).endswith('.kicad_pcb')]
        if s.get('ok', True) and len(bs) >= 2:
            made[bs[1]] = bs[0]
            out_of[s.get('tag')] = bs[1]
    for d in plan.get('decisions') or ():
        b = name(d.get('board'))
        if b and b not in made and d.get('tag') in out_of and out_of[d['tag']] != b:
            made[b] = out_of[d['tag']]
    at = name(final) if final else name(plan['final'])
    if final and at not in made:
        raise ValueError(f"no step of {os.path.join(run_dir, 'plan.json')} writes {at}")
    line = []
    while at in made and at not in line:
        line.append(at)
        at = made[at]
    return [p for p in (os.path.join(run_dir, b) for b in reversed(line)) if os.path.isfile(p)]


def run_words(folder):
    """{a board's file name: (what its step is for, how it ended)} in the run's
    own words: an Autorouter's folder by its plan.json (the planned step's
    `what`, or why a decision made the board; the step's result, of a shift of
    the board by how much alone), any other by its redo_commands.sh (the tool
    that wrote the board)."""
    name = lambda p: os.path.basename(p) if p else None                          # noqa: E731
    plan, manifest, out = autoroute_plan(folder), os.path.join(folder, 'redo_commands.sh'), {}
    if plan:
        rows = {r['tag']: r for r in (plan.get('plan') or {}).get('steps') or ()}
        for s in plan['steps']:
            bs = [name(x) for x in s.get('argv') or () if str(x).endswith('.kicad_pcb')]
            row = next((rows[k] for k in (s.get('tag'), s.get('parent')) if k in rows and rows[k]['tool'] == s.get('tool')), {})
            if len(bs) >= 2:
                by = re.search(r' shifted by (\(.*?\) mm)', s.get('result') or '')
                out[bs[1]] = row.get('what', ''), f'the whole board moved by {by[1]}' if by else s.get('result') or ''
        for d in plan.get('decisions') or ():
            if d.get('board'):
                out.setdefault(name(d['board']), (d.get('why') or '', ''))
    elif os.path.isfile(manifest):
        R = _manifest_reader()
        out = {R.board_io(argv)[1]: (tool_of(argv), '') for _cwd, argv in R.parse_manifest(manifest) if not R.is_check_cmd(argv)}
    return out


def chain_steps(boards):
    """The steps a chain's `boards` are played in: [(name, board, what it is
    for, how it ended)], a step named by its board's file. A step that is an
    Autorouter run of its own (a chain's finishing command) is played by ITS
    steps, from the folder beside its board, named after it."""
    out, words = [], {}
    for b in boards:
        folder, file = os.path.split(os.path.abspath(b))
        if folder not in words:
            words[folder] = run_words(folder)
        name, work = os.path.splitext(file)[0], autoroute_folder(b + '.autoroute')
        plan = autoroute_plan(work)
        its = chain_steps(autoroute_boards(work, plan)) if plan else []
        out += [(f'{name} {s[0]}', *s[1:]) for s in its] or [(name, b, *words[folder].get(file, ('', '')))]
    return out


def shipped_words(boards):
    """The last frame's words: the last of `boards`, and how the board an
    Autorouter ships graded."""
    last = os.path.abspath(boards[-1])
    grade = next((p.get('grade') for p in map(autoroute_plan, (autoroute_folder(last + '.autoroute'), os.path.dirname(last))) if p), None)
    return f"{os.path.splitext(os.path.basename(last))[0]}: the " + (
        f"board that ships, {_n(grade['open'], 'net')} open, {_n(grade['drc'], 'rule violation')}" if grade else 'final board')


def run_boards(run_dir, manifest=None, final=None):
    """The run dir's boards in chain order: the boards of the final board's
    lineage in the order the chain's manifest (`manifest`, default the dir's
    redo_commands.sh) writes them (`chain_order`; `final` names the kept
    board) -- a name cannot say it: tigard's chain writes step2a_diffpairs
    before step2_route. An Autorouter run's by its plan.json
    (`autoroute_boards`). Without either, step-numbered boards by step,
    then `final*` boards by write time; with no step numbers, write-time
    order."""
    work = autoroute_folder(run_dir)
    plan = autoroute_plan(work) if manifest is None else None
    if plan:
        got = autoroute_boards(work, plan, final)
        if got:
            return got
    manifest = manifest or os.path.join(run_dir, 'redo_commands.sh')
    if os.path.isfile(manifest):
        got = chain_order(manifest, run_dir, final)
        if got:
            return got
    all_pcb = glob.glob(os.path.join(run_dir, '*.kicad_pcb'))
    stepped = [p for p in all_pcb if re.search(r'step\s*\d', os.path.basename(p), re.I)]
    by_time = lambda p: (os.path.getmtime(p), os.path.basename(p))  # noqa: E731
    if not stepped:
        return sorted(all_pcb, key=by_time)
    finals = [p for p in all_pcb if p not in stepped and 'final' in os.path.basename(p).lower()]
    return sorted(stepped, key=_step_key) + sorted(finals, key=by_time)


def chain_input(run_dir):
    """The first board `redo_commands.sh` reads that lives outside the run
    dir (the chain's unrouted input), or an Autorouter run's own copy of its
    input, or None."""
    if autoroute_plan(run_dir) or os.path.abspath(run_dir).endswith('.autoroute'):
        path = os.path.join(autoroute_folder(run_dir), 'input.kicad_pcb')
        return path if os.path.isfile(path) else None
    path = os.path.join(run_dir, 'redo_commands.sh')
    if not os.path.isfile(path):
        return None
    here = os.path.realpath(run_dir)
    for line in open(path, encoding='utf-8', errors='replace'):
        if line.lstrip().startswith('#') or '.kicad_pcb' not in line:
            continue
        try:
            words = shlex.split(line)
        except ValueError:
            continue
        for w in words:
            if w.endswith('.kicad_pcb') and os.path.isabs(w) and os.path.isfile(w) \
                    and os.path.dirname(os.path.realpath(w)) != here:
                return w
    return None


def plan_frames(step, plan, most=PLAN_FRAMES):
    """HOW A STEP'S PLAN OF ITS NETS CAME ABOUT (its trace's 'plan':
    route_trace.plan_watch), before it lays one: [(caption, the ways as they
    stand {route: its legs}, the routes lit, frames)] -- first the supplies,
    which keep room for their width; the rounds, lit the routes on another's
    ground; the last routes placed one at a time, lit the one placed (in
    `most` frames at most); what gave way after that; and what is kept of it,
    the rest left to the step's search."""
    who, ways, out = plan['who'], {}, []
    left = sum(m['what'] in ('placed', 'left') for m in plan['moments'])
    per, hold, held, lit = max(1, math.ceil(left / most)), max(1, min(ROUND_HOLD, most // max(1, left))), 0, set()
    for m in plan['moments']:
        what, changed = m['what'], {k: legs for k, legs in m['ways']}
        ways = {k: legs for k, legs in {**ways, **changed}.items() if legs}
        nets, pads = (sum(w[2] == k for w in who[:m['of']]) for k in (0, 1))
        if what in ('placed', 'left'):
            left, held = left - 1, held + 1
            lit |= {k for k in changed if k in ways and (what == 'left' or who[k][1] == m['name'])}
            if held < per and left:
                continue
            said = (f"one route at a time: {m['name']} " + ("has had its turns, the search's now" if what == 'left' else 'placed'
                    + (f", {_n(m['off'], 'other')} taken up for it" if m['off'] else '')) + f", {m['wait']} to go"
                    if per == 1 else f"one route at a time: {held} placed, {m['wait']} to go")
            out.append((f'{step}: the plan, {said}', ways, lit & set(ways), hold))
            held, lit = 0, set()
            continue
        lit = set(changed) & set(ways)
        if what == 'supplies':
            its = [f"{_n(nets, 'net')}"] * bool(nets) + [f"the vias of {_n(pads, 'supply pad')}"] * bool(pads)
            said = (f"before a net is laid: {' and '.join(its)} together"
                    + (f", {_n(m['found'], 'supply').replace('ys', 'ies')} first" if m['found'] else ''))
        elif what == 'round':
            lit = set(m['on']) & set(ways)
            said = (f"round {m['n']}: {_n(m['found'], 'route')} found{' again' if m['n'] > 1 else ''}, "
                    f"{len(m['on'])} of {m['of']} on another's ground")
        elif what == 'cut':
            said = "its routes cut a pour: " + ', '.join(f'{_n(n, one)} {how}' for n, one, how in (
                (m['pads'], 'pad', 'given a way back to it'), (m['again'], 'via', 'found again')) if n)
        elif what == 'room':
            said = f"{_n(m['moved'], 'route')} moved to leave the supplies their width"
        elif what != 'kept':
            raise ValueError(f'the plan tells of a moment "{what}", which this movie has no picture of yet: give it one here')
        else:
            ways, lit = {k: ways[k] for k in m['kept'] if k in ways}, set()
            said = f"made in {_n(m['rounds'], 'round')}: " + ', '.join(
                [f"{m['planned']} of {_n(m['nets'], 'net')}"] * bool(m['nets']) + [f"{m['part']} more in part"] * bool(m['part'])
                + [f"{m['pads_kept']} of {_n(m['pads'], 'supply pad')}"] * bool(m['pads']))
        out.append((f'{step}: the plan, {said}', ways, lit, WORDS_HOLD if what in ('supplies', 'kept') else ROUND_HOLD))
        lit = set()
    return out


def draw_ways(ways, lit, layers, faint=False):
    """An overlay of planned `ways` {route: its legs}: thin lines in their
    layers' colours, a dot where a way changes layer, the `lit` ones in the
    new copper's white; `faint`: weaker, a plan still to be laid."""
    def draw(d, rr):
        body, new = rr.theme.rgb('board_body'), rr.theme.rgb('event_new')
        shade = lambda c: tuple((2 * a + b) // 3 for a, b in zip(c, body)) if faint else c           # noqa: E731
        r = max(1.5, rr.tf.length(0.15))
        for k in sorted(ways, key=lambda k: k in lit):
            for (x1, y1, a), (x2, y2, b) in ((p, q) for leg in ways[k] for p, q in zip(leg, leg[1:])):
                c = new if k in lit else shade(rr.palette.get(layers[a], new))
                (x, y), to = rr.tf.pt(x1, y1), rr.tf.pt(x2, y2)
                if a == b:
                    d.line([(x, y), to], fill=c, width=max(1, 2 * rr.ss - faint))
                else:
                    d.ellipse([x - r, y - r, x + r, y + r], fill=c)
    return draw


def light_pours(zones):
    """An overlay of the outlines of pours, lit: a step's new ones, which one
    on a layer above may hide."""
    def draw(d, rr):
        for z in zones:
            pts = [rr.tf.pt(x, y) for x, y in z.polygon]
            d.line(pts + pts[:1], fill=rr.theme.rgb('event_new'), width=2 * rr.ss)
    return draw


def _cue(movie, kind, x=0.5):
    """an effect at the present frame, where the movie has a sound track (--sound: awx/film_sound.SoundFilm)"""
    if hasattr(movie, 'cue'):
        movie.cue(kind, x)


def _scene(movie, key, stage):
    """a new scene (its line spoken, the last one's held till done), where the movie has a sound track"""
    if hasattr(movie, 'cue'):
        movie.stage = stage
        movie.caption = key


def shoot(movie, r, live_s, live_v, label, hl_s=(), hl_v=(), role='event_new', rips=(),
          times=1, over=()):
    """One frame: `live_*` copper on `r`'s board, `hl_*` lit in the theme's
    `role` colour, `rips` red and dashed over it, then the overlays `over`,
    `label` top left."""
    over = list(over)
    if rips:
        over.insert(0, lambda d, rr: rr._draw_segments(d, rips, color=rr.theme.rgb('event_ripped'), mark='dashed'))
    movie.add(r.frame(segments=list(live_s.values()), vias=list(live_v.values()),
                      highlight_segments=list(hl_s), highlight_vias=list(hl_v),
                      highlight_color=r.theme.rgb(role), label=label, overlays=over), times)


def traces_of(steps):
    """{board: its step's route trace} of `chain_steps`, where a step left one."""
    paths = {b: os.path.splitext(b)[0] + '_routetrace.json' for _name, b, *_w in steps}
    return {b: json.load(open(p)) for b, p in paths.items() if os.path.isfile(p)}


def play_chain(movie, boards, first=None, *, size=SIZE, theme='dark', max_frames=MAX_FRAMES,
               prefix='', first_label='input', zone_tint=ZONE_TINT):
    """Play the steps of `boards` (chain order: `chain_steps`) into `movie`
    from `first`, the board the chain started from (None: its first board's
    pads and no copper): what each is for, what it did, how it ended. Each
    caption starts with `prefix`. Returns the last step's (renderer, tracks,
    vias) so a caller can go on from the board it ends on."""
    from kicad_parser import parse_kicad_pcb
    from route_render import BoardRenderer
    steps = chain_steps(boards)
    traces = traces_of(steps)
    n_events = sum(len(t.get('events', ())) for t in traces.values())
    per = max(1, math.ceil(n_events / max_frames)) if max_frames else 1

    def draw(*a, **kw):
        shoot(movie, *a, **kw)

    pcb0 = parse_kicad_pcb(first or boards[0])
    live_s, live_v = _board_copper(pcb0) if first else ({}, {})
    r = BoardRenderer(pcb0, size=size, supersample=1, theme=theme, show_zones=bool(first),
                      zone_tint=zone_tint)
    _scene(movie, 'input', 'input')
    draw(r, live_s, live_v, prefix + first_label)
    before = pcb0 if first else None
    for name, board, what, result in steps:
        step = prefix + name
        _scene(movie, name, 'step')
        if what:                                        # (said over the board the step is given)
            draw(r, live_s, live_v, f'{step}: {what}', times=WORDS_HOLD)
        pcb = parse_kicad_pcb(board)
        r = BoardRenderer(pcb, size=size, supersample=1, theme=theme, zone_tint=zone_tint)
        layers, trace = list(pcb.board_info.copper_layers), traces.get(board, {})
        events, tlayers = trace.get('events', []), trace.get('layers') or layers
        said, shift, plan = None, None, {}
        if before is not None:
            shift = board_shift(before, pcb)
            if shift:
                live_s, live_v = shifted(live_s, live_v, *shift)
            said = step_opening(step, before, pcb, shift)
            if said:
                draw(r, live_s, live_v, said, times=WORDS_HOLD, over=[light_pours(poured(before, pcb))])
        before = pcb
        for label, plan, lit, times in plan_frames(step, trace['plan']) if trace.get('plan') else ():
            _cue(movie, 'blip' if ' at a time' in label else 'ping', 0.5)
            draw(r, live_s, live_v, label, times=times, over=[draw_ways(plan, lit, tlayers)])
        for i in range(0, len(events), per):
            batch = events[i:i + per]
            label = event_label(step, i, len(batch), len(events), batch[-1])
            if plan:                                    # (what is laid is no plan any more)
                nets = {e.get('net') for e in batch}
                plan = {k: legs for k, legs in plan.items() if trace['plan']['who'][k][0] not in nets}
            over = [draw_ways(plan, (), tlayers, faint=True)] if plan else []
            added, ripped = {}, {}
            for e in batch:
                ds, dv = _trace_rows(e, 'del', tlayers)
                if len(batch) == 1 and (ds or dv):      # the rip shows, then goes
                    draw(r, live_s, live_v, label, rips=ds, hl_v=dv, role='event_ripped',
                         times=RIP_HOLD, over=over)
                for s in ds:
                    live_s.pop(_skey(s), None)
                    ripped[_skey(s)] = s
                for v in dv:
                    live_v.pop(_vkey(v), None)
                a_s, a_v = _trace_rows(e, 'add', tlayers)
                for s in a_s:
                    live_s[_skey(s)] = added[_skey(s)] = s
                for v in a_v:
                    live_v[_vkey(v)] = added[_vkey(v)] = v
            if ripped:
                _cue(movie, 'snap', 0.5)
            elif all(e.get('event') == 'restore' for e in batch):
                _cue(movie, 'blip', 0.5)
            else:
                _cue(movie, 'tick', 0.3 + 0.5 * (i / max(1, len(events))))
            hl_s = [o for k, o in added.items() if isinstance(o, _S) and k in live_s]
            hl_v = [o for k, o in added.items() if isinstance(o, _V) and k in live_v]
            if hl_s or hl_v or len(batch) > 1:
                role = 'event_restored' if all(e.get('event') == 'restore' for e in batch) \
                    else 'event_new'
                rips = [s for k, s in ripped.items() if k not in live_s] if len(batch) > 1 else ()
                draw(r, live_s, live_v, label, hl_s, hl_v, role, rips=rips, over=over)
        # the rest of what the step changed, until the frame is the board it wrote
        want_s, want_v = _board_copper(pcb)
        frames = change_frames(step, pcb, step_changes(live_s, live_v, want_s, want_v), bool(events))
        if shift and len(frames) == 1 and not frames[0][3]:
            frames = []                                 # (a board moved: its rounding, nothing drawn differently)
        for j, (label, went, came, show) in enumerate(frames):
            off = bool(show) and any(o is show[0] for o in went)
            if off:                                     # it shows red, then goes with the next frame
                draw(r, live_s, live_v, label, rips=[o for o in show if isinstance(o, _S)],
                     hl_v=[o for o in show if isinstance(o, _V)], role='event_ripped', times=ROUND_HOLD)
            for o in went:
                (live_s.pop(_skey(o), None) if isinstance(o, _S) else live_v.pop(_vkey(o), None))
            for o in came:
                if isinstance(o, _S):
                    live_s[_skey(o)] = o
                else:
                    live_v[_vkey(o)] = o
            _cue(movie, 'snap' if off else 'pluck', 0.2 + 0.6 * j / len(frames))
            lit = () if off else show
            draw(r, live_s, live_v, label, [o for o in lit if isinstance(o, _S)], [o for o in lit if isinstance(o, _V)],
                 times=1 if off else ROUND_HOLD)
        live_s, live_v = want_s, want_v                 # (the same pieces, in the board's own drawables)
        if not events and not frames and not said:
            draw(r, live_s, live_v, f"{step}: no copper changed")
        if result and result not in (said or ''):
            draw(r, live_s, live_v, f'{step}: {result}', times=WORDS_HOLD)
    return r, live_s, live_v


def aloud(text):
    """The run's words as a voice can say them: `2 pair(s)` two pairs, `31/31` 31 of 31, `359 -> 344` 359 to 344, a
    layer by its place, `1 DRC` one rule violation."""
    many = lambda n, one, more='s': f"{n} {one}{'' if n == '1' else more}"                              # noqa: E731
    text = re.sub(r'(\d+)/(\d+)', r'\1 of \2', text)
    text = re.sub(r'\s*->\s*', ' to ', text)
    text = re.sub(r'(\d+)((?: [A-Za-z-]+){1,3})\((e?s)\)', lambda m: many(m[1], m[2][1:], m[3]), text)
    text = re.sub(r'\((e?s)\)', r'\1', text)
    text = re.sub(r'(\d+) open\b(?!,? net)', lambda m: many(m[1], 'net') + ' open', text)
    text = re.sub(r'(\d+) DRC\b', lambda m: many(m[1], 'rule violation'), text)
    text = re.sub(r'([\d.]+)\)? mm\b', lambda m: many(m[1], 'millimetre') if ')' not in m[0] else f'{m[1]}) millimetres', text)
    text = re.sub(r'\b(F|B|In(\d+))\.Cu\b', lambda m: {'F': 'the front', 'B': 'the back'}.get(m[1], f'inner layer {m[2]}'), text)
    return re.sub(r'Net-\(([^)]*)\)', r'net \1', text).replace('.py', '').replace('_', ' ')


def step_lines(boards):
    """{scene: its spoken line} for a --sound movie: the input, each step by its name, what it is for, what its plan
    and its router's events came to (from its trace, where it left one) and how it ended; and the board that ships"""
    said = lambda name: re.sub(r'step0*(\d+)_', r'step \1, ', name).replace('_', ' ')                    # noqa: E731
    steps = chain_steps(boards)
    traces = traces_of(steps)
    lines = {'input': 'The board before this run.', 'final': aloud(said(shipped_words(boards))) + '.'}
    for name, board, what, result in steps:
        tr = traces.get(board, {})
        plan, ev = plan_frames('', tr['plan']) if tr.get('plan') else [], [e.get('event') for e in tr.get('events', ())]
        done = [f"{ev.count(k)} {w}" for k, w in WORDS.items() if ev.count(k)]
        words = [w for w in (what, plan[-1][0][2:] if plan else '', ', '.join(done), result) if w]
        name_ = said(name)
        lines[name] = aloud(name_[:1].upper() + name_[1:] + (': ' if words else '')
                            + '. '.join(w if k == 0 else w[:1].upper() + w[1:] for k, w in enumerate(words)) + '.')
    return lines


def make_movie(inputs, out=None, size=SIZE, fps=FPS, theme='dark', max_frames=MAX_FRAMES,
               quiet=False, final=None, sound=False, voice=None):
    """Write the movie of a run dir (one entry) or of a board sequence; returns
    its path, or None when there is no board. `final` names a run dir's kept
    board (see `chain_order`). `sound`: the steps narrated and the router's
    events heard (awx/film_sound.py), in `voice` (whole_movie_sound's default:
    Kokoro-82M's am_puck, installed into the cache on first use)."""
    say = (lambda *a: None) if quiet else print
    if len(inputs) == 1 and os.path.isfile(inputs[0]) and autoroute_plan(inputs[0] + '.autoroute'):
        # (the Autorouter's output board: its run, from the work folder beside it)
        out = out or os.path.splitext(inputs[0])[0] + '_routing.mp4'
        inputs = [inputs[0] + '.autoroute']
    if len(inputs) == 1 and os.path.isdir(inputs[0]):
        run_dir = inputs[0]
        boards, first = run_boards(run_dir, final=final), chain_input(run_dir)
        if os.path.abspath(run_dir).endswith('.autoroute') and not autoroute_plan(run_dir):
            boards = [b for b in boards if _step_key(b)[0] != 9999]
            say(f"route_movie: {run_dir} has no plan.json (the run did not finish): its steps are played by number, "
                "the tries it did not keep among them")
        out = out or os.path.join(run_dir, 'routing.mp4')
    else:
        boards, first = [os.path.abspath(b) for b in inputs], None
        out = out or os.path.splitext(boards[-1])[0] + '_routing.mp4'
    if not boards:
        say(f"route_movie: no boards in {inputs[0]}")
        return None
    if sound:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'awx'))
        from film_sound import SoundFilm
        import whole_movie_sound
        if not out.lower().endswith('.mp4'):
            raise ValueError('--sound writes an .mp4 (with ffmpeg)')
        movie = SoundFilm(out, fps, step_lines(boards), voice=voice or whole_movie_sound.DEFAULT_VOICE)
    else:
        movie = MovieWriter(out, fps)
    r, live_s, live_v = play_chain(movie, boards, first, size=size, theme=theme,
                                   max_frames=max_frames)
    _scene(movie, 'final', 'final')
    _cue(movie, 'chord', 1.0)
    shoot(movie, r, live_s, live_v, shipped_words(boards))
    path = movie.close(hold=END_HOLD)
    say(f"route_movie: {path} ({movie.n} frames, {movie.n / fps:.0f} s{', with sound' if sound else ''})")
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('inputs', nargs='+', help='a run dir, or boards in chain order')
    ap.add_argument('-o', '--output', help='the movie (default RUNDIR/routing.mp4, or '
                                           '<last board>_routing.mp4); .gif writes a GIF')
    ap.add_argument('--size', type=int, default=SIZE, help=f'longest frame side, px (default {SIZE})')
    ap.add_argument('--fps', type=float, default=FPS, help=f'frames per second (default {FPS:g})')
    ap.add_argument('--theme', default='dark', help="render theme: dark (default) or light")
    ap.add_argument('--max-frames', type=int, default=MAX_FRAMES,
                    help=f'past this many router events, several share a frame (default '
                         f'{MAX_FRAMES}; 0 = one frame each)')
    ap.add_argument('--final', metavar='BOARD',
                    help='a run dir\'s KEPT board (a name or path): the movie plays its '
                         'lineage and ends on it. Default: the last board the chain '
                         'writes whose name says final, else the last board it writes')
    ap.add_argument('--sound', action='store_true',
                    help='narrate the steps and give the router\'s events a sound (awx/film_sound.py): needs '
                         'ffmpeg, numpy and scipy, and an .mp4 output')
    ap.add_argument('--voice', help='the narration\'s voice (default whole_movie_sound.DEFAULT_VOICE, '
                                    'kokoro:am_puck, installed into the cache on first use; or a macOS say voice)')
    a = ap.parse_args(argv)
    if a.final and not (len(a.inputs) == 1 and os.path.isdir(a.inputs[0])):
        ap.error('--final names a board of a run dir; give the run dir')
    try:
        path = make_movie(a.inputs, out=a.output, size=a.size, fps=a.fps, theme=a.theme,
                          max_frames=a.max_frames, final=a.final, sound=a.sound, voice=a.voice)
    except ValueError as e:
        ap.error(str(e))
    return 0 if path else 1


if __name__ == '__main__':
    sys.exit(main())
