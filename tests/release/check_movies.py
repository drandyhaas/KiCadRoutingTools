#!/usr/bin/env python3
"""RELEASE GATE: the movies show what the programs do today.

  python3 tests/release/check_movies.py --self-test       # the gate's own logic, a second
  python3 tests/release/check_movies.py                   # the real run, about five minutes on one laptop
  python3 tests/release/check_movies.py --only bus 3d     # some of them; --workdir DIR keeps the films there

WHY A GATE. A movie is a second telling of a run, and the programs change under it: a step the chain gains is not in the
film, a caption names what no longer happens, the last frame is not the board that shipped -- and nothing fails, since a
film of the wrong thing plays as well as one of the right thing. So before a release each movie is made of a run of
today's programs, on small boards of this repository, and held against that run's OWN record and boards.

THE FOUR MOVIES, one line each at the end:

  routing    py_router/route_movie.py: six runs -- the Autorouter on kicad_files/watchy (nearly every step a board of four
             layers has), on a generated ball array off the routing grid (the board is shifted, and shifted back), on one
             with a supply the route leaves in tracks (it gets an area), on one with a byte of a DDR memory (its nets are
             drawn out to arrive with their strobe), on one with two buses (--bus-step); and a recorded chain that ends
             with the finishing command, as the plan-pcb-routing skill ends every chain
  placement  py_placer/place_movie.py: kicad_files/esp_prog prepared as the skill prepares a board, two seeds placed,
             judged and the best routed in full
  3d         movie3d/make_movie.py: the same flow, off the same seeds and routes, drawn on the 3D board
  bus        awx/whole_movie.py: two bus steps on generated boards, two buses negotiated, and three, of an array and two
             chips on the same lines: one of them goes on from chip to chip

WHAT IS HELD (read here from the boards' text by a reader of its own, never the films'):

  - every step behind the board that shipped is in the film, in order, by its name, and the film says what it is for;
  - at a step's last frame the copper on screen is the copper of the board it wrote, and the last frame of all that of
    the board that shipped; the parts stand where that board has them;
  - whatever else a step changed on the board the film shows too, or it is a kind named in NOT_PICTURED with the reason;
  - a caption's counts are the run's: nets planned, rounds, pads tapped, steps' results, scores, lanes, vias;
  - the film on disk has as many frames as were drawn;
  - neither the film nor the record it is made from touches the run: the folder of the run is as it was before the film,
    and the board routed with KICAD_ROUTE_TRACE=1 has the copper of the one routed without.

A STEP THE CHAIN GAINS FAILS THIS UNTIL THE MOVIE KNOWS IT: by its words (no planned row, no decision), by what it
changes (a kind the film does not picture), by what its trace tells (a router's event or a moment of the plan without
words of its own), or because no run here made it change a board: every tool of autoroute.TOOLS has to stand behind one
of the boards shipped here, and every stage the bus step tells of has to have its scene (BUS_STAGES).

NOT RUN is no pass: what needs a thing this machine lacks (node, ffmpeg, ortools, KiCad's 3D models) is named, and the
exit is 3. Exit 0: all four films made and held. 1: a fault, named. 3: nothing wrong in what ran, and something did not.
The lines a narrated film speaks are held; its sound is not made here (tests/test_film_sound.py and
tests/test_622_whole_movie_sound.py hold how it is).
"""
import argparse
import collections
import contextlib
import glob
import importlib.util
import inspect
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MOVIES = ('routing', 'placement', '3d', 'bus')

#: what a step may change on a board that no film shows, and why that is right
NOT_PICTURED = {
    'lock': 'a track held, or let go: it stands where it stood',
    'fill': "a pour's fill: KiCad's own, made again whenever the board is opened; the film shows its outline",
    'zone settings': 'how a pour is filled (its clearance, its rank): its outline and layer are shown',
    'how a pin is joined': 'its joint with the pour, solid or by spokes: a part of the fill, which KiCad makes anew',
}

#: the scene of awx/whole_movie.py that shows each stage the bus step tells of (its events.jsonl; docs/bus-routing.md)
BUS_STAGES = {
    'step': 'closing', 'group': 'closing', 'capture': 'lat_lattice', 'ends': 'lat_search', 'route': 'negotiate',
    'bus': 'negotiate', 'round': 'rounds', 'fanout': 'lat_field', 'solve': 'solve', 'loop': 'rounds', 'lay': 'route',
    'coupled': 'couplings', 'merge': 'together', 'grade': 'together', 'router': 'last',
}


# ------------------------------------------------------------------------------------------- the boards, by an own reader
_TOKEN = re.compile(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()"]+')


def tree(text):
    """an s-expression as nested lists of its words"""
    stack = [[]]
    for t in _TOKEN.findall(text):
        if t == '(':
            stack.append([])
        elif t == ')':
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(t)
    return stack[0][0]


def _num(t):
    try:
        return round(float(t), 5)
    except (TypeError, ValueError):
        return t


def _sub(x, name):
    return next((y for y in x if isinstance(y, list) and y and y[0] == name), None)


def _at(x, name):
    y = _sub(x, name)
    return tuple(round(float(v), 3) for v in y[1:3]) if y else None


def _word(x, name):
    y = _sub(x, name)
    return y[1].strip('"') if y and len(y) > 1 else ''


def _canon(x, skip=()):
    """`x` as a value that compares: its numbers as numbers, without what is written anew each time"""
    if not isinstance(x, list):
        return _num(x)
    return tuple(_canon(y, skip) for y in x if not (isinstance(y, list) and y and y[0] in ('uuid', 'tstamp', *skip)))


class Board:
    """a board file as the gate reads it: `copper` its tracks and vias {key}, `pours` {(net, layer): how many}, `parts`
    {reference: (x, y, turn, face)}, `rest` everything else by kind {(kind, what it says): how many}"""

    def __init__(self, path=None, text=None, shift=(0.0, 0.0)):
        if text is None:
            with open(path, encoding='utf-8') as f:
                text = f.read()
        if shift != (0.0, 0.0):
            from board_frame import nm_text, shift_text
            text = shift_text(text, nm_text(shift[0]), nm_text(shift[1]))
        nets = {}
        self.copper, self.pours, self.parts, self.rest = set(), collections.Counter(), {}, collections.Counter()
        for x in tree(text)[1:]:
            if not isinstance(x, list) or not x:
                continue
            kind = x[0]
            if kind == 'net' and len(x) > 2:
                nets[x[1]] = x[2].strip('"')
            if kind == 'segment':
                a, b = _at(x, 'start'), _at(x, 'end')
                self.copper.add(('t', _word(x, 'layer'), round(float(_word(x, 'width')), 3), min(a, b), max(a, b)))
                self.rest['lock', _canon([kind, _sub(x, 'start'), _sub(x, 'end'), 'locked' if 'locked' in str(x) else ''])] += 1
            elif kind == 'via':
                self.copper.add(('v', *_at(x, 'at'), round(float(_word(x, 'size')), 3), round(float(_word(x, 'drill')), 3)))
                self.rest['lock', _canon([kind, _sub(x, 'at'), 'locked' if 'locked' in str(x) else ''])] += 1
            elif kind == 'zone' and not _sub(x, 'keepout'):
                net = _word(x, 'net_name') or nets.get(_word(x, 'net'), _word(x, 'net'))
                on = [y.strip('"') for y in (_sub(x, 'layers') or _sub(x, 'layer') or ['', ''])[1:]]
                for la in on:
                    self.pours[net, la] += 1
                fill = [y for y in x if isinstance(y, list) and y and y[0] in ('filled_polygon', 'fill_segments', 'filled_areas_thickness')]
                self.rest['fill', _canon(fill)] += 1
                self.rest['zone settings', (net, *on, _canon(x, ('polygon', 'filled_polygon', 'fill_segments')))] += 1
                self.rest['zone outline', (net, *on, _canon([y for y in x if isinstance(y, list) and y and y[0] == 'polygon']))] += 1
            elif kind == 'footprint':
                ref = next((y[2].strip('"') for y in x if isinstance(y, list) and len(y) > 2 and y[1] in ('"Reference"', 'reference')), '')
                while ref in self.parts:
                    ref += '~'
                at = [float(v) for v in _sub(x, 'at')[1:] if re.match(r'-?[\d.]+$', v)]
                self.parts[ref] = (round(at[0], 3), round(at[1], 3), round((at[2] if len(at) > 2 else 0.0) % 360, 2), _word(x, 'layer'))
                self.rest['part ' + ref, _canon(x, ('at', 'layer', 'zone_connect'))] += 1
                self.rest['how a pin is joined', (ref, *(_word(y, 'zone_connect') for y in x if isinstance(y, list) and y and y[0] == 'pad'))] += 1
            elif kind not in ('version', 'generator', 'generator_version'):
                self.rest[kind, _canon(x)] += 1

    def moved(self, was):
        """the parts that stand elsewhere than on the board `was`"""
        def off(a, b):
            return a[3] != b[3] or max(abs(a[0] - b[0]), abs(a[1] - b[1])) > 0.0015 or abs((a[2] - b[2] + 180) % 360 - 180) > 0.02
        return [r for r, at in self.parts.items() if r in was.parts and off(at, was.parts[r])]

    def also(self, was):
        """{kind: how many items} of what differs from the board `was` besides tracks, vias, new pours and where the parts
        stand (a part that moved is drawn anew: its own text is not compared)"""
        went, came = was.rest - self.rest, self.rest - was.rest
        n, moved = collections.Counter(), {f'part {r}' for r in self.moved(was)}
        for (kind, _what), k in [*went.items(), *came.items()]:
            # (a track that came or went took its lock with it: only where none did is a lock told)
            if kind not in moved and kind != 'zone outline' and not (kind == 'lock' and self.copper != was.copper):
                n['a part itself' if kind.startswith('part ') else kind] += k
        n['a pour taken off'] = sum((was.pours - self.pours).values())
        # (one net's pour on the same layers with another outline)
        old, new = (collections.Counter(what[:-1] for (kind, what), k in side.items() if kind == 'zone outline' for _ in range(k)) for side in (went, came))
        n["a pour's outline"] = sum((old & new).values())
        return +n


def copper_of(live_s, live_v):
    """a film's copper on screen as Board.copper has a board's"""
    r = lambda v: round(v, 3)                                                                    # noqa: E731
    return {('t', o.layer, r(o.width), *sorted(((r(o.start_x), r(o.start_y)), (r(o.end_x), r(o.end_y))))) for o in live_s.values()} \
        | {('v', r(o.x), r(o.y), r(o.size), r(o.drill)) for o in live_v.values()}


# ----------------------------------------------------------------------------------------------- the run's own record
def lines_of(log, token):
    """the JSON lines `TOKEN: {..}` a run printed"""
    return [json.loads(m) for m in re.findall(rf'^{token}: (\{{.*\}})$', log, re.M)]


def chain_of(log):
    """what an Autorouter run printed of itself -> (the steps behind the board it shipped, in order: [{name, board, input,
    tag, tool, what, result, shift}], its summary)"""
    name = lambda p: os.path.basename(p or '')                                                   # noqa: E731
    plan, summary = lines_of(log, 'AUTOROUTE_PLAN')[-1], lines_of(log, 'AUTOROUTE_SUMMARY')[-1]
    rows, made, last = {r['tag']: r for r in plan['steps']}, {}, None
    for m in re.finditer(r'^AUTOROUTE_(STEP|DECISION): (\{.*\})$', log, re.M):
        d = json.loads(m.group(2))
        if m.group(1) == 'STEP' and d.get('state') == 'done' and d.get('tool') != 'grade':
            row = next((rows[k] for k in (d['tag'], d.get('parent')) if k in rows and rows[k]['tool'] == d['tool']), {})
            by = re.search(r' shifted by (\((\S+), (\S+)\) mm)', d.get('result') or '')
            made[name(d['board'])] = dict(board=d['board'], input=name(d['input']), tag=d['tag'], tool=d['tool'], what=row.get('what', ''),
                                          result=f'the whole board moved by {by[1]}' if by else d.get('result') or '',
                                          shift=(float(by[2]), float(by[3])) if by else None)
            last = name(d['board'])
        elif m.group(1) == 'DECISION' and d.get('board') and name(d['board']) not in made and name(d['board']) != 'input.kicad_pcb':
            made[name(d['board'])] = dict(board=d['board'], input=last, tag=d.get('step') or d['tag'], tool=None, what=d['why'], result='', shift=None)
    at = last if summary.get('frame') else name(summary.get('final_step'))
    line = []
    while at in made and made[at] not in line:
        line.append(dict(made[at], name=os.path.splitext(at)[0]))
        at = made[at]['input']
    return line[::-1], summary


def plan_said(log):
    """what a route step's log says of its plan: {nets, planned, part, rounds, pads, kept, tapped, laid (nets routed by it)},
    {} where it made none"""
    m = re.search(r'^Plan: (\d+) of (\d+) net\(s\) routed by a plan made of them together \((\d+) round\(s\)', log, re.M)
    if not m:
        return {}
    one = lambda rx: next((tuple(map(int, g if isinstance(g, tuple) else (g,))) for g in re.findall(rx, log, re.M)), None)   # noqa: E731
    pads = one(r'^Plan: (\d+) of (\d+) supply pad\(s\) with no via given one')
    return dict(planned=int(m.group(1)), nets=int(m.group(2)), rounds=int(m.group(3)), kept=pads and pads[0], pads=pads and pads[1],
                part=(one(r'; (\d+) laid as far as its route reaches') or (0,))[0], tapped=(one(r'^Plan: (\d+) supply pad\(s\) tapped') or (0,))[0],
                parts=(one(r'^Plan: (\d+) route\(s\) kept as far as they reach laid') or (0,))[0], laid=len(re.findall(r'^  Routed by the plan \(', log, re.M)))


# --------------------------------------------------------------------------------------------------- the film against it
def follow(frames, steps, first, prefix='', did=None):
    """The faults of a film's `frames` [{'label', 'copper', 'lit'}] against the `steps` behind the board that shipped
    (chain_of's), which began on the board file `first`: each in the film, in order, named and explained, ending on its
    board's copper, and all else it changed shown or named in NOT_PICTURED. The tools that changed a board go to `did`"""
    faults, was, at = [], Board(first), 0
    for s in steps:
        head = f"{prefix}{s['name']}: "
        its = [i for i, f in enumerate(frames) if f['label'].startswith(head)]
        said = [frames[i]['label'][len(head):] for i in its]
        fault = lambda what: faults.append(f"step {s['name']}: {what}")                           # noqa: B023,E731
        now = Board(s['board'])
        if not its:
            fault('is not in the movie')
            was = now
            continue
        if its[0] < at:
            fault('is not in its place in the movie')
        at = its[-1]
        if not s['what']:
            fault('the run says nowhere what it is for (no planned row, no decision): the movie can only name it')
        elif s['what'] not in said:
            fault(f"the movie does not say what it is for: {s['what']!r}")
        if s['result'] and not any(s['result'] in t for t in said):
            fault(f"the movie does not say how it ended: {s['result']!r}")
        on = frames[its[-1]]['copper']
        if on != now.copper:
            fault(f"the copper on screen at its end is not its board's: {len(on - now.copper)} piece(s) the board has not, {len(now.copper - on)} not shown")
        if s.get('shift'):                                         # (.get: a step of a chain by hand has none)
            # (the whole board moved: held against the board before it, moved by what the run says)
            was = Board(first_of(s), shift=s['shift'])
            if did is not None:
                did.add(s['tool'])
        if now.copper != was.copper and not any(frames[i]['lit'] for i in its):
            fault('changed copper, and no frame of the movie shows which')
        moved = now.moved(was)
        if moved and not any(re.search(rf'\b{len(moved)} parts? moved\b', t) for t in said):
            fault(f"moved {len(moved)} part(s) ({', '.join(moved[:4])}), and the movie does not say so")
        for (net, la), n in sorted((now.pours - was.pours).items()):
            if not any(re.search(rf'poured .*{re.escape(net)} on [^,;]*{re.escape(la)}', t) for t in said) \
                    and not any(re.search(r'poured .*\+\d+$', t) for t in said):
                fault(f'poured {net} on {la}, and the movie does not say so')
        also = now.also(was)
        if did is not None and (now.copper != was.copper or moved or now.pours != was.pours or also):
            did.add(s['tool'])
        for kind, n in also.items():
            if kind not in NOT_PICTURED:
                fault(f'changed {n} item(s) of the kind "{kind}", which the movie does not show: teach it, or name the kind in NOT_PICTURED with the reason')
        was = now
    return faults


def told(frames, step, words, prefix=''):
    """The faults of what the film says of the router's events in a `step`, against the trace the step left: a kind of event
    the movie has no `words` for (route_movie.WORDS), or not each event told"""
    p = os.path.splitext(step['board'])[0] + '_routetrace.json'
    if not os.path.isfile(p):
        return []
    with open(p, encoding='utf-8') as f:
        kinds = collections.Counter(e['event'] for e in json.load(f)['events'])
    head, seen = f"{prefix}{step['name']}: ", set()
    for f in frames:
        m = re.match(r'(\d+)(?:-(\d+))?/(\d+) ', f['label'][len(head):]) if f['label'].startswith(head) else None
        if m and int(m.group(3)) == sum(kinds.values()):
            seen |= set(range(int(m.group(1)), int(m.group(2) or m.group(1)) + 1))
    faults = [f"step {step['name']}: its router tells of an event \"{k}\" the movie has no words for" for k in sorted(set(kinds) - set(words))]
    if len(seen) != sum(kinds.values()):
        faults.append(f"step {step['name']}: its router laid, ripped or put back {sum(kinds.values())} time(s), the movie shows {len(seen)}")
    return faults


def first_of(step):
    """the board file a step was given, beside the one it wrote"""
    return os.path.join(os.path.dirname(step['board']), step['input'])


def planned(frames, name, log, prefix=''):
    """The faults of what the film says of a route step's plan and of the nets laid by it, against the step's own `log`"""
    said, head = plan_said(log), f'{prefix}{name}: '
    its = [f['label'][len(head):] for f in frames if f['label'].startswith(head)]
    of_plan = [t for t in its if t.startswith('the plan, ')]
    if not said:
        return [f'step {name}: the movie tells of a plan, its log of none'] if of_plan else []
    faults = []

    def want(what, got):
        if not got:
            faults.append(f'step {name}: {what}')
    made = next((t for t in of_plan if ' made in ' in t), '')
    want(f"made its plan of {said['nets']} net(s) in {said['rounds']} round(s), and the movie does not show it so ({made or 'nothing said'})",
         f"made in {said['rounds']} round" in made and (not said['nets'] or f"{said['planned']} of {said['nets']} net" in made)
         and (not said['part'] or f"{said['part']} more in part" in made) and (not said['pads'] or f"{said['kept']} of {said['pads']} supply pad" in made))
    rounds = len({t for t in of_plan if t.startswith('the plan, round ')})
    want(f"planned in {said['rounds']} round(s), the movie shows {rounds}", rounds == said['rounds'])
    laid = [t for t in its if re.match(r'\d+/\d+ laid as planned: ', t)]
    pads = sum(int(m.group(1)) for t in laid for m in [re.search(r': the vias of (\d+) supply pad', t)] if m)
    nets = sum(' supply pad' not in t for t in laid)
    want(f"tapped {said['tapped']} supply pad(s) by its plan, the movie says {pads}", pads == said['tapped'])
    want(f"laid {said['laid'] + said['parts']} net(s) as planned, the movie shows {nets}", nets == said['laid'] + said['parts'])
    return faults


def frames_in(path):
    """how many frames a film on disk has, None where there is no ffprobe to ask"""
    if not shutil.which('ffprobe'):
        return None
    r = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_packets', '-show_entries', 'stream=nb_read_packets', '-of', 'csv=p=0', path],
                       capture_output=True, text=True)
    return int(re.sub(r'\D', '', r.stdout) or 0)


def files(folder):
    """{path: (its size, when it was written)} of a run's folder, without what a film keeps for itself there (movie/)"""
    return {p: (os.stat(p).st_size, os.stat(p).st_mtime_ns) for d, _dirs, fs in os.walk(folder)
            if 'movie' not in d.split(os.sep) for p in (os.path.join(d, f) for f in fs)}


def touched(folder, before):
    """[the fault], where a film made of the run in `folder` changed what stood there `before` (files())"""
    now = files(folder)
    odd = sorted(os.path.relpath(p, folder) for p in set(now) | set(before) if now.get(p) != before.get(p))
    return [f"the film changed the run it shows: {', '.join(odd[:3])}" + (f' +{len(odd) - 3}' if len(odd) > 3 else '')] if odd else []


def called(f, a, k):
    """the arguments a call of `f` gives it, by name, those it leaves out as they stand by themselves"""
    x = inspect.signature(f).bind(*a, **k)
    x.apply_defaults()
    return x.arguments


class Watch:
    """The 2D films watched as they are drawn: `frames`, those of the route's player [{'label', 'copper', 'lit'}]; `said`,
    every caption put on a picture, whoever draws it; `drawn`, how many frames the film last closed was given"""

    def __init__(self):
        import route_movie
        from route_render import BoardRenderer
        self.frames, self.said, self.drawn = [], [], 0
        shoot, stamp, close = route_movie.shoot, BoardRenderer._label, route_movie.MovieWriter.close

        def noted(*a, **k):
            x = called(shoot, a, k)
            self.frames.append({'label': x['label'], 'copper': copper_of(x['live_s'], x['live_v']), 'lit': bool(x['hl_s'] or x['hl_v'] or x['rips'])})
            return shoot(*a, **k)

        def stamped(r, img, text):
            self.said.append(text)
            return stamp(r, img, text)

        def closed(movie, *a, **k):
            path, self.drawn = close(movie, *a, **k), movie.n
            return path
        route_movie.shoot, BoardRenderer._label, route_movie.MovieWriter.close = noted, stamped, closed

    def take(self):
        got, self.frames[:] = list(self.frames), []
        return got

    def on_disk(self, path):
        """[the fault], where the film at PATH has not the frames it was given"""
        n = frames_in(path) if path.endswith('.mp4') else None
        return [f'{self.drawn} frames drawn, {n} in {path}'] if n not in (None, self.drawn) else []


# ------------------------------------------------------------------------------------------------------------ the runs
def run(argv, log, env=None):
    """a program of this checkout, run to its end: what it printed. A run that fails is no fault of a film: it ends the
    gate with the reason"""
    r = subprocess.run([sys.executable, '-X', 'utf8', *argv], cwd=REPO, env=dict(os.environ, **(env or {})), capture_output=True, text=True, errors='replace')
    with open(log, 'w', encoding='utf-8') as f:
        f.write(r.stdout + r.stderr)
    if r.returncode:
        raise SystemExit(f"BROKEN GATE: {os.path.basename(argv[0])} exited {r.returncode} ({log}): "
                         + ' | '.join((r.stdout + r.stderr).strip().splitlines()[-3:])[:400])
    return r.stdout


def a_supply():
    """a supply of 17 pads in three groups over another one's sheet (tests/test_supply_blocks.py's board), no track of it laid"""
    import test_supply_blocks
    with tempfile.TemporaryDirectory() as td:
        p = os.path.join(td, 'b.kicad_pcb')
        test_supply_blocks.board(p, own=(), vias=())
        with open(p, encoding='utf-8') as f:
            return f.read().replace('"R"', '"+1V8"').replace('"V"', '"+3V3"')


def off_the_grid():
    """a ball array a few hundredths of a millimetre off the routing grid (tests/test_autoroute_field_frame.py's board)"""
    import test_autoroute_field_frame
    return test_autoroute_field_frame.plain_text()


def two_buses():
    """a ball array with two connectors off one face, 9 nets and 5: two buses (tests/test_622_bus_a_part.py's board, its
    maker alone: that test runs as it is read)"""
    with open(os.path.join(REPO, 'tests', 'test_622_bus_a_part.py'), encoding='utf-8') as f:
        text = f.read()
    space = {}
    for a, b in (('N, PITCH, ROWS, RP', 'def check('), ('def board(', 'def plan(')):
        exec(text[text.index(a):text.index(b)], space)
    return space['board']((9, 5))


def arrays(names, *parts, caps=()):
    """a board of 50 x 46 mm with four layers and ball arrays on it, its nets `names`, the last two its supplies: `parts` [(reference, x, y, n: a grid of n x n balls, its nets {(column, row): name})],
    the supplies in the core of each; `caps` [(reference, x, y)]: capacitors between the supplies, on the back"""
    def part(ref, x, y, n, its):
        its = {**{(c, r): names[-1 - (c + r) % 2] for c in (n // 2 - 1, n // 2) for r in (n // 2 - 1, n // 2)}, **its}
        net = lambda q: f'(net {names.index(its[q]) + 1} "{its[q]}")' if q in its else ''                                 # noqa: E731
        return (f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}-0") (at {x} {y}) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (uuid "{ref}-1"))'
                + ''.join(f'\n  (pad "{chr(65 + r)}{c + 1}" smd circle (at {(c - (n - 1) / 2) * 0.8:.3f} {(r - (n - 1) / 2) * 0.8:.3f}) (size 0.4 0.4) (layers "F.Cu") {net((c, r))})'
                          for r in range(n) for c in range(n)) + ')')

    def cap(ref, x, y):
        return (f'  (footprint "t:C_1206" (layer "B.Cu") (uuid "{ref}-0") (at {x} {y}) (property "Reference" "{ref}" (at 0 0 0) (layer "B.SilkS") (uuid "{ref}-1"))'
                + ''.join(f'\n  (pad "{k + 1}" smd rect (at {2.4 * k - 1.2:.1f} 0) (size 1.2 1.4) (layers "B.Cu") (net {len(names) - k} "{names[-1 - k]}"))' for k in (0, 1)) + ')')
    return '\n'.join(['(kicad_pcb (version 20240108) (generator "t")', '  (general (thickness 1.6))',
                      '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))',
                      '  (net 0 "")', *(f'  (net {i + 1} "{nm}")' for i, nm in enumerate(names)), *(part(*p) for p in parts), *(cap(*c) for c in caps),
                      '  (gr_rect (start 0 0) (end 50 46) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts") (uuid "e-0"))', ')'])


def shared_lines():
    """a ball array with two smaller ones side by side, 9 nets on all three, a line each, and 4 more to either: three buses, one from chip to chip"""
    names = [f'A{i}' for i in range(9)] + [f'D{k}{i}' for k in (1, 2) for i in range(4)] + ['GND', 'VCC']
    two_rows = lambda c0, r0, to: {(c0 + i % 5, r0 + to * (i // 5)): f'A{i}' for i in range(9)}                          # noqa: E731
    side = lambda k, c0, r0, to: {(c0 + to * (i % 2), r0 + i // 2): f'D{k}{i}' for i in range(4)}                        # noqa: E731
    return arrays(names, ('U1', 25, 14, 10, {**two_rows(3, 9, -1), **side(1, 0, 8, 1), **side(2, 9, 8, -1)}),
                  ('U2', 18, 32, 8, {**two_rows(2, 0, 1), **side(1, 0, 3, 1)}), ('U3', 32, 32, 8, {**two_rows(2, 0, 1), **side(2, 7, 3, -1)}))


def a_memory():
    """a ball array, a capacitor under it where its supplies' vias come down, and a memory's array beside it: a byte with its strobe and the memory's bank address, by their names a DDR's, and the ball array's rows farther apart than the memory's: some of
    the bits run twice as far as others"""
    names = [f'DDR_DQ{i}' for i in range(8)] + ['DDR_DQS0', 'DDR_BA0', 'GND', 'VCC']
    far = {(9, r): names[k] for k, r in enumerate((0, 1, 2, 3, 6, 7, 8, 9, 5, 4))}
    return arrays(names, ('U1', 12, 23, 10, far), ('U2', 38, 23, 8, {(c, r): names[k] for k, (c, r) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1), (0, 6), (1, 6), (0, 7), (1, 7), (0, 4), (0, 3)))}), caps=[('C1', 13.6, 22.6)])


def routing(work, say):
    import autoroute
    import route_movie
    watch, faults, missing, tools, n = Watch(), [], [], set(), [0, 0, 0]
    traced = {'KICAD_ROUTE_TRACE': '1'}
    auto = os.path.join('py_router', 'autoroute.py')

    def film(name, steps, out, first, last_words, run_, logs):
        """the movie of one run `run_` (its folder, or an Autorouter run's output board) made, and held against it"""
        d, before = os.path.join(work, name), files(os.path.join(work, name))
        path = route_movie.make_movie([run_], out=os.path.join(work, f'routing_{name}.mp4'), size=700, quiet=True)
        frames = watch.take()
        got = follow(frames, steps, first, did=tools) + touched(d, before)
        for s in steps:
            got += told(frames, s, route_movie.WORDS) + (planned(frames, s['name'], logs[s['name']]) if s['name'] in logs else [])
        end = frames[-1]
        if end['copper'] != Board(out).copper:
            got.append('the last frame is not the copper of the board that shipped')
        if last_words not in end['label']:
            got.append(f"the last frame says {end['label']!r}, the run {last_words!r}")
        spoken = route_movie.step_lines(route_movie.run_boards(run_ + '.autoroute' if os.path.isfile(run_) else run_))
        got += [f"step {s['name']}: its spoken line leaves out {w!r}" for s in steps for w in (s['what'], s['result'])
                if w and route_movie.aloud(w).lower() not in spoken.get(s['name'], '').lower()]
        faults.extend(f'{name}: {f}' for f in got + watch.on_disk(path))
        n[:] = n[0] + len(steps), n[1] + watch.drawn, n[2] + 1
        say(f'  {name}: {len(steps)} step(s), {watch.drawn} frames, {path}')

    def grade(summary):
        one = lambda k, what: f"{k} {what}{'' if k == 1 else 's'}"                                # noqa: E731
        return f"the board that ships, {one(summary['open'], 'net')} open, {one(summary['drc'], 'rule violation')}"

    def logs_of(steps):
        out = {}
        for s in steps:
            log = os.path.splitext(s['board'])[0] + '.log'
            if s['tool'] == 'route' and os.path.isfile(log):
                out[s['name']] = open(log, encoding='utf-8', errors='replace').read()
        return out

    def chain(name, text_or_board, *more):
        d = os.path.join(work, name)
        os.makedirs(d, exist_ok=True)
        board, out = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
        if os.path.isfile(text_or_board):
            for ext in ('pcb', 'pro', 'dru'):
                src = f'{text_or_board[:-len("pcb")]}{ext}'
                if os.path.isfile(src):
                    shutil.copy(src, f'{board[:-len("pcb")]}{ext}')
        else:
            with open(board, 'w', encoding='utf-8') as f:
                f.write(text_or_board)
        steps, summary = chain_of(run([auto, board, out, *more], os.path.join(d, 'autoroute.log'), traced))
        film(name, steps, out, os.path.join(out + '.autoroute', 'input.kicad_pcb'), grade(summary), out, logs_of(steps))
        if name == 'every_step':
            bare = os.path.join(d, 'untraced.kicad_pcb')
            run([auto, board, bare, *more], os.path.join(d, 'untraced.log'), {'KICAD_ROUTE_TRACE': '0'})
            if Board(bare).copper != Board(out).copper:
                faults.append(f'{name}: the run recorded for the movie (KICAD_ROUTE_TRACE=1) laid other copper than the one that is not')
    chain('every_step', os.path.join(REPO, 'kicad_files', 'watchy.kicad_pcb'), '--no-bus-step')
    chain('supply', a_supply(), '--no-bus-step')
    chain('shifted', off_the_grid(), '--no-bus-step')
    chain('memory', a_memory(), '--no-bus-step')
    if lacking('ortools'):
        missing.append('a run with the bus step (needs ortools)')
        tools.add('bus')
    else:
        chain('buses', two_buses(), '--bus-step')

    # an agent's chain, recorded as the harness records one, its finishing command last
    d = os.path.join(work, 'recorded')
    os.makedirs(d, exist_ok=True)
    given, b = os.path.join(REPO, 'kicad_files', 'esp_prog.kicad_pcb'), lambda n_: os.path.join(d, n_ + '.kicad_pcb')    # noqa: E731
    env = dict(traced, REDO_MANIFEST=os.path.join(d, 'redo_commands.sh'))
    run(['py_router/route_planes.py', given, b('step1_planes'), '--nets', 'GND', '--plane-layers', 'B.Cu'], os.path.join(d, '1.log'), env)
    run(['py_router/route.py', b('step1_planes'), b('step2_try'), '--nets', '*', '--clearance-ceiling', '0.2'], os.path.join(d, '2.log'), env)
    route = run(['py_router/route.py', b('step1_planes'), b('board_final'), '--nets', '*', '--clearance-ceiling', '0.15'], os.path.join(d, '3.log'), env)
    said = run([auto, b('board_final'), b('board_finished'), '--finish', '--given', given], os.path.join(d, '4.log'), env)
    inner, summary = chain_of(said)
    steps = [dict(name=n_, board=b(n_), input=None, tool=t_, what=t_, result='') for n_, t_ in (('step1_planes', 'route_planes.py'), ('board_final', 'route.py'))] \
        + [dict(s, name=f"board_finished {s['name']}") for s in inner]
    film('recorded', steps, b('board_finished'), given, grade(summary).split(', ', 1)[1], d, {'board_final': route})

    return faults + unseen(autoroute.TOOLS, tools), missing + lacking('ffmpeg', 'ffprobe', of='the .mp4s of it'), f'{n[0]} steps of {n[2]} runs, {n[1]} frames'


def unseen(tools, did):
    """[the fault], where the chain can run a tool that changed no board on its way to one that shipped here"""
    left = ', '.join(sorted(set(tools) - set(did)))
    return [f'the chain can run {left}, which changed no board filmed here: add a run in which it does'] if left else []


def lacking(*needs, of=''):
    """what of `needs` this machine has not: programs, or modules of its Python ([one line that names them], for `of`)"""
    gone = [w for w in needs if not (shutil.which(w) or importlib.util.find_spec(w))]
    return [f"{of} (needs {', '.join(gone)})"] if gone and of else gone


GROUPS = {'schema': 1, 'groups': [
    {'name': 'usb bridge', 'role': 'core', 'refs': ['U1', 'C3', 'R3', 'R4'], 'anchor': 'U1', 'why': 'the bridge chip, its decap, its series resistors'},
    {'name': 'clock', 'role': 'clock', 'refs': ['Y1', 'C2', 'C4'], 'anchor': 'Y1', 'near': ['usb bridge'], 'why': 'the crystal and its load caps'},
    {'name': 'regulator', 'role': 'power', 'refs': ['U2', 'C1'], 'anchor': 'U2', 'why': 'the regulator and its input cap'},
    {'name': 'reset', 'role': 'interface', 'refs': ['Q1', 'Q2', 'R1', 'R2'], 'anchor': 'Q1', 'why': 'the reset transistors'},
    {'name': 'connectors', 'role': 'interface', 'refs': ['USB1', 'CON1', 'CON2'], 'anchor': 'USB1', 'why': 'fixed'}]}
CHAIN = '''python3 -X utf8 py_router/route_planes.py {in} {out} --nets GND --plane-layers B.Cu
python3 -X utf8 py_placer/place_fanout_clearance.py {in} {out} --clearance 0.15 --intent {run}/intent.json
python3 -X utf8 py_router/route.py {in} {out} --nets '*' --track-width 0.2 --clearance-ceiling 0.15 --json-out {dir}/route.json
python3 -X utf8 py_router/autoroute.py {in} {out} --finish --given {run}/fixed.kicad_pcb
'''


def prepared(work):
    """the board to place, as the skill prepares one: its fixed parts locked, the rest piled, its intent, groups and
    judging chain ({run}: that folder) -> place_simple's arguments and the flow's"""
    d = os.path.join(work, 'place')
    f = lambda n: os.path.join(d, n)                                                              # noqa: E731
    argv = [f('fixed.kicad_pcb'), f('placed.kicad_pcb'), '--groups', f('groups.json'), '--intent', f('intent.json'), '--route-chain', f('chain.txt'),
            '--scattered', '1', '--clustered', '1', '--judge', '2', '--jobs', '2', '--frames', '45']
    if os.path.isfile(f('chain.txt')):
        return d, argv
    os.makedirs(d, exist_ok=True)
    run(['py_router/copy_board.py', 'kicad_files/esp_prog.kicad_pcb', f('board.kicad_pcb')], f('0.log'))
    run(['py_placer/place_pose.py', f('board.kicad_pcb'), f('locked.kicad_pcb'), 'lock', 'USB1', 'CON1', 'CON2', 'Ref*', 'Ref*~2'], f('1.log'))
    run(['.claude/skills/plan-pcb-placement/scripts/make_unplaced.py', f('locked.kicad_pcb'), f('fixed.kicad_pcb'), '--keep-locked'], f('2.log'))
    run(['py_tools/check_floorplan.py', f('fixed.kicad_pcb'), '--emit-intent', f('intent.json')], f('3.log'))
    with open(f('groups.json'), 'w', encoding='utf-8') as fh:
        json.dump(GROUPS, fh)
    with open(f('chain.txt'), 'w', encoding='utf-8') as fh:
        fh.write(CHAIN)
    return d, argv


def route_steps(folder):
    """the steps of a seed's route in `folder` (judge_seeds'), as follow() wants them: each command's board, its finishing
    command by its own steps"""
    out, log = [], open(os.path.join(folder, 'chain.log'), encoding='utf-8', errors='replace').read()
    ended = re.findall(r'^# exit (-?\d+)', log, re.M)
    if set(ended) != {'0'}:
        raise SystemExit(f"BROKEN GATE: the commands of a judging route ended with {', '.join(ended) or 'nothing'} ({os.path.join(folder, 'chain.log')})")
    for p in sorted(glob.glob(os.path.join(folder, '[0-9]*.kicad_pcb'))):
        name = os.path.splitext(os.path.basename(p))[0]
        if os.path.isdir(p + '.autoroute'):
            out += [dict(s, name=f"{name} {s['name']}") for s in chain_of(log)[0]]
        else:
            out.append(dict(name=name, board=p, input=None, tool=name.split('_', 1)[1] + '.py', what=name.split('_', 1)[1] + '.py', result=''))
    return out, {s['name']: log for s in out if s['tool'] == 'route.py'}


def flow_faults(frames, said, work, films, at_end, out):
    """The faults of a placement flow's film: the `frames` of its routes, all it `said`, the flow's own files in `work`, the
    seed it `films`, the board that seed was filmed into, the board the flow wrote"""
    faults = []

    def want(ok, what):
        if not ok:
            faults.append(what)
    score = lambda s, k: json.load(open(os.path.join(work, f's{s}_{k}.score.json')))              # noqa: E731
    judged = sorted(int(re.match(r's(\d+)_', os.path.basename(p)).group(1)) for p in glob.glob(os.path.join(work, 's*_fast.score.json')))
    best = min(judged, key=lambda s: score(s, 'fast')['judge_key'])
    has = lambda t: any(t in x for x in said)                                                     # noqa: E731

    def words(sc):
        q = sc['quality']
        return f"blocking {sc['blocking']} | {q['vias']} vias | {q['copper_mm']:.0f} mm"
    report = json.load(open(os.path.join(work, f's{films}.json')))
    seed, kept = Board(os.path.join(work, f's{films}.kicad_pcb')), Board(os.path.join(work, f's{best}.kicad_pcb'))
    want(not seed.moved(at_end), f'the last frame of the placement has {len(seed.moved(at_end))} part(s) elsewhere than seed {films} as it was placed')
    want(has(f"placed: cost {report['final']['cost']:.0f}"), f"seed {films} was placed at cost {report['final']['cost']:.0f}, the film says otherwise")
    want(has(f"seed {report['seed']})") and has('scatter: '), 'the film does not say from which seed the parts were scattered')
    want(has(f'the {len(judged)} legal seeds judged'), f'{len(judged)} seeds were judged, the film says otherwise')
    fast, full = words(score(films, 'fast')), words(score(best, 'full'))
    want(has(f'fast route, seed {films}: {fast}'), f'the fast route of seed {films} scored {fast}, the film says otherwise')
    want(has(f"the best: seed {best} ({words(score(best, 'fast'))})"), f'the judge picked seed {best}, the film says otherwise')
    want(has(f'full route, seed {best}: {full}'), f'the full route of seed {best} scored {full}, the film says otherwise')
    want(not kept.moved(Board(out)), f'the board the flow wrote is not seed {best}')
    for kind, folder in (('fast', f's{films}_route'), ('full', f's{best}_full_route')):
        steps, logs = route_steps(os.path.join(work, folder))
        faults.extend(f'{kind} route: {f}' for f in follow(frames, steps, os.path.join(work, folder, 'in.kicad_pcb'), f'{kind} route | '))
        for s in steps:
            if s['name'] in logs:
                faults.extend(f'{kind} route: {f}' for f in planned(frames, s['name'], logs[s['name']], f'{kind} route | '))
    return faults


def filmed(said):
    """the seed a flow's film says it films"""
    return int(next(m.group(1) for t in said for m in [re.match(r'fast route, seed (\d+):', t)] if m))


def elsewhere(stood, board):
    """[the fault], where a film's last placement frame has parts elsewhere than the board they were filmed into. `stood`:
    {reference: (x, y ..)}"""
    off = [r for r, at in stood.items() if r in board.parts and max(abs(at[0] - board.parts[r][0]), abs(at[1] - board.parts[r][1])) > 0.0015]
    return [f"the last placement frame has {', '.join(off[:4])} elsewhere than the board it was filmed into"] if off or not stood else []


def placement(work, say):
    import place_movie
    d, argv = prepared(work)
    watch, stood, shot = Watch(), {}, place_movie.Film.shot

    def noted(self, *a, **k):
        at = called(shot, (self, *a), k)['poses'] or {}
        stood.update({r: at.get(r) or (p.x, p.y, p.rot) for r, p in self.state.parts.items()})
        return shot(self, *a, **k)
    place_movie.Film.shot = noted
    movie = os.path.join(d, 'placed.mp4')
    rc = place_movie.main([*argv, '--movie', movie, '--size', '700', '--work', os.path.join(d, 'flow')])
    if rc:
        raise SystemExit(f'BROKEN GATE: place_movie.py exited {rc}')
    flow, frames = os.path.join(d, 'flow'), watch.take()
    films = filmed(watch.said)
    at_end = Board(os.path.join(flow, f'film_s{films}.kicad_pcb'))
    faults = flow_faults(frames, watch.said, flow, films, at_end, os.path.join(d, 'placed.kicad_pcb')) + elsewhere(stood, at_end)
    if not os.path.isfile(movie):
        movie = os.path.splitext(movie)[0] + '.gif'
    say(f'  {watch.drawn} frames, {movie}')
    return faults + watch.on_disk(movie), lacking('ffmpeg', 'ffprobe', of='the .mp4 of it'), f'2 seeds placed, judged and routed, {watch.drawn} frames'


def movie3d(work, say):
    lacks = lacking('node', 'ffmpeg', 'ffprobe')
    if not os.path.isdir(os.path.join(REPO, 'movie3d', 'node_modules', 'playwright-core')):
        lacks.append('movie3d/node_modules: npm ci in movie3d')
    if lacks:
        return [], [f"the whole 3D movie (needs {', '.join(lacks)})"], ''
    d, argv = prepared(work)
    flow, movie = os.path.join(d, 'flow'), os.path.join(d, 'placed_3d.mp4')
    log = io.StringIO()
    import make_movie
    with contextlib.redirect_stdout(log):
        rc = make_movie.main([*argv, '--route-work', flow, '--movie', movie, '--route-frames', '0'])
    with open(os.path.join(d, '3d.log'), 'w', encoding='utf-8') as f:
        f.write(log.getvalue())
    if rc:
        raise SystemExit(f"BROKEN GATE: make_movie.py exited {rc} ({os.path.join(d, '3d.log')})")
    made = os.path.join(d, 'placed_movie3d')
    rows, scene = json.load(open(os.path.join(made, 'timeline.json')))['frames'], json.load(open(os.path.join(made, 'scene.json')))
    refs, cu = [p['ref'] for p in scene['parts']], scene['copper']
    r3 = lambda v: round(v, 3)                                                                    # noqa: E731

    def copper(t):
        # (a planned way is a hair-thin track, its dots vias without a hole: no copper)
        on = lambda r: r[6] <= t and not 0 <= r[7] <= t                                           # noqa: E731
        return {('t', cu['layers'][r[5]], r3(r[4]), *sorted(((r3(r[0]), r3(r[1])), (r3(r[2]), r3(r[3]))))) for r in cu['segs'] if on(r) and r[9]} \
            | {('v', *map(r3, r[:4])) for r in cu['vias'] if on(r) and r[3] > 0}
    lit = {r[k] for r in [*cu['segs'], *cu['vias']] for k in (6, 7)}
    frames, seen = [], {}
    for r in rows:
        t = r.get('tick', -1)
        if t not in seen:
            seen[t] = copper(t)
        frames.append({'label': r['label'], 'copper': seen[t], 'lit': t in lit})
    said = [f['label'] for f in frames]
    films, end = filmed(said), [i for i, t in enumerate(said) if t.startswith('placed: cost')][-1]
    at_end = Board(os.path.join(flow, f'film3d_s{films}.kicad_pcb'))
    faults = flow_faults(frames, said, flow, films, at_end, os.path.join(d, 'placed.kicad_pcb')) + elsewhere(dict(zip(refs, rows[end]['p'])), at_end)
    pictures = len(glob.glob(os.path.join(made, 'frames', 'f*.png')))
    if not len(rows) == pictures == (frames_in(movie) or pictures):
        faults.append(f'{len(rows)} frames told, {pictures} drawn, {frames_in(movie)} in {movie}')
    parts = re.search(r'record: (\d+) of (\d+) populated parts drawn from their KiCad model', log.getvalue())
    say(f'  {len(rows)} frames, {movie}')
    missing = [] if parts and int(parts.group(1)) else ["the parts' KiCad models (no kicad-cli with its 3D library): every part a box"]
    return faults, missing, f'{len(rows)} frames' + (f', {parts.group(1)} of {parts.group(2)} parts drawn from their models' if parts else '')


def unshown(events, scenes):
    """The faults of a bus film with the `scenes`, against the `events` of its step: a stage without a scene. (A stage starts,
    ends or is graded; one that only says how far it is speaks to who waits for the run, as the progress bar does.)"""
    faults = []
    for stage in sorted({e['stage'] for e in events if e['kind'] != 'progress'}):
        scene = BUS_STAGES.get(stage)
        if not scene:
            faults.append(f'the bus step tells of a stage "{stage}" the film knows nothing of: teach it, and name its scene in BUS_STAGES')
        elif scene not in scenes:
            faults.append(f'the stage "{stage}" is shown by the scene {scene}, which the film no longer has')
    return faults


def bus(work, say):
    lacks = lacking('ffmpeg', 'ffprobe', 'ortools', of='the whole bus film')
    if lacks:
        return [], lacks, ''
    faults, did = [], []
    for name, text, buses in (('bus', two_buses(), ('J1', 'J2')), ('lines', shared_lines(), ('U2', 'U2-U3', 'U3'))):
        got, what = bus_film(os.path.join(work, name), text, buses, say)
        faults += [f'{name}: {f}' for f in got]
        did.append(what)
    return faults, [], '; '.join(did)


def bus_film(d, text, buses, say):
    """(the faults, what was made) of the film of a bus step on the board `text`, run and filmed in the folder `d`: `buses`, by the names its log gives them"""
    os.makedirs(d, exist_ok=True)
    board, out, movie = (os.path.join(d, n) for n in ('in.kicad_pcb', 'out.kicad_pcb', 'bus.mp4'))
    with open(board, 'w', encoding='utf-8') as f:
        f.write(text)
    run(['awx/route_bus.py', board, out, '--clearance', '0.1', '--track-width', '0.1', '--fanout-track-width', '0.1', '--via-size', '0.45', '--via-drill', '0.2',
         '--keep-work'], os.path.join(d, 'bus.log'))
    before = files(os.path.join(d, 'out.bus'))
    runs = sorted(glob.glob(os.path.join(d, 'out.bus', '*.bus', 'neg', '*', 'bus.bus', 'run')))
    if sorted(r.split(os.sep)[-3] for r in runs) != sorted(buses):
        raise SystemExit(f'BROKEN GATE: the bus step kept the runs of {len(runs)} negotiated bus(es), not of {", ".join(buses)}')
    # (the film is refused where one of its re-runs does not write what the step wrote, byte for byte)
    run(['awx/whole_movie.py', runs[0], movie, '--fps', '4', '--workers', '4'], os.path.join(d, 'film.log'))
    faults = touched(os.path.join(d, 'out.bus'), before)

    def want(ok, what):
        if not ok:
            faults.append(what)
    with open(os.path.join(d, 'out.bus', 'events.jsonl'), encoding='utf-8') as f:
        ev = [json.loads(ln) for ln in f]
    import whole_movie as wm
    with contextlib.redirect_stdout(io.StringIO()):
        rows = wm.group_bus_rows(runs[0])
        S = wm.load_story(argparse.Namespace(rundir=wm.featured_bus(rows)['run'], human=None, force=False, check=False))
        film = wm.Film(S)
        film.title = 'the bus step'
        scenes = wm.build_scenes(film)
    faults += unshown(ev, [s.key for s in scenes])
    words = ' '.join([t for s in scenes for _at, t, *_x in [*s.says, *getattr(s, 'captions', ())] if isinstance(t, str)])
    lays = {e['bus']: e for e in ev if e['stage'] == 'lay' and e['kind'] == 'end'}
    lay = lays[':'.join(S.buses[S.name])]
    want((film.vias_ours, round(film.mm_ours)) == (lay['vias'], lay['copper_mm']), f"the bus followed was laid with {lay['vias']} vias and {lay['copper_mm']} mm, "
         f'the film counts {film.vias_ours} and {film.mm_ours:.0f}')
    want(all(re.search(rf'(?<![\w-]){b}(?![\w-])', words) for b in buses), f'the film does not name each of its buses as the step\'s log does: {", ".join(buses)}')
    odd = [b for b in buses if len(S.N.copper[b][1]) != lays[':'.join(S.buses[b])]['vias']]
    want(not odd, f"the copper shown for {', '.join(odd)} on the merged board has not the vias it was laid with")
    one = {(*q[:2], 'v') if len(q) == 4 else q[:6]: q for b in buses for its in S.N.copper[b] for q in its}
    all_ = wm.copper(wm._parse(os.path.join(S.G.work[:-len('.bus')] + '.kicad_pcb')), set().union(*S.N.nets.values()))
    want(len(one) == sum(map(len, all_)), f"the buses' copper on the merged board is {sum(map(len, all_))} pieces, the film shows {len(one)}")
    log = open(glob.glob(os.path.join(d, 'out.bus', '*.bus', 'group.log'))[0], encoding='utf-8').read()
    drawn = re.search(r'drawn: (\d+) tracks, (\d+) vias', log)
    field = f'{int(drawn.group(1)):,} tracks and {int(drawn.group(2)):,} vias'
    want(field in words, f'the field was drawn with {field}, the film says otherwise')
    starts = re.findall(r'^  START (\d+) \(.*?\): .*?\((\d+), ([\d.]+), (\d+)\)$', log, re.M)
    want(all([round(float(v)) for v in S.G.starts[int(k)][:3]] == [int(a), round(float(b)), int(c)] for k, a, b, c in starts) and starts,
         "a start's worth on screen is not the one its search found")
    shipped, L = Board(out), S.last
    at = {(round(x, 3), round(y, 3)) for _t, x, y, *_s in (c for c in shipped.copper if c[0] == 'v')}
    turn = lambda p: tuple(round(v, 3) for v in S.G.tb(p))                                        # noqa: E731
    want(L is not None and {turn(p) for p in at} == {(round(v[0], 3), round(v[1], 3)) for v in L.vias},
         "the last frame's vias are not those of the board the step hands on")
    ends = {(c[1], c[2], *sorted((turn(c[3]), turn(c[4])))) for c in shipped.copper if c[0] == 't'}
    want(L is not None and ends == {(q[5], round(q[4], 3), *sorted(((round(q[0], 3), round(q[1], 3)), (round(q[2], 3), round(q[3], 3))))) for q in L.segs},
         "the last frame's tracks are not those of the board the step hands on")
    secs, n = sum(s.span for s in scenes), frames_in(movie)
    want(n is None or abs(n - secs * 4) <= 2, f'a film of {secs:.0f} s at 4 frames a second has {n} frames')
    say(f'  {len(scenes)} scenes, {movie}')
    return faults, f'{len(scenes)} scenes of a group of {len(buses)} buses, {n} frames'


RUN = {'routing': routing, 'placement': placement, '3d': movie3d, 'bus': bus}


def paths_of_the_programs():
    for p in ('tests', os.path.join('tests', 'stress'), 'movie3d', 'awx', 'py_tools', 'py_placer', 'py_router'):
        sys.path.insert(0, os.path.join(REPO, p))


def one(name, work):
    """one movie's check, in a process of its own (a film's hooks are for one film a process): its verdict to WORK/NAME.json"""
    paths_of_the_programs()
    os.chdir(REPO)
    faults, missing, did = RUN[name](work, lambda t: print(t, flush=True))
    with open(os.path.join(work, f'{name}.json'), 'w', encoding='utf-8') as f:
        json.dump({'faults': faults, 'missing': missing, 'did': did}, f)


def verdict(results):
    """({movie: its line}, the exit) of {movie: {'faults', 'missing', 'did'} or {'broke': why}}: 1 where any has a fault or
    broke, else 3 where any did not run, whole or in part, else 0"""
    lines, code = {}, 0
    for name, r in results.items():
        if r.get('broke'):
            lines[name], code = f"BROKEN    {r['broke']}", 1
        elif r['faults']:
            lines[name], code = f"FAIL      {len(r['faults'])} fault(s): " + r['faults'][0], 1
        elif r['missing'] and not r['did']:
            lines[name] = 'NOT RUN   ' + '; '.join(r['missing'])
        else:
            lines[name] = f"ok        {r['did']}" + (f" -- NOT RUN: {'; '.join(r['missing'])}" if r['missing'] else '')
        if r.get('missing') and code != 1:
            code = 3
    return lines, code


# ------------------------------------------------------------------------------------------------------- the self-test
def self_test():
    """The gate's own logic, both ways: a true film of a run passes, and each thing that must fail does, by its reason. And
    the boards of the real run can be made"""
    paths_of_the_programs()
    seg = lambda x1, y1, x2, y2, w=0.2: f'(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "F.Cu") (net 1) (uuid "{x1}-{y1}-{x2}"))'   # noqa: E731
    pcb = lambda x, *items: ('(kicad_pcb (version 20240108) (generator "t") (net 0 "") (net 1 "A") '                                                # noqa: E731
                             f'(footprint "R" (layer "F.Cu") (uuid "r") (at {x} 10) (property "Reference" "R1" (at 0 0)) (pad "1" smd rect (at 0 0) (size 1 1)))' + ' '.join(items) + ')')
    pour = '(zone (net 1) (net_name "A") (layer "B.Cu") (uuid "z") (polygon (pts (xy 0 0) (xy 9 0) (xy 9 9))))'
    text = '(gr_text "HELLO" (at 1 1) (layer "F.SilkS"))'
    fails = []

    def expect(ok, what, got=None):
        if not ok:
            fails.append(f'{what}' + (f' -- got {got}' if got is not None else ''))

    def only(reason, faults):
        """`faults` is one, and gives the `reason`"""
        expect(len(faults) == 1 and reason in faults[0], f'must fail by {reason!r} alone', faults)

    def none(what, faults):
        expect(faults == [], what, faults)
    with tempfile.TemporaryDirectory() as td:
        def write(name, t):
            p = os.path.join(td, name + '.kicad_pcb')
            with open(p, 'w', encoding='utf-8') as f:
                f.write(t)
            return p
        first = write('input', pcb(5))
        boards = {'step01_planes': pcb(5, pour), 'step02_decap': pcb(5.5, pour), 'step03_route': pcb(5.5, pour, seg(0, 0, 9, 0), seg(9, 0, 9, 5))}
        paths = {n: write(n, t) for n, t in boards.items()}
        ev = [('planes', 'planes', 'input', 'step01_planes', 'poured A on B.Cu'), ('decap', 'decap', 'step01_planes', 'step02_decap', 'moved 1 cap'),
              ('route', 'route', 'step02_decap', 'step03_route', '0 open'), ('route_p2', 'route', 'step03_route', 'step04_route_p2', '0 open: not kept')]
        plan = {'steps': [dict(tag=t, tool=k, what=f'do {t}') for t, k, *_x in ev]}
        said = lambda final: '\n'.join(['AUTOROUTE_PLAN: ' + json.dumps(plan)] + ['AUTOROUTE_STEP: ' + json.dumps(dict(                              # noqa: E731
            tag=t, tool=k, state='done', input=os.path.join(td, a + '.kicad_pcb'), board=os.path.join(td, b + '.kicad_pcb'), result=r)) for t, k, a, b, r in ev]
            + ['AUTOROUTE_SUMMARY: ' + json.dumps(dict(final_step=final + '.kicad_pcb', open=0, drc=0))])
        steps, _sm = chain_of(said('step03_route'))
        expect([s['name'] for s in steps] == ['step01_planes', 'step02_decap', 'step03_route'],
               'the steps behind the board that shipped, without the pass not kept', steps)
        on = {n: Board(p).copper for n, p in paths.items()}
        fr = lambda label, copper=frozenset(), lit=False: {'label': label, 'copper': set(copper), 'lit': lit}                          # noqa: E731
        good = [fr('input'), fr('step01_planes: do planes'), fr('step01_planes: poured A on B.Cu'),
                fr('step02_decap: do decap'), fr('step02_decap: 1 part moved: R1'), fr('step02_decap: moved 1 cap'),
                fr('step03_route: do route'), fr('step03_route: 1/1 laid as planned: A', on['step03_route'], True),
                fr('step03_route: 0 open', on['step03_route'])]
        none('a true film of the run passes', follow(good, steps, first))

        def fails_by(reason, frames=good, its=steps):
            only(reason, follow(frames, its, first))

        def last_on(name, text):
            """the steps, the last one's board another"""
            return [*steps[:2], dict(steps[2], board=write(name, text))]
        without = lambda t: [f for f in good if t not in f['label']]                              # noqa: E731
        fails_by('step02_decap: is not in the movie', without('step02_decap'))
        fails_by('step02_decap: is not in its place in the movie', [f for k in ('input', 'step02', 'step01', 'step03') for f in good if f['label'].startswith(k)])
        fails_by('step01_planes: the movie does not say what it is for', without('do planes'))
        fails_by('step03_route: the movie does not say how it ended', without(': 0 open') + [fr('step03_route: done', on['step03_route'])])
        fails_by("step03_route: the copper on screen at its end is not its board's: 0 piece(s) the board has not, 1 not shown",
                 good[:-1] + [fr('step03_route: 0 open', list(on['step03_route'])[:1])])
        fails_by('step03_route: changed copper, and no frame', [dict(f, lit=False) for f in good])
        fails_by('step02_decap: moved 1 part(s) (R1)', without('part moved'))
        fails_by('step01_planes: poured A on B.Cu, and the movie does not say so',
                 [dict(f, label=f['label'].replace(' on B.Cu', '')) for f in good], [dict(s, result='') for s in steps])
        fails_by('step03_route: the run says nowhere what it is for', without('do route'), [dict(s, what='' if s['tool'] == 'route' else s['what']) for s in steps])
        # a step of tomorrow, that draws text: the film shows nothing of it
        last = boards['step03_route']
        fails_by('step03_route: changed 1 item(s) of the kind "gr_text", which the movie does not show', good, last_on('new', last[:-1] + text + ')'))
        fails_by('step03_route: changed 1 item(s) of the kind "a pour\'s outline"', good, last_on('cut', last.replace('9 9)', '8 8)')))
        fails_by('step03_route: changed 1 item(s) of the kind "a pour taken off"', good, last_on('off', last.replace(pour, '')))
        held = last.replace('(uuid "z")', '(priority 3)').replace('(net 1) (uuid "0-0-9")', '(net 1) (locked yes)')
        none("a lock, a pour's settings: no picture asked, by NOT_PICTURED", follow(good, last_on('held', held), first))
        did = set()
        follow(good, steps, first, did=did)
        none('the tools that changed a board are seen', unseen(('planes', 'route', 'decap'), did))
        only('can run engrave, which changed no board', unseen(('planes', 'route', 'engrave'), did))
        # the router's events against its trace
        with open(os.path.join(td, 'step03_route_routetrace.json'), 'w', encoding='utf-8') as f:
            json.dump({'events': [{'event': 'plan'}, {'event': 'route'}, {'event': 'route'}]}, f)
        two = [fr('step03_route: 1/3 laid as planned: A'), fr('step03_route: 2-3/3 routed: B')]
        none('each event told passes, two to a frame too', told(two, steps[2], ('plan', 'route')))
        only('put back 3 time(s), the movie shows 1', told(two[:1], steps[2], ('plan', 'route')))
        only('an event "plan" the movie has no words for', told(two, steps[2], ('route',)))
        # the run's folder before and after a film
        ran = os.path.join(td, 'run')
        os.makedirs(os.path.join(ran, 'movie'))
        note = lambda name, t: open(os.path.join(ran, name), 'w').write(t)                        # noqa: E731
        note('events.jsonl', 'end')
        before = files(ran)
        note(os.path.join('movie', 'trace.json'), 'its own')
        none("a film's own folder is its own", touched(ran, before))
        note('events.jsonl', 'end, and more')
        only('changed the run it shows: events.jsonl', touched(ran, before))
        # the plan of a route step against its log
        log = ('Plan: 3 of 4 net(s) routed by a plan made of them together (2 round(s), 1 via(s), 0.1 s); 1 laid as far as its route reaches, the search\'s\n'
               'Plan: 5 of 6 supply pad(s) with no via given one by the same plan\nPlan: 5 supply pad(s) tapped by the plan laid (1 track(s), 1 via(s))\n'
               'Plan: 1 route(s) kept as far as they reach laid (1 track(s))\n' + '  Routed by the plan (1 segment(s), 0 via(s))\n' * 3)
        its = ['the plan, round 1: 4 routes found', 'the plan, round 2: 1 route found again',
               'the plan, made in 2 rounds: 3 of 4 nets, 1 more in part, 5 of 6 supply pads',
               '1/5 laid as planned: the vias of 5 supply pads of G', *(f'{k}/5 laid as planned: N{k}' for k in range(2, 6))]
        plan_of = lambda t: planned([fr('r: ' + x) for x in t], 'r', log)                         # noqa: E731
        none('a plan told as its log has it passes', plan_of(its))
        for t, why in ((its[1:], 'the movie shows 1'), ([x.replace('3 of 4', '4 of 4') for x in its], 'does not show it so'), (its[:-1], 'the movie shows 3'),
                       ([x.replace('of 5 supply', 'of 4 supply') for x in its], 'the movie says 4')):
            only(why, plan_of(t))
    # the bus step's stages against the film's scenes
    ran = [dict(stage=s, kind=k) for s, k in (('ends', 'start'), ('ends', 'progress'), ('ends', 'end'), ('work', 'progress'), ('lay', 'end'))]
    none('stages with their scenes pass, words on the way are no stage', unshown(ran, ['lat_search', 'route']))
    only('the scene lat_search, which the film no longer has', unshown(ran, ['route']))
    only('a stage "polish" the film knows nothing of', unshown([*ran, dict(stage='polish', kind='end')], ['lat_search', 'route']))
    # the boards the runs are made on, three of them made by tests
    for make, parts, pours in ((a_supply, 38, 2), (off_the_grid, 2, 0), (two_buses, 3, 0), (shared_lines, 3, 0), (a_memory, 3, 0)):
        b = Board(text=make())
        expect((len(b.parts), sum(b.pours.values())) == (parts, pours), f'the board {make.__name__} makes', (len(b.parts), dict(b.pours)))
    # a pin joined solid is no part changed
    was, now = a_memory(), a_memory().replace('(size 1.2 1.4) (layers "B.Cu")', '(size 1.2 1.4) (zone_connect 2) (layers "B.Cu")', 1)
    expect(was != now and Board(text=now).also(Board(text=was)) == {'how a pin is joined': 2}, 'a pin with a mark for its pour is one joined otherwise', Board(text=now).also(Board(text=was)))
    for name in ('watchy', 'esp_prog'):
        expect(os.path.isfile(os.path.join(REPO, 'kicad_files', name + '.kicad_pcb')), f'{name} is in kicad_files')
    ok, bad = dict(faults=[], missing=[], did='x'), dict(faults=['f'], missing=[], did='x')
    gone, part = dict(faults=[], missing=['node'], did=''), dict(faults=[], missing=['models'], did='x')
    expect([verdict({'a': r, 'b': ok})[1] for r in (ok, bad, gone, part, {'broke': 'why'})] == [0, 1, 3, 3, 1], 'the exits: ok 0, a fault 1, not run 3, broken 1')
    expect(verdict({'a': gone, 'b': bad})[1] == 1 and verdict({'a': gone})[0]['a'].startswith('NOT RUN') and 'NOT RUN: models' in verdict({'a': part})[0]['a'],
           'what did not run is named, and hides no fault', verdict({'a': gone, 'b': bad}))
    only('a film (needs no-such-program)', lacking('no-such-program', of='a film'))
    none('what is installed is not named', lacking('json'))
    if fails:
        print('SELF-TEST FAILED:', *(f'  - {f}' for f in fails), sep='\n')
        return 1
    print("self-test OK: a true film passes; a step left out, unexplained, unfinished or off its board's copper, a part, a pour or a text changed unseen, "
          'a tool no run shows, an event or a plan told wrong: each fails by its reason; what did not run is named and is no pass')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--self-test', action='store_true', help="check the gate's own logic on made-up boards and films, in a second")
    ap.add_argument('--only', nargs='+', choices=MOVIES, default=list(MOVIES), metavar='MOVIE', help='some of: ' + ' '.join(MOVIES) + ' (default all)')
    ap.add_argument('--workdir', help='an empty folder, or a new one, for the runs and the films, which stay there (default: a temporary folder, kept as '
                                      'well, its path printed)')
    ap.add_argument('--one', choices=MOVIES, help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    work = os.path.abspath(a.workdir or tempfile.mkdtemp(prefix='movies_'))
    os.makedirs(work, exist_ok=True)
    if a.one:
        one(a.one, work)
        return 0
    if os.listdir(work):
        ap.error(f'{work} is not empty: what lies there would be held in place of what today\'s programs make')
    results, t_all = {}, time.time()
    print(f'the movies of today\'s programs, made in {work}', flush=True)
    for name in [m for m in MOVIES if m in a.only]:
        t0, verd = time.time(), os.path.join(work, f'{name}.json')
        print(f'{name} ..', flush=True)
        with open(os.path.join(work, f'{name}.log'), 'w', encoding='utf-8') as log:
            p = subprocess.Popen([sys.executable, '-X', 'utf8', '-u', os.path.abspath(__file__), '--one', name, '--workdir', work], stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, errors='replace')
            tail = collections.deque(maxlen=12)
            for ln in p.stdout:
                log.write(ln)
                if ln.startswith('  ') and ln.rstrip().endswith(('.mp4', '.gif')):
                    print(ln, end='', flush=True)
                if ln.strip():
                    tail.append(ln.rstrip())
            p.wait()
        if os.path.isfile(verd):
            with open(verd, encoding='utf-8') as f:
                results[name] = json.load(f)
        else:
            # (it ended before it held anything: no verdict, whatever its exit)
            why = tail[-1][:300] if tail else 'it said nothing'
            results[name] = {'broke': f"{why} (exit {p.returncode}, {os.path.join(work, name + '.log')})"}
        results[name]['secs'] = time.time() - t0
    lines, code = verdict(results)
    print()
    for name, r in results.items():
        for f in r.get('faults') or ():
            print(f'  - {name}: {f}')
    for name, ln in lines.items():
        print(f'{name:10s} {ln}   ({results[name]["secs"]:.0f} s)')
    print({0: 'PASS: every movie shows what its run did', 1: 'FAIL', 3: 'NO PASS: nothing wrong in what ran, but not all of it ran (NOT RUN, above)'}[code]
          + f' ({(time.time() - t_all) / 60:.1f} min; the films are in {work})')
    return code


if __name__ == '__main__':
    sys.exit(main())
