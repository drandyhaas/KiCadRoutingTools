"""Exact zone-fill geometry from KiCad itself (pcbnew ZONE_FILLER).

Why this exists
---------------
ZoneFillModel and the oracle's island tracer are RASTER APPROXIMATIONS of
KiCad's fill. At marginal sites -- a pour pinched to ~the min-thickness
threshold, a corridor carved by clearance the model prices differently --
the approximation grades the fill CONNECTED where KiCad's exact polygon
math splits it. Every repair actor keyed off the model (region joiner,
island tracer) then sees one region where KiCad sees two, and the only
remaining actor is the link-router, which cannot handle zone|zone links
(zero-length: both endpoints are the pinch point) or walled endpoints.

This module asks KiCad for the truth: drive pcbnew's ZONE_FILLER headless
(refill + save, the fill-fidelity ground-truth recipe), then parse the
saved board's (filled_polygon ...) blocks. Each filled_polygon is one
connected island polygon -- island discovery comes free with the geometry,
so one pcbnew run yields both the diagnosis and the strap targets.

The pcbnew script is STRAIGHT-LINE module scope on purpose: pcbnew
scripting segfaults when board work happens inside functions/loops.

Availability: KiCad's bundled python (macOS/Windows, KiCad 9 and 10;
KiCad 11 bundles none) or a system python with pcbnew (Linux distro
installs); without one, or for a board saved by a later KiCad than that
pcbnew's, kicad-cli of KiCad 10 or later, whose own check refills the pours
and saves the board (`_refill_by_cli`).
All entry points degrade to
None when unavailable; callers fall back to the raster model. That
degradation is SILENT by design, so a discovery bug reads as a modelling
quirk rather than a missing capability -- #647 shipped with the Windows
interpreter unfindable, which cost every Windows user the exact fill in
every consumer. Set `KICAD_PYTHON` to override the search, and print the
reason (not just the symptom) when falling back.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Dict, List, NamedTuple, Optional, Tuple

import kicad_locate
from kicad_quiet import QUIET_WX_SOURCE
from progress_stages import doing, run_child
from swig_compat import patch_swig_iterators as _patch_swig_iterators, pcbnew_env

# #795: repin_netcodes_from_file() walks board.GetTracks() in the pcbnew
# subprocess, which imports THIS module -- so the alias must be restored here
# too, not only via kicad_parser.
_patch_swig_iterators()

EXACT_FILL_TIMEOUT = 300

# The wx log goes to stderr before LoadBoard: a load warning (a missing font)
# otherwise opens a modal box nobody closes, and the refill hangs to its timeout.
_REFILL_SCRIPT = "import sys\n" + QUIET_WX_SOURCE + """\
import pcbnew
src = sys.argv[1]
dst = sys.argv[2]
if len(sys.argv) > 3:
    sys.path.insert(0, sys.argv[3])   # py_router, for kicad_exact_fill
board = pcbnew.LoadBoard(src)
if board is None:
    # LoadBoard returns None (no exception) on a file it rejects;
    # ZONE_FILLER(None) then SEGFAULTS in C++ -- a macOS crash-report popup
    # per occurrence during test runs. Exit cleanly; the caller already
    # degrades to the raster model on any non-REFILL_OK outcome.
    print("REFILL_FAIL LoadBoard returned None")
    sys.exit(3)
# LoadBoard's net propagation REASSIGNS the netcode of a via/track that
# touches a STALE fill (no knockout around it yet) to the zone's net, so
# filling as-loaded keeps NO knockout around it -- phantom pour joins for
# exactly the copper the fill was meant to pull back from. Restore the
# FILE's stored netcodes before filling (mez_rx: 24 fanout vias per load).
try:
    from kicad_exact_fill import repin_netcodes_from_file
    n = repin_netcodes_from_file(board, src)
    if n:
        print("REPIN", n)
except Exception as e:
    print("(net repin skipped:", e, ")")
filler = pcbnew.ZONE_FILLER(board)
zones = board.Zones()
filler.Fill(zones)
# aSkipSettings: dst is parsed for island polygons only; the settings save
# aborts this subprocess (SIGABRT, degrading the fill to the raster model)
# when the staged project predates KiCad 10.
# tool_records.save_board: the record stays on the saved file, which is the
# delivered board for fill_for_delivery (#1906: KiCad 10.0.7+ drops it)
import tool_records
tool_records.save_board(pcbnew.SaveBoard, dst, board, aSkipSettings=True)
print("REFILL_OK", len(list(zones)), flush=True)   # (what follows may fail, the fill is there)
# How many links are missing on the board as filled: KiCad's own count, a
# hundredth of a second here and a whole check in a process of its own.
try:
    board.BuildConnectivity()
    print("LINKS", board.GetConnectivity().GetUnconnectedCount(False))
except Exception as e:
    print("(links not counted:", e, ")")
"""

# A board that KiCad has filled before and that differs from then in some pours
# (`refill_changed`). KiCad 10 goes twice through every pour that others lie
# over: what is over it is cut out, those pours lose the pieces that hang on
# no pad, and it is filled again beside what is left of them. Here what lies
# over the grounds is filled first, or taken as it was, and the grounds after
# that, once, with every field; which hang on no pad KiCad has marked, and
# those go then. The result is that of a whole fill, to slivers, but for a
# ground that is larger than the pour a tie has gone through: it keeps the fill
# it had, without the ground under the tie's own ring.
# Zones are told apart by their number in the list: `==` between two of them
# asks KiCad whether they LOOK alike, and two layers' pours do.
_CHANGED_SCRIPT = "import functools, json, sys\n" + QUIET_WX_SOURCE + """\
with open(sys.argv[1], encoding='utf-8') as f:
    ask = json.load(f)
if int(pcbnew.GetMajorMinorVersion().split('.')[0]) < 10:
    print('CHANGED_NOT_HERE')        # (it fills once, beside the pieces that go)
    sys.exit(4)
board = pcbnew.LoadBoard(ask['board'])
if board is None:
    print('REFILL_FAIL LoadBoard returned None')
    sys.exit(3)
# (the reader and the writer alone: LoadBoard and SaveBoard work out what is
# joined each time, which takes as long as a small fill)
plain = pcbnew.PCB_IO_MGR.FindPlugin(pcbnew.PCB_IO_MGR.KICAD_SEXP)
names = {pcbnew.F_Cu: 'F.Cu', pcbnew.B_Cu: 'B.Cu'}
names.update({getattr(pcbnew, f'In{i}_Cu'): f'In{i}.Cu' for i in range(1, 31)})
zones = [z for z in board.Zones() if not z.GetIsRuleArea()]
own = [z.m_Uuid.AsString() for z in zones]
ids = [u if own.index(u) == k else f'{u} {k}' for k, u in enumerate(own)]      # (two pours may have one uuid: neither keeps a fill)
on = [list(z.GetLayerSet().Seq()) for z in zones]
net = [z.GetNetCode() for z in zones]
ground = [z.GetNetname() in ask['grounds'] for z in zones]
mode = [z.GetIslandRemovalMode() for z in zones]
rank = sorted(range(len(zones)), key=functools.cmp_to_key(
    lambda a, b: -1 if zones[a].HigherPriority(zones[b]) else 1))
place = {k: n for n, k in enumerate(rank)}
far = pcbnew.FromMM(3)
def edges(b):
    return b.GetLeft(), b.GetTop(), b.GetRight(), b.GetBottom()
def meet(a, b):
    return a[0] - far < b[2] and b[0] - far < a[2] and a[1] - far < b[3] and b[1] - far < a[3]
box = [edges(z.GetBoundingBox()) for z in zones]
def over(a, b):
    return place[a] < place[b] and net[a] != net[b] and not set(on[a]).isdisjoint(on[b]) and meet(box[a], box[b])
def drawn(z, k):
    return [[z.GetFilledPolysList(l).Outline(i).Format(False) for i in range(z.GetFilledPolysList(l).OutlineCount())]
            if z.HasFilledPolysForLayer(l) else [] for l in on[k]]
was, files = {}, {}
for k in range(len(zones)):
    path = ask['was'].get(ids[k])
    if path and own.count(ids[k]) == 1:
        if path not in files:
            files[path] = plain.LoadBoard(path, None)
            files[path] = files[path], {z.m_Uuid.AsString(): z for z in files[path].Zones()}
        if ids[k] in files[path][1]:
            was[k] = files[path][1][ids[k]]
left = {k for k in range(len(zones)) if k not in was or ids[k] in ask['look']}
def beneath(tops, its):              # (those of ITS that lie under one of TOPS, or under one that does)
    out = set()
    for k in rank:
        if k in its and any(over(j, k) for j in tops | out if j != k):
            out.add(k)
    return out
left |= beneath(left - set(was), set(was))
held = set(range(len(zones))) - left                  # (they keep the fill they had)
def take(its):
    for k in its:
        for l in on[k]:
            if was[k].HasFilledPolysForLayer(l):
                zones[k].SetFilledPolysList(l, was[k].GetFilledPolysList(l))
        zones[k].SetIsFilled(True)
def seen(its):                       # (KiCad does not see that something hangs on a pour whose triangles it has not worked out)
    for k in its:
        for l in on[k]:
            zones[k].CacheTriangulation(l)
def goes(k, field):                  # (whether KiCad leaves out the loose FIELD, by the pour's own word)
    return mode[k] == pcbnew.ISLAND_REMOVAL_MODE_ALWAYS or (
        mode[k] == pcbnew.ISLAND_REMOVAL_MODE_AREA and field.Area(True) < zones[k].GetMinIslandArea())
def fill(its):
    for k in its:
        if ground[k]:
            zones[k].SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    filler.Fill([zones[k] for k in its])
    for k in its:
        zones[k].SetIslandRemovalMode(mode[k])
filler, fresh = pcbnew.ZONE_FILLER(board), set(left)
take(k for k in held if not ground[k])
first = [k for k in rank if k in left - beneath({k for k in left if ground[k]}, left) and not ground[k]]
if first:
    seen(k for k in held if not ground[k] and net[k] in {net[j] for j in first})
    fill(first)
    # (what lies under a pour that has changed changes too, but for a ground larger than it, or with HOLD: a tie went through it, and the ground gains no more than what lies under the tie's ring)
    size = lambda z, k: sum(z.GetFilledPolysList(l).Area() for l in on[k])
    new = [j for j in first if j in was and drawn(zones[j], j) != drawn(was[j], j)]
    fresh |= {k for k in held if any(over(j, k) and not (ground[k] and (ask['hold'] or size(was[k], k) > size(zones[j], j))) for j in new)}
    fresh |= beneath(fresh - left, {k for k in held if not (ask['hold'] and ground[k])})
    held -= fresh
# (a ground under another one stands beside what KiCad leaves of that, and which fields the upper one loses is seen only where it is filled too: where it has a loose one, both are filled)
hang = {k for k in was if ground[k] and any(was[k].IsIsland(l, i) for l in on[k] for i in range(was[k].GetFilledPolysList(l).OutlineCount()))}
more = True
while more:
    more = {k for k in held if ground[k] and any(ground[j] and (k in hang and over(k, j) or j in hang and over(j, k)) for j in fresh)}
    fresh |= more
    held -= more
then = [k for k in rank if k in fresh and k not in first]
marked, beside = not any(ground[k] for k in held), set()
if then:
    under = beneath({k for k in then if ground[k]}, set(then))
    if under:
        take(k for k in held if ground[k])
        seen(k for k in held if ground[k])
    fill(then)
    loose = {k: {l: [i for i in range(zones[k].GetFilledPolysList(l).OutlineCount())
                     if zones[k].IsIsland(l, i) and goes(k, zones[k].GetFilledPolysList(l).Outline(i))] for l in on[k]} for k in then if ground[k]}
    under = {k for k in under if any(over(j, k) and meet(edges(zones[j].GetFilledPolysList(l).Outline(i).BBox()), box[k])
                                     for j in loose for l in loose[j] if l in on[k] for i in loose[j][l])}
    if ask['every']:
        beside = under
    elif under:                      # (the loose fields go, and what lies under them is filled again)
        whole = {(k, l): pcbnew.SHAPE_POLY_SET(zones[k].GetFilledPolysList(l)) for k in loose if k not in under for l in on[k] if loose[k][l]}
        for k, l in whole:
            for i in reversed(loose[k][l]):
                zones[k].GetFilledPolysList(l).DeletePolygon(i)
        fill([k for k in rank if k in under])
        for (k, l), p in whole.items():
            zones[k].SetFilledPolysList(l, p)
        marked = False
print('MARKED', int(marked))
with open(ask['pieces'], 'w', encoding='utf-8') as f:
    for k in sorted(range(len(zones)), key=lambda k: (on[k], ids[k])):     # (as KiCad's writer has them)
        f.write(json.dumps([ids[k], zones[k].GetNetname(), k in fresh, k not in beside]) + '\\n')
        for l in on[k] if k in fresh else ():
            p = zones[k].GetFilledPolysList(l)
            for i in range(p.OutlineCount()) if l in names else ():
                s = p.Outline(i).Format(False)
                s = s[s.index('{') + 1:s.rindex('}')].replace('VECTOR2I(', '').replace(')', '').replace(',', '')
                f.write(f'{names[l]}\\t{int(zones[k].IsIsland(l, i))}\\t{s}\\n')
if ask['links'] or ask['save'] or fresh:
    take(k for k in held if ground[k])
if fresh:
    plain.SaveBoard(ask['after'], board, None)
if ask['links'] or ask['save']:      # (without the loose fields, as KiCad itself leaves the board)
    for k in range(len(zones)):
        for l in on[k] if ground[k] else ():
            p, out = zones[k].GetFilledPolysList(l), ask['out'].get(ids[k], {}).get(names.get(l), ())
            for i in reversed(range(p.OutlineCount())):
                if i in out or k in fresh and marked and zones[k].IsIsland(l, i) and goes(k, p.Outline(i)):
                    p.DeletePolygon(i)
if ask['links']:
    board.BuildConnectivity()
    print('LINKS', board.GetConnectivity().GetUnconnectedCount(False))
if ask['save']:
    plain.SaveBoard(ask['save'], board, None)
print('REFILL_OK', len(fresh), flush=True)
"""


def _file_nets_by_uuid(board_path: str) -> Dict[str, object]:
    """{uuid: stored net (str name or int code)} for every (segment ...)/
    (via ...) in the file.

    The FILE is the net-assignment truth: pcbnew.LoadBoard runs net
    propagation, which silently reassigns items touching stale zone fills
    (see repin_netcodes_from_file). This tool's writer stores item nets BY
    NAME ((net "B19"), no numeric net table at all); stock KiCad stores
    numeric codes. Light balanced-paren scan, no parser dependency."""
    with open(board_path, encoding='utf-8') as f:
        text = f.read()
    out: Dict[str, object] = {}
    for m in re.finditer(r'\((?:segment|via)\b', text):
        depth_, i = 0, m.start()
        while i < len(text):
            c = text[i]
            if c == '(':
                depth_ += 1
            elif c == ')':
                depth_ -= 1
                if depth_ == 0:
                    break
            i += 1
        block = text[m.start():i + 1]
        um = re.search(r'\(uuid\s+"?([0-9a-fA-F-]+)"?\)', block)
        if not um:
            continue
        nm = re.search(r'\(net\s+(\d+)\)', block)
        if nm:
            out[um.group(1).lower()] = int(nm.group(1))
            continue
        nn = re.search(r'\(net\s+"((?:[^"\\]|\\.)*)"\)', block)
        if nn:
            out[um.group(1).lower()] = nn.group(1).replace('\\"', '"')
    return out


def repin_netcodes_from_file(board, board_path: str) -> int:
    """Restore every track/via netcode on a LOADED pcbnew board to what the
    file actually stores. Returns the number of items re-pinned.

    pcbnew.LoadBoard (and any bare BuildConnectivity) runs net propagation:
    an item touching a STALE zone fill -- one poured before the item existed,
    so it has no knockout -- gets the ZONE's netcode instead of its own
    (measured on mez_rx: 24 of 125 fanout vias flipped to V3P3/V1P8/GND at
    load). Matching is by item UUID, so position rounding cannot mispair;
    net names resolve through the board's own net table."""
    want = _file_nets_by_uuid(board_path)
    if not want:
        return 0
    fixed = 0
    for t in board.GetTracks():
        u = getattr(t, 'm_Uuid', None)
        if u is None:
            continue
        spec = want.get(str(u.AsString()).lower())
        if spec is None:
            continue
        if isinstance(spec, int):
            nid = spec
        else:
            net = board.FindNet(spec)
            if net is None:
                continue
            nid = net.GetNetCode()
        if t.GetNetCode() != nid:
            t.SetNetCode(nid)
            fixed += 1
    return fixed


def _win_version_key(path: str):
    """Sort key for a versioned Windows KiCad dir, NEWEST first.

    `C:\\Program Files\\KiCad\\<ver>\\bin\\python.exe` -> the numeric parts of
    <ver>. Plain string sorting orders "9.0" above "10.0", which would hand a
    KiCad 10 user their old KiCad 9 interpreter.

    Thin wrapper over kicad_locate.path_version_key (#763 moved the platform
    knowledge to ONE module); kept because it is this module's published name
    for the key and is pinned by tests. `(0,)` rather than `()` for an
    unversioned path, preserving the original ordering contract.
    """
    return kicad_locate.path_version_key(path) or (0,)


def _this_interpreter() -> str:
    """Path of a REAL python interpreter for THIS process ('' if none found).

    Inside KiCad's embedded python -- i.e. the GUI plugin -- `sys.executable`
    is the HOST C++ BINARY (`.../MacOS/pcbnew`, `pcbnew.exe`), not python3.
    Handing that to subprocess.run([exe, script, board, ...]) does not run a
    script: pcbnew treats every argument as a FILE TO OPEN, so the exact-fill
    refill re-launched the APPLICATION -- once per call -- and KiCad answered
    "Pcbnew:OpenProjectFiles() takes a single filename" (the output path in
    that argv does not exist yet, which is the empty filename in the message).

    So reconstruct the interpreter from sys.prefix, the same way the plugin's
    deps_check._find_python_executable does for `-m pip`. Returning '' is
    correct when nothing is found: the caller then falls through to the
    platform paths below rather than spawning the host binary.
    """
    exe = sys.executable or ""
    if exe and os.path.basename(exe).lower().startswith('python'):
        return exe                      # already a python (CLI, KiCad python3)
    prefix = sys.prefix or getattr(sys, 'base_prefix', '') or ""
    if not prefix:
        return ""
    v = sys.version_info
    if sys.platform == 'win32':
        cands = [os.path.join(prefix, 'python.exe'),
                 os.path.join(prefix, 'Scripts', 'python.exe')]
    else:
        cands = [os.path.join(prefix, 'bin', n) for n in
                 (f'python{v.major}.{v.minor}', f'python{v.major}',
                  'python3', 'python')]
    for c in cands:
        if os.path.isfile(c):
            return c
    return ""


def kicad_python_candidates() -> List[str]:
    """Plausible pcbnew-capable interpreters, best first (unverified).

    Shared with the other re-exec front-ends (`headless_plan`,
    `py_tools/validate_pcb_data`) so a platform's install layout is described
    ONCE. Each caller still verifies -- they want different modules (pcbnew
    here, pcbnew + wx for the GUI launchers).

    The platform layouts themselves live in `kicad_locate` (#763): they were
    duplicated here and in install_plugin.py, and BOTH copies hardcoded drive
    C:, so a KiCad on D: was invisible to every consumer. `_this_interpreter()`
    stays here -- it is about THIS process (the GUI's pcbnew host binary), not
    about where KiCad is installed.
    """
    return kicad_locate.kicad_python_candidates(
        # THIS interpreter, when it is already KiCad's python (the GUI plugin)
        # or a Linux system python with pcbnew installed. _this_interpreter(),
        # NOT sys.executable: in the GUI the latter is the pcbnew HOST BINARY
        # and spawning it opens the app instead of running a script (see
        # _this_interpreter's docstring).
        this_interpreter=_this_interpreter())


_KICAD_PYTHON_MEMO: List[Optional[str]] = []

#: What a run hands on to its steps in their environment: the python it has
#: found to have pcbnew (`python_for_the_steps`). Not a KICAD_ name: those are
#: the settings a step reports and its recorded command repeats.
PYTHON_FOUND = 'PYTHON_WITH_PCBNEW_FOUND'


def python_for_the_steps() -> Dict[str, str]:
    """{name: value} for the environment of a run's steps: the python with
    pcbnew, looked for once here and not by each step anew (a third of a
    second apiece: pcbnew is started to see that it can be)."""
    found = find_kicad_python()
    return {PYTHON_FOUND: found} if found else {}


def find_kicad_python() -> Optional[str]:
    """Path of a python that can import pcbnew, or None.

    VERIFIES the candidate rather than trusting that the file exists: on a
    macOS box with no KiCad, `/usr/bin/python3` exists and cannot import
    pcbnew, so the unverified answer sent every caller down a subprocess that
    could only fail. Memoized -- the probe is one subprocess per process.

    Verification is deliberately OUT-OF-PROCESS even for sys.executable
    (unless pcbnew is already loaded, which settles it for free): a distro
    python that can import pcbnew is the common Linux case, and probing it
    in-process would pull pcbnew's ~100MB into every routing run to answer a
    question the subprocess answers anyway.
    """
    if _KICAD_PYTHON_MEMO:
        return _KICAD_PYTHON_MEMO[0]
    handed = os.environ.get(PYTHON_FOUND)
    if handed and os.environ.get('KICAD_PYTHON') in (None, '', handed) and os.path.isfile(handed):
        _KICAD_PYTHON_MEMO.append(handed)   # (the run this step belongs to has tried it)
        return handed
    found = None
    for cand in kicad_python_candidates():
        # The free settle: this IS the running interpreter and pcbnew is
        # already imported, so no probe can tell us anything new. Requires
        # `cand is sys.executable` LITERALLY -- a path DERIVED from sys.prefix
        # (the GUI case, see _this_interpreter) is a reconstruction, so it
        # gets probed like any other candidate rather than trusted.
        if cand and cand == sys.executable and sys.modules.get('pcbnew') is not None:
            found = cand           # the GUI plugin on a python-exe front
            break
        if not os.path.isfile(cand):
            continue
        try:
            if subprocess.run([cand, '-c', 'import pcbnew'], capture_output=True, timeout=120,
                              env=pcbnew_env()).returncode == 0:
                found = cand
                break
        except Exception:
            continue
    _KICAD_PYTHON_MEMO.append(found)
    return found


def live_fill_islands(board):
    """{(net_name, layer_name): [island_polygon, ...]} from an IN-PROCESS
    ZONE_FILLER refill of a live pcbnew BOARD (#424 GUI path).

    Same result shape as refill_islands, with no file round-trip and no
    subprocess: the fill reflects exactly the copper the caller is routing
    against, unsaved edits included -- staleness is impossible by
    construction. Only callable under KiCad's python (pcbnew importable).
    Side effect: the live board's zone fills are recomputed, which is
    derived data KiCad refreshes on any fill action anyway.
    """
    import pcbnew
    from kicad_parser import pcbnew_copper_layer_names
    # Keyed by the CANONICAL name, as refill_islands' file parse is: the
    # display name of a renamed layer ("GND" for In1.Cu) matches no engine
    # lookup (#1056).
    copper_names = pcbnew_copper_layer_names()
    zones = board.Zones()
    pcbnew.ZONE_FILLER(board).Fill(zones)
    out: Dict = {}
    for z in zones:
        if z.GetIsRuleArea():
            continue
        net = z.GetNetname()
        for lid in z.GetLayerSet().Seq():
            if not pcbnew.IsCopperLayer(lid):
                continue
            lname = copper_names.get(lid) or board.GetLayerName(lid)
            sps = z.GetFilledPolysList(lid)
            for i in range(sps.OutlineCount()):
                ol = sps.Outline(i)
                poly = [(pcbnew.ToMM(ol.CPoint(j).x),
                         pcbnew.ToMM(ol.CPoint(j).y))
                        for j in range(ol.PointCount())]
                # Same degenerate-polygon guard as the file path
                # (_MIN_ISLAND_AREA_MM2): KiCad's fracturing emits these on
                # the live board too, and a guard on only one of the two
                # fronts is exactly the CLI/GUI divergence class.
                if len(poly) >= 3 \
                        and _polygon_area(poly) >= _MIN_ISLAND_AREA_MM2:
                    out.setdefault((net, lname), []).append(poly)
    return out


def _balanced_block(text: str, start: int) -> Tuple[str, int]:
    """The parenthesized block starting at text[start] == '(' and the index
    one past its closing paren. Quote-aware (net names may hold parens)."""
    from kicad_parser import find_matching_paren
    end = find_matching_paren(text, start)
    return text[start:end], end


_XY_RE = re.compile(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)')
_LAYER_RE = re.compile(r'\(layer\s+"([^"]+)"\)')
_NET_ID_RE = re.compile(r'\(net\s+(\d+)\)')
_NET_NAME_RE = re.compile(r'\(net_name\s+"((?:[^"\\]|\\.)*)"\)')
# KiCad 10 files reference zone nets BY NAME with no net table (#344 class):
# (net "Earth") -- there is no numeric token and no net_name attribute.
_NET_STR_RE = re.compile(r'\(net\s+"((?:[^"\\]|\\.)*)"\)')


# Smallest fill polygon that can be real copper, mm^2. KiCad's fracturing
# emits DEGENERATE polygons -- 3-5 collinear or ~coincident points enclosing
# no area -- alongside the real islands, and they are indistinguishable from
# real islands to anything that just counts (filled_polygon ...) blocks.
# Measured on storm_tracker's routed board: 741 of 788 polygons enclose less
# than 1e-3 mm^2 (verbatim examples: three points sharing a y to 6 decimals;
# three points 2 um apart), and the real copper starts at 1.04e-2 mm^2 -- a
# THREE-ORDER-OF-MAGNITUDE gap, so the exact cut is not load-bearing anywhere
# in [2e-4, 1e-2].
#
# Deliberately NOT a KiCad island_removal_mode / island_area_min decision:
# those choose which REAL islands the filler keeps (corpus values are ~5 mm^2,
# 5000x this), and honoring them is plane_region_connector's job
# (_island_kept_by_filler). This is strictly a "this polygon encloses no
# copper" test, so it is correct under every removal mode. 1e-3 mm^2 is a
# 32 um square -- an order of magnitude below the ~0.1 mm minimum feature any
# fab will image.
_MIN_ISLAND_AREA_MM2 = 1e-3


def _polygon_area(poly) -> float:
    """Absolute shoelace area of a closed polygon, mm^2."""
    a = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        a += x1 * y2 - x2 * y1
    return abs(a) / 2.0


#: {what the fill hangs on: (its islands, how many links it leaves missing or None)}
_REFILL_MEMO: Dict[tuple, tuple] = {}
_REFILL_MEMO_CAP = 8
# Keys whose refill FAILED (audit finding): remember the "no" so N consumers
# do not each pay a pcbnew subprocess to rediscover it.
_REFILL_FAILED: set = set()


#: The siblings a refill reads (#1494): the project's net classes and the
#: .kicad_dru's custom rules both move a pour's clearance.
_FILL_SIBLINGS = ('.kicad_pro', '.kicad_dru')


def _effective_sibling(board_file: str, ext: str, project_from: str = None):
    """The `ext` sibling a refill of `board_file` runs with: its own, else
    `project_from`'s (a mid-chain board has none yet: the writeback runs after
    the oracle, #338), else None."""
    own = os.path.splitext(os.path.abspath(board_file))[0] + ext
    if os.path.isfile(own):
        return own
    if project_from:
        alt = os.path.splitext(os.path.abspath(project_from))[0] + ext
        if os.path.isfile(alt):
            return alt
    return None


def _stage_siblings(board_file: str, tmpdir: str, stem: str,
                    project_from: str = None) -> None:
    """Copy every `copy_board.SIBLING_EXTS` sibling of `board_file` (each
    falling back to `project_from`'s) beside the staged board, so
    `pcbnew.LoadBoard` builds its DRC engine with the board's custom rules
    too: staged with the .kicad_pro alone, a pour pulled back only to the
    zone or class clearance and shipped against a .kicad_dru it was never
    filled to (#1494: 202 pad-to-zone errors under a 0.8 mm rule)."""
    try:
        from copy_board import SIBLING_EXTS
    except Exception:                                        # noqa: BLE001
        SIBLING_EXTS = _FILL_SIBLINGS
    for ext in SIBLING_EXTS:
        src = _effective_sibling(board_file, ext, project_from)
        if src is not None:
            shutil.copyfile(src, os.path.join(tmpdir, stem + ext))


def _refill_memo_key(board_file: str, project_from: str = None):
    """Identity of everything a refill's result depends on: the board file's
    bytes (path + mtime_ns + size as proxy) and the EFFECTIVE .kicad_pro and
    .kicad_dru (the sibling, else project_from's -- netclass rules and custom
    rules both change the fill, #1494). None = unkeyable (missing file);
    caller skips the memo."""
    try:
        bp = os.path.abspath(board_file)
        st = os.stat(bp)
        key = [bp, st.st_mtime_ns, st.st_size]
        for ext in _FILL_SIBLINGS:
            sib = _effective_sibling(bp, ext, project_from)
            if sib is not None:
                sst = os.stat(sib)
                key += [sib, sst.st_mtime_ns, sst.st_size]
            else:
                key += [None]
        return tuple(key)
    except OSError:
        return None


#: Why an exact fill produced no islands. A CLOSED vocabulary (#713 item 4):
#: before this, FIVE distinct causes all returned a bare `None`, so no caller
#: could tell "this machine has no pcbnew" from "this board is too slow for a
#: 300 s subprocess" -- and exactly one of the five, `timeout`, is a fact about
#: the MACHINE rather than about the board. `plane_fragility` reported that one
#: to the user as "the KiCad refill failed", which is the wrong repair.
REFILL_REASONS = ('ok', 'no_kicad_python', 'memoised_failure',
                  'refill_failed', 'timeout', 'error')


class RefillStatus(NamedTuple):
    """Why `refill_islands_ex` returned the islands it did (or did not).

    `reason` is one of `REFILL_REASONS`; `ok` is the only one carrying
    islands. `detail` is a short free-text clause for the human line, never
    parsed. `elapsed_s` is filled on the timeout arm so a caller can say how
    long it waited rather than only that it gave up.

    The module docstring already asks callers to "print the reason (not just
    the symptom) when falling back" -- this is the channel that makes that
    possible. It is a return value rather than a module-global precisely
    because a module-global would reintroduce the run-history dependence
    #713 is about.
    """
    reason: str
    detail: str = ''
    elapsed_s: Optional[float] = None
    #: `write_filled_board` only (#1367): the record of what the re-save did to
    #: the board's file format and via protection, or None when it did not
    #: change the format (see `fab_notes.reconcile_resaved_via_protection`).
    via_protection: Optional[dict] = None

    @property
    def ok(self) -> bool:
        return self.reason == 'ok'

    @property
    def is_timeout(self) -> bool:
        """The one arm whose answer depends on how fast THIS MACHINE is.

        It is the arm that makes an output depend on CPU speed, which is the
        whole of #713, and a caller deciding between candidates must not treat
        it as a fact about the board.

        This says nothing about whether the OTHER reasons are stable: an
        `error` (a full disk, a transient OSError) and a `memoised_failure`
        (scoped to this process, by its own wording) are not "the same answer
        next run" either. Only `no_kicad_python` is genuinely stable, and
        `PlaneScoreStatus.uniform` is where that finer question is answered --
        an earlier draft of this docstring claimed every non-timeout reason was
        stable, which contradicted `uniform` in the same change.
        """
        return self.reason == 'timeout'

    def why(self) -> str:
        """One clause naming the real cause, for a fallback notice."""
        base = {
            'ok': 'the KiCad refill succeeded',
            'no_kicad_python': ('no python with pcbnew found (KiCad 11 and later '
                                'bundle none); on KiCad 9 or 10 set KICAD_PYTHON to '
                                'KiCad\'s bundled interpreter'),
            'memoised_failure': ('the KiCad refill already failed on these '
                                 'exact board+project bytes in this process'),
            'refill_failed': 'the KiCad refill failed',
            'timeout': 'the KiCad refill TIMED OUT',
            'error': 'the KiCad refill could not be attempted',
        }.get(self.reason)
        if base is None:
            # REFILL_REASONS is otherwise only a convention. Say so loudly
            # rather than echoing the token, which reads like a real clause.
            return f'unknown refill reason {self.reason!r}'
        if self.reason == 'timeout' and self.elapsed_s is not None:
            base += f' after {self.elapsed_s:.0f}s'
        return f'{base} ({self.detail})' if self.detail else base


def _ok_status(out, elapsed_s=None, memo=False) -> RefillStatus:
    """The success status, DERIVED from the islands rather than written at one
    return site.

    An EMPTY dict is a sixth outcome that several callers treat exactly like
    None (they test truthiness, not `is None`): the refill ran and KiCad poured
    nothing, which is a real answer about the board rather than an
    unavailability. Deriving the detail here is what makes that survive the
    MEMO -- an earlier draft wrote the clause only at the fresh-refill return,
    so the second consumer of the same unchanged file got a bare 'memo hit' and
    the distinction evaporated in exactly the many-consumers-one-file case the
    memo exists for.
    """
    detail = '' if out else 'the refill ran and produced no islands'
    if memo:
        detail = f'{detail}; memo hit' if detail else 'memo hit'
    return RefillStatus('ok', detail, elapsed_s)


def refill_islands(board_file: str, timeout: int = EXACT_FILL_TIMEOUT,
                   verbose: bool = False, project_from: str = None
                   ) -> Optional[Dict[Tuple[str, str],
                                      List[List[Tuple[float, float]]]]]:
    """The islands alone. See `refill_islands_ex` for why there are none.

    Kept at its original signature and return type so the existing call sites
    are untouched; a caller that makes a DECISION on the absence should use
    `refill_islands_ex` instead.
    """
    return refill_islands_ex(board_file, timeout=timeout, verbose=verbose,
                             project_from=project_from)[0]


def _packed(islands):
    """The islands as the memo keeps them: 16 bytes a point, where a pair of numbers takes 112."""
    import numpy as np
    return {k: [np.array(ring, dtype=float).reshape(-1, 2) for ring in rings] for k, rings in islands.items()}


def _own_islands(packed):
    """The islands of the memo as a caller has them, its own."""
    return {k: [list(map(tuple, ring.tolist())) for ring in rings] for k, rings in packed.items()}


def memoized_refill_islands(board_file: str, project_from: str = None
                            ) -> Optional[Dict[Tuple[str, str],
                                               List[List[Tuple[float, float]]]]]:
    """The islands of a refill of `board_file` THIS PROCESS already made, or
    None -- never a refill of its own: no pcbnew subprocess is spawned. Keyed
    as `refill_islands_ex` keys its memo (the file's bytes and its effective
    .kicad_pro / .kicad_dru), so a rewritten file or project reads as None.
    For a reader that measures on KiCad's fill when the run already has it
    and on something cheaper otherwise (the keep-away report, #2070)."""
    _mk = _refill_memo_key(board_file, project_from)
    if _mk is None or _mk not in _REFILL_MEMO:
        return None
    return _own_islands(_REFILL_MEMO[_mk][0])


def links_left(board_file: str, project_from: str = None) -> Optional[int]:
    """How many links KiCad found missing on `board_file` as it filled its
    pours in this process, every net counted; None where it has not filled
    them, or did not say. Never a fill of its own."""
    return _REFILL_MEMO.get(_refill_memo_key(board_file, project_from), (None, None))[1]


def _links_told(r, filled: str) -> Optional[int]:
    """What the process R that filled the board FILLED said of the links left:
    pcbnew counts them, kicad-cli lists them in the report beside the board."""
    said = re.search(r'^LINKS (\d+)$', r.stdout or '', re.M)
    if said:
        return int(said.group(1))
    try:
        with open(filled + '.json', encoding='utf-8') as f:
            return len(json.load(f)['unconnected_items'])
    except (OSError, ValueError, KeyError):
        return None


def _without_fills(text: str) -> str:
    """Board text without the pours' stored fills."""
    kept, pos = [], 0
    while True:
        i = text.find('(filled_polygon', pos)
        if i < 0:
            return ''.join(kept) + text[pos:]
        kept.append(text[pos:i])
        pos = _balanced_block(text, i)[1]


def _no_kicad() -> bool:
    """Neither a python with pcbnew nor a kicad-cli to fill pours with."""
    from kicad_oracle import find_kicad_cli
    return find_kicad_python() is None and find_kicad_cli(warn=False) is None


#: File formats that the pcbnew at hand could not load and kicad-cli could, in
#: this process: with KiCad 10 and 11 side by side, KiCad 11's.
_LATER_FORMATS: set = set()


def stage_bare(board_file: str, to: str) -> None:
    """`board_file` copied `to` a file that KiCad is asked about and that is then thrown away, without the lines its
    footprints draw on the user's own layers (`kicad_parser.without_user_lines`): no fill and no link hangs on them, and they can be
    nine tenths of what KiCad loads. Never a board anyone is given."""
    from kicad_parser import bytes_without_user_lines
    with open(to, 'wb') as f:
        f.writelines(bytes_without_user_lines(board_file))


def _filled_copy(board_file: str, tmpdir: str, timeout: int,
                 project_from: Optional[str] = None, bare: bool = False):
    """(a copy of `board_file` in `tmpdir` whose pours KiCad has filled, or
    None where it did not; the finished process). By pcbnew where a python has
    it and it loads the board, else by kicad-cli. `bare`: staged by `stage_bare`,
    for a caller that reads the fill off the copy and keeps nothing else of it.

    The copy is staged with the board's siblings. Mid-chain boards have no
    sibling project yet (the writeback runs after the oracle, #338) -- the
    INPUT's project and rules (`project_from`) are staged so the refill runs
    at the real netclasses and custom rules (#1494)."""
    stem = os.path.splitext(os.path.basename(board_file))[0]
    staged = os.path.join(tmpdir, stem + '.kicad_pcb')
    (stage_bare if bare else shutil.copyfile)(board_file, staged)
    _stage_siblings(board_file, tmpdir, stem, project_from)
    kpy, r = find_kicad_python(), None
    with open(staged, encoding='utf-8', errors='replace') as f:
        m = re.search(r'\(version\s+(\d+)\)', f.read(4096))
    file_format = m.group(1) if m else ''
    if kpy is not None and file_format not in _LATER_FORMATS:
        script = os.path.join(tmpdir, 'refill.py')
        with open(script, 'w') as f:
            f.write(_REFILL_SCRIPT)
        filled = os.path.join(tmpdir, stem + '_filled.kicad_pcb')
        # 3rd arg: py_router dir, so the script can import kicad_exact_fill
        # for the net re-pin (LoadBoard flips netcodes over stale fills).
        r = run_child([kpy, script, staged, filled,
                       os.path.dirname(os.path.abspath(__file__))],
                      timeout=timeout, env=pcbnew_env())
        if 'REFILL_OK' in (r.stdout or '') and os.path.isfile(filled):
            return filled, r
        if 'REFILL_FAIL' not in (r.stdout or ''):
            return None, r              # (it loaded the board and failed later)
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if cli is None:
        return None, r
    r = _refill_by_cli(cli, staged, timeout)
    if r.returncode != 0:
        return None, r
    if kpy is not None:
        _LATER_FORMATS.add(file_format)
    return staged, r


def _refill_by_cli(cli: str, staged: str, timeout: int):
    """The STAGED board's pours filled, in place, by `kicad-cli pcb drc
    --refill-zones --save-board` (KiCad 10 and later): the finished process.
    On every board tried it gives the polygons pcbnew gives. All its checks
    but the one for open links are off.
    The stored fills go first: as KiCad loads a board it gives copper that
    touches one the pour's own net (`repin_netcodes_from_file`)."""
    from kicad_oracle import check_env, quiet_checks
    with open(staged, encoding='utf-8') as f:
        text = f.read()
    with open(staged, 'w', encoding='utf-8') as f:
        f.write(_without_fills(text))
    quiet_checks(os.path.splitext(staged)[0] + '.kicad_pro')
    return run_child([cli, 'pcb', 'drc', '--refill-zones', '--save-board',
                      '--format', 'json', '-o', staged + '.json', staged],
                     timeout=timeout, env=check_env())


#: What Windows says of a process that ended before its first line: a library
#: that would not start, no memory, no room in the paging file (NTSTATUS)
NOT_STARTED = frozenset({0xC0000142, 0xC0000017, 0xC000012D})


def _not_started(rc: Optional[int]) -> bool:
    """whether a child with the exit code RC never came to the board it was
    given: the machine's fault of that moment, not the board's"""
    return (rc or 0) & 0xFFFFFFFF in NOT_STARTED


def refill_islands_ex(board_file: str, timeout: int = EXACT_FILL_TIMEOUT,
                      verbose: bool = False, project_from: str = None
                      ) -> Tuple[Optional[Dict[Tuple[str, str],
                                               List[List[Tuple[float, float]]]]],
                                 RefillStatus]:
    """({(net_name, layer): [island_polygon, ...]}, RefillStatus) from a KiCad
    refill of `board_file`. The islands are None whenever `status.ok` is False,
    and the status says WHICH of the six causes it was.

    The board is staged into a temp dir WITH its siblings -- the .kicad_pro,
    so the refill runs at the project's real netclasses (a bare board refills
    at stock rules and shrinks tight pours -- the phantom-divergence trap),
    and the .kicad_dru, whose custom rules move a pour too (#1494).
    Each (filled_polygon ...) block of the saved board is one connected
    island polygon (KiCad's fracture output), so island discovery is free.

    MEMOIZED on (board bytes, effective .kicad_pro and .kicad_dru) identity -- a
    refill is a pure function of those, and the plane-finalize pipeline
    (#562) refills the same unchanged file from several consumers
    (per-net fragility, the oracle's first round) at a pcbnew subprocess
    apiece. A file rewrite changes mtime_ns -> miss. Deep-copied on hit so
    a caller mutating its polygons cannot poison later consumers. And kept for
    the other processes of the run by those files' bytes, 16 bytes a point
    (`kicad_parser.kept`): a checker fills the board its step fills again to
    grade the pours.
    """
    if _no_kicad():
        return None, RefillStatus('no_kicad_python', 'and no kicad-cli')
    _mk = _refill_memo_key(board_file, project_from)
    # FAILURES are memoized too (audit finding): the memo used to store only
    # successes, so a board whose refill fails re-spawned a pcbnew subprocess
    # for every consumer and every oracle round -- the slowest possible way to
    # learn the same "no" repeatedly. Keyed on content like the success path,
    # so the next edit to the board retries for real.
    if _mk is not None and _mk in _REFILL_FAILED:
        return None, RefillStatus('memoised_failure')
    if _mk is not None and _mk in _REFILL_MEMO:
        return (_own_islands(_REFILL_MEMO[_mk][0]),
                _ok_status(_REFILL_MEMO[_mk][0], memo=True))
    from kicad_parser import _file_sha1, kept
    anew = []

    def fill():
        anew.append(_fill_anew(board_file, timeout, verbose, project_from, _mk))
        islands, _status, links = anew[0]
        return None if islands is None else (_packed(islands), links)
    got = kept(lambda: ('fill', _file_sha1(board_file), *(_file_sha1(_effective_sibling(board_file, ext, project_from)) for ext in _FILL_SIBLINGS)),
               fill, good=lambda got: got is not None)
    if got is not None and _mk is not None:
        if len(_REFILL_MEMO) >= _REFILL_MEMO_CAP:
            _REFILL_MEMO.pop(next(iter(_REFILL_MEMO)))
        _REFILL_MEMO[_mk] = got
    return anew[0][:2] if anew else (_own_islands(got[0]), _ok_status(got[0], memo=True))


def _fill_anew(board_file, timeout, verbose, project_from, _mk):
    """(refill_islands_ex's islands and status, the links left: `_links_told`), of KiCad started on the board"""
    tmpdir = tempfile.mkdtemp(prefix='exact_fill_')
    _t0 = time.monotonic()
    try:
        doing('KiCad fills the pours')
        for again in range(3):
            filled, r = _filled_copy(board_file, tmpdir, timeout, project_from, bare=True)
            if filled is not None or not _not_started(r.returncode):
                break
            print(f"  (KiCad did not start, exit code 0x{r.returncode & 0xFFFFFFFF:08X}"
                  f"{': once more' if again < 2 else ', three times: its fill is not asked here'})", flush=True)
            time.sleep(1.0 + again)
        if filled is None:
            _why = (r.stderr or '').strip()[-200:]
            if verbose:
                print(f"  (exact-fill refill failed: rc={r.returncode} {_why})")
            if _mk is not None and not _not_started(r.returncode):
                if len(_REFILL_FAILED) >= _REFILL_MEMO_CAP:
                    _REFILL_FAILED.clear()
                _REFILL_FAILED.add(_mk)
            return None, RefillStatus('refill_failed',
                                      f'rc={r.returncode} {_why}'.strip(),
                                      time.monotonic() - _t0), None
        doing("reading KiCad's fill")
        with open(filled, 'r', encoding='utf-8') as f:
            text = f.read()
        links = _links_told(r, filled)
    except subprocess.TimeoutExpired:
        # A TIMEOUT is not remembered as a failure: it is a budget verdict,
        # not a property of the board, and a later step may legitimately have
        # more headroom. (The kicad-cli twin used to keep a module-global
        # _ORACLE_TIMED_OUT for that; #713 replaced it with a call-scoped
        # set, for the same reason this arm records nothing.)
        _dt = time.monotonic() - _t0
        if verbose:
            print(f"  (exact-fill refill timed out after {_dt:.0f}s)")
        return None, RefillStatus('timeout',
                                  f'limit {timeout}s', _dt), None
    except Exception as e:
        if verbose:
            print(f"  (exact-fill unavailable: {e})")
        if _mk is not None:
            if len(_REFILL_FAILED) >= _REFILL_MEMO_CAP:
                _REFILL_FAILED.clear()
            _REFILL_FAILED.add(_mk)
        return None, RefillStatus('error', f'{type(e).__name__}: {e}',
                                  time.monotonic() - _t0), None
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
    _out = parse_filled_islands(text)
    return _out, _ok_status(_out, time.monotonic() - _t0), links


#: whether the pcbnew at hand has refused `refill_changed` in this process: KiCad 9's
_CHANGED_NOT_HERE: List[bool] = []


def refill_changed(staged: str, grounds, after: str, was: Dict[str, str] = None, look=(), hold: bool = False,
                   every: bool = False, out: Dict[str, dict] = None, links: bool = False, save: str = None,
                   timeout: int = 1800):
    """KiCad's fill of the board STAGED, whose project and rules stand beside
    it and which no one is given, where some of its pours have their fill
    already: ({a pour's uuid: (its net, its fill, True)}, in the order of
    KiCad's writer; how many links are missing, None where LINKS does not ask;
    whether LOOSE below holds), or None where no pcbnew of KiCad 10 answers.

    A fill is [(layer, loose, (N, 2) array of an outline)], None for a pour
    that has the one it had. LOOSE: a field of a pour of the nets GROUNDS that
    hangs on no pad, and which KiCad leaves out of its own fill (said for good
    only where all the grounds are filled at once: KiCad does not see on what
    else a field may hang).

    WAS {uuid: the file it is filled in}, one this wrote AFTER an earlier call.
    LOOK: of those the ones something may have changed in since: filled anew,
    and what lies under them if they have changed, but for the grounds with
    HOLD. EVERY: a pour under a loose field of a ground stands beside that, as
    if the field stayed; False in the place of True tells which do. AFTER: the
    file to write, with every field, where a pour was filled anew; SAVE: one
    for KiCad's check. OUT {uuid: {layer: [numbers]}}: the outlines of the
    pours in WAS that KiCad would leave out, which neither has nor LINKS
    counts. `_CHANGED_SCRIPT` has how."""
    import numpy as np
    kpy = find_kicad_python()
    if kpy is None or _CHANGED_NOT_HERE:
        return None
    folder = os.path.dirname(staged)
    script, ask, pieces = (os.path.join(folder, n) for n in ('changed.py', 'changed.json', 'changed.txt'))
    with open(script, 'w', encoding='utf-8') as f:
        f.write(_CHANGED_SCRIPT)
    with open(ask, 'w', encoding='utf-8') as f:
        json.dump({'board': staged, 'grounds': sorted(grounds), 'was': was or {}, 'look': sorted(look), 'hold': hold, 'every': every, 'out': out or {},
                   'pieces': pieces, 'links': links, 'save': save, 'after': after}, f)
    try:
        r = run_child([kpy, script, ask], timeout=timeout, env=pcbnew_env())
    except subprocess.TimeoutExpired:
        return None
    if 'CHANGED_NOT_HERE' in (r.stdout or ''):
        _CHANGED_NOT_HERE.append(True)
    if 'REFILL_OK' not in (r.stdout or ''):
        return None
    its: Dict[str, tuple] = {}
    with open(pieces, encoding='utf-8') as f:
        for line in f:
            if line.startswith('['):
                uid, net, fresh, sure = json.loads(line)
                its[uid] = net, [] if fresh else None, sure
            else:
                layer, loose, xy = line.split('\t')
                its[uid][1].append((layer, loose == '1', np.fromstring(xy, np.int64, sep=' ').reshape(-1, 2) / 1e6))
    os.remove(pieces)
    return its, _links_told(r, staged), 'MARKED 1' in r.stdout


def write_filled_board(board_file: str, dst_file: str,
                       timeout: int = EXACT_FILL_TIMEOUT,
                       verbose: bool = False,
                       project_from: str = None,
                       baseline_file: str = None) -> RefillStatus:
    """Write a FILLED copy of `board_file` to `dst_file` (#910).

    The save is KiCad's, so a board older than KiCad 10 comes back in KiCad
    10's file format, with an explicit `(capping no) (filling no)` on every
    via. Those tokens are undone and the vias in a pad or paste opening are
    declared Type VII (#1367, `fab_notes.reconcile_resaved_via_protection`);
    `baseline_file` is the board BEFORE the routing that made `board_file`,
    whose own vias under solder keep what it gave them. What was done rides
    in the returned status's `via_protection`.

    The routed deliverable carries zone OUTLINES with no `(filled_polygon ...)`
    -- `kicad_writer` writes the `(fill yes ...)` properties and nothing in the
    plane path ever writes a fill. Opened in KiCad before a refill, or graded
    by `kicad-cli pcb drc` WITHOUT `--refill-zones`, such a board reports
    plane-net opens that are not real: measured on run 25's routed.kicad_pcb,
    5 unconnected (all GND) without the flag and 0 with it.

    Same machinery as `refill_islands_ex` -- KiCad's own ZONE_FILLER through
    its bundled python, or kicad-cli where that has no pcbnew (KiCad 11, and
    the copy is then in that KiCad's file format) -- except that the filled
    board is the PRODUCT rather than a temp file the reader is parsed out of
    and deleted.

    The save is `aSkipSettings=True`, for the reason `headless_plan` documents:
    a plain `pcbnew.SaveBoard` rewrites the project from KiCad's in-memory
    (pre-stamp, possibly pre-migration) view -- deleting every non-Default net
    class -- and aborts the process outright on a pre-KiCad-10 project. Note
    what that does NOT do here: the fill runs in a temp dir on a STAGED copy,
    so the caller's destination `.kicad_pro` is never in reach either way.
    The caller's own net-class audit is the check that this stayed true, not a
    restatement of it.

    The caller is responsible for the sibling files at `dst_file` (use
    `copy_board.copy_board` first); this writes ONLY the board.

    Returns a `RefillStatus`; `dst_file` is untouched unless `.ok`.
    """
    if _no_kicad():
        return RefillStatus('no_kicad_python', 'and no kicad-cli')
    tmpdir = tempfile.mkdtemp(prefix='fill_delivery_')
    _t0 = time.monotonic()
    try:
        filled, r = _filled_copy(board_file, tmpdir, timeout, project_from)
        if filled is None:
            _why = (r.stderr or '').strip()[-200:]
            if verbose:
                print(f"  (fill-for-delivery failed: rc={r.returncode} {_why})")
            return RefillStatus('refill_failed',
                                f'rc={r.returncode} {_why}'.strip(),
                                time.monotonic() - _t0)
        # The record a step left on the board: KiCad 10.0.7 and later drop it
        # as they save (#1906), and only the pcbnew script puts it back itself.
        from tool_records import board_namespace, write_board_namespace
        _record = board_namespace(board_file)
        if _record and board_namespace(filled) != _record:
            write_board_namespace(filled, _record)
        # The re-save is KiCad 10's: undo the migration's explicit via tokens
        # and declare Type VII where it is owed (#1367). Done on the temp
        # copy, so a failure here never touches the destination.
        via_rec = None
        try:
            from fab_notes import reconcile_resaved_via_protection
            via_rec = reconcile_resaved_via_protection(
                board_file, filled, baseline_file, quiet=not verbose)
        except Exception as e:  # noqa: BLE001 -- the fill itself succeeded
            if verbose:
                print(f"  (via protection after the re-save not reconciled: "
                      f"{type(e).__name__}: {e})")
        # Written only once the refill succeeded, so a failure never leaves a
        # half-written deliverable behind.
        shutil.copyfile(filled, dst_file)
    except subprocess.TimeoutExpired:
        _dt = time.monotonic() - _t0
        if verbose:
            print(f"  (fill-for-delivery timed out after {_dt:.0f}s)")
        return RefillStatus('timeout', f'limit {timeout}s', _dt)
    except Exception as e:
        if verbose:
            print(f"  (fill-for-delivery unavailable: {e})")
        return RefillStatus('error', f'{type(e).__name__}: {e}',
                            time.monotonic() - _t0)
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)
    return RefillStatus('ok', '', time.monotonic() - _t0, via_rec)


def parse_filled_islands(text: str
                         ) -> Dict[Tuple[str, str],
                                   List[List[Tuple[float, float]]]]:
    """Parse (zone ...)/(filled_polygon ...) blocks of saved board text into
    {(net_name, layer): [island_polygon, ...]}. Net resolution: the zone's
    net_name token when present (KiCad <=9 keeps it), else the numeric
    (net N) mapped through the file's net table / item net names."""
    id_to_name: Dict[int, str] = {}
    for m in re.finditer(r'\(net\s+(\d+)\s+"((?:[^"\\]|\\.)*)"\)', text):
        id_to_name[int(m.group(1))] = m.group(2)
    out: Dict[Tuple[str, str], List[List[Tuple[float, float]]]] = {}
    pos = 0
    while True:
        z = text.find('(zone', pos)
        if z < 0:
            break
        block, pos = _balanced_block(text, z)
        head = block[:block.find('(filled_polygon')] \
            if '(filled_polygon' in block else block
        nm = _NET_NAME_RE.search(head) or _NET_STR_RE.search(head)
        net_name = nm.group(1) if nm else None
        if net_name is None:
            ni = _NET_ID_RE.search(head)
            if ni:
                net_name = id_to_name.get(int(ni.group(1)))
        if not net_name:
            continue
        fp_pos = 0
        while True:
            fp = block.find('(filled_polygon', fp_pos)
            if fp < 0:
                break
            fp_block, fp_pos = _balanced_block(block, fp)
            lm = _LAYER_RE.search(fp_block)
            if not lm:
                continue
            poly = [(float(a), float(b))
                    for a, b in _XY_RE.findall(fp_block)]
            if len(poly) >= 3 \
                    and _polygon_area(poly) >= _MIN_ISLAND_AREA_MM2:
                out.setdefault((net_name, lm.group(1)), []).append(poly)
    return out


def point_in_poly(x: float, y: float,
                  poly: List[Tuple[float, float]]) -> bool:
    """Even-odd ray cast."""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xc:
                inside = not inside
    return inside


# The most (edge, point) pairs points_in_poly works out at once: 8 MB per
# float64 array, however large the island or the batch.
_PIP_CHUNK_ELEMS = 1 << 20


def points_in_poly(xs, ys, poly: List[Tuple[float, float]]):
    """`point_in_poly` over many points at once: a numpy bool array, element
    k equal to point_in_poly(xs[k], ys[k], poly) bit for bit (same float64
    operations in the same order, `<` on the boundary as there).

    An edge is crossed by the points between the heights of its two ends
    alone, the lower one's among them: with the points in the order of their
    height those stand side by side, and only they are worked out, a hundredth
    of all pairs on a pour of fifty thousand corners. In chunks of about
    _PIP_CHUNK_ELEMS pairs, so peak memory stays bounded."""
    import numpy as np
    X = np.asarray(xs, dtype=float).reshape(-1)
    Y = np.asarray(ys, dtype=float).reshape(-1)
    out = np.zeros(X.size, dtype=bool)
    if X.size == 0 or len(poly) == 0:
        return out
    pv = np.asarray(poly, dtype=float).reshape(-1, 2)
    x1, y1 = pv[:, 0], pv[:, 1]
    x2, y2 = np.roll(x1, -1), np.roll(y1, -1)
    if np.isnan(y1).any():
        # (NaN > y is false: an edge from there to a point above y crosses it)
        return np.array([point_in_poly(x, y, poly) for x, y in zip(X.tolist(), Y.tolist())], dtype=bool)
    order = np.argsort(Y, kind='stable')            # (NaN last, on no edge)
    X, Y = X[order], Y[order]
    first, last = (np.searchsorted(Y, f(y1, y2), 'left') for f in (np.minimum, np.maximum))
    on = np.nonzero(last > first)[0]
    first, many = first[on], (last - first)[on]
    x1, y1, dx, dy = x1[on], y1[on], (x2 - x1)[on], (y2 - y1)[on]
    ends, turns, lo = np.cumsum(many), np.zeros(X.size, dtype=np.int64), 0
    while lo < len(on):
        hi = max(lo + 1, int(np.searchsorted(ends, (ends[lo - 1] if lo else 0) + _PIP_CHUNK_ELEMS, 'right')))
        n = many[lo:hi]
        e = np.repeat(np.arange(lo, hi), n)
        k = np.arange(len(e)) - np.repeat(np.cumsum(n) - n, n) + first[e]
        xc = x1[e] + (Y[k] - y1[e]) * dx[e] / dy[e]
        turns += np.bincount(k[X[k] < xc], minlength=X.size)
        lo = hi
    out[order] = (turns & 1) == 1
    return out


#: Two fills of one net this near each other (mm) touch: the filler ends one
#: on the other's edge, to its own rounding.
_ABUT_MM = 0.002


def abutting_islands(islands):
    """[(a, b)]: the pairs of `islands` ([(layer, polygon)], one net's) whose
    outlines touch on one layer. Where two pours of a net meet, KiCad ends
    the one's fill on the edge of the other's and joins them; no island holds
    a point of the other. Outlines that touch have a corner of one on an edge
    of the other, so the corners near the other's box are measured."""
    import numpy as _np
    P = [_np.asarray([q[:2] for q in poly], dtype=float) for _l, poly in islands]
    lo = [p.min(axis=0) - _ABUT_MM for p in P]
    hi = [p.max(axis=0) + _ABUT_MM for p in P]

    def corner_on_edge(c, p, l, h):
        c = c[((c >= l) & (c <= h)).all(axis=1)]
        if not len(c):
            return False
        a, b = p, _np.roll(p, -1, axis=0)
        cl, ch = c.min(axis=0) - _ABUT_MM, c.max(axis=0) + _ABUT_MM
        k = ((_np.maximum(a, b) >= cl) & (_np.minimum(a, b) <= ch)).all(axis=1)
        a, d = a[k], b[k] - a[k]
        l2 = (d ** 2).sum(axis=1)
        for i in range(0, len(c), 256):
            v = c[i:i + 256, None, :] - a[None, :, :]
            s = _np.clip((v * d).sum(axis=2) / _np.where(l2 > 0, l2, 1.0), 0.0, 1.0)
            if (((v - s[:, :, None] * d) ** 2).sum(axis=2) <= _ABUT_MM ** 2).any():
                return True
        return False

    by_layer: dict = {}
    for i, (layer, _p) in enumerate(islands):
        by_layer.setdefault(layer, []).append(i)
    out = []
    for idx in by_layer.values():
        L, H = _np.array([lo[i] for i in idx]), _np.array([hi[i] for i in idx])
        for k, i in enumerate(idx):
            for m in _np.flatnonzero(((L[k + 1:] <= H[k]) & (H[k + 1:] >= L[k])
                                      ).all(axis=1)).tolist():
                j = idx[k + 1 + m]
                l, h = _np.maximum(lo[i], lo[j]), _np.minimum(hi[i], hi[j])
                if corner_on_edge(P[i], P[j], l, h) \
                        or corner_on_edge(P[j], P[i], l, h):
                    out.append((i, j))
    return out


def exact_clusters(pcb_data, net_id: int, islands,
                   tolerance: float = 0.06, held: dict = None,
                   points: bool = True):
    """Deterministic KiCad-truth connectivity clusters for one net.

    THE ORACLE REPLACEMENT (#490): kicad-cli DRC's connectivity is
    nondeterministic (threaded refill/ratsnest -- rp2040 gave three
    different unconnected-item reports on one unchanged board; orangecrab's
    repair graded 103/65/92 across identical-input runs because the welds
    chased a different report each round). pcbnew's ZONE_FILLER itself is
    measured-deterministic (3x byte-identical island signatures on both
    boards), so KiCad's fill truth + a deterministic union-find gives the
    same verdict every run -- and hands back real cluster geometry for
    strapping instead of ratsnest anchor names.

    `islands` = the net's exact filled_polygon list as [(layer, poly), ...]
    (from refill_islands); two that touch on a layer are one
    (abutting_islands). Copper components come from kicad_oracle's
    authoritative _net_track_components (no fill credit); an island joins a
    component when the copper of any of its segments or vias on the island's
    layer touches the island polygon, anywhere along it, as KiCad joins them
    (a via's ring over the pour's edge, a track across an island); pads join
    every component that touches their copper on a shared layer, and directly
    join islands whose polygon contains them on one.

    `held`: a caller's dict that asks the same net over the same `islands` with
    other tracks again: what of the answer no track is part of (which islands
    touch, which of them each pad stands on) is kept in it. POINTS: whether
    the samples of the islands' edges are wanted, a fifth of the work.

    Returns clusters largest-first, each
      {'islands': [idx...], 'pads': [Pad...], 'points': [(x, y, layer)...],
       'copper_points': [(x, y, layer)...], 'has_pads': bool}.
    `points` holds the islands' edge samples and the copper's points;
    `copper_points` only the pads, track ends and vias -- a fill EDGE point
    is not a legal start for a track, a copper point is.
    len(clusters) > 1 => KiCad demands links.
    """
    import math as _m
    from kicad_oracle import _net_track_components
    from kicad_parser import pad_is_plated_through

    comps = _net_track_components(pcb_data, net_id)
    comp_of_seg, comp_of_via, segs, vias, _ = comps
    # _net_track_components returns EMPTY comp lists when the net has no
    # segments (via-only nets) and None entries for vias the graph did not
    # place -- give every such item its own component identity.
    if len(comp_of_seg) != len(segs):
        comp_of_seg = ['s%d' % i for i in range(len(segs))]
    if len(comp_of_via) != len(vias):
        comp_of_via = ['v%d' % j for j in range(len(vias))]
    comp_of_via = [r if r is not None else 'v%d' % j
                   for j, r in enumerate(comp_of_via)]
    pads = list(pcb_data.pads_by_net.get(net_id, []))

    parent: dict = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    import numpy as _np
    from geometry_utils import segment_to_segment_distance, via_on_layer
    _edges_cache = {}

    def _edges_near(ii, x0, y0, x1, y1):
        """The edges (ax, ay, bx, by) of island `ii` whose box meets the box."""
        if ii not in _edges_cache:
            a = _np.asarray(islands[ii][1], float)
            b = _np.roll(a, -1, axis=0)
            _edges_cache[ii] = (_np.hstack([a, b]), _np.minimum(a, b),
                                _np.maximum(a, b), a.min(axis=0), a.max(axis=0))
        ab, lo, hi, plo, phi = _edges_cache[ii]
        if x1 < plo[0] or x0 > phi[0] or y1 < plo[1] or y0 > phi[1]:
            return []
        return ab[(hi[:, 0] >= x0) & (lo[:, 0] <= x1)
                  & (hi[:, 1] >= y0) & (lo[:, 1] <= y1)].tolist()

    def _island_touches_pad(ii, p, reach):
        # (the island's edges near the pad, each measured exactly against the
        # pad's copper)
        from check_drc import segment_pad_gap
        px, py = p.global_x, p.global_y
        return any(segment_pad_gap(*e, p) <= tolerance for e in _edges_near(
            ii, px - reach, py - reach, px + reach, py + reach))

    def _island_touches_track(ii, x0, y0, x1, y1, width):
        # (a via is a track of no length. What overlaps, not what comes near)
        r = width / 2.0 - 1e-6
        return any(segment_to_segment_distance(x0, y0, x1, y1, *e) < r
                   for e in _edges_near(ii, min(x0, x1) - r, min(y0, y1) - r,
                                        max(x0, x1) + r, max(y0, y1) + r))

    # Island <-> copper components: a segment or a via joins an island on a
    # layer of its own that its copper touches. One points_in_poly call per
    # island tests the ends of the layer's segments and the centres of its
    # vias together; what has neither inside is measured against the edges.
    segs_by_layer: dict = {}
    for i, s in enumerate(segs):
        segs_by_layer.setdefault(s.layer, []).append(i)
    vias_by_layer = {l: [j for j, v in enumerate(vias) if via_on_layer(v, l)]
                     for l in {l for l, _p in islands}}
    layer_pts: dict = {}
    for ii, (layer, poly) in enumerate(islands):
        inode = ('i', ii)
        parent.setdefault(inode, inode)
        if layer not in layer_pts:
            its = ([(comp_of_seg[i], segs[i].start_x, segs[i].start_y, segs[i].end_x, segs[i].end_y, segs[i].width) for i in segs_by_layer.get(layer, [])]
                   + [(comp_of_via[j], vias[j].x, vias[j].y, vias[j].x, vias[j].y, vias[j].size) for j in vias_by_layer[layer]])
            at = _np.array([c[1:] for c in its], dtype=float).reshape(-1, 5)
            r = (at[:, 4] / 2.0 - 1e-6)[:, None]
            layer_pts[layer] = its, at, _np.minimum(at[:, :2], at[:, 2:4]) - r, _np.maximum(at[:, :2], at[:, 2:4]) + r
        its, at, lo, hi = layer_pts[layer]
        if not its:
            continue
        ins = points_in_poly(_np.concatenate([at[:, 0], at[:, 2]]), _np.concatenate([at[:, 1], at[:, 3]]), poly)
        ins = ins[:len(its)] | ins[len(its):]
        for k in _np.nonzero(ins)[0].tolist():
            union(inode, ('c', its[k][0]))
        # (only what comes near its box can touch it)
        q = _np.asarray(poly, float)[:, :2]
        for k in _np.nonzero(~ins & (hi >= q.min(axis=0)).all(axis=1) & (lo <= q.max(axis=0)).all(axis=1))[0].tolist():
            c, *track = its[k]
            if find(('c', c)) != find(inode) and _island_touches_track(ii, *track):
                union(inode, ('c', c))
    held = {} if held is None else held
    if 'abut' not in held:
        held['abut'] = abutting_islands(islands)
    for ia, ib in held['abut']:
        union(('i', ia), ('i', ib))

    # EVERY copper component a pad touches is joined to it. The lookup this
    # was (_cluster_points at the pad's centre) names the first one found, so
    # a through pad with a track on each of two layers held one of them, and
    # which one followed the order the tracks were listed in.
    from check_drc import point_to_pad_distance, segment_pad_gap
    from geometry_utils import point_to_segment_distance
    _sx, _sy, _ex, _ey, _sw = (
        _np.array([getattr(s, a) for s in segs], dtype=float)
        for a in ('start_x', 'start_y', 'end_x', 'end_y', 'width'))
    _vx, _vy, _vs = (_np.array([getattr(v, a) for v in vias], dtype=float)
                     for a in ('x', 'y', 'size'))
    # (the net's own filled shapes, each with the component of its outline)
    from pcb_modification import own_fill_shapes
    _outline = {(id(getattr(s, 'graphic_ring', None)), s.layer): comp_of_seg[i]
                for i, s in enumerate(segs)}
    _shapes = [(f, _outline[id(f.ring), f.layer]) for f in own_fill_shapes(segs)]

    def _pad_roots(p, every_layer):
        # Touch: the pad's centre on a track or in a via, or a track's end or
        # a via reaching the pad's COPPER, each within `tolerance`, or a track
        # over that copper between its ends, or a filled shape the pad lies in.
        # Never within the pad's half-size: that circle reached copper that
        # does not touch the pad, a long finger a via 1.40 mm off its copper,
        # and the net read whole where KiCad grades it open.
        px, py = p.global_x, p.global_y
        reach = _m.hypot(p.size_x, p.size_y) / 2.0 + tolerance
        roots = []
        far = reach + _sw / 2.0
        for i in _np.nonzero(
                (_np.minimum(_sx, _ex) - far <= px)
                & (_np.maximum(_sx, _ex) + far >= px)
                & (_np.minimum(_sy, _ey) - far <= py)
                & (_np.maximum(_sy, _ey) + far >= py))[0].tolist():
            s, lim = segs[i], segs[i].width / 2.0 + tolerance
            if not every_layer and s.layer not in p.layers:
                continue
            ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
            if point_to_segment_distance(px, py, *ends[0], *ends[1]) <= lim \
                    or any(point_to_pad_distance(x, y, p) <= lim
                           for x, y in ends) \
                    or segment_pad_gap(*ends[0], *ends[1], p) < s.width / 2.0 - 1e-6:
                roots.append(comp_of_seg[i])
        for j in _np.nonzero(_np.hypot(_vx - px, _vy - py)
                             <= reach + _vs / 2.0)[0].tolist():
            v, lim = vias[j], vias[j].size / 2.0 + tolerance
            if not every_layer and not any(via_on_layer(v, l) for l in p.layers
                                           if l.endswith('.Cu')):
                continue
            if _m.hypot(v.x - px, v.y - py) <= lim \
                    or point_to_pad_distance(v.x, v.y, p) <= lim:
                roots.append(comp_of_via[j])
        roots += [c for f, c in _shapes
                  if (every_layer or f.layer in p.layers) and f.contains(px, py)]
        # An unplated hole has no copper to join two of them with.
        return roots[:1] if getattr(p, 'pad_type', '') == 'np_thru_hole' \
            else roots

    # Pads <-> copper (`_pad_roots`) and pads <-> islands (containment on a
    # shared layer / plated barrel).
    _boxes = _np.array([(*_np.min(poly, axis=0)[:2], *_np.max(poly, axis=0)[:2])
                        for _l, poly in islands], dtype=float).reshape(-1, 4)
    _middle = None                 # (which of the pads' middles each island holds)
    for p_n, p in enumerate(pads):
        pnode = ('p', id(p))
        parent.setdefault(pnode, pnode)
        _th = pad_is_plated_through(p)
        for root in _pad_roots(p, _th or '*.Cu' in p.layers):
            if root is not None:
                union(pnode, ('c', root))
        # Pad <-> island: NEVER by center containment alone -- a
        # thermal-relief connection excludes the pad area from the filled
        # polygon (the spokes land on the pad ring), so the center tests
        # OUTSIDE the fill. Touch = the island's BOUNDARY within `tolerance`
        # of the pad's COPPER, measured on the pad's own shape
        # (check_drc.segment_pad_gap over the island's edges near it): a
        # spoke's end lies on the pad, the relief gap and a NONE pad's
        # clearance lie beyond it. Measured from the pad's bounding CIRCLE
        # (half its longer side), a 2.8 x 0.74 mm header finger reached the
        # fill islands round its neighbours 1.27 mm away: its own island,
        # cut off by the tracks between the fingers, read as joined, and the
        # oracle asked no link for a pad KiCad grades open (the #346 class,
        # pad <-> island).
        if ('on', id(p)) not in held:
            _pr = max(p.size_x, p.size_y) / 2.0 + tolerance
            if _middle is None:
                _middle = [points_in_poly([q.global_x for q in pads], [q.global_y for q in pads], poly) for _l, poly in islands]
            _by = _np.nonzero((_boxes[:, 0] - _pr <= p.global_x) & (p.global_x <= _boxes[:, 2] + _pr)
                              & (_boxes[:, 1] - _pr <= p.global_y) & (p.global_y <= _boxes[:, 3] + _pr))[0].tolist()
            held['on', id(p)] = [
                ii for ii in _by
                if (_th or '*.Cu' in p.layers or islands[ii][0] in p.layers)
                and (_middle[ii][p_n] or _island_touches_pad(ii, p, _pr))]
        for ii in held['on', id(p)]:
            union(pnode, ('i', ii))

    # Pad <-> pad: copper-overlap union (the dual-pad / castellated class).
    # Two same-net pads whose copper physically overlaps are one cluster
    # even when neither touches a track or island on its OWN layers -- a
    # via-in-pad footprint (0.9mm SMD pad + 0.3mm TH sibling 0.25mm away)
    # otherwise yields one manufactured link per pad pair: dilemma graded
    # 141 phantom links and the oracle welded every one (286s, ~420 junk
    # segments) while kicad-cli's own connectivity reported the copper
    # connected. Shape-accurate test (#346: bounding circles
    # false-connect); the center-distance prefilter keeps it O(near
    # pairs); NPTH pads have no copper to touch (#328). Physical (#1157):
    # pads 15 um apart are two clusters to KiCad, so they are two here.
    from check_connected import _pads_join
    from net_queries import expand_pad_layers as _epl
    _cu_layers = pcb_data.board_info.copper_layers
    _cupads = [p for p in pads
               if getattr(p, 'pad_type', '') != 'np_thru_hole']

    def _shares_cu(pi, pj):
        if pad_is_plated_through(pi) or pad_is_plated_through(pj):
            return True
        return bool(set(_epl(pi.layers, _cu_layers))
                    & set(_epl(pj.layers, _cu_layers)))

    for i in range(len(_cupads)):
        pi = _cupads[i]
        _ri = max(pi.size_x, pi.size_y) / 2.0
        for j in range(i + 1, len(_cupads)):
            pj = _cupads[j]
            _reach = _ri + max(pj.size_x, pj.size_y) / 2.0 + tolerance
            if abs(pi.global_x - pj.global_x) > _reach \
                    or abs(pi.global_y - pj.global_y) > _reach:
                continue
            if _shares_cu(pi, pj) and _pads_join(pi, pj, tolerance):
                union(('p', id(pi)), ('p', id(pj)))

    # Every copper component gets a node even if it touched nothing.
    for r in set(comp_of_seg) | set(comp_of_via):
        parent.setdefault(('c', r), ('c', r))

    clusters: dict = {}

    def bucket(root):
        return clusters.setdefault(root, {'islands': [], 'pads': [],
                                          'points': [], 'copper_points': [],
                                          'has_pads': False})

    for ii, (layer, poly) in enumerate(islands):
        c = bucket(find(('i', ii)))
        c['islands'].append(ii)
        c['points'].extend((x, y, layer)
                           for x, y in (sample_poly_edges(poly, cap=800) if points else ()))
    for p in pads:
        c = bucket(find(('p', id(p))))
        c['pads'].append(p)
        c['has_pads'] = True
        cu = [l for l in p.layers if l.endswith('.Cu')]
        c['copper_points'].append((p.global_x, p.global_y, cu[0] if cu else None))
    for i, s in enumerate(segs):
        c = bucket(find(('c', comp_of_seg[i])))
        c['copper_points'].append((s.start_x, s.start_y, s.layer))
        c['copper_points'].append((s.end_x, s.end_y, s.layer))
    for j, v in enumerate(vias):
        c = bucket(find(('c', comp_of_via[j])))
        c['copper_points'].append((v.x, v.y, None))
    for c in clusters.values():
        c['points'].extend(c['copper_points'])
    return sorted(clusters.values(), key=lambda c: -len(c['points']))


def nearest_pair(pa_pts, pb_pts, same_layer_within: float = 3.0):
    """Nearest-approach pair between two point sets (items indexable as
    (x, y, layer[, ...])); returns (pa, pb) or (None, None).

    FULL point sets via KD-tree (#648): the old O(n*m) scan in
    exact_unconnected capped the primary cluster at its first 1500 points --
    island-ordered, so on the #589 champion the true 0.036mm gap to a
    mid-list island sat beyond the cap and the link anchored at a 1.34mm
    pair two ball-columns west; every downstream weld then fought the wrong
    corridor.

    LAYER-AWARE: the global nearest is often a CROSS-LAYER overlap
    (distance ~0 where two layers' fills interpenetrate) whose only bond is
    a via -- frequently infeasible in the very pocket that isolated the
    cluster -- while a nearby same-layer gap takes a plain track weld.
    Prefer a same-layer pair within `same_layer_within` mm; layer None
    (via points) matches any layer."""
    import numpy as _np
    from scipy.spatial import cKDTree as _KD
    if not pa_pts or not pb_pts:
        return None, None
    aa = _np.asarray([(p[0], p[1]) for p in pa_pts])
    bb = _np.asarray([(p[0], p[1]) for p in pb_pts])
    dq, jq = _KD(bb).query(aa, k=1)
    i = int(_np.argmin(dq))
    best = (pa_pts[i], pb_pts[int(jq[i])])
    lay_best = None
    for L in sorted({p[2] for p in pa_pts if len(p) > 2 and p[2]}):
        ai = [k for k, p in enumerate(pa_pts)
              if len(p) > 2 and (p[2] == L or p[2] is None)]
        bi = [k for k, p in enumerate(pb_pts)
              if len(p) > 2 and (p[2] == L or p[2] is None)]
        if not ai or not bi:
            continue
        dq2, jq2 = _KD(bb[bi]).query(aa[ai], k=1)
        k2 = int(_np.argmin(dq2))
        d2 = float(dq2[k2])
        if lay_best is None or d2 < lay_best[0]:
            lay_best = (d2, pa_pts[ai[k2]], pb_pts[bi[int(jq2[k2])]])
    if lay_best is not None and lay_best[0] <= same_layer_within:
        return lay_best[1], lay_best[2]
    return best


def exact_unconnected(board_file: str, net_names=None, pcb_data=None,
                      verbose: bool = False, project_from: str = None,
                      clusters_out: Dict[str, list] = None,
                      islands_out: Dict[str, list] = None):
    """Drop-in DETERMINISTIC replacement for kicad_oracle.kicad_unconnected:
    [(net, (x, y, layer|None, kind), (x, y, layer|None, kind)), ...] --
    one link per secondary cluster, anchored at the true nearest-approach
    pair between that cluster and the net's primary cluster (real strap
    geometry, not ratsnest item names). A cluster of fill alone, no pad, via
    or track on it, is no link. None when pcbnew is unavailable.

    Scope: nets in `net_names` get full island+copper clustering; every
    OTHER net with copper gets a cheap pad-less-component sweep so the
    debris pass keeps seeing stranded-fragment links (XTAL_O class).

    `clusters_out`, `islands_out`: dicts of the caller's, filled by net name
    with each scoped net's clusters (exact_clusters' list, the primary one
    first) and with the fill they were read from, [(layer, polygon), ...].
    """
    import math as _m
    # LIVE board first (#424 provider): the GUI applies each step's copper to
    # the in-memory board and only saves at the end, so `board_file` is the
    # ORIGINAL board mid-plan -- refilling it would price the oracle against a
    # board missing every step's copper. When pcb_data carries a provider it IS
    # the current board, so ask it. Same {(net, layer): [poly, ...]} shape.
    # (plane_fragility.py has consumed this provider since #424. The oracle
    # was MEANT to be the last consumer still insisting on a file, but it
    # never adopted this: all three of its call sites -- kicad_oracle's rounds
    # loop and its for-else refetch, and repair_planes -- still pass no
    # pcb_data, so from the oracle this branch is dead and every round pays a
    # file round-trip + pcbnew refill. Audit finding; left as-is rather than
    # wired blind, because the oracle mutates the board FILE between rounds
    # and a live provider would have to be re-derived each round to match.)
    provider = getattr(pcb_data, 'exact_fill_provider', None)
    if provider is not None:
        try:
            m = provider()
        except Exception as e:
            if verbose:
                print(f"  exact_unconnected: live fill provider failed ({e}); "
                      f"falling back to the file")
            m = refill_islands(board_file, verbose=verbose,
                               project_from=project_from)
    else:
        m = refill_islands(board_file, verbose=verbose,
                           project_from=project_from)
    if m is None:
        return None
    if pcb_data is None:
        from kicad_parser import parse_kicad_pcb
        pcb_data = parse_kicad_pcb(board_file)
    names = set(net_names or [])
    by_net: Dict[str, list] = {}
    for (net, layer), polys in m.items():
        by_net.setdefault(net, []).extend((layer, p) for p in polys)
    if islands_out is not None:
        islands_out.update(by_net)

    links = []

    _nearest = nearest_pair

    name_to_id = {net.name: nid for nid, net in pcb_data.nets.items()}
    for name in sorted(names):
        nid = name_to_id.get(name)
        if nid is None:
            continue
        cl = exact_clusters(pcb_data, nid, by_net.get(name, []))
        if clusters_out is not None:
            clusters_out[name] = cl
        if len(cl) <= 1:
            continue
        primary = cl[0]
        ppts = primary['points']
        for c in cl[1:]:
            if not c['copper_points']:
                continue    # bare fill: nothing on it to be joined, and
                #             KiCad asks for no link to it
            a, b = _nearest(c['points'], ppts)
            if a is None:
                continue
            kind_a = 'zone' if c['islands'] and not c['pads'] else \
                ('pad' if c['pads'] else 'track')
            links.append((name, (a[0], a[1], a[2], kind_a),
                          (b[0], b[1], b[2], 'zone'
                           if primary['islands'] else 'track')))

    # Debris sweep on every other net with copper: pad-less components.
    from kicad_oracle import _net_track_components
    # Each net's copper in board order, bucketed once: the sweep reads the
    # board and moves nothing, and a scan of every track per net was the
    # sweep's own cost on a board of many nets.
    segs_of: Dict[int, list] = {}
    for s in pcb_data.segments:
        segs_of.setdefault(s.net_id, []).append(s)
    vias_of: Dict[int, list] = {}
    for v in pcb_data.vias:
        vias_of.setdefault(v.net_id, []).append(v)
    for nid, net in pcb_data.nets.items():
        if not net.name or net.name in names:
            continue
        segs = segs_of.get(nid, [])
        vias = vias_of.get(nid, [])
        if not segs and not vias:
            continue
        pads = pcb_data.pads_by_net.get(nid, [])
        comps = _net_track_components(pcb_data, nid, net_copper=(segs, vias))
        comp_of_seg, comp_of_via, csegs, cvias, _cl2 = comps
        if not comp_of_seg and not comp_of_via:
            continue
        roots = set(comp_of_seg) | set(r for r in comp_of_via
                                       if r is not None)
        # A single-component net with NO pads demands nothing (one cluster,
        # no ratsnest). Debris semantics: a pad-less component matters when
        # the net ALSO has pads elsewhere (XTAL_O class) or splits into
        # multiple components.
        if len(roots) <= 1 and not pads:
            continue
        # A component with no pad within reach of any of its items is
        # debris-candidate; emit one self-link so the oracle's stranded-
        # fragment deletion can inspect it (it re-derives authoritatively).
        for root in sorted(roots, key=str):
            pts = []
            for i, s in enumerate(csegs):
                if comp_of_seg[i] == root:
                    # BOTH ends (audit, #659): a component whose only contact
                    # with a pad is at a segment's END was credited to nothing
                    # and, worse, a component whose START merely passed over a
                    # foreign-layer pad was credited to it.
                    pts.append((s.start_x, s.start_y, s.layer))
                    pts.append((s.end_x, s.end_y, s.layer))
            for j, v in enumerate(cvias):
                if j < len(comp_of_via) and comp_of_via[j] == root:
                    pts.append((v.x, v.y, None))
            if not pts:
                continue

            def _pad_reaches(p, x, y, lyr):
                """Could this pad actually TOUCH this point -- same layer,
                not just the same XY?

                The old test was pure XY, so an SMD pad on F.Cu credited a
                B.Cu component sitting under it. Measured on daisho:
                /ddr2/DM6's dead 3-segment B.Cu component starts at
                (124.50, 87.50), the centre of U1.AB9 -- an F.Cu-only SMD pad
                -- so has_pad was True, no link was emitted, and the
                authoritative deletion below never got to look at it. That is
                the fragment that then survived eleven chain steps.

                This filter only decides whether to ASK: the caller's
                _delete_stranded_link_fragment re-derives the verdict from the
                authoritative graph. So erring toward emitting costs one
                cheap check, while erring toward skipping loses the fragment
                for good -- the filter must be conservative in THAT
                direction."""
                if _m.hypot(p.global_x - x, p.global_y - y) > \
                        max(p.size_x, p.size_y) / 2.0 + 0.06:
                    return False
                if lyr is None:
                    return True      # via barrel: spans layers, any pad plausible
                from kicad_parser import pad_is_plated_through
                if pad_is_plated_through(p):
                    return True      # plated barrel ties every copper layer
                _pl = p.layers or ()
                return lyr in _pl or any(str(_l).startswith('*') for _l in _pl)

            has_pad = any(_pad_reaches(p, x, y, lyr)
                          for p in pads for x, y, lyr in pts)
            if not has_pad:
                x, y, lyr = pts[0]
                links.append((net.name, (x, y, lyr, 'track'),
                              (x, y, lyr, 'track')))
    return links


def rasterize_interior(poly: List[Tuple[float, float]],
                       window: Tuple[float, float, float, float],
                       step: float = 0.25, inset: float = 0.0,
                       edge_samples=None) -> List[Tuple[float, float]]:
    """Grid points inside `poly`, clipped to the `window` bbox, at least
    `inset` from the boundary (distance to `edge_samples`). Row-vectorized
    ray cast (numpy) -- pure-python point-in-poly over a window against a
    10k-vertex island polygon is prohibitive."""
    import numpy as np
    x0, y0, x1, y1 = window
    xs = np.arange(x0, x1 + step, step)
    ys = np.arange(y0, y1 + step, step)
    if not len(xs) or not len(ys):
        return []
    px = np.asarray([p[0] for p in poly])
    py = np.asarray([p[1] for p in poly])
    x2 = np.roll(px, -1)
    y2 = np.roll(py, -1)
    inside = np.zeros((len(xs), len(ys)), dtype=bool)
    for j, yv in enumerate(ys):
        mask = (py > yv) != (y2 > yv)
        if not mask.any():
            continue
        xc = px[mask] + (yv - py[mask]) * (x2[mask] - px[mask]) \
            / (y2[mask] - py[mask])
        cnt = (xs[:, None] < xc[None, :]).sum(axis=1)
        inside[:, j] = (cnt % 2) == 1
    ii, jj = np.nonzero(inside)
    pts = np.column_stack([xs[ii], ys[jj]])
    if inset > 0 and edge_samples is not None and len(pts):
        es = np.asarray([(p[0], p[1]) for p in edge_samples])
        keep = np.ones(len(pts), dtype=bool)
        chunk = 4000
        for i0 in range(0, len(pts), chunk):
            d2 = ((pts[i0:i0 + chunk, None, :] - es[None, :, :]) ** 2
                  ).sum(axis=2).min(axis=1)
            keep[i0:i0 + chunk] = d2 >= inset * inset
        pts = pts[keep]
    return [(float(x), float(y)) for x, y in pts]


def sample_poly_edges(poly: List[Tuple[float, float]], step: float = 0.25,
                      cap: int = 4000) -> List[Tuple[float, float]]:
    """Points along the polygon boundary every ~`step` mm (vertices always
    included), decimated to <= cap points."""
    import math
    pts: List[Tuple[float, float]] = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        pts.append((x1, y1))
        seg_len = math.hypot(x2 - x1, y2 - y1)
        for k in range(1, int(seg_len / step)):
            t = k * step / seg_len
            pts.append((x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
    if len(pts) > cap:
        stride = len(pts) // cap + 1
        pts = pts[::stride]
    return pts
