"""The exact geometry of a board's filled pours, as KiCad fills them.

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

So a board is filled here (`filled`) by our own fill (pour_fill, in Rust),
which lays the polygons KiCad lays, on any machine, with a KiCad or without.
Each filled_polygon is one connected island polygon -- island discovery comes
free with the geometry. What a board may hold that it does not read (a hatched
pour, a rule for spokes: `pour_fill.unread`) is said, and KiCad's own check
fills such a board where a kicad-cli of KiCad 10 or later is installed.

What asks for KiCad's python (`find_kicad_python`) needs pcbnew itself: the
plugin's installer, and what compares with it.
"""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Dict, List, NamedTuple, Optional, Tuple

import kicad_locate
from progress_stages import doing, run_child
from swig_compat import patch_swig_iterators as _patch_swig_iterators, pcbnew_env

# #795: repin_netcodes_from_file() walks board.GetTracks() in the pcbnew
# subprocess, which imports THIS module -- so the alias must be restored here
# too, not only via kicad_parser.
_patch_swig_iterators()

EXACT_FILL_TIMEOUT = 300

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


#: {what the fill hangs on: its islands}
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


#: Why an exact fill produced no islands. A CLOSED vocabulary (#713 item 4): each
#: is a fact about the board, and none about the machine it is filled on.
REFILL_REASONS = ('ok', 'memoised_failure', 'refill_failed', 'error')


class RefillStatus(NamedTuple):
    """Why `refill_islands_ex` returned the islands it did (or did not).

    `reason` is one of `REFILL_REASONS`; `ok` is the only one carrying
    islands. `detail` is a short free-text clause for the human line, never
    parsed. `elapsed_s`: how long it took.

    What goes on without a fill prints the reason, not just the symptom -- this
    is the channel that makes that possible. It is a return value rather than a
    module-global precisely because a module-global would reintroduce the
    run-history dependence #713 is about.
    """
    reason: str
    detail: str = ''
    elapsed_s: Optional[float] = None
    @property
    def ok(self) -> bool:
        return self.reason == 'ok'

    def why(self) -> str:
        """One clause naming the real cause, for a fallback notice."""
        base = {
            'ok': 'the pours were filled',
            'memoised_failure': ('the pours could already not be filled on these '
                                 'exact board+project bytes in this process'),
            'refill_failed': 'the pours could not be filled',
            'error': 'the board could not be read to fill its pours',
        }.get(self.reason)
        if base is None:
            # REFILL_REASONS is otherwise only a convention. Say so loudly
            # rather than echoing the token, which reads like a real clause.
            return f'unknown refill reason {self.reason!r}'
        return f'{base} ({self.detail})' if self.detail else base


def _ok_status(out, elapsed_s=None, memo=False) -> RefillStatus:
    """The success status, DERIVED from the islands rather than written at one
    return site.

    An EMPTY dict is an outcome of its own that several callers treat exactly like
    None (they test truthiness, not `is None`): the fill ran and poured
    nothing, which is a real answer about the board rather than an
    unavailability. Deriving the detail here is what makes that survive the
    MEMO -- an earlier draft wrote the clause only at the fresh-refill return,
    so the second consumer of the same unchanged file got a bare 'memo hit' and
    the distinction evaporated in exactly the many-consumers-one-file case the
    memo exists for.
    """
    detail = '' if out else 'the fill ran and produced no islands'
    if memo:
        detail = f'{detail}; memo hit' if detail else 'memo hit'
    return RefillStatus('ok', detail, elapsed_s)


def refill_islands(board_file: str, verbose: bool = False, project_from: str = None
                   ) -> Optional[Dict[Tuple[str, str],
                                      List[List[Tuple[float, float]]]]]:
    """The islands alone. See `refill_islands_ex` for why there are none.

    A caller that makes a DECISION on the absence should use
    `refill_islands_ex` instead.
    """
    return refill_islands_ex(board_file, verbose=verbose, project_from=project_from)[0]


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
    return _own_islands(_REFILL_MEMO[_mk])


def _without_fills(text: str) -> str:
    """Board text without the pours' stored fills."""
    kept, pos = [], 0
    while True:
        i = text.find('(filled_polygon', pos)
        if i < 0:
            return ''.join(kept) + text[pos:]
        kept.append(text[pos:i])
        pos = _balanced_block(text, i)[1]


#: what has been said of boards that our own fill does not read whole
_SAID: set = set()


def not_read(board_file: str, by: Optional[str] = None) -> List[str]:
    """What the board holds, or the rules beside BY, that our own fill does not read, in words (`pour_fill.unread`)."""
    from kicad_parser import text_to_read
    from pour_fill import unread
    try:
        with open(os.path.splitext(by or board_file)[0] + '.kicad_dru', encoding='utf-8', errors='replace') as f:
            rules = f.read()
    except OSError:
        rules = ''
    return unread(text_to_read(board_file), rules)


#: how our own fill takes what it does not read, where no KiCad is asked
TAKEN = 'a hatched pour is filled whole, and such a rule counts for nothing'


def say_not_read(what: List[str], then: str) -> None:
    """Said once in a process: that the board holds WHAT (`not_read`), and what is done about it."""
    if what and (then, *what) not in _SAID:
        _SAID.add((then, *what))
        print(f"  (the board has {', '.join(what)}, which our own fill of the pours does not read: {then})", flush=True)


def filled(board_file: str, by: Optional[str] = None, text: bool = False):
    """({(net name, layer): [(N, 2) array of an island's outline, mm]}, the text of the board with these fills in it, None without TEXT): the board
    with its pours filled by the project and the rules beside it, or by those beside the file BY. THE ONE PLACE where a board is filled: by our own
    fill, whose file is the board's own but for the fills; where the board holds something that does not read, by KiCad's own check where there is one,
    and the run says which and why. A RuntimeError says why there is no fill."""
    from pour_fill import fill_board
    by = by or board_file
    what = not_read(board_file, by)
    got = _filled_by_kicad(board_file, by) if what else None
    say_not_read(what, "KiCad's check fills them" if got else 'without a kicad-cli of KiCad 10 or later ' + TAKEN)
    if got:
        return parse_filled_islands(got), got if text else None
    islands, its = fill_board(board_file, project_from=by, text=text)
    return {(net, layer): big for (net, layer), all_ in islands.items() if net for big in [[p for p in all_ if _polygon_area(p) >= _MIN_ISLAND_AREA_MM2]] if big}, its


def _filled_by_kicad(board_file: str, by: str) -> Optional[str]:
    """The text of the board with the fills that `kicad-cli pcb drc --refill-zones --save-board` (KiCad 10 and later) gives its pours, by the project
    and the rules beside BY; None where no such check is installed or it gives none. Of the file KiCad saves the fills alone are taken: the rest of it
    is in the format of that KiCad."""
    from copy_board import SIBLING_EXTS
    from kicad_oracle import check_env, find_kicad_cli, quiet_checks
    from kicad_parser import read_board_text
    cli = find_kicad_cli(warn=False)
    if cli is None:
        return None
    text = read_board_text(board_file, quiet=True)
    with tempfile.TemporaryDirectory(prefix='kicad_fill_') as folder:
        staged = os.path.join(folder, 'b.kicad_pcb')
        # (as KiCad loads a board it gives copper that touches a stored fill the pour's own net)
        with open(staged, 'w', encoding='utf-8') as f:
            f.write(_without_fills(text))
        for ext in SIBLING_EXTS:
            if os.path.isfile(os.path.splitext(by)[0] + ext):
                shutil.copyfile(os.path.splitext(by)[0] + ext, os.path.join(folder, 'b' + ext))
        quiet_checks(os.path.join(folder, 'b.kicad_pro'))
        try:
            r = run_child([cli, 'pcb', 'drc', '--refill-zones', '--save-board', '--format', 'json', '-o', staged + '.json', staged],
                          timeout=EXACT_FILL_TIMEOUT, env=check_env())
        except (subprocess.TimeoutExpired, OSError):
            return None
        if r.returncode != 0:
            return None
        with open(staged, encoding='utf-8') as f:
            return _with_the_fills_of(text, f.read())


def _with_the_fills_of(text: str, other: str) -> Optional[str]:
    """The board's TEXT with the fills its pours have in the text OTHER, the same board saved by KiCad; None where a pour is not found there. A pour goes
    by its net, its layers and the corners of its outline: a KiCad gives one without a uuid another at each reading."""
    def pours(t):
        pos = 0
        while (z := t.find('(zone', pos)) >= 0:
            block, pos = _balanced_block(t, z)
            head = _without_fills(block)
            if '(keepout' in head or '(polygon' not in head:
                continue
            net = _NET_NAME_RE.search(head) or _NET_STR_RE.search(head)
            on = re.search(r'\(layers?\s+([^)]*)\)', head)
            yield (net.group(1) if net else '', on and on[1].replace('"', ''), frozenset((round(float(x), 4), round(float(y), 4)) for x, y in _XY_RE.findall(head))), z, block, head
    its: Dict[tuple, list] = {}
    for key, _z, block, _head in pours(other):
        its.setdefault(key, []).append(''.join(_balanced_block(block, m.start())[0] + '\n' for m in re.finditer(r'\(filled_polygon\b', block)))
    out, at = [], 0
    for key, z, block, head in pours(text):
        if not its.get(key):
            return None
        out += [text[at:z], head[:-1].rstrip(), '\n', its[key].pop(0), ')']
        at = z + len(block)
    return ''.join(out) + text[at:]


def _rules_by(board_file: str, project_from: Optional[str], folder: str) -> str:
    """The file whose project and rules hold for BOARD_FILE: its own, and PROJECT_FROM's for what it has none of. Where one comes from each, both are
    put into FOLDER."""
    its = {ext: _effective_sibling(board_file, ext, project_from) for ext in _FILL_SIBLINGS}
    stems = {os.path.splitext(path)[0] for path in its.values() if path}
    if len(stems) < 2:
        return stems.pop() + '.kicad_pcb' if stems else board_file
    for ext, path in its.items():
        shutil.copyfile(path, os.path.join(folder, 'b' + ext))
    return os.path.join(folder, 'b.kicad_pcb')


def refill_islands_ex(board_file: str, verbose: bool = False, project_from: str = None, packed: bool = False
                      ) -> Tuple[Optional[Dict[Tuple[str, str],
                                               List[List[Tuple[float, float]]]]],
                                 RefillStatus]:
    """({(net_name, layer): [island_polygon, ...]}, RefillStatus) from a fill of
    `board_file` (`filled`). The islands are None whenever `status.ok` is False,
    and the status says why.

    The board is filled by the .kicad_pro beside it, at the project's real
    netclasses (a bare board fills at stock rules and shrinks tight pours --
    the phantom-divergence trap), and by the .kicad_dru, whose custom rules move
    a pour too (#1494); what it has none of is PROJECT_FROM's.

    MEMOIZED on (board bytes, effective .kicad_pro and .kicad_dru) identity -- a
    fill is a pure function of those, and the plane-finalize pipeline
    (#562) asks for the same unchanged file from several consumers
    (per-net fragility, the oracle's first round). A file rewrite changes
    mtime_ns -> miss. Copied on hit so
    a caller mutating its polygons cannot poison later consumers. And kept for
    the other processes of the run by those files' bytes, 16 bytes a point
    (`kicad_parser.kept`): a checker fills the board its step fills again to
    grade the pours. PACKED: each polygon as the memo has it, an (N, 2) array that the caller
    does not change.
    """
    mine = (lambda its: its) if packed else _own_islands                               # noqa: E731
    _mk = _refill_memo_key(board_file, project_from)
    # FAILURES are memoized too (audit finding), so that N consumers do not each
    # learn the same "no". Keyed on content like the success path, so the next
    # edit to the board retries for real.
    if _mk is not None and _mk in _REFILL_FAILED:
        return None, RefillStatus('memoised_failure')
    if _mk is not None and _mk in _REFILL_MEMO:
        return (mine(_REFILL_MEMO[_mk]),
                _ok_status(_REFILL_MEMO[_mk], memo=True))
    from kicad_parser import _file_sha1, kept
    why = []

    def fill():
        doing('filling the pours')
        t0 = time.monotonic()
        try:
            with tempfile.TemporaryDirectory(prefix='exact_fill_') as folder:
                islands = _packed(filled(board_file, _rules_by(board_file, project_from, folder))[0])
        except Exception as e:                               # noqa: BLE001 -- what asks goes on without
            if verbose:
                print(f"  (the pours could not be filled: {e})")
            if _mk is not None:
                if len(_REFILL_FAILED) >= _REFILL_MEMO_CAP:
                    _REFILL_FAILED.clear()
                _REFILL_FAILED.add(_mk)
            why.append(RefillStatus('refill_failed' if isinstance(e, RuntimeError) else 'error', f'{type(e).__name__}: {e}', time.monotonic() - t0))
            return None
        why.append(_ok_status(islands, time.monotonic() - t0))
        return islands
    got = kept(lambda: ('fill', _file_sha1(board_file), *(_file_sha1(_effective_sibling(board_file, ext, project_from)) for ext in _FILL_SIBLINGS)),
               fill, good=lambda got: got is not None)
    if got is None:
        return None, why[0]
    if _mk is not None:
        if len(_REFILL_MEMO) >= _REFILL_MEMO_CAP:
            _REFILL_MEMO.pop(next(iter(_REFILL_MEMO)))
        _REFILL_MEMO[_mk] = got
    return mine(got), why[0] if why else _ok_status(got, memo=True)


def write_filled_board(board_file: str, dst_file: str,
                       verbose: bool = False,
                       project_from: str = None) -> RefillStatus:
    """Write a FILLED copy of `board_file` to `dst_file` (#910): the board's own
    text with its pours' fills in it, in its own file format.

    The routed deliverable carries zone OUTLINES with no `(filled_polygon ...)`
    -- `kicad_writer` writes the `(fill yes ...)` properties and nothing in the
    plane path ever writes a fill. Opened in KiCad before a refill, or graded
    by `kicad-cli pcb drc` WITHOUT `--refill-zones`, such a board reports
    plane-net opens that are not real: measured on run 25's routed.kicad_pcb,
    5 unconnected (all GND) without the flag and 0 with it.

    Filled as for `refill_islands_ex`, by the project and the rules beside it,
    PROJECT_FROM's for what it has none of. The caller is responsible for the
    sibling files at `dst_file` (use `copy_board.copy_board` first); this writes
    ONLY the board.

    Returns a `RefillStatus`; `dst_file` is untouched unless `.ok`.
    """
    _t0 = time.monotonic()
    try:
        with tempfile.TemporaryDirectory(prefix='fill_delivery_') as folder:
            text = filled(board_file, _rules_by(board_file, project_from, folder), text=True)[1]
        with open(dst_file, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
    except Exception as e:                                   # noqa: BLE001 -- the board ships unfilled then, and says so
        if verbose:
            print(f"  (the pours could not be filled: {e})")
        return RefillStatus('refill_failed' if isinstance(e, RuntimeError) else 'error', f'{type(e).__name__}: {e}',
                            time.monotonic() - _t0)
    return RefillStatus('ok', '', time.monotonic() - _t0)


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
    from routing_utils import _kernels
    corner_by_side = _kernels().corner_by_side
    P = [_np.asarray([q[:2] for q in poly], dtype=float) for _l, poly in islands]
    lo = [p.min(axis=0) - _ABUT_MM for p in P]
    hi = [p.max(axis=0) + _ABUT_MM for p in P]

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
                l, h = (tuple(c.tolist()) for c in (_np.maximum(lo[i], lo[j]), _np.minimum(hi[i], hi[j])))
                if corner_by_side(P[i], P[j], l, h, _ABUT_MM) or corner_by_side(P[j], P[i], l, h, _ABUT_MM):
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
    """[(net, (x, y, layer|None, kind), (x, y, layer|None, kind)), ...], as
    board_check.links has them --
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
        chunk = 200             # (at 4000 by 4000 samples of the edge a step held 0.9 GB for its tables)
        for i0 in range(0, len(pts), chunk):
            at = pts[i0:i0 + chunk]
            d2 = ((at[:, 0, None] - es[:, 0]) ** 2 + (at[:, 1, None] - es[:, 1]) ** 2).min(axis=1)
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
