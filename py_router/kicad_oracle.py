#!/usr/bin/env python3
"""KiCad-oracle reconnect pass (#217): satisfy KiCad's own connectivity.

Our raster fill model over-credits (zone-outline union, coarse blocked-cell
stamping), so some gaps KiCad's REAL fill produces are invisible to region
detection: a fill island the model believes is attached (castor +3.3VA at
(45,99)), a pad in a clearance-carved pocket the fill never enters (lumenpnp
U5 GND). Chasing raster fidelity has diminishing returns; KiCad itself is
the authority. This pass runs `kicad-cli pcb drc --refill-zones`, takes each
reported unconnected pair's EXACT endpoints (position + layer), and routes
precisely those missing links with the plane-join router -- repeating until
KiCad reports the processed nets complete or a round makes no progress.

Shells out to kicad-cli (auto-detected; skipped with a note when absent).
Both fronts use it: the CLI runs it on the written file, and the GUI stages
its live board to a temp file (batch_route's stage_board_fn in-run;
gui_utils.run_kicad_oracle_on_live_board post-run) -- kicad-cli's exact fill
needs a real file either way.
"""
import atexit
import env_knobs
import functools
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Dict, List, Optional, Tuple

from kicad_parser import Segment as _Seg, Via as _Via, is_immutable_copper
from progress_stages import doing, run_child

KICAD_CLI_CANDIDATES = [
    shutil.which('kicad-cli'),
    '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli',
    '/usr/lib/kicad/bin/kicad-cli',
]

# Per-round kicad-cli DRC timeout (#420). Was 600s: some boards
# (lily58: keyboard-shaped zones) made kicad-cli's DRC spend 10+ minutes in
# pathological polygon triangulation (SHAPE_POLY_SET::Collide ->
# cacheTriangulation, driven by the silk/copper-clearance providers), burning
# the whole timeout and losing the oracle data. With the fast-connectivity
# project below a normal DRC is seconds, so a genuinely stuck board is caught
# far sooner and its remaining rounds are skipped.
ORACLE_DRC_TIMEOUT = 240

# NO MODULE-GLOBAL TIMEOUT MEMO. There used to be one, `_ORACLE_TIMED_OUT`,
# keyed on a fill-cost signature so it survived a chain's fresh output board
# each step. #713 item 3 retires it, and the reason is worth stating because
# the issue's own reading of the situation was the opposite of the truth.
#
# The issue says a single slow DRC "disables the KiCad oracle for the rest of
# the run". It did not: the memo's ONLY read sat behind an escape hatch that
# was off by default and set by nothing in this repo, so the set was written
# and never consulted. The live defect was the INVERSE -- the 240 s was
# re-paid on every round of every oracle leg, which is the pathology
# the memo had been added to stop. (repair_planes:2316 records the compound
# form: a repair that cancelled cleanly at 45 s then sat in a KiCad child until
# an external kill.)
#
# A module-global fixes the re-pay at the price of making the result depend on
# RUN HISTORY -- which board happened to be opened first in this process. That
# is precisely what #713 is about, and it is not hypothetical: pcbnew is a
# long-lived process, so in the GUI one slow board would poison every board
# opened afterwards in the same session, and a fill-cost key (rather than a
# path) is exactly what makes that cross-board hit land.
#
# CALL-SCOPED state gets both halves. `oracle_reconnect` creates one set and
# passes it to every `kicad_unconnected` it makes, so a timeout in round 1
# stops rounds 2 and 3 re-paying -- while two runs of the same command on the
# same board still do the same thing, whatever ran before them.


def _fill_cost_key(board_file: str):
    """(zones, pads, footprints, outline-ish) -- stable across a routing chain.

    Falls back to the realpath when the board cannot be read, which restores the
    old behaviour rather than failing closed on a parse error.
    """
    try:
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(board_file)
        bb = pcb.board_info.board_bounds or (0, 0, 0, 0)
        return ('fill', len(getattr(pcb, 'zones', ()) or ()),
                sum(len(f.pads) for f in pcb.footprints.values()),
                len(pcb.footprints),
                tuple(round(v, 2) for v in bb))
    except Exception:                                          # noqa: BLE001
        return ('path', os.path.realpath(board_file))

# The oracle reads ONLY unconnected_items, which KiCad's connectivity engine
# computes independently of the geometric DRC rule providers. Forcing every
# such provider to "ignore" (#420) skips the expensive silk/copper-clearance
# polygon triangulation while leaving the ratsnest (unconnected_items) intact.
# Zone-fill geometry is unaffected -- only rule SEVERITIES change here, never
# the clearance values or net classes that drive the fill. Empirically this
# took a lily58 oracle DRC from 10+ min to ~6 s with an identical 13-item
# unconnected report.
# The names are those KiCad 5.99 to 10 write into a project (`rule_severities`):
# one left out keeps its whole provider at work, as the board's edge, the
# shorts and the forbidden areas were for years.
_IGNORE_SEVERITIES = [
    "annular_width", "clearance", "connection_width", "copper_edge_clearance",
    "copper_sliver", "courtyards_overlap", "creepage",
    "diff_pair_gap_out_of_range", "diff_pair_uncoupled_length_too_long",
    "drill_out_of_range", "drill_too_small", "duplicate_footprints",
    "extra_footprint", "footprint", "footprint_filters_mismatch",
    "footprint_symbol_field_mismatch", "footprint_symbol_mismatch",
    "footprint_type_mismatch", "hole_clearance", "hole_near_hole",
    "hole_to_hole", "holes_co_located", "invalid_outline", "isolated_copper",
    "item_on_disabled_layer", "items_not_allowed", "length_out_of_range",
    "lib_footprint_issues", "lib_footprint_mismatch", "malformed_courtyard",
    "microvia_drill_out_of_range", "microvia_drill_too_small",
    "mirrored_text_on_front_layer", "missing_courtyard", "missing_footprint",
    "missing_tuning_profile", "net_conflict",
    "nonmirrored_text_on_back_layer", "npth_inside_courtyard",
    "overlapping_pads", "padstack", "pth_inside_courtyard", "shorting_items",
    "silk_edge_clearance", "silk_over_copper", "silk_overlap",
    "skew_out_of_range", "solder_mask_bridge", "starved_thermal",
    "text_height", "text_on_edge_cuts", "text_thickness",
    "through_hole_pad_without_hole", "too_many_vias", "track_angle",
    "track_dangling", "track_not_centered_on_via",
    "track_on_post_machined_layer", "track_segment_length", "track_width",
    "tracks_crossing", "tuning_profile_track_geometries",
    "unresolved_variable", "via_dangling", "zone_has_empty_net",
    "zones_intersect",
]


_CLI_VERSION_CACHE = {}


def version_read(cli: str, report: dict) -> None:
    """KEEP which KiCad wrote REPORT, a check's of the kicad-cli CLI: `kicad_cli_version` then answers without a process."""
    said = re.search(r'\d+\.\d+\.\d+', str(report.get('kicad_version') or ''))
    if said:
        _CLI_VERSION_CACHE.setdefault(cli, said.group(0))


def kicad_cli_version(cli: Optional[str] = None) -> Optional[str]:
    """The version string `kicad-cli version` prints (e.g. '10.0.7'), or None
    when no kicad-cli is found or it does not answer. Cached per binary."""
    cli = cli or find_kicad_cli(warn=False)
    if not cli:
        return None
    if cli not in _CLI_VERSION_CACHE:
        try:
            r = subprocess.run([cli, 'version'], capture_output=True, text=True,
                               timeout=30)
            m = re.search(r'\d+\.\d+\.\d+', r.stdout or '')
            _CLI_VERSION_CACHE[cli] = m.group(0) if m else None
        except Exception:                                    # noqa: BLE001
            _CLI_VERSION_CACHE[cli] = None
    return _CLI_VERSION_CACHE[cli]


def find_kicad_cli(warn: bool = True) -> Optional[str]:
    # `warn=False` resolves SILENTLY, for a module that looks kicad-cli up at
    # IMPORT and says the not-found warning itself later -- a CLI whose output
    # must start with its CMD banner (tests/stress/kicad_drc_compare.py).
    #
    # The ENV OVERRIDE GOES FIRST. It used to be checked after the unix
    # candidates, so `KICAD_CLI=/my/build/kicad-cli` was ignored on any machine
    # that also had a packaged one -- an override that the presence of a
    # default silently defeats is not an override.
    env = os.environ.get('KICAD_CLI', '')
    if env and os.path.exists(env):
        return env
    for c in KICAD_CLI_CANDIDATES:
        if c and os.path.exists(c):
            return c
    # Versioned Windows installs (not on PATH; newest wins). Run 5 silently
    # skipped every oracle recheck on Windows because none of the unix
    # candidates exist there. The single hard-coded root missed a 32-bit
    # install, a per-user install, and any non-C: drive -- all of which fail
    # exactly like "no KiCad", i.e. silently, because a missing oracle is
    # indistinguishable from a clean one downstream.
    if sys.platform == 'win32':
        import glob
        roots = [os.environ.get('ProgramFiles', r'C:\Program Files'),
                 os.environ.get('ProgramFiles(x86)', r'C:\Program Files (x86)'),
                 os.environ.get('ProgramW6432', ''),
                 os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Programs'),
                 r'C:\Program Files']
        hits = []
        for root in roots:
            if not root:
                continue
            hits += glob.glob(os.path.join(root, 'KiCad', '*', 'bin',
                                           'kicad-cli.exe'))
        if hits:
            # Newest KiCad by version-ish directory name, de-duplicated: the
            # roots overlap (ProgramFiles and ProgramW6432 are usually equal).
            def _ver(p):
                try:
                    return tuple(int(x) for x in
                                 os.path.basename(os.path.dirname(
                                     os.path.dirname(p))).split('.'))
                except ValueError:
                    return (0,)
            return sorted(set(hits), key=_ver)[-1]
    if warn:
        _warn_no_kicad_cli()
    return None


_WARNED_NO_CLI = []


def _warn_no_kicad_cli() -> None:
    """Say loudly, ONCE per process, that KiCad is missing.

    KiCad is expected to be present now -- even the cloud image ships it --
    so its absence is an ENVIRONMENT DEFECT, not a supported mode. It is
    worth shouting about because of how it fails: every oracle leg returns
    available=False and becomes a NO-OP rather than degrading, so a run looks
    successful while the finalize audit, the #589 re-audit and the oracle-summary
    check all silently did nothing. A change that acts only through those legs
    then A/Bs as a PERFECT NULL -- the worst result shape, because it reads as
    a measurement (#650). Grades are affected too: check_drc's drc_real falls
    back to raw DRC without kicad-cli.
    """
    if _WARNED_NO_CLI:
        return
    _WARNED_NO_CLI.append(True)
    try:
        from terminal_colors import RED, RESET
    except Exception:
        RED = RESET = ''
    print(f"{RED}WARNING: kicad-cli NOT FOUND. This is not a supported mode "
          f"-- every KiCad-oracle leg becomes a NO-OP (not a degraded pass): "
          f"the plane-finalize audit, the #589 re-audit and the oracle-summary "
          f"check all silently do nothing, and check_drc's drc_real falls "
          f"back to raw DRC. A result measured here can be a perfect null "
          f"that looks like data (#650). Install KiCad, or set KICAD_CLI=/path/"
          f"to/kicad-cli if it lives somewhere non-standard; "
          f"KICAD_RASTER_ORACLE=1 substitutes a weaker KiCad-free link "
          f"source (#648).{RESET}")
    return None


def quiet_checks(project_file: str) -> None:
    """Set every check in PROJECT_FILE (made where there is none) to 'ignore'
    but the one for unconnected items (#420); its rules and classes stay."""
    proj = {}
    if os.path.isfile(project_file):
        with open(project_file, 'r', encoding='utf-8') as f:
            proj = json.load(f)
    ds = proj.setdefault('board', {}).setdefault('design_settings', {})
    sev = dict(ds.get('rule_severities', {}))
    for k in _IGNORE_SEVERITIES:
        sev[k] = 'ignore'
    sev['unconnected_items'] = 'error'
    ds['rule_severities'] = sev
    if 'meta' not in proj:
        proj['meta'] = {'filename': 'oracle.kicad_pro', 'version': 1}
    with open(project_file, 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=2)


def _fast_connectivity_project(board_file: str, project_from: Optional[str] = None):
    """Stage `board_file` in a temp dir beside a .kicad_pro whose DRC rule
    severities are all 'ignore' except unconnected_items (#420), so kicad-cli
    skips the pathological silk/copper-clearance polygon triangulation and
    still reports the ratsnest opens the oracle consumes.

    The staged project preserves the real board's design rules and net
    classes (only severities are flipped), and the board's .kicad_dru is
    staged beside it (#1494), so `--refill-zones` produces the same fill
    geometry -- the connectivity result is identical, just fast.
    When the board has no sibling .kicad_pro yet, nor `project_from` (the
    board it was written from: the plugin's check runs on a file of its own),
    a minimal ignore-only project is synthesized, which matches kicad-cli's
    own default-rule fill it would have used anyway.

    Returns (staged_board_path, tempdir) on success, or (board_file, None) if
    staging fails (caller runs kicad-cli directly on the original board)."""
    tmpdir = None
    try:
        from kicad_exact_fill import _effective_sibling, stage_bare
        tmpdir = tempfile.mkdtemp(prefix='oracle_drc_')
        stem = os.path.splitext(os.path.basename(board_file))[0]
        staged_pcb = os.path.join(tmpdir, stem + '.kicad_pcb')
        stage_bare(board_file, staged_pcb)
        # #1494: the board's custom rules move the pour `--refill-zones`
        # makes, so they are staged too, or the opens are read off a fill
        # the board will not ship with
        for ext in ('.kicad_pro', '.kicad_dru'):
            sib = _effective_sibling(board_file, ext, project_from)
            if sib:
                shutil.copyfile(sib, os.path.join(tmpdir, stem + ext))
        quiet_checks(os.path.join(tmpdir, stem + '.kicad_pro'))
        return staged_pcb, tmpdir
    except Exception:
        if tmpdir:
            shutil.rmtree(tmpdir, ignore_errors=True)
        return board_file, None


# Greedy: a net name may itself contain ']' (the old lazy match truncated
# 'BUS[3]' to 'BUS[3' and the link silently vanished). Descriptions carry
# exactly one bracket pair around the net, so greedy is safe.
_NET_RE = re.compile(r'\[(.*)\]')
_LAYER_RE = re.compile(r'\bon ([A-Za-z0-9_.]+\.Cu)\b(?!\s*-)')


def _parse_item(item: dict) -> Optional[Tuple[str, float, float, Optional[str]]]:
    """(net, x, y, layer_or_None) from one DRC unconnected sub-item."""
    desc = item.get('description', '')
    pos = item.get('pos') or {}
    m = _NET_RE.search(desc)
    if m is None or 'x' not in pos:
        return None
    lm = None if ' - ' in desc else _LAYER_RE.search(desc)
    kind = 'zone' if desc.startswith('Zone') else \
        'via' if desc.startswith('Via') else \
        'pad' if 'pad' in desc.lower().split('[')[0] else 'track'
    # Vias span layers ("on F.Cu - B.Cu"); layer None lets the router stamp
    # all layers at a via position.
    return (m.group(1), float(pos['x']), float(pos['y']),
            lm.group(1) if lm else None, kind)


_ESCAPED_NAME_RE = re.compile(rb'\(net (?:\d+ )?"((?:[^"\\]|\\.)*\{slash\}(?:[^"\\]|\\.)*)"')


def _spelled_names(board_text: bytes) -> Dict[str, str]:
    """{a name as KiCad's report prints it: as the board file spells it}, the
    names with an escaped slash: the file writes a pin function's slash as
    `{slash}`, to keep it apart from a sheet's, and the report as `/`. Read by
    the file's name alone, "this net is open" was said of a net nobody had, and
    the net passed for whole."""
    from kicad_parser import _unescape_kicad_string
    names = {_unescape_kicad_string(m.decode('utf-8', 'replace'))
             for m in set(_ESCAPED_NAME_RE.findall(board_text))}
    return {n.replace('{slash}', '/'): n for n in names}


@functools.lru_cache(maxsize=None)
def _no_settings() -> str:
    """an empty folder for a KiCad's settings, gone with this process"""
    folder = tempfile.mkdtemp(prefix='kicad_settings_')
    atexit.register(shutil.rmtree, folder, ignore_errors=True)
    return folder


def check_env() -> Dict[str, str]:
    """The environment of a kicad-cli that checks or fills a board: this
    process's, but KiCad finds no settings of the user's. From KiCad 10 on it
    loads every footprint library of the user's list beside each check, on all
    processors: 3.7 of the 4.6 processor seconds, and half a second of the 1.3,
    of a question about a small board, of which a chain asks eight and more.
    What a board is checked and filled by is in its project. Without a list only
    the checks against the libraries say something else (lib_footprint_issues,
    lib_footprint_mismatch), and nothing here reads those."""
    return dict(os.environ, KICAD_CONFIG_HOME=_no_settings())


#: kicad-cli binaries whose check cannot fill the pours itself: KiCad 9's.
_CHECKS_AS_FILLED: set = set()


def refilled_drc(cli: str, board: str, out: str, timeout: int, every_track: bool = False,
                 severity: str = 'all', save: bool = False, project_from: Optional[str] = None,
                 filled: bool = False):
    """`kicad-cli pcb drc` of BOARD into the report OUT, its pours filled by
    KiCad first; the finished process. Whoever asks KiCad's check about a board
    with pours asks here. EVERY_TRACK: all the errors of each
    track, not the first one KiCad comes to, which differs from one run to the
    next (84 and 102 on one board). SEVERITY: 'all' or 'error'. SAVE: the file
    BOARD keeps the fill. The check fills the pours itself
    (--refill-zones) from KiCad 10 on. KiCad 9's refuses the option, and every
    question put to KiCad came back unanswered there: it is given a copy
    that pcbnew has filled (by the rules of PROJECT_FROM, where BOARD has none
    beside it). FILLED: KiCad has just filled the file BOARD, and it is checked
    as it is."""
    argv = [cli, 'pcb', 'drc', board, '--format', 'json',
            '-o', out, f'--severity-{severity}'] + ['--all-track-errors'] * every_track
    if filled:
        return run_child(argv, timeout=timeout, env=check_env())
    if cli not in _CHECKS_AS_FILLED:
        r = run_child(argv + ['--refill-zones'] + ['--save-board'] * save, timeout=timeout, env=check_env())
        if 'Unknown argument: --refill-zones' not in \
                (r.stdout or '') + (r.stderr or ''):
            return r
        _CHECKS_AS_FILLED.add(cli)
    from kicad_exact_fill import _filled_copy
    with tempfile.TemporaryDirectory(prefix='oracle_fill_') as d:
        filled, r = _filled_copy(board, d, timeout, project_from)
        if filled is None:
            return subprocess.CompletedProcess(argv, 1, '', r.stderr if r else '')
        # (beside the project and the rules it was filled with)
        argv[3] = os.path.join(d, os.path.basename(board))
        os.replace(filled, argv[3])
        r = run_child(argv, timeout=timeout, env=check_env())
        if save:
            shutil.copyfile(argv[3], board)
        return r


# Content-keyed memo for kicad_unconnected (audit finding): one full
# kicad-cli DRC is seconds, and the re-audit path pays for two identical ones.
_UNCONNECTED_MEMO: Dict[Tuple, Optional[List[Tuple]]] = {}
_UNCONNECTED_MEMO_CAP = 8


def kicad_unconnected(board_file: str, kicad_cli: str,
                      timeout: int = ORACLE_DRC_TIMEOUT,
                      timed_out: Optional[set] = None,
                      again: bool = False,
                      project_from: Optional[str] = None,
                      count_first: bool = False) -> Optional[List[Tuple]]:
    """[(net, (x,y,layer|None), (x,y,layer|None)), ...] per kicad-cli DRC
    unconnected item, after a zone refill. None on tool failure.

    Runs against a fast-connectivity staged project (#420) so the DRC skips
    the expensive geometric providers and returns in seconds.

    `timed_out` is a CALLER-OWNED set of fill-cost keys that already blew the
    timeout. Pass one to make a multi-round caller stop re-paying `timeout`
    per round; leave it None (every direct caller does) and each call decides
    for itself. It replaces a module-global that made the answer depend on
    what ran earlier in the same process -- see the note at the top of this
    module. A board named in the set is refused WITHOUT spawning anything.

    MEMOIZED on the board's CONTENT (audit finding): the #589/#659 re-audit
    runs this for its scope-widen and then oracle_reconnect immediately runs
    it again on the same unchanged file -- measured at 5.1s per call on
    daisho, paid twice for one answer. Keyed on the bytes of the file and of
    the project and rules its pours are filled by, so the moment
    the oracle rewrites the board between rounds the memo misses and a fresh
    DRC runs; there is no staleness window. refill_islands memoizes the same
    way for the same reason. `again` asks KiCad anew whatever the memo holds.

    Where the process that filled the board's pours counted no link left
    (kicad_exact_fill.links_left), there is nothing to list and no check runs:
    the check fills them the same way, and takes many times as long as the
    fill where a pour meets hundreds of keep-outs. `count_first`: for a caller
    that has not had them filled, the fill is asked for that count first."""
    # `if timed_out and` -- truthiness, not `is not None`. The deleted
    # cross-call skip was criticised in this very change for evaluating
    # `_fill_cost_key` as its LEFT operand and parsing the whole board for a
    # test that could not matter. `timed_out is not None` is ALWAYS true
    # from oracle_reconnect, so the first draft of the replacement paid that
    # same parse on all three calls -- more of the cost it named, not less.
    # An EMPTY set short-circuits for free.
    if timed_out and _fill_cost_key(board_file) in timed_out:
        print(f"  KiCad-oracle recheck: kicad-cli DRC already timed out on "
              f"this board earlier in THIS call; not re-paying {timeout}s")
        return None
    from kicad_exact_fill import (_FILL_SIBLINGS, _effective_sibling, find_kicad_python,
                                  links_left, refill_islands)
    if not again:
        if count_first and find_kicad_python():
            refill_islands(board_file, project_from=project_from)
        if links_left(board_file, project_from) == 0:
            return []
    _memo_key, _text = None, b''
    try:
        with open(board_file, 'rb') as _bf:
            _text = _bf.read()
        _said = hashlib.sha1(_text)
        for _ext in _FILL_SIBLINGS:
            _sib = _effective_sibling(board_file, _ext, project_from)
            with open(_sib or os.devnull, 'rb') as _bf:
                _said.update(_ext.encode() + _bf.read())
        _memo_key = _said.hexdigest(), kicad_cli, timeout
        if _memo_key in _UNCONNECTED_MEMO and not again:
            return _UNCONNECTED_MEMO[_memo_key]
    except OSError:
        _memo_key = None
    with tempfile.NamedTemporaryFile(suffix='.json', delete=False) as f:
        out = f.name
    staged, tmpdir = _fast_connectivity_project(board_file, project_from)
    doing('KiCad checks what is joined')
    t0 = time.monotonic()
    try:
        r = refilled_drc(kicad_cli, staged, out, timeout)
        if r.returncode not in (0, 5):  # 5 = violations exist, still wrote json
            return None
        with open(out) as f:
            data = json.load(f)
    except subprocess.TimeoutExpired:
        dt = time.monotonic() - t0
        if timed_out is not None:
            timed_out.add(_fill_cost_key(board_file))
        print(f"  KiCad-oracle recheck: WARNING kicad-cli DRC timed out after "
              f"{dt:.0f}s (>{timeout}s) on {os.path.basename(board_file)}; "
              f"skipping the oracle for this board")
        return None
    except Exception:
        return None
    finally:
        try:
            os.unlink(out)
        except OSError:
            pass
        if tmpdir:
            shutil.rmtree(tmpdir, ignore_errors=True)
    dt = time.monotonic() - t0
    if dt > 60:
        print(f"  KiCad-oracle recheck: WARNING kicad-cli DRC took {dt:.0f}s "
              f"on {os.path.basename(board_file)}")
    links = []
    spelled = _spelled_names(_text)
    for u in data.get('unconnected_items', []):
        items = u.get('items', [])
        if len(items) < 2:
            continue
        if any(re.match(r'(PTH )?pad\b[^\[]*$', i.get('description') or '', re.I)
               for i in items[:2]):
            return None     # KiCad 9.0.0 names no pad's net: open, but which?
        a = _parse_item(items[0])
        b = _parse_item(items[1])
        if a and b and a[0] == b[0]:
            links.append((spelled.get(a[0], a[0]), (a[1], a[2], a[3], a[4]),
                          (b[1], b[2], b[3], b[4])))
    if _memo_key is not None:
        if len(_UNCONNECTED_MEMO) >= _UNCONNECTED_MEMO_CAP:
            _UNCONNECTED_MEMO.clear()   # bounded; a chain re-derives cheaply
        _UNCONNECTED_MEMO[_memo_key] = links
    return links


def _net_track_components(pcb_data, net_id, net_copper=None):
    """Track+via components of a net, graded with NO zone-fill credit.
    Returns (comp_of_seg: list[root per segment], comp_of_via, segs, vias,
    comp_len: {root: total_mm}).

    `net_copper` = (segs, vias): the net's tracks and vias in board order,
    from a caller that walks every net of an unchanging board (a whole-board
    scan per net otherwise). None reads them off the board.

    The two label lists are ALWAYS parallel to segs/vias -- callers index
    them by enumerate() position (`comp_of_via[j]`), so a short list is an
    IndexError, not a graceful degradation. The no-component paths below
    return `None` per item ("component unknown"), which every caller already
    handles as "fall back to the single reported point". Returning bare []
    crashed the oracle on any net whose copper is vias-only (no segments) --
    usp_obc_v7's Net-(U5-GND), 2 vias + 2 pads, fed entirely by zone fill --
    taking down both exact_clusters() and _cluster_points()'s own via scan.
    """
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind
    from collections import defaultdict
    if net_copper is not None:
        segs, vias = list(net_copper[0]), list(net_copper[1])
    else:
        segs = [s for s in pcb_data.segments if s.net_id == net_id]
        vias = [v for v in pcb_data.vias if v.net_id == net_id]
    if not segs:
        return [None] * len(segs), [None] * len(vias), segs, vias, {}
    r = check_net_connectivity(net_id, segs, vias, [], [], return_graph=True)
    graph = r.get('graph')
    if not graph:
        return [None] * len(segs), [None] * len(vias), segs, vias, {}
    uf = UnionFind()
    for a, b in graph.get('edges', []):
        uf.union(a, b)
    comp_of_seg = [uf.find(2 * i) for i in range(len(segs))]
    n2 = 2 * len(segs)
    via_ids = graph.get('via_index_repr', {})
    comp_of_via = []
    for j, v in enumerate(vias):
        rep = via_ids.get(j)
        comp_of_via.append(uf.find(rep) if rep is not None else None)
    comp_len = defaultdict(float)
    for i, s in enumerate(segs):
        comp_len[comp_of_seg[i]] += math.hypot(s.end_x - s.start_x,
                                               s.end_y - s.start_y)
    return comp_of_seg, comp_of_via, segs, vias, comp_len


def _component_points(segs, vias, comp_of_seg, comp_of_via, root,
                      max_pts: int = 40):
    """Sample (x, y, layer) / (x, y) points across one component.

    Never on a protected sense branch's member copper (#1279): the branch
    is part of the component (it carries the connectivity), but a link that
    attaches to it off the join pad taps the sense trace."""
    pts = []
    for i, s in enumerate(segs):
        if comp_of_seg[i] == root and not getattr(s, 'sense', ''):
            pts.append((s.start_x, s.start_y, s.layer))
            pts.append((s.end_x, s.end_y, s.layer))
    for j, v in enumerate(vias):
        if comp_of_via[j] == root and not getattr(v, 'sense', ''):
            pts.append((v.x, v.y))  # via: all layers
    if len(pts) > max_pts:
        stride = len(pts) // max_pts + 1
        pts = pts[::stride]
    return pts


def _pad_cluster_rung(pcb_data, net_id, x, y, layer, comps, tol):
    """Pad rung of _cluster_points (see its docstring for the motivation).

    Returns (root, pts): a comps root when the containing pad's copper
    reaches tracked copper (weld anywhere on that component), else
    (None, pad-group extent points) when the point sits on a bare pad
    group, else (None, []) when no pad contains the point.
    """
    from check_drc import point_to_pad_distance
    from check_connected import _pads_join
    comp_of_seg, comp_of_via, segs, vias, _ = comps

    def _pad_on_layer(p):
        if p.drill > 0 or '*.Cu' in p.layers:
            return True
        return layer is None or layer in p.layers

    pads = [p for p in pcb_data.pads_by_net.get(net_id, [])
            if p.pad_type != 'np_thru_hole' and _pad_on_layer(p)]
    hit = None
    for p in pads:
        if point_to_pad_distance(x, y, p) <= tol:
            hit = p
            break
    if hit is None:
        return None, []

    def _share_layer(a, b):
        if a.drill > 0 or b.drill > 0:
            return True
        la, lb = set(a.layers), set(b.layers)
        return bool(la & lb) or '*.Cu' in la or '*.Cu' in lb

    # Overlap group: the hit pad plus same-net pads its copper touches
    # (transitive, but these groups are tiny -- dual-pad footprints).
    # Cheap bounding-circle prefilter before the exact test, which is
    # physical as exact_clusters' is (#1157): a sibling 15 um away is
    # another cluster, and a weld on it would not reach this one.
    group, stack, seen = [hit], [hit], {id(hit)}
    while stack:
        base = stack.pop()
        b_r = math.hypot(base.size_x, base.size_y) / 2
        for p in pads:
            if id(p) in seen or not _share_layer(base, p):
                continue
            reach = b_r + math.hypot(p.size_x, p.size_y) / 2 + tol
            if math.hypot(p.global_x - base.global_x,
                          p.global_y - base.global_y) > reach:
                continue
            if _pads_join(base, p, tol):
                seen.add(id(p))
                group.append(p)
                stack.append(p)

    # Does the pad group reach TRACKED copper (a seg endpoint or via barrel
    # on/at the pad)? Then the pad is part of that component and any of its
    # points is a valid attachment.
    for p in group:
        p_r = math.hypot(p.size_x, p.size_y) / 2
        for i, s in enumerate(segs):
            if comp_of_seg[i] is None:
                continue
            if p.drill <= 0 and '*.Cu' not in p.layers \
                    and s.layer not in p.layers:
                continue
            reach = p_r + s.width / 2 + tol
            for ex, ey in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                if abs(ex - p.global_x) <= reach \
                        and abs(ey - p.global_y) <= reach \
                        and point_to_pad_distance(ex, ey, p) \
                        <= s.width / 2 + tol:
                    return comp_of_seg[i], []
        for j, v in enumerate(vias):
            if comp_of_via[j] is None:
                continue
            if point_to_pad_distance(v.x, v.y, p) <= v.size / 2 + tol:
                return comp_of_via[j], []

    # Bare pad group (no tracked copper): its centers stand in for its
    # copper extent -- still better than the single reported nib. A sense
    # pad is never one of them (#1279, as in _component_points).
    pts = []
    for p in group:
        if getattr(p, 'sense', ''):
            continue
        if p.drill > 0 or '*.Cu' in p.layers:
            pts.append((p.global_x, p.global_y))  # spans all layers
        else:
            cu = [l for l in p.layers if l.endswith('.Cu')]
            pl = layer if (layer is not None and layer in p.layers) \
                else (cu[0] if cu else None)
            pts.append((p.global_x, p.global_y, pl) if pl
                       else (p.global_x, p.global_y))
    return None, pts


def _cluster_points(pcb_data, net_id, x, y, layer, comps, tol=0.06):
    """Expand a reported endpoint to its WHOLE copper cluster: any copper
    of the island is an equally good attachment, and the reported nib is
    often the worst (boxed into the very pocket that caused the gap).

    Pad-aware (2026-08-05, dilemma-class boards): a reported endpoint can
    land on a bare PAD with no track/via within tol -- dual-pad footprints
    and via-in-pad twins where KiCad's ratsnest anchors on the pad copper
    itself. The a0907dd exact_clusters pad-union fixed link GENERATION for
    these; this rung fixes weld ATTACHMENT quality: previously such a point
    fell through to the bare single-point fallback (root=None), so the weld
    attached at the worst nib instead of anywhere on the cluster. Pads are
    checked shape-accurately (check_drc.point_to_pad_distance <= tol, the
    same geometry check_connected._pads_copper_touch applies to degenerate
    points). A containing pad resolves to a comps component when it -- or
    an overlapping same-net sibling pad (_pads_join) -- reaches
    tracked copper; a bare pad group instead contributes its pads' centers
    as the copper extent (still root=None: pads carry no comps label).

    Falls back to the single point when nothing contains it (bare fill)."""
    comp_of_seg, comp_of_via, segs, vias, _ = comps
    root = None
    for i, s in enumerate(segs):
        if layer is not None and s.layer != layer:
            continue
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((x - s.start_x) * dx + (y - s.start_y) * dy) / L2)) if L2 else 0.0
        if math.hypot(x - (s.start_x + t * dx),
                      y - (s.start_y + t * dy)) <= s.width / 2 + tol:
            root = comp_of_seg[i]
            break
    if root is None:
        for j, v in enumerate(vias):
            if math.hypot(x - v.x, y - v.y) <= v.size / 2 + tol:
                root = comp_of_via[j]
                break
    if root is None:
        try:
            root, _pad_pts = _pad_cluster_rung(
                pcb_data, net_id, x, y, layer, comps, tol)
        except Exception:
            root, _pad_pts = None, []
        if root is None and _pad_pts:
            return _pad_pts, None
    if root is None:
        return [(x, y, layer)] if layer else [(x, y)], None
    return (_component_points(segs, vias, comp_of_seg, comp_of_via, root)
            or ([(x, y, layer)] if layer else [(x, y)])), root


def _polygon_index(poly):
    """Exact acceleration structure for point_in_polygon over one polygon.

    NOT an approximation -- it returns the identical boolean for identical
    arithmetic. The even-odd ray cast only ever flips on edges that straddle
    the query's y ((yi > y) != (yj > y)), and the flip count's PARITY is
    order-independent, so restricting the scan to the edges a y-bucket holds
    (plus rejecting y outside [miny, maxy)) changes nothing but the work:

      * a horizontal edge (yi == yj) can never satisfy the straddle test, so
        dropping it is exact;
      * an edge straddles y iff min(yi, yj) <= y < max(yi, yj), so bucketing
        each edge over the buckets its half-open y-span touches (inclusive of
        the end bucket -- conservative, never lossy) keeps every edge that
        could flip;
      * y < miny has no edge with ylo <= y, and y >= maxy has no edge with
        y < yhi, so both are provably zero flips == False.

    The surviving per-edge test below is copied term for term from
    check_connected.point_in_polygon, so it is float-identical, not merely
    close. Deliberately no x-bounds early-out: the "left of the bbox implies
    an even flip count" argument is only true up to rounding of the
    interpolated crossing, and the y index already carries the speedup.
    """
    n = len(poly)
    if n < 3:
        return None
    ys = [p[1] for p in poly]
    miny, maxy = min(ys), max(ys)
    span = maxy - miny
    if span <= 0:
        return None                      # all-horizontal: never inside
    nb = max(16, min(1024, n // 4))
    bh = span / nb
    buckets = [[] for _ in range(nb)]
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        j = i
        if yi == yj:
            continue
        ylo, yhi = (yi, yj) if yi < yj else (yj, yi)
        k0 = int((ylo - miny) / bh)
        k1 = int((yhi - miny) / bh)
        # Clamp BOTH ends into range. ylo < maxy strictly holds for every
        # non-horizontal edge, so k0 == nb is unreachable in real arithmetic
        # -- but it is reachable by rounding when ylo sits an ulp under maxy,
        # and an unclamped k0 would make range(k0, k1 + 1) empty and drop the
        # edge from the index entirely (a silently wrong containment answer).
        k0 = 0 if k0 < 0 else (nb - 1 if k0 >= nb else k0)
        k1 = 0 if k1 < 0 else (nb - 1 if k1 >= nb else k1)
        if k1 < k0:
            k1 = k0
        e = (xi, yi, xj, yj)
        for k in range(k0, k1 + 1):
            buckets[k].append(e)
    return (miny, maxy, bh, buckets)


def _pip_indexed(x, y, idx):
    """point_in_polygon(x, y, poly) through a _polygon_index -- same result."""
    if idx is None:
        return False
    miny, maxy, bh, buckets = idx
    if y < miny or y >= maxy:
        return False
    k = int((y - miny) / bh)
    if k < 0:
        k = 0
    elif k >= len(buckets):
        k = len(buckets) - 1
    inside = False
    for xi, yi, xj, yj in buckets[k]:
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
    return inside


def _trace_real_island(start, net_id, layer, pcb_data, zone_polys, margin,
                       step=0.25, max_cells=40000, cache=None):
    """BFS over provably-REAL fill from the ratsnest point: cells inside one
    zone outline whose `margin` disc is clear of all foreign copper (exact
    geometry, spatially bucketed). This maps the actual island KiCad saw,
    so seeds can come from anywhere on it -- not just the one reported
    point, which often sits at the island's edge.

    `cache` (optional dict) memoizes the three pure things this rebuilt from
    scratch on every call -- the zone-outline point-in-polygon indexes, the
    foreign-copper buckets, and the traced components themselves. It is the
    CALLER's job to scope it to a stretch where pcb_data's copper cannot
    change; the keys carry the copper counts as a second guard. Only an
    UNCAPPED trace is memoized: it is then exactly the 4-connected component
    of clear cells, so a later start whose seed lands inside it would run the
    identical BFS to the identical set. A capped trace depends on BFS order
    from its own seed, so it is never reused.
    """
    from bisect import bisect_right
    from collections import deque
    from check_drc import point_to_pad_distance

    _ckey = (net_id, layer, margin, step, max_cells,
             len(pcb_data.segments), len(pcb_data.vias))

    # Zone-outline indexes: a pure function of the polygon list.
    idxs = None
    if cache is not None:
        _got = cache.get(('polys', net_id, layer))
        if _got is not None and _got[0] is zone_polys:
            idxs = _got[1]
    if idxs is None:
        idxs = [_polygon_index(p) for p in zone_polys]
        if cache is not None:
            # Hold the polygon list alongside its indexes: the identity test
            # above is only sound while that list is alive (id() reuse).
            cache[('polys', net_id, layer)] = (zone_polys, idxs)

    buckets = cache.get(('buckets', _ckey)) if cache is not None else None
    if buckets is not None:
        _need_buckets = False
    else:
        _need_buckets = True
        buckets = {}

    if _need_buckets:
        def _add_span(x1, y1, x2, y2, reach, obj):
            for bx in range(int(min(x1, x2) - reach) - 1,
                            int(max(x1, x2) + reach) + 2):
                for by in range(int(min(y1, y2) - reach) - 1,
                                int(max(y1, y2) + reach) + 2):
                    buckets.setdefault((bx, by), []).append(obj)

        for v in pcb_data.vias:
            if v.net_id != net_id:
                _add_span(v.x, v.y, v.x, v.y, v.size / 2 + margin,
                          ('c', v.x, v.y, v.size / 2))
        for s in pcb_data.segments:
            if s.net_id != net_id and s.layer == layer:
                _add_span(s.start_x, s.start_y, s.end_x, s.end_y,
                          s.width / 2 + margin, ('s', s))
        for pads in pcb_data.pads_by_net.values():
            for p in pads:
                if p.net_id == net_id:
                    continue
                if p.drill <= 0 and layer not in p.layers \
                        and '*.Cu' not in p.layers:
                    continue
                r = max(p.size_x, p.size_y) / 2
                _add_span(p.global_x, p.global_y, p.global_x, p.global_y,
                          r + margin, ('p', p))
        if cache is not None:
            cache[('buckets', _ckey)] = buckets

    # Scanline memo for the outline test: _pip_indexed(x, y, ix) is the
    # parity of the edges in y's bucket that straddle y and whose crossing
    # abscissa (computed term for term as there) exceeds x. Per (outline, y)
    # those crossings are fixed, so they are computed once, sorted, and each
    # probe counts the ones above x by bisection -- the identical boolean,
    # not an approximation. A trace probes only a few rows (y, y +- margin
    # per grid row), so the memo turns ~4M edge scans into a few thousand.
    _rows = [{} for _ in idxs]

    def _row(i, y):
        r = _rows[i].get(y)
        if r is None:
            ix = idxs[i]
            if ix is None:
                r = False
            else:
                miny, maxy, bh, ebuckets = ix
                if y < miny or y >= maxy:
                    r = False
                else:
                    k = int((y - miny) / bh)
                    if k < 0:
                        k = 0
                    elif k >= len(ebuckets):
                        k = len(ebuckets) - 1
                    r = sorted((xj - xi) * (y - yi) / (yj - yi) + xi
                               for xi, yi, xj, yj in ebuckets[k]
                               if (yi > y) != (yj > y))
            _rows[i][y] = r
        return r

    def _odd(r, x):
        return r is not False and (len(r) - bisect_right(r, x)) & 1 == 1

    def _disc_in(i, x, y):
        # all five probes of the margin disc inside outline i
        rows = _rows[i]
        r = rows.get(y)
        if r is None:
            r = _row(i, y)
        if r is False:
            return False
        n = len(r)
        a = bisect_right(r, x - margin)
        if (n - a) & 1 == 0:
            return False
        # x - margin <= x <= x + margin: equal counts at both ends pin the
        # middle (bisect is monotone), so one compare settles all three.
        if bisect_right(r, x + margin) != a:
            if (n - bisect_right(r, x + margin)) & 1 == 0 \
                    or (n - bisect_right(r, x)) & 1 == 0:
                return False
        yu = y + margin
        ru = rows.get(yu)
        if ru is None:
            ru = _row(i, yu)
        if not _odd(ru, x):
            return False
        yd = y - margin
        rd = rows.get(yd)
        if rd is None:
            rd = _row(i, yd)
        return _odd(rd, x)

    _nidx = range(len(idxs))

    def clear(x, y):
        for i in _nidx:
            if _disc_in(i, x, y):
                break
        else:
            return False
        for obj in buckets.get((int(x), int(y)), ()):
            if obj[0] == 'c':
                _, cx, cy, r = obj
                if math.hypot(x - cx, y - cy) < r + margin:
                    return False
            elif obj[0] == 's':
                s = obj[1]
                dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
                L2 = dx * dx + dy * dy
                t = max(0.0, min(1.0, ((x - s.start_x) * dx +
                                       (y - s.start_y) * dy) / L2)) if L2 else 0.0
                if math.hypot(x - (s.start_x + t * dx),
                              y - (s.start_y + t * dy)) < s.width / 2 + margin:
                    return False
            else:
                if point_to_pad_distance(x, y, obj[1]) < margin:
                    return False
        return True

    # The ratsnest anchor often sits at the island EDGE and fails the
    # conservative disc test; spiral to the nearest clear cell within ~1mm.
    g0 = (round(start[0] / step), round(start[1] / step))
    seed = None
    for rr in range(0, 5):
        for dgx in range(-rr, rr + 1):
            for dgy in range(-rr, rr + 1):
                if max(abs(dgx), abs(dgy)) != rr:
                    continue
                gx, gy = g0[0] + dgx, g0[1] + dgy
                if clear(gx * step, gy * step):
                    seed = (gx, gy)
                    break
            if seed:
                break
        if seed:
            break
    if seed is None:
        return set()
    # Already traced this component (from a different anchor on the same
    # island)? Same predicate + same seed-component => same BFS => same set.
    if cache is not None:
        for _comp in cache.get(('comp', _ckey), ()):
            if seed in _comp:
                return set(_comp)
    cells = {seed}
    q = deque([seed])
    while q and len(cells) < max_cells:
        gx, gy = q.popleft()
        for dgx, dgy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            n = (gx + dgx, gy + dgy)
            if n in cells:
                continue
            if clear(n[0] * step, n[1] * step):
                cells.add(n)
                q.append(n)
    if cache is not None and len(cells) < max_cells:
        cache.setdefault(('comp', _ckey), []).append(frozenset(cells))
    return cells


def _island_seed_points(cells, step, pcb_data, net_id, layer,
                        routing_layers, start, max_cell_pts=24,
                        track_half=0.0):
    """Seeds across the traced island: every existing via and THT pad on it
    (the best join points -- they already bond the fill), SMD pads and track
    ends on the zone layer, a subsample of the fill itself, and the reported
    point. Multi-source A* then attaches wherever is cheapest.

    Seeds are stamped source/target cells and override the obstacle map's
    NPTH drill keep-out, so bare-fill seeds (and the raw reported point) are
    filtered to the NPTH-to-track fab floor at `track_half` (#390) -- zone
    fill lawfully sits closer to a no-copper hole than track copper may.
    Existing vias/pads/track-ends are kept as-is: they are already copper."""
    from plane_region_connector import _npth_holes
    from obstacle_map import resolve_hole_clearance
    import routing_defaults as defaults

    def inside(x, y):
        return (round(x / step), round(y / step)) in cells

    # npth_floor_ok, with its board floor resolved ONCE per call: resolving
    # it stats the project file each time, which was most of this function's
    # cost when it ran per fill cell. Same comparison, same arithmetic.
    _floor = max(defaults.NPTH_TO_TRACK_CLEARANCE,
                 resolve_hole_clearance(pcb_data, None))
    _holes = [(hx, hy, hdia / 2.0 + (max(_floor, own) + track_half))
              for hx, hy, hdia, own in _npth_holes(pcb_data)]

    def floor_ok(x, y):
        for hx, hy, lim in _holes:
            if math.hypot(x - hx, y - hy) < lim:
                return False
        return True
    pts = []
    for v in pcb_data.vias:
        if v.net_id == net_id and inside(v.x, v.y):
            pts.append((v.x, v.y))  # via: all layers
    for p in pcb_data.pads_by_net.get(net_id, []):
        if not inside(p.global_x, p.global_y):
            continue
        if p.drill > 0 or '*.Cu' in p.layers:
            pts.append((p.global_x, p.global_y, routing_layers[0]))
            pts.append((p.global_x, p.global_y, routing_layers[-1]))
        elif layer in p.layers:
            pts.append((p.global_x, p.global_y, layer))
    for s in pcb_data.segments:
        if s.net_id == net_id and s.layer == layer \
                and inside(s.start_x, s.start_y):
            pts.append((s.start_x, s.start_y, layer))
    cell_pts = [(gx * step, gy * step, layer) for gx, gy in cells
                if floor_ok(gx * step, gy * step)]
    if len(cell_pts) > max_cell_pts:
        stride = len(cell_pts) // max_cell_pts + 1
        cell_pts = cell_pts[::stride]
    pts.extend(cell_pts)
    if floor_ok(start[0], start[1]):
        pts.append((start[0], start[1], layer))
    return pts


def _snap_zone_anchor(pcb_data, net_id, x, y, layer, clearance, cache=None):
    """Canonicalize a kicad-reported Zone anchor to a stable point on its
    fill island. kicad-cli's fill/ratsnest anchor coordinates wobble from
    run to run (its zone fill is threaded), and every downstream decision
    keyed on the raw coordinates -- the same-position test, the Zone|Zone
    split, the attempted-retry cap keys, the routed seed sets -- wobbles
    with them, so identical invocations ship different copper. Trace the
    island the anchor lands on and return the lexicographically smallest
    fill cell's center: the same island always yields the same point.

    The trace's margin ladder can succeed at different rungs for different
    anchor positions on the same island (a pocketed anchor needs a finer
    rung than a clear one), which would change the traced cell set -- so
    one refinement pass re-traces from the canonical candidate (open fill,
    coarse rung) to make the result rung-independent. Returns (x, y)
    unchanged when no island is traceable or the trace over-floods.

    `cache` is forwarded to _trace_real_island (see its docstring). Snapping a
    round's anchors is the oracle's single hottest phase -- every anchor
    re-flooded its island from scratch, and a plane net's links overwhelmingly
    share a handful of islands, so the identical flood ran dozens of times
    (storm_tracker: 362 anchors, 155s -> 1.3s).
    """
    if not layer:
        return x, y
    zp = [z.polygon for z in (getattr(pcb_data, 'zones', []) or [])
          if z.net_id == net_id and z.layer == layer
          and getattr(z, 'polygon', None)]
    if not zp:
        return x, y
    _cap = 40000

    def _trace(sx, sy):
        for _m in (max(clearance, 0.2) + 0.1, 0.2, 0.15):
            cells = _trace_real_island((sx, sy), net_id, layer, pcb_data,
                                       zp, _m, max_cells=_cap, cache=cache)
            if cells:
                return cells
        return None

    cells = _trace(x, y)
    if not cells or len(cells) >= _cap:
        return x, y
    gx, gy = min(cells)
    cells2 = _trace(gx * 0.25, gy * 0.25)
    if cells2 and len(cells2) < _cap:
        gx, gy = min(cells2)
    return gx * 0.25, gy * 0.25


def _merge_collinear(route_points, keep=frozenset()):
    """Collapse same-layer collinear runs of raw grid steps into single
    long segments, matching how other tracks are written. Points in `keep`
    (via positions) always stay as vertices so every via sits on a segment
    endpoint."""
    if len(route_points) < 3:
        return route_points
    out = [route_points[0]]
    for p in route_points[1:]:
        if len(out) >= 2:
            x1, y1, l1 = out[-2]
            x2, y2, l2 = out[-1]
            x3, y3, l3 = p
            if (round(x2, 3), round(y2, 3)) in keep:
                pass  # via vertex: never merged away
            elif l1 == l2 == l3:
                cross = (x2 - x1) * (y3 - y2) - (y2 - y1) * (x3 - x2)
                dot = (x2 - x1) * (x3 - x2) + (y2 - y1) * (y3 - y2)
                if abs(cross) < 1e-9 and dot >= 0:
                    out[-1] = p
                    continue
        out.append(p)
    return out


def _fold_close_via_hop(route_points, keep_xy, drop_xy):
    """Drop the layer change at `drop_xy` by moving the hop that joins it to
    the link's previous layer change at `keep_xy` onto the layer the path
    leaves `drop_xy` on: in -> mid (keep), a run on mid, mid -> out (drop)
    becomes in -> out at `keep_xy` and the run on out, so the dropped hole is
    never drilled. A #340 connector on `out` would join the same points but
    leave the run on mid as a stub hanging off the kept via.

    Returns (route_points, keep_still_changes_layer) -- False when in == out,
    so the hop was a dip and `keep_xy` needs no hole either -- or None when
    another layer change lies between the two (the caller bridges instead).
    """
    def _at(p, xy):
        return abs(p[0] - xy[0]) < 1e-6 and abs(p[1] - xy[1]) < 1e-6
    changes = [i for i in range(len(route_points) - 1)
               if route_points[i][2] != route_points[i + 1][2]
               and _at(route_points[i], route_points[i + 1])]
    jd = next((i for i in changes if _at(route_points[i], drop_xy)), None)
    before = [i for i in changes if jd is not None and i < jd]
    if not before or not _at(route_points[before[-1]], keep_xy):
        return None
    ik = before[-1]
    out_l = route_points[jd + 1][2]
    pts = (list(route_points[:ik + 1])
           + [(x, y, out_l) for x, y, _l in route_points[ik + 1:jd + 1]]
           + list(route_points[jd + 2:]))
    if pts[ik][2] == out_l:
        del pts[ik + 1]
        return pts, False
    return pts, True


def _layers_at(route_points, x, y):
    """The layers of the route's legs that start or end at (x, y), by name.
    Copper is laid in this order, and what reads the board after it can depend
    on the order; a set of names has another one in every process."""
    layers = set()
    for (x1, y1, l1), (x2, y2, l2) in zip(route_points, route_points[1:]):
        if (abs(x1 - x) < 1e-6 and abs(y1 - y) < 1e-6) or \
                (abs(x2 - x) < 1e-6 and abs(y2 - y) < 1e-6):
            layers |= {l1, l2}
    return sorted(layers)


def clamp_emitted_width(route_points, extra_conn, used_width, nominal_width,
                        pcb_data, net_id, config, ladder=(0.2, 0.4, 0.8)):
    """The widest width <= `used_width` at which the copper ABOUT TO BE WRITTEN
    (`route_points` plus the same-net weld connectors `extra_conn`) actually
    clears foreign copper, the board edge and NPTH drills. Floors at
    `nominal_width`.

    Issue #495/#496. The oracle's width upgrade validates the route the ladder
    produced, but that is not always the route that ships:

    * A DEGENERATE wide route (fewer than 2 points) has no same-layer legs, and
      wide_route_clear returns True vacuously for a leg-less route -- so the
      upgrade is accepted on an empty check. The caller then re-routes with
      track_margin=0 (geometry sized for the NOMINAL width) and that real path
      inherits the upgraded width. The exact-fill tier re-routes after the
      ladder for the same reason.
    * The weld connectors are synthesized after the ladder and were never
      clearance-checked at all.

    On rp2350_fpga_eensy that shipped 8 GND straps 0.026-0.361mm inside J1's
    0.65mm USB-C mounting hole, emitted at 0.8mm against a map stamped for
    0.0762. Stepping DOWN only ever declines the upgrade -- the nominal width is
    what the route was planned at -- so this can never lose a link that would
    otherwise have shipped.
    """
    if used_width <= nominal_width:
        return used_width
    w = used_width
    while w > nominal_width and not emitted_copper_clear(
            route_points, extra_conn, w, pcb_data, net_id, config):
        lower = [c for c in (nominal_width,) + tuple(ladder) if c < w]
        w = max(lower)
    return w


def widen_link_legs(route_points, used_width, pcb_data, net_id, config,
                    piece_mm=None):
    """An oracle link's legs as ``[(x1, y1, x2, y2, layer, width)]`` (#1169):
    each at the NET's own requested width wherever that copper clears, and at
    ``used_width`` only through the pinch.

    The width ladder above re-routes the WHOLE link at each width and stops at
    the first that does not fit, and the exact-fill tier has no ladder at all,
    so one pinch anywhere shipped the whole strap at the class width
    (complex_hierarchy: GND 74.0 of 92.9 mm under its requested 0.6, all of it
    oracle copper, where 58.6 mm of it fits at 0.6). This is the bulk route's
    piecewise rule (#1033, ``_widen_fitting_pieces``) applied to the copper
    about to be written, judged by the same exact check every oracle width
    decision uses (``wide_route_clear``: foreign copper, board edge, NPTH
    drills): a leg that clears whole ships wide whole; otherwise it is cut
    into ``_WIDEN_PIECE_MM`` pieces and each is judged with its own end caps.
    Both tiers emit through it."""
    from plane_region_connector import wide_route_clear
    from single_ended_routing import _WIDEN_PIECE_MM
    piece = piece_mm or _WIDEN_PIECE_MM
    bec = getattr(config, 'board_edge_clearance', 0.0)
    out = []
    for k in range(len(route_points) - 1):
        x1, y1, l1 = route_points[k]
        x2, y2, l2 = route_points[k + 1]
        if l1 != l2 or (abs(x1 - x2) < 1e-9 and abs(y1 - y2) < 1e-9):
            continue
        try:
            want = float(config.get_net_track_width(net_id, l1))
        except Exception:                                   # noqa: BLE001
            want = used_width
        if want <= used_width + 1e-9:
            out.append((x1, y1, x2, y2, l1, used_width))
            continue

        def _ok(a, b, _l=l1, _w=want):
            return wide_route_clear([(a[0], a[1], _l), (b[0], b[1], _l)], _w,
                                    pcb_data, net_id, config,
                                    board_edge_clearance=bec)
        if _ok((x1, y1), (x2, y2)):
            out.append((x1, y1, x2, y2, l1, want))
            continue
        n = int(math.ceil(math.hypot(x2 - x1, y2 - y1) / piece))
        if n <= 1:
            out.append((x1, y1, x2, y2, l1, used_width))
            continue
        pts = [(x1 + (x2 - x1) * i / n, y1 + (y2 - y1) * i / n) for i in range(n)]
        pts.append((x2, y2))
        flags = [_ok(pts[i], pts[i + 1]) for i in range(n)]
        i = 0
        while i < n:
            j = i
            while j < n and flags[j] == flags[i]:
                j += 1
            out.append((pts[i][0], pts[i][1], pts[j][0], pts[j][1], l1,
                        want if flags[i] else used_width))
            i = j
    return out


def neck_refusal(legs, extra_conn, used_width, pcb_data, net_id,
                            config) -> str:
    """Why this link's copper may not be as narrow as it is, else ''.

    No piece of it goes below the track width a rule of the board asks of the
    net on its layer (rule_width_bounds): the link stays open instead, as a net
    of the route step does.

    Under ``--escalation off`` a net's copper keeps its own width (get_net_track_width on
    each layer), with the one exception fab_tiers documents: a neck of at
    most PAD_ENTRY_NECK_MM of path at a pad entry. A link's under-width
    copper must therefore total no more than that and lie within it of one
    of the net's pads. Under ``board`` / ``fab`` nothing is refused here
    (the narrowing is disclosed by the caller). ``legs`` are
    ``(x1, y1, x2, y2, layer, width)``; ``extra_conn`` ``(p1, p2, layer)``
    at ``used_width``."""
    from fab_tiers import may_narrow
    from routing_defaults import PAD_ENTRY_NECK_MM
    pieces = list(legs) + [(p1[0], p1[1], p2[0], p2[1], l, used_width)
                           for p1, p2, l in extra_conn]
    for *_ends, l, w in pieces:
        least = config.rule_width_bounds(net_id, l, w)
        if w < least - 1e-6:
            return f"{w:g} mm wide on {l}, where a rule of the board asks for {least:g} mm"
    if may_narrow():
        return ''
    narrow = []
    for x1, y1, x2, y2, l, w in pieces:
        try:
            want = float(config.get_net_track_width(net_id, l))
        except Exception:                                   # noqa: BLE001
            continue
        if w < want - 1e-6:
            narrow.append((x1, y1, x2, y2, w, want))
    if not narrow:
        return ''
    total = sum(math.hypot(x2 - x1, y2 - y1) for x1, y1, x2, y2, _w, _r in narrow)
    if total > PAD_ENTRY_NECK_MM + 1e-6:
        return (f"--escalation off: {total:.2f} mm below the net's "
                f"{narrow[0][5]:g} mm, over the {PAD_ENTRY_NECK_MM:g} mm "
                f"pad-entry allowance")
    pads = list(getattr(pcb_data, 'pads_by_net', {}).get(net_id, []) or [])

    def _to_pad(x, y):
        best = math.inf
        for p in pads:
            dx = max(abs(x - p.global_x) - (p.size_x or 0) / 2, 0.0)
            dy = max(abs(y - p.global_y) - (p.size_y or 0) / 2, 0.0)
            best = min(best, math.hypot(dx, dy))
        return best
    for x1, y1, x2, y2, w, want in narrow:
        if max(_to_pad(x1, y1), _to_pad(x2, y2)) > PAD_ENTRY_NECK_MM + 1e-6:
            return (f"--escalation off: {w:g} mm copper below the net's "
                    f"{want:g} mm away from any pad entry")
    return ''


def emitted_copper_clear(route_points, extra_conn, width, pcb_data, net_id,
                         config):
    """True when the copper about to be written -- `route_points` at `width`
    PLUS the same-net weld connectors `extra_conn` -- clears foreign copper,
    the board edge and NPTH drills.

    Split out of clamp_emitted_width so the caller can also ask the question at
    the NOMINAL width, where there is no lower rung left to fall back to.
    """
    from plane_region_connector import wide_route_clear
    bec = getattr(config, 'board_edge_clearance', 0.0)
    if not wide_route_clear(route_points, width, pcb_data, net_id, config,
                            board_edge_clearance=bec):
        return False
    for (p1, p2, layer) in (extra_conn or []):
        if not wide_route_clear([(p1[0], p1[1], layer), (p2[0], p2[1], layer)],
                                width, pcb_data, net_id, config,
                                board_edge_clearance=bec):
            return False
    return True


def rescue_copper_clear(segments, pcb_data, net_id, config, vias=(), in_mask=False):
    """True when a rescue-ladder result's segments, each at its own width,
    clear foreign copper, the board edge, NPTH drills and keep-outs --
    `wide_route_clear`, the measurement `emitted_copper_clear` makes for the
    main link path (#2004).

    The weld escalation and the exact-fill strap commit a rescue result
    directly, and the rescue's fine-grid A* judges clearance on its grid
    map: an off-grid foreign track is rounded there, and an exact-fill
    endpoint seeds a cell beside the fill's edge, so the copper as written
    could graze what the map said was clear (zynq_ad9364: a 0.0889 GND strap
    14 um inside clearance of an off-grid fanout track). Segments are graded
    per width, one call each: a None-layer point between two segments
    separates them, so no leg is invented between them.

    Its `vias` are graded too (#2010), each against the board as KiCad
    grades a barrel: foreign copper on every layer it spans, drill to drill
    on any net and the board's hole rules (check_drc.new_copper_refusal),
    filled footprint copper (filled_graphic_refusal) and the outline
    (BoardEdgeGate). A rescue via's clearance was judged on the same grid
    map as its tracks.

    `in_mask`: the rescue found its way without the mask openings of the other
    nets' pads (net_rescue.attempt_edge_at_last), so it is judged without."""
    if in_mask:
        from mask_openings import lifted
        with lifted(pcb_data):
            return rescue_copper_clear(segments, pcb_data, net_id, config, vias)
    from plane_region_connector import wide_route_clear
    bec = getattr(config, 'board_edge_clearance', 0.0)
    by_width = {}
    for s in segments or ():
        by_width.setdefault(s.width, []).append(s)
    for width, segs in by_width.items():
        pts = []
        for s in segs:
            if pts:
                pts.append((s.start_x, s.start_y, None))
            pts.append((s.start_x, s.start_y, s.layer))
            pts.append((s.end_x, s.end_y, s.layer))
        if not wide_route_clear(pts, width, pcb_data, net_id, config,
                                board_edge_clearance=bec):
            return False
    vias = list(vias or ())
    if vias:
        from check_drc import (new_copper_refusal, filled_graphic_refusal,
                               BoardEdgeGate)
        if new_copper_refusal((), vias, pcb_data, config):
            return False
        if filled_graphic_refusal(pcb_data, vias, config.clearance):
            return False
        edge = BoardEdgeGate(pcb_data, bec or 0.0)
        if edge and any(edge.via_refused(v.x, v.y, v.size) for v in vias):
            return False
    return True


def _largest_track_component_points(pcb_data, net_id, max_pts: int = 40):
    """Sample points (x, y, layer) on the net's largest track+via copper
    component, graded WITHOUT any zone-fill credit. The biggest genuine
    copper harness is the best available proxy for 'the main cluster'."""
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    if not segs:
        return []
    r = check_net_connectivity(net_id, segs, vias, [], [], return_graph=True)
    graph = r.get('graph')
    if not graph:
        return []
    uf = UnionFind()
    for a, b in graph.get('edges', []):
        uf.union(a, b)
    from collections import defaultdict
    comp_len = defaultdict(float)
    comp_segs = defaultdict(list)
    for i, s in enumerate(segs):
        if getattr(s, 'sense', ''):
            continue  # #1279: sense copper connects, it is never a target
        root = uf.find(2 * i)
        comp_len[root] += math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        comp_segs[root].append(s)
    if not comp_len:
        return []
    best = max(comp_len, key=comp_len.get)
    pts = []
    for s in comp_segs[best]:
        pts.append((s.start_x, s.start_y, s.layer))
        pts.append((s.end_x, s.end_y, s.layer))
    if len(pts) > max_pts:
        stride = len(pts) // max_pts + 1
        pts = pts[::stride]
    return pts


def _via_abuts_graphic(vias_, segs) -> bool:
    """True if any of `vias_` overlaps a same-net GRAPHIC in `segs` (#337 art).

    Graphics ARE copper to KiCad (and to our connectivity graph since it
    conducts through board art), so a barrel touching one is joined to the
    net through it. Every
    debris deleter has to honour this or it removes a real connection: the
    segment-based guards test `any(seg.graphic)` over the cluster, which is
    vacuous for a cluster that has no segments. No layer test -- a barrel
    spans them.
    """
    art = [g for g in segs if getattr(g, 'graphic', False)]
    if not art:
        return False
    for v in vias_:
        for g in art:
            dx, dy = g.end_x - g.start_x, g.end_y - g.start_y
            L2 = dx * dx + dy * dy
            t = (max(0.0, min(1.0, ((v.x - g.start_x) * dx
                                    + (v.y - g.start_y) * dy) / L2))
                 if L2 else 0.0)
            if math.hypot(v.x - (g.start_x + t * dx),
                          v.y - (g.start_y + t * dy)) \
                    <= v.size / 2.0 + g.width / 2 + 1e-6:
                return True
    return False


def _delete_stranded_link_fragment(pcb_data, net_id, pt_a, pt_b):
    """When either link endpoint sits on a PAD-LESS copper cluster of the
    net (per the authoritative connectivity graph, vias/zone credit
    included), return (segments, vias) of that cluster for deletion; else
    None. A pad-less cluster is invisible to our pads-only "connected"
    verdict and protected as input copper by every cleanup, so KiCad
    demands a link to it forever -- deleting the dead fragment IS the
    resolution (no cluster, no ratsnest demand). Graphics-art components
    are never touched, nor is a cluster holding locked or sense-held copper
    (#1261): a locked lone via is a port a later step joins."""
    import math
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    pads = pcb_data.pads_by_net.get(net_id, [])
    zones = [z for z in (getattr(pcb_data, 'zones', None) or [])
             if z.net_id == net_id]
    # VIA-ONLY copper counts (#659 audit): a failed reroute strips a net's
    # tracks and keeps the barrels, so `not segs` is a live case, not an
    # empty one. Measured on spartan6_4layer step 6, this early return plus
    # the segment-only search below refused ALL 10 of the net's bare orphan
    # vias -- and the caller then falls through to the WELD path and routes
    # copper to dead metal, the outcome #659 exists to stop.
    if not pads or (not segs and not vias):
        return None
    r = check_net_connectivity(net_id, segs, vias, pads, zones,
                               return_graph=True, pcb_data=pcb_data)
    g = r.get('graph')
    if not g:
        return None
    uf = UnionFind()
    for a, b in g.get('edges', []):
        uf.union(a, b)
    pad_roots = {uf.find(rep)
                 for rep in (g.get('pad_index_repr') or {}).values()}
    zone_roots = {uf.find(rep)
                  for rep in (g.get('zone_index_repr') or {}).values()}
    via_reprs = g.get('via_index_repr') or {}

    def _cluster_at(pt):
        px, py = pt
        best, bd = None, 0.35
        for i, s in enumerate(segs):
            dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
            L2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((px - s.start_x) * dx
                                   + (py - s.start_y) * dy) / L2)) \
                if L2 else 0.0
            d = math.hypot(px - (s.start_x + t * dx),
                           py - (s.start_y + t * dy))
            if d < bd:
                best, bd = i, d
        if best is not None:
            return uf.find(2 * best)
        # No segment within reach: the endpoint can be a BARE VIA (#659
        # audit). Match the barrel itself, nearest first.
        vbest, vbd = None, None
        for j, v in enumerate(vias):
            rep = via_reprs.get(j)
            if rep is None:
                continue
            d = math.hypot(px - v.x, py - v.y)
            if d <= max(0.35, v.size / 2.0 + 0.05) and (vbd is None or d < vbd):
                vbest, vbd = j, d
        return None if vbest is None else uf.find(via_reprs[vbest])

    for pt in (pt_a, pt_b):
        root = _cluster_at(pt)
        if root is None or root in pad_roots or root in zone_roots:
            continue
        csegs = [s for i, s in enumerate(segs) if uf.find(2 * i) == root]
        if any(getattr(s, 'graphic', False) for s in csegs):
            continue
        # ...and a VIA-ONLY cluster has no csegs at all, so the test above is
        # vacuous for it (#659 audit follow-up). A barrel sitting on same-net
        # ART is joined to it in copper -- KiCad credits the graphic, we do
        # not -- so deleting it breaks a connection that existed. Measured on
        # openstint /A-: 0 unconnected items became 2.
        _cv = [v for j, v in enumerate(vias)
               if via_reprs.get(j) is not None and uf.find(via_reprs[j]) == root]
        if _cv and _via_abuts_graphic(_cv, segs):
            continue
        cvias = [v for j, v in enumerate(vias)
                 if via_reprs.get(j) is not None
                 and uf.find(via_reprs[j]) == root]
        if any(is_immutable_copper(x) for x in csegs + cvias):
            continue
        if csegs or cvias:
            return csegs, cvias
    return None


def _seed_edge_clearance(config):
    """The edge keep-out the obstacle map stamps for `config`: its
    board_edge_clearance, else its clearance (obstacle_map's own fallback)."""
    bec = getattr(config, 'board_edge_clearance', 0.0) or 0.0
    return bec if bec > 0 else (getattr(config, 'clearance', 0.0) or 0.0)


def seeds_clear_of_edge(seeds, pcb_data, edge_clearance, track_half):
    """`seeds` ((x, y[, layer]) tuples) without those a strap could not START
    at: within `edge_clearance + track_half` of the board edge (#1168).

    A source/target cell OVERRIDES the static board-edge keep-out in the
    obstacle map (it has to: a seed is where the route must be allowed to
    begin), so a seed inside the band hands the A* a start in copper the
    run's own edge floor forbids. The exact-fill tier's seeds are fill
    interior points, and the fill they come from is refilled against the
    PROJECT's edge rule -- sonde_xilinx declares 0.01 mm, the run pins 0.2,
    and its GND strap ended 0.0275 mm inside the band. Measured against
    every Edge.Cuts ring (outlines and cutouts), else the board bounds."""
    if not seeds or not edge_clearance or edge_clearance <= 0:
        return list(seeds or ())
    need = edge_clearance + track_half - 1e-9
    import numpy as np
    xy = np.asarray([(p[0], p[1]) for p in seeds], dtype=float)
    from check_drc import board_edge_geometry
    rings, _outer, _cuts = board_edge_geometry(pcb_data.board_info)
    if rings:
        import shapely
        from shapely.geometry import LineString, MultiLineString
        lines = MultiLineString([LineString(list(r) + [r[0]]) for r in rings])
        d = shapely.distance(lines, shapely.points(xy))
    else:
        bb = getattr(pcb_data.board_info, 'board_bounds', None)
        if not bb:
            return list(seeds)
        d = np.minimum.reduce([xy[:, 0] - bb[0], bb[2] - xy[:, 0],
                               xy[:, 1] - bb[1], bb[3] - xy[:, 1]])
    return [p for p, dd in zip(seeds, d) if dd >= need]


def _end_cluster(clusters, end, containing, tol=0.1):
    """Index into `clusters` (exact_clusters' list) of the cluster a link end
    lies on, or None. A zone end is its island's cluster; a pad, track or via
    end is the cluster holding a pad centre, track end or via within `tol` of
    it on its layer (a via point, layer None, matches any layer)."""
    import math as _m
    x, y, layer, kind = end
    if kind == 'zone':
        ii, _ = containing(x, y, layer)
        if ii is None:
            return None
        for k, c in enumerate(clusters):
            if ii in c['islands']:
                return k
        return None
    best = None
    for k, c in enumerate(clusters):
        for px, py, pl in c['points']:
            if layer and pl and pl != layer and '*' not in pl:
                continue
            d = _m.hypot(px - x, py - y)
            if d <= tol and (best is None or d < best[0]):
                best = (d, k)
    return best[1] if best else None


def _link_order(link):
    """A sort key for links: by net and ends, never by the order a report
    lists them in (a layer may be None)."""
    return tuple([link[0]] + [(e[0], e[1], str(e[2]), e[3])
                              for e in link[1:3]])


def _in_one_piece(clusters, a, b) -> bool:
    """True when kicad-cli's link a|b lies inside one of the net's `clusters`
    (exact_clusters' list): there is only one, or both ends are items on the
    same one. A zone end places nothing -- it names the zone and its
    outline's first corner, never the island."""
    if len(clusters) < 2:
        return True
    if 'zone' in (a[3], b[3]):
        return False
    k = _end_cluster(clusters, a, None)
    return k is not None and k == _end_cluster(clusters, b, None)


def union_links(exact, cli, names, clusters):
    """The round's links from the two sources (#648): kicad-cli's report says
    WHICH nets are open, the exact source where. Returns (links, dropped,
    unseen, left).

    kicad-cli's connectivity is threaded, and its ratsnest has no tie-break:
    of one unchanged board it names other END POINTS from one call to the
    next (two touching tracks of one cluster, say), in another order. So
    none of its ends becomes copper where our clusters show the gap. A link
    whose ends lie on two of them is a gap `exact` already holds a link for:
    it has one for every cluster with copper but the primary. What the
    report's own ends were good for, a second way over the same gap, is
    `second_ways`'.

    Per net of `names`: KiCad demands nothing -> no link (`dropped` counts
    ours: the clusters split bonded copper now and then). Else ours, plus the
    links KiCad reports INSIDE one of our clusters (`unseen`): we show no gap
    to derive ends from, and the net is open all the same, so these keep
    KiCad's own ends (the caller asks KiCad again before it believes them).
    So does every link of an open net we hold no link for at all: a pour that
    keeps its islands has KiCad ask for one of bare fill, which `exact`
    skips, and without KiCad's link the net would read complete. `left`
    counts what KiCad demands of a net beyond the links it gets here, which
    the next round asks for again. Links on other nets come from both
    sources; they only say where the debris pass looks."""
    out = [l for l in exact if l[0] not in names]
    seen = {(l[0], round(l[1][0], 3), round(l[1][1], 3),
             round(l[2][0], 3), round(l[2][1], 3)) for l in out}
    by_net: Dict[str, list] = {}
    for l in sorted(cli, key=_link_order):
        if l[0] in names:
            by_net.setdefault(l[0], []).append(l)
            continue
        k = (l[0], round(l[1][0], 3), round(l[1][1], 3),
             round(l[2][0], 3), round(l[2][1], 3))
        if k not in seen:
            seen.add(k)
            out.append(l)
    dropped = unseen = left = 0
    for net in sorted(names):
        ours = [l for l in exact if l[0] == net]
        if net not in by_net:
            dropped += len(ours)
            continue
        blind = [l for l in by_net[net]
                 if not ours
                 or _in_one_piece(clusters.get(net) or [], l[1], l[2])]
        out += ours + blind
        unseen += len(blind)
        left += max(0, len(by_net[net]) - len(ours) - len(blind))
    return out, dropped, unseen, left


def second_ways(links, clusters) -> Dict[str, list]:
    """{net: [(P, Q), ...]} for the nets of `links`: one copper point (x, y,
    layer) of each cluster but the primary, and one of the primary. The link
    loop tries such a pair after the net's own links, when P and Q still lie
    on two clusters (`_copper_gap`): an exact link's nearest approach is
    mostly a point of the fill's edge, exactly the zone clearance from what
    carved it, and a track started there can graze, where one from the same
    cluster's pads or vias clears. A cluster of bare fill has none."""
    out: Dict[str, list] = {}
    for net in sorted({l[0] for l in links}):
        cl = clusters.get(net) or []
        if len(cl) < 2 or not cl[0]['copper_points']:
            continue
        ways = [(c['copper_points'][0], cl[0]['copper_points'][0])
                for c in cl[1:] if c['copper_points']]
        if ways:
            out[net] = ways
    return out


def _copper_gap(clusters, p, q, usable=None):
    """The nearest approach of the COPPER (pads, track ends, vias) of the
    clusters p and q lie on, as two points (x, y, layer), or None when they
    are one cluster or have no copper `usable(x, y)` accepts. Points are
    taken in coordinate order, so equal gaps resolve alike on every run."""
    from kicad_exact_fill import nearest_pair
    kp, kq = (_end_cluster(clusters, (*e, 'track'), None) for e in (p, q))
    if kp is None or kq is None or kp == kq:
        return None
    pts = [sorted({c for c in clusters[k]['copper_points']
                   if usable is None or usable(c[0], c[1])},
                  key=lambda c: (c[0], c[1], str(c[2]))) for k in (kp, kq)]
    a, b = nearest_pair(*pts)
    return None if a is None else (a, b)


def _exact_fill_endpoints(pcb_data, net_id, net_name, A, B, exact_map,
                          track_half=0.1, edge_clearance=0.0):
    """Strap endpoints from KiCad's EXACT fill (kicad_exact_fill): the two
    clusters' nearest approach, as (src_seeds, tgt_seeds, pa, pb, layer).

    The approximate island tracer fails on marginal pinches: it walks
    straight through the very gap KiCad's polygon math splits, seeds both
    sides as one island, and the weld bonds an island to itself. Exact
    filled_polygon islands make the split unambiguous: a same-point
    zone|zone link resolves to (its island) vs (every OTHER island + the
    main track cluster); a distinct-endpoint link resolves each end to its
    containing island when one exists. Returns None when exact geometry
    cannot separate two clusters (both ends in one island = the refill
    flicker class; no fill on this net; approach implausibly far), and the
    string 'cross-board' when the two clusters lie on DIFFERENT board
    outlines: on a multi-outline panel Edge.Cuts clips the fill per
    sub-board, the link is board-to-board and no copper can ever join it
    (g474's pad-less Earth pour, len42's per-board GND -- pad-less nets
    never enter the pad-based per-outline grading, so they surface here).
    Without the guard the A* burns its whole budget against the outline
    gap (546k iterations on g474)."""
    import math as _m
    import numpy as np
    from kicad_exact_fill import point_in_poly, sample_poly_edges
    from check_connected import point_in_polygon as _pip
    ax, ay, al, ak = A
    bx, by, bl, bk = B
    _outlines = pcb_data.board_info.board_outlines or []
    _multi = len(_outlines) >= 2

    def _outline_of(x, y):
        if not _multi:
            return None
        for _oi, _o in enumerate(_outlines):
            if _pip(x, y, _o):
                return _oi
        return None

    islands = []
    for (nn, layer), polys in exact_map.items():
        if nn != net_name:
            continue
        for p in polys:
            islands.append((layer, p))
    if not islands:
        return None

    samples_cache = {}

    def _samples(idx):
        if idx not in samples_cache:
            layer, poly = islands[idx]
            samples_cache[idx] = [(x, y, layer)
                                  for x, y in sample_poly_edges(poly)]
        return samples_cache[idx]

    def _containing(x, y, prefer):
        """(island index, contained) for an anchor, or (None, False).

        An anchor on a NAMED layer is copper on that layer only, so only
        that layer's islands can hold it. Falling through to any layer that
        covers the point (the inner planes cover nearly everything) named
        two parts of the PRIMARY cluster as the link's sides, and their
        nearest approach is wherever their outlines coincide -- the board
        edge: on one board's GND, a carved-off BGA ball was 'strapped' at
        an In1<->F.Cu point 30 mm away, zero copper, every round.
        A via or barrel end (None, '*.Cu') is on every layer it spans."""
        named = prefer is not None and '*' not in str(prefer) \
            and '&' not in str(prefer)
        for i, (layer, poly) in enumerate(islands):
            if named and layer != prefer:
                continue
            if point_in_poly(x, y, poly):
                return i, True
        # Edge quantization: the anchor can sit ON the island boundary;
        # take the island whose edge passes within 1mm, nearest first.
        cand = []
        for i, (layer, poly) in enumerate(islands):
            if named and layer != prefer:
                continue
            d = min((_m.hypot(px - x, py - y)
                     for px, py, _ in _samples(i)), default=float('inf'))
            if d <= 1.0:
                cand.append((d, i))
        return (min(cand)[1], False) if cand else (None, False)

    same_pt = abs(ax - bx) < 1e-6 and abs(ay - by) < 1e-6
    # A ZONE end that no island holds is kicad-cli's stand-in anchor too
    # (#1564): it names the zone outline's first corner, which on a
    # non-rectangular board lies outside the outline, so containment names
    # nothing and the strap had no side to start from. The OTHER end is real
    # copper; `_real_end` keeps it to pick its cluster below.
    _real_end = None
    if not same_pt:
        for _E, _O in ((A, B), (B, A)):
            if _E[3] == 'zone' and _containing(_E[0], _E[1], _E[2])[0] is None:
                _real_end = _O
                break

    def _island_outline(idx):
        s = _samples(idx)
        return _outline_of(s[0][0], s[0][1]) if s else None

    # CLUSTER MODE (#648/#666): a coincident zone|zone anchor is an
    # OUTLINE-VERTEX artifact (kicad-cli anchors both ends at each zone
    # outline's first corner), not the gap. Anchor containment then names
    # whichever island's edge passes nearest the artifact -- on the #589
    # champion the 340mm2 main flood at the board corner -- so every strap
    # bonded already-connected copper while the real orphan (a 0.5mm2
    # BGA-ball sliver 30mm away, {island F8, pad U3.B16}) survived six
    # surgical placements. Derive the split from KiCad's own islands plus
    # the copper union-find (exact_clusters) instead: strap the secondary
    # cluster with the SMALLEST gap to the main cluster (weldable first,
    # deterministic; later rounds pick up any remaining orphans).
    a_pts = b_pts = None
    _pref_pair = None
    if same_pt or _real_end is not None:
        try:
            from kicad_exact_fill import exact_clusters
            _cl = exact_clusters(pcb_data, net_id, islands)
        except Exception:
            _cl = None
        if _cl and len(_cl) >= 2:
            def _tagged(c):
                # each island by its own index (its interior seeds the
                # strap); untagged, only the copper -- the cluster's
                # `points` repeat the islands' EDGE samples, and tagged
                # None they won the nearest approach and became seeds
                pts = [(x, y, l, None) for x, y, l in c['copper_points']]
                for ii in c['islands']:
                    pts += [(x, y, l, ii) for x, y, l in _samples(ii)]
                return pts
            from scipy.spatial import cKDTree as _KD
            _main_pts = _tagged(_cl[0])
            _mt = _KD(np.asarray([(p[0], p[1]) for p in _main_pts]))
            _best = None
            _cands = _cl[1:]
            if _real_end is not None:
                # The real end's own cluster is the orphan when it is not
                # the main one; on the main one (or matched nowhere) the
                # orphan is unnamed, and the smallest gap decides as above.
                _k = _end_cluster(_cl, _real_end, _containing)
                if _k:
                    _cands = [_cl[_k]]
            for _sc in _cands:
                _sp = _tagged(_sc)
                if not _sp:
                    continue
                _dq, _ = _mt.query(np.asarray([(p[0], p[1]) for p in _sp]),
                                   k=1)
                _dm = float(np.min(_dq))
                if _best is None or _dm < _best[0]:
                    _best = (_dm, _sp)
            if _best is not None:
                a_pts, b_pts = _best[1], _main_pts
                # LAYER-AWARE pairing: the global nearest approach is often
                # a CROSS-LAYER overlap (distance 0 where the orphan island
                # overlaps another layer's fill) whose only bond is a via --
                # frequently infeasible in the very pocket that stranded the
                # island (#589 champ: In2/In4 tracks fence every via site,
                # while a SAME-LAYER 0.036mm gap two pads over takes a plain
                # 0.2mm track weld). Prefer a same-layer gap within welding
                # range; layer-None points (vias) match any layer.
                _lay_best = None
                _mxy = np.asarray([(p[0], p[1]) for p in b_pts])
                for _L in sorted({p[2] for p in a_pts if p[2]}):
                    _mi = [j for j, p in enumerate(b_pts)
                           if p[2] == _L or p[2] is None]
                    _si = [i for i, p in enumerate(a_pts)
                           if p[2] == _L or p[2] is None]
                    if not _mi or not _si:
                        continue
                    _mt2 = _KD(_mxy[_mi])
                    _sxy = np.asarray([(a_pts[i][0], a_pts[i][1])
                                       for i in _si])
                    _dq2, _jq2 = _mt2.query(_sxy, k=1)
                    _k = int(np.argmin(_dq2))
                    _dm2 = float(_dq2[_k])
                    if _lay_best is None or _dm2 < _lay_best[0]:
                        _lay_best = (_dm2, a_pts[_si[_k]],
                                     b_pts[_mi[int(_jq2[_k])]])
                if _lay_best is not None and _lay_best[0] <= 3.0:
                    _pref_pair = (_lay_best[1], _lay_best[2])

    if a_pts is None and _real_end is not None:
        return None  # exact clusters show no split to strap
    ia, ina = _containing(ax, ay, al) if a_pts is None else (None, False)
    ib, inb = (None, False) if (same_pt or a_pts is not None) \
        else _containing(bx, by, bl)
    if not same_pt and ia is not None and ia == ib:
        if ina and inb:
            return None  # both ends inside ONE exact island: flicker class
        # One end only lies NEAR the island the other end is in: that end
        # is not on it (a pad whose own fill was carved away sits beside
        # the main pour), so it seeds from its own point.
        if not ina:
            ia = None
        else:
            ib = None
    if a_pts is None and ia is None and ib is None:
        return None

    # (x, y, layer, origin_island_or_None) point lists per side.
    if a_pts is not None:
        pass  # cluster mode resolved both sides above
    elif same_pt:
        if ia is None:
            return None
        a_pts = [(x, y, l, ia) for x, y, l in _samples(ia)]
        a_out = _island_outline(ia)
        b_pts = []
        _dropped_cross = 0
        for j in range(len(islands)):
            if j == ia:
                continue
            if _multi and _island_outline(j) != a_out:
                _dropped_cross += 1
                continue
            b_pts += [(x, y, l, j) for x, y, l in _samples(j)]
        for x, y, l in _largest_track_component_points(pcb_data, net_id):
            if _multi and _outline_of(x, y) != a_out:
                continue
            b_pts.append((x, y, l, None))
        if not b_pts:
            return 'cross-board' if _dropped_cross else None
    else:
        a_pts = [(x, y, l, ia) for x, y, l in _samples(ia)] \
            if ia is not None else \
            ([(ax, ay, al, None)] if al else [(ax, ay, None, None)])
        b_pts = [(x, y, l, ib) for x, y, l in _samples(ib)] \
            if ib is not None else \
            ([(bx, by, bl, None)] if bl else [(bx, by, None, None)])
        if _multi:
            a_out = _island_outline(ia) if ia is not None \
                else _outline_of(ax, ay)
            b_out = _island_outline(ib) if ib is not None \
                else _outline_of(bx, by)
            if a_out is not None and b_out is not None and a_out != b_out:
                return 'cross-board'
    if not a_pts or not b_pts:
        return None

    aa = np.asarray([(p[0], p[1]) for p in a_pts])
    bb = np.asarray([(p[0], p[1]) for p in b_pts])
    # Nearest approach via KD-tree, not an all-pairs distance matrix (#499).
    # The brute force materialised a (2000 x len(bb)) matrix per chunk: on
    # kbic65 that is aa=3.9k x bb=82k = 317M pairs, 25-90s PER CALL, and the
    # oracle calls it once per missing link (483 of them, mostly for the SAME
    # island pair) -- 99% of that board's 6876s chain. scipy is a declared
    # dependency (requirements.txt) and already used by plane_fill_model.
    #
    # Tie-breaks are resolved explicitly to keep the choice deterministic and
    # identical to the old row-major argmin: smallest aa index among the
    # minimum distances, then smallest bb index among ITS minima.
    if _pref_pair is not None:
        pa, pb = _pref_pair
    else:
        from scipy.spatial import cKDTree
        _d, _j = cKDTree(bb).query(aa, k=1)
        _dmin = float(np.min(_d))
        i_best = int(np.flatnonzero(_d <= _dmin + 1e-12)[0])
        _dj = ((bb - aa[i_best]) ** 2).sum(axis=1)
        j_best = int(np.flatnonzero(_dj <= float(np.min(_dj)) + 1e-18)[0])
        pa, pb = a_pts[i_best], b_pts[j_best]
    if _m.hypot(pb[0] - pa[0], pb[1] - pa[1]) > 60.0:
        return None
    # Cluster mode can pair copper across panel sub-boards (each outline's
    # fill is its own cluster) -- same exemption as the anchor paths.
    if _multi:
        _ao2 = _outline_of(pa[0], pa[1])
        _bo2 = _outline_of(pb[0], pb[1])
        if _ao2 is not None and _bo2 is not None and _ao2 != _bo2:
            return 'cross-board'

    # Seed WINDOW: the pinch corridor, pa..pb expanded 8mm each way. The
    # geometric nearest approach can be walled (uhk: the carving /MOTION
    # track's crossing is only legal 4mm south of the minimum-distance
    # point) -- seeding the islands' full interiors within the window lets
    # the A* pick ANY crossing along the facing boundary, not just the
    # closest one. Interior cells (inset by the strap's half-width) because
    # fill-EDGE points are illegal starts: the edge sits exactly zone
    # clearance from the foreign copper that carved it.
    from kicad_exact_fill import rasterize_interior
    _win = (min(pa[0], pb[0]) - 8.0, min(pa[1], pb[1]) - 8.0,
            max(pa[0], pb[0]) + 8.0, max(pa[1], pb[1]) + 8.0)

    def _interior(ii):
        layer, poly = islands[ii]
        return [(x, y, layer) for x, y in rasterize_interior(
            poly, _win, 0.25, inset=track_half + 0.05,
            edge_samples=_samples(ii))][:1500]

    def _in_win(x, y):
        return _win[0] <= x <= _win[2] and _win[1] <= y <= _win[3]

    def _side_seeds(pt, pts):
        origin = pt[3]
        if origin is not None:
            cells = _interior(origin)
            if cells:
                return cells
            # Sliver island with no interior at track width: edge samples.
            return [(x, y, l) for x, y, l in _samples(origin)
                    if _in_win(x, y)][:400]
        # The nearest approach is track, pad or via copper: seed the side's
        # copper points, and each of its islands by its INTERIOR -- the
        # side's island points are edge samples, the illegal starts above
        # (one GND strap ended on such a point, 0.032 mm inside a foreign
        # track's clearance, because a seed overrides the obstacle map).
        seeds = [(px, py, pl) if pl else (px, py)
                 for px, py, pl, _o in pts
                 if _o is None and _in_win(px, py)][:400]
        for ii in sorted({p[3] for p in pts if p[3] is not None
                          and _in_win(p[0], p[1])}):
            seeds += _interior(ii)
        return seeds

    # #1168: never a seed the run's own edge floor forbids.
    src = seeds_clear_of_edge(_side_seeds(pa, a_pts), pcb_data,
                              edge_clearance, track_half)
    tgt = seeds_clear_of_edge(_side_seeds(pb, b_pts), pcb_data,
                              edge_clearance, track_half)
    if not src or not tgt:
        return None
    layer = pa[2] if pa[2] else (al or bl)
    # pa/pb carry their own layers (index [2], may be None for via points):
    # the caller's cluster-mode rebind needs BOTH endpoint layers, and every
    # older consumer indexes only [0]/[1].
    return src, tgt, (pa[0], pa[1], pa[2]), (pb[0], pb[1], pb[2]), layer


def _direct_sliver_weld(pcb_data, net_id, ax, ay, bx, by, layer, config,
                        islands_map=None, net_name=None):
    """#648/#666 sub-mm SAME-LAYER weld: a straight track across a fill
    pinch the A* cannot thread (the corridor is off-grid -- the #589
    champion's 0.036mm F.Cu gap sits in a 0.092mm lane between 0.5mm-pitch
    BGA pads). Endpoints are the gap's nearest-approach pair extended one
    track-width INTO each fill (so the weld overlaps both islands), and the
    whole segment is exact-checked against foreign copper with shape-aware
    pad distances (a circumscribed-radius test false-blocks every BGA
    corridor: 0.23mm pads at 0.25mm offset leave 8um of real margin that a
    0.163mm circumradius eats). Returns a kicad_parser.Segment or None.

    Each foreign item is priced at the value check_drc grades the pair at
    (#1137): `config.pair_clearance` for a track (kind 'track': the weld IS a
    track) or a via (met on `layer`), and for a pad the class and the layer
    rule on `layer` (`pad_pair_clearance_before_override`), raised to the
    pad's override as before. An NPTH hole has no net and keeps the flat
    clearance. With no class map and no .kicad_dru rule every term is what
    it was."""
    import math as _m
    from kicad_parser import Segment, pad_is_plated_through
    from geometry_utils import point_to_segment_distance
    from net_queries import expand_pad_layers
    d = _m.hypot(bx - ax, by - ay)
    if d > 1.0:
        return None
    ux, uy = ((bx - ax) / d, (by - ay) / d) if d > 1e-9 else (1.0, 0.0)
    w = config.rule_width_bounds(net_id, layer, config.track_width)
    clr = config.clearance
    ext = max(0.05, w)
    x1, y1 = ax - ux * ext, ay - uy * ext
    x2, y2 = bx + ux * ext, by + uy * ext
    # Both extended ends must land on same-net fill (any island on `layer`)
    # or the weld dangles in carved space (measured: an endpoint 0.15mm past
    # a sliver's real edge left the link open with 0 DRC).
    if islands_map is not None and net_name is not None:
        from kicad_exact_fill import point_in_poly
        polys = [p for (nn, ll), ps in islands_map.items()
                 if nn == net_name and ll == layer for p in ps]
        for _px, _py in ((x1, y1), (x2, y2)):
            if not any(point_in_poly(_px, _py, p) for p in polys):
                return None
    cu_layers = pcb_data.board_info.copper_layers

    def _pt_pad_dist(px, py, pad):
        dx, dy = px - pad.global_x, py - pad.global_y
        rot = getattr(pad, 'rect_rotation', 0) or 0
        if rot:
            th = _m.radians(-rot)
            dx, dy = (dx * _m.cos(th) - dy * _m.sin(th),
                      dx * _m.sin(th) + dy * _m.cos(th))
        sx, sy = pad.size_x, pad.size_y
        if pad.shape == 'circle':
            return _m.hypot(dx, dy) - sx / 2.0
        if pad.shape == 'oval' and abs(sx - sy) > 1e-9:
            if sx > sy:
                cx = max(abs(dx) - (sx - sy) / 2.0, 0.0)
                return _m.hypot(cx, dy) - sy / 2.0
            cy = max(abs(dy) - (sy - sx) / 2.0, 0.0)
            return _m.hypot(dx, cy) - sx / 2.0
        ox = max(abs(dx) - sx / 2.0, 0.0)
        oy = max(abs(dy) - sy / 2.0, 0.0)
        return _m.hypot(ox, oy)

    # Dense point sampling of the weld's centerline (segment is <= ~1.2mm);
    # 0.02mm step bounds the sampling error well under the 5um safety pad.
    n = max(2, int(_m.hypot(x2 - x1, y2 - y1) / 0.02) + 1)
    pts = [(x1 + (x2 - x1) * i / (n - 1), y1 + (y2 - y1) * i / (n - 1))
           for i in range(n)]
    reach = w / 2.0 + 0.005
    for s in pcb_data.segments:
        if s.net_id == net_id or s.layer != layer:
            continue
        need = reach + s.width / 2.0 + config.pair_clearance(
            net_id, s.net_id, layer, kind='track')
        for px, py in pts:
            if point_to_segment_distance(px, py, s.start_x, s.start_y,
                                         s.end_x, s.end_y) < need:
                return None
    for v in pcb_data.vias:
        if v.net_id == net_id:
            continue
        need = reach + v.size / 2.0 + config.pair_clearance(
            net_id, v.net_id, layer)
        for px, py in pts:
            if _m.hypot(v.x - px, v.y - py) < need:
                return None
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            if pad.net_id == net_id:
                continue
            if pad.pad_type == 'np_thru_hole':
                if pad.drill and pad.drill > 0:
                    need = reach + pad.drill / 2.0 + clr
                    hx = pad.hole_x if pad.hole_x is not None else pad.global_x
                    hy = pad.hole_y if pad.hole_y is not None else pad.global_y
                    for px, py in pts:
                        if _m.hypot(hx - px, hy - py) < need:
                            return None
                continue
            on_layer = pad_is_plated_through(pad) or \
                layer in expand_pad_layers(pad.layers, cu_layers)
            if not on_layer:
                continue
            # the pad's override only RAISES the value here, as it always
            # did: the class and rule term is what #1137 changes
            need = reach + max(
                config.pad_pair_clearance_before_override(pad, net_id,
                                                          layer=layer),
                getattr(pad, 'local_clearance', 0) or 0)
            for px, py in pts:
                if _pt_pad_dist(px, py, pad) < need:
                    return None
    # #1279: the net's own protected sense branch is foreign copper off its
    # join pad; a weld never lands on or crosses it.
    from sense_branch import terminal_sense_dist
    if terminal_sense_dist(pcb_data, net_id, x1, y1, x2, y2, layer, w / 2.0) \
            < reach + config.layer_clearance(layer, config.obstacle_clearance(net_id), net_id):
        return None
    # The board edge and milled slots, as the router's edge keep-out prices
    # them (board_edge_clearance, else the track clearance) and from the
    # geometry check_drc grades with: the weld is a straight shot, not an
    # A* path, so nothing else keeps it out of the band (a GND weld ended
    # 0.048 mm inside it).
    from check_drc import (board_edge_geometry, _point_on_board,
                           _segment_to_rings_distance, npth_slot_capsules,
                           segment_to_npth_slots_distance)
    edge_clr = getattr(config, 'board_edge_clearance', 0.0) or clr
    need = edge_clr + w / 2.0 - 1e-4
    if segment_to_npth_slots_distance(npth_slot_capsules(pcb_data),
                                      x1, y1, x2, y2) < need:
        return None
    rings, outer, cutouts = board_edge_geometry(pcb_data.board_info)
    if rings:
        if not _point_on_board(x1, y1, outer, cutouts) \
                or not _point_on_board(x2, y2, outer, cutouts) \
                or _segment_to_rings_distance(x1, y1, x2, y2, rings) < need:
            return None
    elif pcb_data.board_info.board_bounds:
        # A plain rectangle reaches no rings; inside it the segment's nearest
        # approach to the boundary is at an endpoint.
        bx0, by0, bx1, by1 = pcb_data.board_info.board_bounds
        if any(min(px - bx0, bx1 - px, py - by0, by1 - py) < need
               for px, py in ((x1, y1), (x2, y2))):
            return None
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                   width=w, layer=layer, net_id=net_id)


def _weld_touches_endpoints(segs, vias, x0, y0, x1, y1,
                            tol: float = 1.0, layers=(None, None)) -> bool:
    """#648 sharpening of the #570 guard: the rescue was handed EXACT gap
    endpoints (strict), so its copper must actually REACH both. Copper
    merely inside the corridor box can be an unrelated fragment join -- the
    rescue's own component model credited three In3 debris segments ~2.8mm
    from either endpoint of an F.Cu zone link, three rounds running, while
    KiCad re-reported the identical link. `tol` is deliberately loose (the
    rescue may walk an endpoint to an adjacent legal cell).

    ...but never across layers. `layers` are the two ends' layers as the
    link names them: an end on a named layer is reached only by copper ON
    that layer (a segment there, or a via whose span covers it); None or
    '*.Cu' (a via, a plated barrel) is reached on any layer. The scoped
    rescue is layer-blind, and a GND capacitor's B.Cu pad was
    credited, two rounds running, with a 0.28mm In1.Cu piece lying on the
    net's existing In1 copper: xy within tol of both ends, joining nothing."""
    from geometry_utils import via_on_layer

    def _any_layer(lay):
        return lay is None or '*' in str(lay) or '&' in str(lay)

    def _near(x, y, lay):
        for s in segs:
            if not _any_layer(lay) and s.layer != lay:
                continue
            from geometry_utils import point_to_segment_distance as _p2s
            if _p2s(x, y, s.start_x, s.start_y, s.end_x, s.end_y) \
                    <= s.width / 2.0 + tol:
                return True
        for v in vias:
            if not _any_layer(lay) and not via_on_layer(v, lay):
                continue
            if math.hypot(v.x - x, v.y - y) <= v.size / 2.0 + tol:
                return True
        return False
    l0, l1 = layers
    return bool(segs or vias) and _near(x0, y0, l0) and _near(x1, y1, l1)


def _copper_in_corridor(segs, vias, x0, y0, x1, y1, pad: float = 3.0) -> bool:
    """#570 guard: True iff every emitted seg/via lies inside the link's
    corridor box (inflated by `pad` mm). An escalated weld whose copper lands
    outside the corridor did not weld THIS link -- it routed something else
    (the ecp5 false-claim class) and must not be credited."""
    bx0, bx1 = min(x0, x1) - pad, max(x0, x1) + pad
    by0, by1 = min(y0, y1) - pad, max(y0, y1) + pad
    for s in segs:
        if not (bx0 <= s.start_x <= bx1 and by0 <= s.start_y <= by1
                and bx0 <= s.end_x <= bx1 and by0 <= s.end_y <= by1):
            return False
    for v in vias:
        if not (bx0 <= v.x <= bx1 and by0 <= v.y <= by1):
            return False
    return True


def _weld_joins_seeds(segs, vias, src, tgt, tol: float = 0.06) -> bool:
    """True when a weld routed BETWEEN two seed sets (the oracle's exact-fill
    clusters, `(x, y[, layer])`) reaches a seed of each side on that seed's
    layer. The seeded escalation's copper starts and ends on seeds by
    construction; this is the check that it did, where the anchor-distance
    test (_weld_touches_endpoints) does not apply -- a seeded route may meet
    an island anywhere along its facing edge, not only at the nearest-
    approach anchors."""
    from geometry_utils import point_to_segment_distance as _p2s, via_on_layer

    def _any(lay):
        return lay is None or '*' in str(lay)

    def _reaches(pts):
        for p in pts or ():
            x, y = p[0], p[1]
            lay = p[2] if len(p) > 2 else None
            for s in segs:
                if not _any(lay) and s.layer != lay:
                    continue
                if _p2s(x, y, s.start_x, s.start_y, s.end_x, s.end_y) \
                        <= s.width / 2.0 + tol:
                    return True
            for v in vias:
                if not _any(lay) and not via_on_layer(v, lay):
                    continue
                if math.hypot(v.x - x, v.y - y) <= v.size / 2.0 + tol:
                    return True
        return False
    return bool(segs or vias) and _reaches(src) and _reaches(tgt)


def _via_drill_radius(via, fallback: float) -> float:
    """Half the drill of an EXISTING via, for the hole-to-hole gates (#754).

    Every via has a hole, so a via whose drill the board does not carry must
    NOT be priced as if it had none: `(v.drill or 0) / 2` made the gate weaker
    for exactly the barrel it could not measure, so a candidate was accepted at
    a separation the fab floor forbids. Fall back on the drill the CALLER is
    working at (`config.via_drill` / the ladder's `used_via_drill`) -- the shape
    the sibling gate 250 lines below already used.

    Guarded as `not d or d <= 0` rather than `or`, so a NEGATIVE drill cannot
    take a different branch in the two gates (#732/#750 shape). A fallback that
    is itself unusable yields 0.0 -- there is nothing left to measure with.
    """
    d = getattr(via, 'drill', None)
    if not d or d <= 0:
        d = fallback
    if not d or d <= 0:
        return 0.0
    return d / 2.0


#: The per-net WIDTH maps a GridRouteConfig keys by net id, which a caller
#: hands the oracle by NAME (#1133): the weld's power-layer discipline
#: (power_net_widths membership) and its width ladder (get_net_track_width).
ORACLE_WIDTH_MAPS = ('power_net_widths', 'net_track_widths', 'net_layer_widths')


def oracle_net_widths_by_name(config, nets, fields=ORACLE_WIDTH_MAPS) -> dict:
    """``config``'s per-net width maps keyed by net NAME, for
    ``oracle_reconnect(net_widths_by_name=...)``: {field: {net name: value}},
    only the non-empty ones. ``nets`` is the run's ``pcb_data.nets``, the id
    space the maps are keyed in (on the GUI, pcbnew's netcodes, which the
    staged save the oracle parses does not keep, #1133)."""
    out = {}
    for f in fields:
        named = {}
        for nid, v in (getattr(config, f, None) or {}).items():
            name = getattr(nets.get(nid), 'name', None)
            if name:
                named[name] = dict(v) if isinstance(v, dict) else v
        if named:
            out[f] = named
    return out


def oracle_net_ids_by_name(nets) -> dict:
    """{net name: net id} of the CALLER's board (``pcb_data.nets``), for
    ``oracle_reconnect(net_ids_by_name=...)``. The no-net name '' is 0."""
    out = {'': 0}
    for nid, net in nets.items():
        name = getattr(net, 'name', None)
        if name:
            out[name] = nid
    return out


def rekey_by_name(by_name, nets) -> dict:
    """A {net name: value} map re-keyed onto ``nets``' own ids
    ({net_id: Net}, a parsed board's ``pcb_data.nets``). Names the board does
    not carry are dropped. The oracle re-parses its board every round, and on
    the GUI path that board is a pcbnew save whose ids need not be the
    caller's (#1137/#1133), so every per-net map crosses into it by name."""
    out = {}
    if not by_name:
        return out
    for nid, net in nets.items():
        name = getattr(net, 'name', None)
        if name and name in by_name:
            out[nid] = by_name[name]
    return out


def _stitch_via_clear(pcb_data, net_id, x, y, config, h2h) -> bool:
    """#649b: may a stitching via of `net_id` (config.via_size /
    config.via_drill, the whole stack) go at (x, y)? False when it comes
    within clearance of a foreign segment, via or pad, or within `h2h`
    hole-to-hole of any drill.

    Each foreign item is priced at the value check_drc grades the pair at
    (#1137): a track meets the via on the track's layer
    (`config.pair_clearance`, kind 'layer'), a via meets it on every layer
    (kind 'stack'), a pad on the copper layers it shares with a through via
    (`pad_pair_clearance_before_override`: class and layer rules; this check
    never read a pad override and still does not). The pad keeps its
    circumscribed radius; hole-to-hole is a different term and stays as it
    was. With no class map and no .kicad_dru rule every clearance term is
    `config.clearance`, as before."""
    from geometry_utils import point_to_segment_distance
    vr = config.via_size / 2.0
    vdr = config.via_drill / 2.0
    for s2 in pcb_data.segments:
        if s2.net_id != net_id and point_to_segment_distance(
                x, y, s2.start_x, s2.start_y, s2.end_x, s2.end_y) < (
                vr + s2.width / 2
                + config.pair_clearance(net_id, s2.net_id, s2.layer)):
            return False
    for v2 in pcb_data.vias:
        d2 = math.hypot(v2.x - x, v2.y - y)
        if d2 < vdr + _via_drill_radius(v2, config.via_drill) + h2h:
            return False
        if v2.net_id != net_id and d2 < (
                vr + v2.size / 2
                + config.pair_clearance(net_id, v2.net_id, kind='stack')):
            return False
    for fp2 in pcb_data.footprints.values():
        for pd2 in fp2.pads:
            d2 = math.hypot(pd2.global_x - x, pd2.global_y - y)
            if pd2.net_id != net_id and d2 < (
                    vr + max(pd2.size_x, pd2.size_y) / 2
                    + config.pad_pair_clearance_before_override(pd2, net_id)):
                return False
            if pd2.drill and pd2.drill > 0 and d2 < vdr + pd2.drill / 2 + h2h:
                return False
    return True


def _same_net_pad_via_blocked(config, base_obstacles, x, y) -> bool:
    """True when a positive same-net pad clearance forbids a via at (x, y)
    on `base_obstacles` (build_base_obstacles stamps the routed nets' own
    SMD pad/paste keep-out as blocked vias). The stitching via bypasses A*,
    so it asks the same map."""
    if not (getattr(config, 'same_net_pad_clearance', -1.0) > 0):
        return False
    from routing_config import GridCoord
    return bool(base_obstacles.is_via_blocked(
        *GridCoord(config.grid_step).to_grid(x, y)))


STITCH_SITE_RADII = (0.0, 0.3, 0.6, 1.0, 1.5, 2.0, 3.0)


def stitch_via_site(vx, vy, bounds, edge_reach, covered, admissible):
    """#649b: the first spot of the stitching-via search around (vx, vy) --
    rings of STITCH_SITE_RADII, every 30 degrees -- that lies inside `bounds`
    (min_x, min_y, max_x, max_y; None = anywhere) by `edge_reach`, that both
    fills cover (`covered(x, y)`) and that `admissible(x, y)` accepts (#1778:
    no keep-out forbids a via there). None when no spot qualifies."""
    for r in STITCH_SITE_RADII:
        for th in range(0, 360, 30):
            px = vx + r * math.cos(math.radians(th))
            py = vy + r * math.sin(math.radians(th))
            if bounds and not (bounds[0] + edge_reach <= px <= bounds[2] - edge_reach
                               and bounds[1] + edge_reach <= py <= bounds[3] - edge_reach):
                continue
            if covered(px, py) and admissible(px, py):
                return (px, py)
    return None


def oracle_via_rungs(config, pcb_data, net_id):
    """The via sizes an oracle link tries, largest first (#1170): its own,
    then the first rung ``fab_tiers.escalation_rungs`` allows when that is
    smaller -- the tier's standard floor under ``fab`` (0.45/0.2, the literal
    this replaces), the board's own declared floor under ``board``, and
    nothing under ``off``, where the link fails and is reported instead of
    shipping a via the policy forbids. One descent rung, as before: deeper
    rungs are the rescue ladder's."""
    out = [(config.via_size, config.via_drill)]
    try:
        from fab_tiers import escalation_rungs
        n = len(getattr(getattr(pcb_data, 'board_info', None),
                        'copper_layers', None) or ()) or 2
        _rf = getattr(config, 'rule_floors', None)
        rungs = escalation_rungs(
            n, extra_floors=_rf(net_id) if callable(_rf) else None)
    except Exception:                                   # noqa: BLE001
        rungs = []
    if rungs:
        vs = round(float(rungs[0]['via_diameter']), 4)
        vd = round(float(rungs[0]['via_drill']), 4)
        if vs < config.via_size - 1e-9:
            out.append((vs, vd))
    return out


def oracle_custom_rules(config, pcb, rules_src) -> bool:
    """Install on ``config`` the custom rules of the .kicad_dru beside
    ``rules_src`` (the board the caller routed) for the board ``pcb`` just
    parsed, and its hole_clearance rules (hole_rule_routing.install), Board
    Setup's among them in a run that promised the board's rules
    (DesignRules._keep_board_holes): the floors every descent of the oracle's
    copper is held at. Without a rules file and without that promise nothing
    is installed and ``config`` is unchanged. True when installed. Never
    raises into the recheck."""
    from fab_tiers import rules_are_promised
    if not rules_src or not (rules_are_promised() or os.path.isfile(os.path.splitext(rules_src)[0] + '.kicad_dru')):
        return False
    try:
        from design_rules import DesignRules
        from hole_rule_routing import install as install_hole_rules
        config.rules = DesignRules.from_project(
            pcb, rules_src,
            copper_layers=list(getattr(pcb.board_info, 'copper_layers', None) or ()) or None)
        install_hole_rules(config, pcb)
        return True
    except Exception as e:                                      # noqa: BLE001
        print(f"  KiCad-oracle recheck: the board's custom rules not installed ({e})")
        config.rules = None
        config.hole_rules = None
        return False


def links_on_the_board(board_file: str) -> Optional[Dict[str, int]]:
    """{net: how many links KiCad's own check finds unconnected} on
    `board_file`, its pours filled by KiCad: what a user opening the board in
    KiCad is told. Left out are the links no copper can join: those that end
    off the board (#1544), and those from one board of a panel to another
    (check_connected.between_boards_test); and the pins the design leaves
    unconnected, which KiCad lists where two parts name theirs alike, as our
    own check leaves them out. None where there is no KiCad or its check gave
    no answer."""
    from collections import Counter
    from check_connected import between_boards_test
    from connectivity import make_off_board_link_end_test
    from kicad_exact_fill import refill_islands
    from kicad_parser import parse_kicad_pcb
    cli = find_kicad_cli()
    links = kicad_unconnected(board_file, cli, count_first=True) if cli else None
    if not links:
        return links if links is None else {}
    pcb = parse_kicad_pcb(board_file)
    ids = {n.name: i for i, n in pcb.nets.items()}
    off = make_off_board_link_end_test(pcb)
    between = between_boards_test(pcb, lambda: refill_islands(board_file))
    out = Counter()
    for link in links:
        net, *ends = link[:3]
        if net.lower().startswith('unconnected-'):
            continue
        if net in ids and (between(ids[net], link) or off is not None and any(
                # (a zone's end is its outline's first corner)
                off(ids[net], e[0], e[1]) for e in ends if e[3] != 'zone')):
            continue
        out[net] += 1
    return dict(out)


def oracle_reconnect(board_file: str, net_names, config,
                     track_via_clearance: float,
                     hole_to_hole_clearance: float,
                     max_rounds: int = 3,
                     max_iterations: int = 1_000_000,
                     verbose: bool = False,
                     progress_callback=None,
                     cancel_check=None,
                     project_from: str = None,
                     net_clearances_by_name: Optional[Dict[str, float]] = None,
                     net_widths_by_name: Optional[Dict[str, dict]] = None,
                     net_ids_by_name: Optional[Dict[str, int]] = None
                     ) -> dict:
    """Route the exact missing links kicad-cli reports for `net_names` on
    `board_file`, in place, until KiCad is satisfied or no progress.

    `net_clearances_by_name` (#1137) is the caller's RESOLVED net-class map
    ({net name: mm}, after its --clearance-ceiling clamp). It travels by NAME
    because this function re-parses `board_file` every round, and on the GUI
    path that file is a pcbnew save whose nets are numbered afresh: an
    id-keyed map would land on other nets. It is re-keyed onto each parse's
    own ids (`rekey_by_name`), so the weld obstacle maps, the escalation and
    the admission checks price every foreign net at its class, and each
    link's routing floor is its own net's class. None or {}: the config's own
    map, i.e. the flat clearance when the caller's config carries none.
    `net_widths_by_name` (#1133) carries the per-net width maps the same way
    ({field: {net name: value}} for the fields in ORACLE_WIDTH_MAPS, built by
    `oracle_net_widths_by_name`); each one given replaces the config's own.
    `net_ids_by_name` ({net name: id} of the CALLER's board,
    `oracle_net_ids_by_name`) is the way back: every object returned in
    new_segments / new_vias / removed_segments / removed_vias then carries
    the caller's net id instead of the id of the parse that made it (an
    object whose net the caller does not have is dropped, never shipped on a
    guessed net). None: the parse's ids, as before.
    The board's .kicad_dru track-to-track rules (#735) are installed on every
    parse too (#1135), read beside `project_from` (else `board_file`) and
    resolved against the parse's own nets, over this call's scope nets.
    `config` is never mutated: the oracle works on a private copy.

    progress_callback(current, total, label) fires per round (0, 0, label:
    the kicad-cli DRC run is indeterminate) and per link (k, N, label) --
    issue #364. cancel_check() returning True aborts between links/rounds.

    Returns {'available': bool, 'rounds': n, 'links_routed': n,
             'links_failed': n, 'remaining': n}.
    """
    from dataclasses import replace
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import generate_segment_sexpr, generate_via_sexpr
    from plane_region_connector import (build_base_obstacles,
                                        extend_base_obstacles,
                                        IncrementalBaseMap, base_map_stamp,
                                        route_plane_connection_wide)
    from sense_branch import join_link_end

    # CALL-SCOPED timeout memo (#713 item 3). One set per oracle_reconnect,
    # shared by every kicad_unconnected this call makes -- the union demand
    # gate inside the rounds loop, the exact-source fallback, and the final
    # count. A timeout in round 1 therefore stops rounds 2 and 3 re-paying
    # ORACLE_DRC_TIMEOUT, which is the measured pathology; and because it dies
    # with the call, the same command on the same board does the same thing
    # whatever ran before it in this process.
    _timed_out = set()
    kicad_cli = find_kicad_cli()
    # The cross-call skip that used to sit here is gone (#713 item 3). It read
    # a module-global behind an escape hatch that nothing set, so it never
    # fired -- while `_fill_cost_key(board_file)`, its LEFT operand,
    # parsed the whole board on EVERY call to decide a membership test that
    # could not matter. What it was reaching for is now `_timed_out` below:
    # call-scoped, always live, and unable to carry a verdict between boards.
    # Board-setup copper-to-edge rule (#338): the oracle links route through
    # build_base_obstacles, whose edge band comes from config.board_edge_clearance
    # (0.0 default -> track-clearance fallback). Callers that construct a bare
    # GridRouteConfig shipped oracle copper deep inside the board's edge band
    # (rp2350_dev: 30mm of GND strap 0.375mm from a 0.5mm-rule edge). Resolve
    # from the board's sibling .kicad_pro when present (final boards; a temp
    # save without a project reads 0.0 = no-op, and the explicit config value
    # still wins via max). In-band pads stay reachable through the #338 spoke
    # exemption in obstacle_map.add_board_edge_obstacles.
    try:
        from fix_kicad_drc_settings import (effective_board_edge_clearance,
                                            edge_clearance_source)
        _eff_edge = effective_board_edge_clearance(
            board_file, config.board_edge_clearance)
        if _eff_edge > (config.board_edge_clearance or 0.0):
            print(f"  KiCad-oracle recheck: board edge clearance {_eff_edge}mm "
                  f"({edge_clearance_source(board_file)})")
            config = replace(config, board_edge_clearance=_eff_edge)
    except Exception:
        pass
    # A private copy (#1137): the class map is re-keyed per round and the
    # routing floor set per link below, and the caller's config must not
    # carry either away. A field-for-field copy, so a board with no map
    # routes exactly as before.
    config = replace(config)
    # The caller's drill-to-drill floor is the hole_to_hole_clearance argument
    # (every caller passes its run's); the configs the callers build carry the
    # dataclass's 0.20, and the oracle's #649b stitching via and its rescue
    # escalation (net_rescue reads config.hole_to_hole_clearance) priced holes
    # at that instead.
    if hole_to_hole_clearance and hole_to_hole_clearance > 0:
        config.hole_to_hole_clearance = hole_to_hole_clearance
    # The board's copper-to-HOLE floor (#617/#1038), resolved once from the
    # REAL project. Every NPTH check of this leg -- the link maps' track and
    # via keep-outs (build_base_obstacles), the width upgrade, #1169's leg
    # widening and the emission gate (wide_route_clear), the seed filter
    # (npth_floor_ok) -- asks resolve_hole_clearance(pcb_data, config), which
    # reads the project beside pcb_data.source_path. The board parsed below is
    # `board_file`: the CLI finalize's half-written output, which has no
    # project beside it yet, or the GUI's staged save. Both read as declaring
    # nothing, so the leg held tracks only at the flat 0.20 fab floor and laid
    # no via keep-out at all (neo6502: a 0.4 GND leg 0.21 mm off USB-PWR1's
    # NPTH wall against the declared 0.25). An explicit config.hole_clearance
    # wins, as it does in the resolver.
    if not (getattr(config, 'hole_clearance', 0.0) or 0.0) > 0:
        try:
            from obstacle_map import resolve_hole_clearance
            _hc = resolve_hole_clearance(None, config, project_from or board_file)
            if _hc > 0:
                config.hole_clearance = _hc
        except Exception:                                   # noqa: BLE001
            pass
    _ncl_by_name = dict(net_clearances_by_name or {})
    _bad_fields = set(net_widths_by_name or {}) - set(ORACLE_WIDTH_MAPS)
    if _bad_fields:
        raise ValueError(f"net_widths_by_name: unknown field(s) "
                         f"{sorted(_bad_fields)}; expected {ORACLE_WIDTH_MAPS}")
    _w_by_name = {f: dict(m) for f, m in (net_widths_by_name or {}).items()}
    # #1135: the .kicad_dru track-to-track rules. Read from the rules source
    # the caller names (`project_from`: the real project, as the exact-fill
    # refill stages it) and resolved on each parse below, so the map is keyed by THAT board's ids
    # whichever front staged it. No rules file: nothing is installed.
    # #1602: the same install carries the class/type-scoped rules (#1491),
    # so a board whose .kicad_dru has only those installs it too -- the
    # callers' configs are fresh, and their welds used to route blind to it.
    _track_src = project_from or board_file
    # The board's custom rules hold the oracle's copper as they hold the route
    # step's: its welds, straps, stitching vias and their escalation descend
    # through `config.rule_floors` / `rule_width_bounds` and grade vias by the
    # hole rules (check_drc.new_copper_refusal), all of which read
    # `config.rules`. The callers build fresh configs without one, so the
    # oracle installs the rules file's on each parse (oracle_custom_rules).
    _own_rules = getattr(config, 'rules', None) is None
    try:
        from kicad_dru import (read_board_track_clearances,
                               board_has_scoped_clearance_rules)
        _track_live = (bool(read_board_track_clearances(_track_src)[0])
                       or board_has_scoped_clearance_rules(_track_src))
    except Exception:                                       # noqa: BLE001
        _track_live = False
    _net_keepouts = None

    def _install_net_maps(pcb):
        """Install the by-name maps on the board just parsed, by ITS ids."""
        nonlocal _net_keepouts, hole_to_hole_clearance
        if _ncl_by_name:
            config.net_clearances = rekey_by_name(_ncl_by_name, pcb.nets)
        import margin_layer
        from net_keepouts import attach, derive_hole_rings, derive_mask_openings, derive_mating_keepouts, rule_regions
        if _net_keepouts is None:
            # the rules source's net-filtered keep-outs name nets and
            # polygons, so one derivation serves every parse; an edge
            # connector's (#1116, #2022) are the board's own geometry
            try:
                from design_rules import DesignRules
                rules = DesignRules.from_project(pcb, _track_src)
                _net_keepouts = rule_regions(rules, pcb, config) + derive_mating_keepouts(pcb) + derive_hole_rings(pcb) + derive_mask_openings(pcb) + margin_layer.keepouts(pcb)
            except Exception as _ke:                        # noqa: BLE001
                print(f"  KiCad-oracle recheck: net-filtered keep-outs not "
                      f"derived ({_ke})")
                _net_keepouts = []
        attach(pcb, _net_keepouts)
        if _own_rules:
            oracle_custom_rules(config, pcb, _track_src)
        if getattr(config, 'rules', None) is not None:
            from design_rules import install_hole_spacing
            install_hole_spacing(config, config.rules, pcb)     # (#865: over the caller's number, set above)
            hole_to_hole_clearance = config.hole_to_hole_clearance
        # #1133: the weld's power-layer discipline and width ladder read
        # these by net id, so they follow the parse too
        for _f, _m in _w_by_name.items():
            setattr(config, _f, rekey_by_name(_m, pcb.nets))
        if _track_live:
            # #1135: effective over this call's scope nets, as batch_route's
            # is over its routed set (raise-only on seg-vs-seg pairs: the
            # weld router's maps, the escalation, the sliver weld)
            from kicad_dru import install_track_clearances
            try:
                install_track_clearances(
                    config, None, _track_src, pcb,
                    routed_net_ids=[nid for nid, n in pcb.nets.items()
                                    if n.name in names])
            except Exception as _te:                        # noqa: BLE001
                # the leg is an earner, never a blocker: route on without
                # the raise rather than lose the whole recheck
                print(f"  KiCad-oracle recheck: .kicad_dru track rules not "
                      f"installed ({_te})")
        # `pad_pair_clearance` resolves a `*.Cu` pad's shared layers over the
        # BOARD's copper list, as check_drc does; the callers' configs record
        # their routed subset (or the default two) when they had no board.
        _cu = list(getattr(pcb.board_info, 'copper_layers', None) or [])
        if _cu:
            config.board_copper_layers = _cu

    # #1778: the board's keep-out rule areas and the run's net-filtered
    # keep-outs, judged on the CURRENT parse. The weld routers stamp the rule
    # areas into their maps, but the stitching via, the sliver weld and the
    # rescue escalation lay copper outside any map, so every emission site
    # asks this before it ships: a refused item falls to the next tier or
    # leaves the link honestly open, never inside an area that forbids it.
    _nk_rules = getattr(getattr(config, 'rules', None), 'net_keepouts', None) or None

    def _keepout_why(segs=(), vias=(), in_mask=False):
        # (in_mask: the way was found with the mask openings lifted)
        from check_drc import copper_keepout_gate
        kos = _nk_rules or getattr(pcb_data, '_net_keepouts', None) or ()
        gate = copper_keepout_gate(pcb_data, net_keepouts=[
            ko for ko in kos if not (in_mask and ko.get('mask_opening'))])
        return gate(segments=list(segs), vias=list(vias)) if gate else ''

    names = set(net_names)
    routed = failed = rounds = cross_board = 0
    collapsed_dups = 0  # duplicate work entries dropped (see the round loop)
    _dedup_welded = 0   # repeated welds of one rebound gap skipped this call
    remaining = -1
    links = None
    # True when we never obtained a trustworthy link list (source failure or
    # cancel): `remaining` may then be a STALE count from a previous round,
    # so remaining_links must report None ("unknown"), never [] ("none").
    _links_unavailable = False
    emitted_segments = []  # parser objects, for callers that apply results
    emitted_vias = []      # to a live board instead of reading the file
    # Stranded-fragment deletions (#508 findings 4+15): copper deleted from
    # pcb_data/the file that a live-board caller (planes_gui) must ALSO
    # delete -- the file strip has no pcbnew equivalent.
    removed_board_segments = []
    removed_board_vias = []
    # #1133: the NET NAME of every returned object, read off the parse that
    # made it (keyed by id(): the objects live in the lists above for the
    # whole call), so `net_ids_by_name` can put it back on the caller's ids.
    _obj_net_names = {}

    def _note_net_names(pcb):
        by_id = {nid: n.name for nid, n in pcb.nets.items()}
        by_id.setdefault(0, '')
        for _o in (emitted_segments + emitted_vias + removed_board_segments
                   + removed_board_vias):
            if id(_o) not in _obj_net_names:
                _obj_net_names[id(_o)] = by_id.get(_o.net_id)
    attempted = {}  # (net, endpoints) -> attempt count (graduated retries)
    # #562 custody: links no copper can ever join (cross-board) stay in
    # `links` and keep counting in `remaining`, so a caller that treats
    # `remaining > 0` as "put these nets in custody" would retry a doomed
    # net on EVERY run -- with rip authority. Record their keys and filter
    # them out of remaining_links.
    exempt_keys = set()
    # #1544: links with an end OUTSIDE the outline, exempt the same way (the
    # test is built once, on the first parse: pads and outline never move here)
    off_board_links = 0
    _off_board_end = None

    def _link_key(l):
        """The same (net, rounded endpoints) key `attempted` uses."""
        try:
            _n, (_ax, _ay, _al, _ak), (_bx, _by, _bl, _bk) = l
            return (_n, round(_ax, 2), round(_ay, 2),
                    round(_bx, 2), round(_by, 2))
        except Exception:
            return None
    for rnd in range(max_rounds):
        if cancel_check and cancel_check():
            print("  KiCad-oracle recheck: cancelled")
            _links_unavailable = True
            break
        if progress_callback:
            # Name the link source that actually runs: the default is the
            # deterministic exact-fill refill (#490), not kicad-cli, and a
            # label naming the wrong tool sends anyone profiling a slow run
            # (this leg is the longest in the chain) after the wrong process.
            progress_callback(0, 0,
                              f"KiCad-oracle: finding missing links via "
                              f"KiCad zone refill (round {rnd + 1})...")
        links = None
        # DETERMINISTIC link source (#490): kicad-cli DRC's threaded
        # connectivity reported three different link sets on one unchanged
        # board (rp2040); welds chased a different report each round and
        # orangecrab's repair graded 103/65/92 across identical-input runs.
        # pcbnew's ZONE_FILLER is measured-deterministic -- exact_unconnected
        # clusters its fill truth reproducibly and anchors each link at the
        # true nearest approach.
        _links_from_exact = False
        _clusters, _islands = {}, {}
        try:
            from kicad_exact_fill import exact_unconnected
            links = exact_unconnected(board_file, names,
                                      project_from=project_from,
                                      clusters_out=_clusters,
                                      islands_out=_islands)
            _links_from_exact = links is not None
            if links is not None and rnd == 0:
                print("  KiCad-oracle recheck: deterministic exact-fill "
                      "link source (pcbnew refill)")
        except Exception as _xe:
            print(f"  (exact link source failed: {_xe}; falling back "
                  f"to kicad-cli)")
            links = None
        # SOURCE UNION (#648): kicad-cli DRC is the DEMAND gate, the exact
        # source the GEOMETRY (union_links). Measured divergences, one in
        # each direction: (a) blindness -- the island-derived source saw 6
        # links where kicad-cli saw 66 (7 on GND alone, sub-mm surface
        # gaps), and every unseen link survived a whole repair pass
        # untouched; (b) over-report -- at HEAD the exact clusters split
        # thermal-spoke-bonded pads KiCad grades connected (champ: 4 links
        # on P1.1V/RAM_VDD that KiCad never demanded -> junk welds).
        # KICAD_ORACLE_UNION=0 restores the pure exact source for A/B.
        _second = {}
        if links is not None and _links_from_exact \
                and env_knobs.ORACLE_UNION:
            _cli648 = kicad_unconnected(board_file, kicad_cli,
                                       timed_out=_timed_out,
                                       project_from=project_from)
            if _cli648 is not None:
                _union = union_links(links, _cli648, names, _clusters)
                if _union[2]:
                    # A gap inside one of our clusters is real now and then,
                    # but KiCad also loses a whole pour in some calls (a file
                    # whose outline it reads one way or the other): on such a
                    # board, complete, 120 links came and were all welded.
                    # Ask again; the answer with fewer of them stands.
                    _cli648 = kicad_unconnected(board_file, kicad_cli,
                                                timed_out=_timed_out,
                                                again=True,
                                                project_from=project_from)
                    if _cli648 is not None:
                        _union = min(_union, union_links(
                            links, _cli648, names, _clusters),
                            key=lambda u: u[2])
                links, _dropped648, _unseen648, _left648 = _union
                if _left648:
                    print(f"  KiCad-oracle recheck: KiCad demands "
                          f"{_left648} more link(s) on these nets than are "
                          f"worked this round")
                _second = second_ways([l for l in links if l[0] in names],
                                      _clusters)
                if _dropped648 or _unseen648:
                    print(f"  KiCad-oracle recheck: source union -- "
                          f"{_dropped648} exact link(s) dropped (KiCad "
                          f"does not demand them), {_unseen648} kicad-cli "
                          f"link(s) added (unseen by the exact source)")
        if links is None and kicad_cli:
            links = kicad_unconnected(board_file, kicad_cli,
                                       timed_out=_timed_out,
                                       project_from=project_from)
        if links is None and env_knobs.RASTER_ORACLE:
            # THIRD BRANCH (#648): our own fill-aware model, no KiCad at all.
            # OPT-IN, and deliberately not a silent fallback: making the leg
            # run off a different source when KiCad is absent would make
            # COPPER depend on what is installed, which is the exact failure
            # #675 reverted the B-1 check for. Opt in and you accept a weaker
            # source knowingly. Validated against kicad-cli on daisho (1 link,
            # identical), spartan6_4layer (61 of 87 nets) and openstint (0/0):
            # a strict SUBSET every time -- it never invents demand, it only
            # misses the model-over-credit class it cannot see by construction.
            try:
                from kicad_parser import parse_kicad_pcb as _pk648
                from check_connected import raster_unconnected as _ru648
                links = _ru648(_pk648(board_file), names)
                if rnd == 0:
                    print(f"  KiCad-oracle recheck: RASTER link source "
                          f"(KICAD_RASTER_ORACLE=1, no KiCad needed) -- "
                          f"{len(links)} link(s)")
            except Exception as _re648:
                print(f"  (raster link source failed: {_re648})")
                links = None
        if links is None:
            print("  KiCad-oracle recheck: no link source available "
                  "(kicad-cli DRC failed or absent; KICAD_RASTER_ORACLE=1 "
                  "enables the KiCad-free raster source), skipping")
            _links_unavailable = True
            break
        ours = [l for l in links if l[0] in names]
        remaining = len(ours)
        if ours:
            pcb_data = parse_kicad_pcb(board_file)
            name_to_id = {net.name: nid for nid, net in pcb_data.nets.items()}
            _install_net_maps(pcb_data)
            # #1544: KiCad's links know nothing of the outline, so they
            # include links to and between the pads #291 drops from every
            # routing endpoint set; copper drawn to one ships off the board.
            # Exempt them as the cross-board links are: still counted in
            # `remaining` (the net IS open), never welded, and kept out of
            # remaining_links, so no custody or #572 forced edge routes them.
            if _off_board_end is None:
                from connectivity import make_off_board_link_end_test
                _off_board_end = (make_off_board_link_end_test(pcb_data)
                                  or False)
            if _off_board_end:
                # A ZONE end is never off the board: the fill is clipped to
                # the outline, and kicad-cli anchors a zone end at the zone
                # outline's first corner, which on a non-rectangular board
                # can lie outside the outline although every island of the
                # fill is inside it. Only a pad, track or via end says where
                # copper would have to be drawn.
                def _end_off(nid, end):
                    return (end[3] != 'zone'
                            and _off_board_end(nid, end[0], end[1]))
                _on_board = []
                for l in ours:
                    _lnid = name_to_id.get(l[0])
                    if _lnid is not None and (
                            _end_off(_lnid, l[1]) or _end_off(_lnid, l[2])):
                        if _link_key(l) not in exempt_keys:
                            exempt_keys.add(_link_key(l))
                            off_board_links += 1
                        continue
                    _on_board.append(l)
                if len(_on_board) < len(ours):
                    print(f"  KiCad-oracle recheck round {rnd + 1}: "
                          f"{len(ours) - len(_on_board)} link(s) end OUTSIDE "
                          f"the board outline -- exempt, no copper is drawn "
                          f"to an off-board pad (#291)")
                ours = _on_board
        if not ours:
            if rnd == 0 and not remaining:
                print("  KiCad-oracle recheck: KiCad reports all processed "
                      "nets complete")
            break
        rounds += 1
        print(f"  KiCad-oracle recheck round {rnd + 1}: KiCad reports "
              f"{len(ours)} missing link(s) on processed nets")
        routing_layers = pcb_data.board_info.copper_layers
        layer_map = {name: i for i, name in enumerate(routing_layers)}

        # EXACT-FILL cache (one pcbnew refill per round, fetched lazily only
        # when some link exhausts the approximate tiers below): KiCad's own
        # filled_polygon islands, for nearest-approach strapping.
        _exact_cache = {'fetched': False, 'islands': None}

        def _exact_islands_map():
            if not _exact_cache['fetched']:
                _exact_cache['fetched'] = True
                try:
                    from kicad_exact_fill import refill_islands
                    print("  KiCad-oracle recheck: fetching exact fill "
                          "islands (pcbnew refill)...")
                    # A whole-board pcbnew refill: seconds to minutes on a
                    # dense board, and it used to run with no status of its
                    # own (the caller's last per-link label stayed frozen
                    # on screen for its whole duration).
                    if progress_callback:
                        progress_callback(
                            0, 0, "KiCad-oracle: refilling zones for "
                                  "exact fill islands...")
                    _exact_cache['islands'] = refill_islands(
                        board_file, verbose=verbose)
                    if _exact_cache['islands'] is not None:
                        _ni = sum(len(v) for v in
                                  _exact_cache['islands'].values())
                        print(f"    exact fill: {_ni} island(s) across "
                              f"{len(_exact_cache['islands'])} "
                              f"zone-layer(s)")
                except Exception as _xe:
                    print(f"    (exact fill unavailable: {_xe})")
            return _exact_cache['islands']
        with open(board_file, 'r', encoding='utf-8') as f:
            content = f.read()
        v10 = board_uses_name_nets(content)
        # #749 B: every via the oracle emits below -- the exact-fill strap weld,
        # the escalated/sliver weld, the main link route -- is NEW copper. It
        # emits no protection token and inherits the board's `(setup ...)`
        # policy; None is spelled out rather than omitted so the three call
        # sites state the decision instead of relying on a default.
        _new_via_attrs = None
        new_sexprs = []
        content_dirty = False
        progress = False

        # Determinism (#365): kicad-cli's reported anchors jitter between
        # identical invocations (threaded fill/ratsnest). Snap every Zone
        # anchor to its island's canonical point so reports differing only
        # by jitter drive identical decisions (same-pos test, split, retry
        # cap, seeds), then order the links canonically so processing order
        # doesn't depend on the report's ordering either.
        # Island-trace cache, scoped to EXACTLY this loop: pcb_data was just
        # parsed and no copper lands until the link loop below, so the traced
        # components cannot go stale here. Dropped on exit rather than kept
        # per-round -- these are cell sets, and the link loop mutates copper.
        if progress_callback:
            progress_callback(0, 0, f"KiCad-oracle round {rnd + 1}: "
                                    f"canonicalizing {len(ours)} anchor(s)...")
        _snap_cache = {}
        _snapped = []
        for net_name, A, B in ours:
            nid = name_to_id.get(net_name)
            # #648: snap ONLY kicad-cli anchors. The snap canonicalizes that
            # source's threaded-ratsnest jitter; EXACT-source anchors are
            # already deterministic TRUE nearest-approach geometry, and
            # snapping one to its raster island's lex-min cell moved a
            # 0.036mm gap anchor 1.26mm away (the weld then fought the
            # wrong corridor for three rounds).
            if nid is not None and not _links_from_exact:
                ax_, ay_, al_, ak_ = A
                bx_, by_, bl_, bk_ = B
                if ak_ == 'zone':
                    ax_, ay_ = _snap_zone_anchor(pcb_data, nid, ax_, ay_,
                                                 al_, config.clearance,
                                                 cache=_snap_cache)
                    A = (ax_, ay_, al_, ak_)
                if bk_ == 'zone':
                    bx_, by_ = _snap_zone_anchor(pcb_data, nid, bx_, by_,
                                                 bl_, config.clearance,
                                                 cache=_snap_cache)
                    B = (bx_, by_, bl_, bk_)
            if nid is not None:
                # #1279: an end on a protected sense branch off its join pad
                # lands on the join pad (KiCad's ratsnest and the exact
                # source's nearest approach do not know the rule).
                A, B = (join_link_end(pcb_data, nid, A),
                        join_link_end(pcb_data, nid, B))
            _snapped.append((net_name, A, B))
        del _snap_cache
        ours = sorted(_snapped,
                      key=lambda l: (l[0], l[1][:2], l[2][:2],
                                     l[1][3], l[2][3]))

        # A Zone|Zone link with two DISTINCT ratsnest anchors can span the
        # whole board (castor +3.3V: opposite corners, 63mm -- the A*
        # exhausts 1M iterations twice). Both islands bonding to the net's
        # main track harness connects them transitively with two SHORT
        # links instead of one impossible haul.
        work = []
        for net_name, A, B in ours:
            ax_, ay_, al_, ak_ = A
            bx_, by_, bl_, bk_ = B
            if ak_ == 'zone' and bk_ == 'zone' and \
                    (abs(ax_ - bx_) > 1e-6 or abs(ay_ - by_) > 1e-6):
                work.append((net_name, A, (ax_, ay_, al_, 'main')))
                work.append((net_name, B, (bx_, by_, bl_, 'main')))
            else:
                work.append((net_name, A, B))

        # Collapse duplicate work entries. Canonicalizing anchors to their
        # island's lex-min cell (above) maps MANY distinct links onto the same
        # endpoint pair -- storm_tracker's last round: 400 links, 372 of them
        # degenerate after snapping, collapsing onto just 24 distinct retry
        # keys (255 GND links all became (82.50,60.25)<->(82.50,60.25)). The
        # loop below keys its retry cap on exactly this rounded pair, so the
        # 3rd and later copies of a key can ONLY reach the `already attempted,
        # leaving flagged` branch: no copper, one log line, one `failed`.
        # Dropping them here is copper-identical and makes both the progress
        # total and `links_failed` mean something (759 was one link counted
        # 255 times).
        #
        # Keep TWO per key, not one: the first drives the smart-expansion
        # attempt and the second is what triggers the force_raw retry
        # (`force_raw = _attempt == 1`), so collapsing to a single copy would
        # silently delete that retry -- and its copper.
        _dup_seen: dict = {}
        _deduped, _collapsed = [], 0
        for _w in work:
            _dk = (_w[0], round(_w[1][0], 2), round(_w[1][1], 2),
                   round(_w[2][0], 2), round(_w[2][1], 2))
            _dc = _dup_seen.get(_dk, 0)
            if _dc >= 2:
                _collapsed += 1
                continue
            _dup_seen[_dk] = _dc + 1
            _deduped.append(_w)
        if _collapsed:
            print(f"  KiCad-oracle recheck round {rnd + 1}: collapsed "
                  f"{_collapsed} duplicate link(s) onto {len(_dup_seen)} "
                  f"distinct endpoint pair(s)")
            collapsed_dups += _collapsed
        work = _deduped

        # #1564: links with a zone end off the board (kicad-cli's outline-
        # corner stand-in) go LAST: cluster mode rebinds each to its real
        # split, which is often one an exact-source link of this round
        # already names, and the loop skips a split it has already taken.
        def _off_zone_end(w):
            _nid = name_to_id.get(w[0])
            return bool(_off_board_end) and _nid is not None and any(
                e[3] == 'zone' and _off_board_end(_nid, e[0], e[1])
                for e in (w[1], w[2]))
        work = ([w for w in work if not _off_zone_end(w)]
                + [w for w in work if _off_zone_end(w)])
        # The second ways of each net, after its last link of its own.
        _last = {_w[0]: _i for _i, _w in enumerate(work)}
        work = [_x for _i, _w in enumerate(work) for _x in
                [_w] + ([(_w[0], (*_p, 'second'), (*_q, 'second'))
                         for _p, _q in _second.get(_w[0], ())]
                        if _last[_w[0]] == _i else [])]
        # (net, tracks, vias) the clusters below were read at, and they
        _now = {'at': None, 'clusters': None}
        _round_keys = set()
        # Gaps whose copper LANDED this round, keyed on the CLUSTER-REBOUND
        # endpoints. `_round_keys` keys the ORIGINAL link, so a link rebound
        # to its true gap never matched it, and the same gap was welded again
        # for every duplicate entry that rebound to it (one identical sliver
        # segment per entry): the links are not re-read until the next
        # round's oracle pass, so the gap still read open for each of them.
        _round_welded = set()

        # Obstacle-map memo (#499). The base map is a pure function of
        # (net_id, the board's copper, config) and route_plane_connection_wide
        # CLONES it (`clone_fresh`) rather than mutating, so it is reusable
        # across links until copper actually lands. It was rebuilt PER LINK.
        # Measured on kbic65: each rebuild is 0.4-1.9s -- secondary to the
        # nearest-approach fix above, not the main cost -- but it is pure waste
        # on the links that add no copper (93% of that board's links have
        # identical endpoints). Keyed on the copper counts so any route that
        # DOES land invalidates it; cleared on miss so only one map is ever
        # alive (these maps are hundreds of MB).
        # A link that lands copper grows the board by 1-6 segments (and now
        # and then a via), so the map is EXTENDED with that copper instead of
        # rebuilt (kintex: 47 rebuilds x 0.16 s); see IncrementalBaseMap.
        _base_memo = IncrementalBaseMap()

        for _w_idx, (net_name, (ax, ay, al, akind), (bx, by, bl, bkind)) \
                in enumerate(work):
            if cancel_check and cancel_check():
                print("  KiCad-oracle recheck: cancelled")
                break
            if progress_callback:
                progress_callback(_w_idx + 1, len(work),
                                  f"KiCad-oracle round {rnd + 1}: "
                                  f"routing {net_name} link")
            net_id = name_to_id.get(net_name)
            if net_id is None:
                failed += 1
                continue
            if akind == 'second':
                # Still two clusters, on the board as this round's welds
                # left it? Then their copper's nearest approach is the link.
                _at = (net_id, len(pcb_data.segments), len(pcb_data.vias))
                if _now['at'] != _at:
                    from kicad_exact_fill import exact_clusters
                    _now.update(at=_at, clusters=exact_clusters(
                        pcb_data, net_id, _islands.get(net_name, [])))
                _gap = _copper_gap(
                    _now['clusters'], (ax, ay, al), (bx, by, bl),
                    (lambda _x, _y: not _off_board_end(net_id, _x, _y))
                    if _off_board_end else None)
                if _gap is None or _gap[0][:2] == _gap[1][:2]:
                    continue
                (ax, ay, al, akind), (bx, by, bl, bkind) = (
                    join_link_end(pcb_data, net_id, (
                        _x, _y, None if _l and '*' in _l else _l, 'track'))
                    for _x, _y, _l in _gap)
                print(f"    {net_name}: still two clusters -- a second way, "
                      f"from their copper: ({ax:.2f},{ay:.2f})<->"
                      f"({bx:.2f},{by:.2f})")
            if config.net_clearances:
                # #1137: this link's own class is the floor its obstacle maps
                # price every foreign net from, so `obstacle_clearance` is
                # the pair value max(own, foreign); `_obs_key` below carries
                # net_id, so a map built at one net's floor is never reused
                # for another's.
                config.net_clearance_floor = max(
                    config.clearance,
                    config.net_clearances.get(net_id, 0.0))
            _rk = None  # cluster-rebound key, set below when cluster mode resolves
            _key = (net_name, round(ax, 2), round(ay, 2),
                    round(bx, 2), round(by, 2))
            _attempt = attempted.get(_key, 0)
            if _attempt >= 99:
                continue  # cross-board exempt: accounted once, stay silent
            if _attempt >= 2:
                # Two strategies already spent (expanded, then raw): stacking
                # more copper each round helps nobody. Leave it flagged.
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                      f"<->({bx:.2f},{by:.2f})  already attempted, leaving "
                      f"flagged")
                failed += 1
                continue
            attempted[_key] = _attempt + 1
            _round_keys.add(_key)
            force_raw = _attempt == 1  # smart expansion didn't satisfy KiCad
            # #1564: a zone end off the outline is kicad-cli's outline-corner
            # stand-in, as a coincident zone|zone anchor is -- no fill and no
            # copper can lie there, so the link takes cluster mode below and
            # never a raw retry toward that point.
            _stand_in = _off_zone_end((net_name, (ax, ay, al, akind),
                                       (bx, by, bl, bkind)))
            if force_raw and _stand_in:
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                      f"<->({bx:.2f},{by:.2f})  zone end off the board "
                      f"-- skipping the raw retry (#1564)")
                failed += 1
                continue
            if force_raw and abs(ax - bx) < 1e-6 and abs(ay - by) < 1e-6:
                # A raw retry of a COINCIDENT link is a zero-length bridge at
                # an artifact anchor -- meaningless copper (#648). The smart
                # copy's cluster-mode strap is the only meaningful attempt;
                # leave the link for the next audit round.
                print(f"    {net_name}: ({ax:.2f},{ay:.2f}) coincident link "
                      f"-- skipping the raw retry (zero-length bridge, #648)")
                failed += 1
                continue
            if force_raw:
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                      f"<->({bx:.2f},{by:.2f})  retry with raw endpoints")
            base_obstacles = _base_memo.get(
                net_id, pcb_data,
                lambda: build_base_obstacles(
                    exclude_net_ids={net_id},
                    routing_layers=routing_layers,
                    pcb_data=pcb_data,
                    config=config,
                    track_width=config.track_width,
                    track_via_clearance=track_via_clearance,
                    hole_to_hole_clearance=hole_to_hole_clearance)[0],
                lambda obs, segs, vias: extend_base_obstacles(
                    obs, segs, vias, {net_id}, routing_layers, config,
                    config.track_width, hole_to_hole_clearance),
                *base_map_stamp(pcb_data, config, tuple(routing_layers),
                                track_via_clearance, hole_to_hole_clearance))
            net_vias = [(v.x, v.y) for v in pcb_data.vias
                        if v.net_id == net_id]
            # #479 reuse-audit gap 1: plated THT barrels are reusable layer
            # transitions for reconnect links exactly as for region joins --
            # route_plane_connection_wide's free-via registration and
            # is_at_via suppression only see what this list carries, so
            # without the barrels the oracle pays a fresh via beside one.
            from kicad_parser import pad_is_plated_through as _pipt
            for _p in pcb_data.pads_by_net.get(net_id, []):
                if _pipt(_p):
                    net_vias.append((_p.global_x, _p.global_y))
            island_fallback = False
            # True when the #648 cluster mode rebound this link to its true
            # gap: the tier's anchor re-derivation is then strictly WORSE
            # geometry (measured: it strapped two already-connected islands
            # and false-credited the link) -- such links fail honestly.
            _cluster_link = False
            comps = _net_track_components(pcb_data, net_id)
            src, root_a = _cluster_points(pcb_data, net_id, ax, ay, al, comps)
            tgt, root_b = _cluster_points(pcb_data, net_id, bx, by, bl, comps)

            def _try_exact_tier():
                """EXACT-FILL TIER (last resort, reachable from BOTH failure
                paths -- the not-routable tail and the degenerate raw-retry):
                ask KiCad for its actual fill polygons (one refill per round,
                cached) and strap the true nearest approach between the two
                exact clusters. Fixes zero-length zone|zone pinch links (no
                geometry to route) and island traces that walk through the
                real split. Returns ('exempt'|'welded'|'route', payload) or
                (None, None); 'route' payload = (result, cfg, obstacles) for
                the shared emission path."""
                nonlocal cross_board, routed, progress

                def _plain_failed():
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  FAILED")
                    return None, None

                _ex_map = _exact_islands_map()
                if _ex_map is None:
                    return _plain_failed()
                try:
                    _ex = _exact_fill_endpoints(
                        pcb_data, net_id, net_name,
                        (ax, ay, al, akind), (bx, by, bl, bkind),
                        _ex_map, track_half=config.track_width / 2,
                        edge_clearance=_seed_edge_clearance(config))
                except Exception as _xe2:
                    if verbose:
                        print(f"    (exact-fill tier error: {_xe2})")
                    return _plain_failed()
                if _ex == 'cross-board':
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  EXEMPT (clusters on "
                          f"different board outlines -- board-to-board "
                          f"link, no copper can join it)")
                    attempted[_key] = 99  # never retry
                    exempt_keys.add(_key)
                    cross_board += 1
                    return 'exempt', None
                if _ex is None:
                    return _plain_failed()
                _esrc, _etgt, _pa, _pb, _elayer = _ex
                print(f"    {net_name}: exact-fill tier: strapping "
                      f"nearest approach ({_pa[0]:.2f},{_pa[1]:.2f})<->"
                      f"({_pb[0]:.2f},{_pb[1]:.2f}) [{_elayer}]")
                # Via ladder like the main path: nominal, then the first
                # rung the escalation policy allows (a 0.71 via has nowhere
                # to drop in a dense pocket).
                for _vs, _vd in oracle_via_rungs(config, pcb_data, net_id):
                    # #658: the tier routes with the same per-net power
                    # layer discipline as the main ladder (closure over
                    # config, bound per link before any tier call).
                    _ecfg = config if _vs == config.via_size else \
                        replace(config, via_size=_vs, via_drill=_vd)
                    _eobst = base_obstacles
                    if _vs != config.via_size:
                        _eobst, _ = build_base_obstacles(
                            exclude_net_ids={net_id},
                            routing_layers=routing_layers,
                            pcb_data=pcb_data,
                            config=_ecfg,
                            track_width=_ecfg.track_width,
                            track_via_clearance=track_via_clearance,
                            hole_to_hole_clearance=hole_to_hole_clearance)
                    _eres, _ = route_plane_connection_wide(
                        _esrc, _etgt,
                        plane_layer_idx=layer_map.get(_elayer, anchor_layer),
                        routing_layers=routing_layers,
                        base_obstacles=_eobst,
                        config=_ecfg,
                        net_vias=net_vias,
                        track_margin=0,
                        max_iterations=max_iterations,
                        verbose=verbose)
                    if _eres and (len(_eres[0]) >= 2 or _eres[1]):
                        return 'route', (_eres, _ecfg, _eobst)
                # Rescue-ladder the approach gap (scoped window, fine grid,
                # fab-floor escalation).
                _esc2, _in_mask = None, False
                try:
                    from net_rescue import attempt_edge_at_last
                    _gap2 = (math.hypot(_pb[0] - _pa[0], _pb[1] - _pa[1]),
                             _pa[0], _pa[1], _pb[0], _pb[1])
                    # #1137: the round's re-keyed class map (None when there
                    # is none), so the escalation's own obstacle map prices
                    # foreign nets at their class too
                    # Seeded (#572 follow-up): route the exact clusters'
                    # own seeds to each other, on their layers. The gap
                    # derivation saw only the net's tracks/pads/vias near
                    # the gap -- never the fill a plane link must reach --
                    # and joined whatever lay there on any layer (on one
                    # board, 17 B.Cu GND segments for an F.Cu ball island).
                    _esc2, _esc2_cfg, _in_mask = attempt_edge_at_last(
                        pcb_data, net_id, _gap2, config,
                        config.net_clearances or None,
                        strict_endpoints=True, endpoints=(_esrc, _etgt))
                except Exception:
                    _esc2 = None
                if _esc2 and not _esc2.get('failed'):
                    _fl2 = {i for i, _c in
                            enumerate(config.layer_costs or [])
                            if _c is not None and _c < 0}
                    if _fl2 and any(
                            layer_map.get(_s.layer) in _fl2
                            for _s in (_esc2.get('new_segments') or [])):
                        print(f"    {net_name}: exact-fill strap REJECTED "
                              f"(copper on a layer forbidden for this "
                              f"net, #658)")
                        _esc2 = None
                if _esc2 and not _esc2.get('failed') \
                        and not _weld_joins_seeds(
                            _esc2.get('new_segments') or [],
                            _esc2.get('new_vias') or [], _esrc, _etgt):
                    print(f"    {net_name}: exact-fill strap REJECTED "
                          f"(its copper does not reach both exact clusters "
                          f"on their layers -- #570/#648 false-claim guard)")
                    _esc2 = None
                if _esc2 and not _esc2.get('failed'):
                    _ko2 = _keepout_why(_esc2.get('new_segments') or [],
                                        _esc2.get('new_vias') or [], _in_mask)
                    if _ko2:
                        print(f"    {net_name}: exact-fill strap REJECTED "
                              f"({_ko2}, #1778)")
                        _esc2 = None
                if _esc2 and not _esc2.get('failed') and not rescue_copper_clear(
                        _esc2.get('new_segments'), pcb_data, net_id, _esc2_cfg,
                        vias=_esc2.get('new_vias') or (), in_mask=_in_mask):
                    print(f"    {net_name}: exact-fill strap REJECTED "
                          f"(copper would violate clearance, #2004)")
                    _esc2 = None
                if _esc2 and not _esc2.get('failed'):
                    _off2 = neck_refusal(
                        [(_s.start_x, _s.start_y, _s.end_x, _s.end_y,
                          _s.layer, _s.width)
                         for _s in (_esc2.get('new_segments') or [])],
                        [], 0.0, pcb_data, net_id, config)
                    if _off2:
                        print(f"    {net_name}: exact-fill strap REJECTED "
                              f"({_off2})")
                        _esc2 = None
                if _esc2 and not _esc2.get('failed'):
                    _e2segs = _esc2.get('new_segments') or []
                    _e2vias = _esc2.get('new_vias') or []
                    from plane_pad_tap import note_clearance_used
                    note_clearance_used(pcb_data, _esc2_cfg.clearance,
                                        net_id=net_id,
                                        requested=config.clearance,
                                        site='oracle rescue')
                    for _s in _e2segs:
                        new_sexprs.append(generate_segment_sexpr(
                            (_s.start_x, _s.start_y), (_s.end_x, _s.end_y),
                            _s.width, _s.layer, net_id,
                            net_name if v10 else None))
                        pcb_data.segments.append(_s)
                        emitted_segments.append(_s)
                    for _v in _e2vias:
                        new_sexprs.append(generate_via_sexpr(
                            _v.x, _v.y, _v.size, _v.drill,
                            ['F.Cu', 'B.Cu'], net_id,
                            net_name=net_name if v10 else None,
                            tenting_attrs=_new_via_attrs,
                            via_type=_v.via_type))
                        pcb_data.vias.append(_v)
                        emitted_vias.append(_v)
                    print(f"    {net_name}: exact-fill strap OK (escalated: "
                          f"{len(_e2segs)} seg(s), {len(_e2vias)} via(s))")
                    if _rk is not None:
                        _round_welded.add(_rk)
                    routed += 1
                    progress = True
                    return 'welded', None
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                      f"<->({bx:.2f},{by:.2f})  FAILED "
                      f"(exact-fill strap unroutable)")
                return None, None

            def _zone_expand(x, y, layer):
                # A Zone endpoint is a whole fill island, wherever KiCad
                # anchored the ratsnest -- trace the REAL fill and seed from
                # everything on it (vias, THT, track ends, fill cells). The
                # same-pos-only trigger missed the two-distinct-points form
                # and shipped a raw 15mm point-to-point shot (castor wave).
                if not layer:
                    return None
                zp = [z.polygon for z in (getattr(pcb_data, 'zones', []) or [])
                      if z.net_id == net_id and z.layer == layer
                      and getattr(z, 'polygon', None)]
                if not zp:
                    return None
                # Fill-flow margin ladder: KiCad's fill cannot pass a neck
                # narrower than its clearance + min_thickness, so the trace
                # prefers a wide disc (0.15 walked straight across the very
                # gap that splits the islands). But a ratsnest anchor in a
                # tight pocket finds NO clear cell at the wide margin
                # (castor +3.3V corner) -- ladder down, and when a trace
                # runs away to the max_cells cap (over-flood), trust only
                # the BFS-local cells near the reported point.
                _cap = 40000
                cells = None
                for _m in (max(config.clearance, 0.2) + 0.1, 0.2, 0.15):
                    cells = _trace_real_island((x, y), net_id, layer,
                                               pcb_data, zp, _m,
                                               max_cells=_cap)
                    if cells:
                        break
                if not cells:
                    return None
                if len(cells) >= _cap:
                    step_ = 0.25
                    cells = {(gx, gy) for (gx, gy) in cells
                             if abs(gx * step_ - x) <= 10
                             and abs(gy * step_ - y) <= 10}
                    if not cells:
                        return None
                return _island_seed_points(cells, 0.25, pcb_data, net_id,
                                           layer, routing_layers, (x, y),
                                           track_half=config.track_width / 2)

            if force_raw:
                # The expanded attempt routed copper KiCad still grades as
                # unconnected (an over-flooded trace can attach island-to-
                # same-island). The RAW reported points are guaranteed to
                # lie on the two real clusters; a direct bridge is ugly but
                # bonding, and only fires after the smart attempt failed.
                src = [(ax, ay, al)] if al else [(ax, ay)]
                if bkind != 'main':
                    tgt = [(bx, by, bl)] if bl else [(bx, by)]
            elif akind == 'zone':
                src = _zone_expand(ax, ay, al) or src
            if bkind == 'main':
                tgt = _largest_track_component_points(pcb_data, net_id)
                if not tgt:
                    from connectivity import routable as _routable1279
                    for p in _routable1279(pcb_data.pads_by_net.get(net_id, [])):
                        cu = [l for l in p.layers if l.endswith('.Cu')]
                        if p.drill > 0 or '*.Cu' in p.layers:
                            tgt.append((p.global_x, p.global_y, routing_layers[0]))
                            tgt.append((p.global_x, p.global_y, routing_layers[-1]))
                        elif cu:
                            tgt.append((p.global_x, p.global_y, cu[0]))
                if not tgt:
                    failed += 1
                    continue
            elif not force_raw and bkind == 'zone':
                tgt = _zone_expand(bx, by, bl) or tgt
            if root_a is not None and root_a == root_b:
                # Both reported points sit on the same track cluster; the
                # split must be fill-side. Fall back to the raw points.
                src = [(ax, ay, al)] if al else [(ax, ay)]
                tgt = [(bx, by, bl)] if bl else [(bx, by)]
            if (_stand_in or (abs(ax - bx) < 1e-6 and abs(ay - by) < 1e-6)) \
                    and not force_raw:
                # Zone|Zone items carry ONE ratsnest position for both ends
                # (the isolated island). Target copper provably in the MAIN
                # cluster: the net's largest track+via component, graded
                # with NO fill credit (routing to the nearest pad connected
                # the castor island to RV4.3 -- itself a dangling pad -- and
                # the merged cluster still floated). Pads are the fallback
                # when a net has no track copper, on their outer layers only
                # (remove_unused_layers can strip inner PTH annuli).
                island_fallback = True
                # #648/#666 CLUSTER MODE FIRST: the coincident anchor is an
                # outline-vertex ARTIFACT, so every anchor-seeded expansion
                # below starts from the WRONG island (#589 champion: the
                # anchor named the main flood; the true orphan -- a 0.5mm2
                # BGA-ball sliver -- sat 30mm away and survived six straps).
                # Derive the true gap from KiCad's own islands + the copper
                # union-find, and REBIND the link endpoints to it so the
                # weld router, the escalation ladder, the #570 corridor
                # guard and the #649b stitch all act at the real split.
                _cg = None
                _exm6 = _exact_islands_map()
                if _exm6 is not None:
                    try:
                        _cg = _exact_fill_endpoints(
                            pcb_data, net_id, net_name,
                            (ax, ay, al, akind), (bx, by, bl, bkind),
                            _exm6, track_half=config.track_width / 2,
                            edge_clearance=_seed_edge_clearance(config))
                    except Exception as _ce:
                        if verbose:
                            print(f"    (cluster gap derivation failed: "
                                  f"{_ce})")
                        _cg = None
                if _cg == 'cross-board':
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  EXEMPT (clusters on "
                          f"different board outlines -- board-to-board "
                          f"link, no copper can join it)")
                    attempted[_key] = 99
                    exempt_keys.add(_key)
                    cross_board += 1
                    continue
                if _cg:
                    _cluster_link = True
                    src, tgt, _pa6, _pb6, _lay6 = _cg
                    ax, ay = _pa6[0], _pa6[1]
                    bx, by = _pb6[0], _pb6[1]
                    if len(_pa6) > 2 and _pa6[2]:
                        al = _pa6[2]
                    if len(_pb6) > 2 and _pb6[2]:
                        bl = _pb6[2]
                    print(f"    {net_name}: cluster mode: true gap "
                          f"({ax:.2f},{ay:.2f})[{al}] <-> "
                          f"({bx:.2f},{by:.2f})[{bl}]")
                    _rk = (net_name, round(ax, 2), round(ay, 2),
                           round(bx, 2), round(by, 2))
                    # A gap whose copper already landed this round cannot need
                    # the same weld again (see `_round_welded`).
                    if (_rk in _round_welded
                            or (_rk[0], *_rk[3:], *_rk[1:3]) in _round_welded):
                        print(f"    {net_name}: that gap is a link this "
                              f"round already welded -- skipped")
                        _dedup_welded += 1
                        continue
                    if _stand_in and (
                            _rk in _round_keys
                            or (_rk[0], *_rk[3:], *_rk[1:3]) in _round_keys):
                        print(f"    {net_name}: that gap is a link this "
                              f"round already took -- not welded twice "
                              f"(#1564)")
                        continue
                    # src/tgt are the cluster seeds; the anchor-seeded
                    # derivation in the else-branch is skipped entirely.
                else:
                    tgt = _largest_track_component_points(pcb_data, net_id)
                    if not tgt:
                        for p in pcb_data.pads_by_net.get(net_id, []):
                            cu = [l for l in p.layers if l.endswith('.Cu')]
                            if p.drill > 0 or '*.Cu' in p.layers:
                                tgt.append((p.global_x, p.global_y,
                                            routing_layers[0]))
                                tgt.append((p.global_x, p.global_y,
                                            routing_layers[-1]))
                            elif cu:
                                tgt.append((p.global_x, p.global_y, cu[0]))
                    if not tgt:
                        failed += 1
                        continue
                    if al:
                        zone_polys = [z.polygon for z in
                                      (getattr(pcb_data, 'zones', []) or [])
                                      if z.net_id == net_id and z.layer == al
                                      and getattr(z, 'polygon', None)]
                        if zone_polys:
                            _margin = max(config.clearance, 0.2) + 0.1
                            _cells = _trace_real_island(
                                (ax, ay), net_id, al, pcb_data, zone_polys,
                                _margin)
                            if _cells:
                                src = _island_seed_points(
                                    _cells, 0.25, pcb_data, net_id, al,
                                    routing_layers, (ax, ay),
                                    track_half=config.track_width / 2)
            anchor_layer = layer_map.get(al or bl or routing_layers[0], 0)
            result = None
            used_via_size, used_via_drill = config.via_size, config.via_drill
            # Via-size ladder: a 0.5 via has nowhere to drop in a QFN pocket
            # (lumenpnp U5); the descent rung is the escalation policy's
            # (#1170), as at the fine-pitch tap escalation.
            for vs, vd in oracle_via_rungs(config, pcb_data, net_id):
                rung_cfg = config if vs == config.via_size else \
                    replace(config, via_size=vs, via_drill=vd)
                rung_obstacles = base_obstacles
                if vs != config.via_size:
                    rung_obstacles, _ = build_base_obstacles(
                        exclude_net_ids={net_id},
                        routing_layers=routing_layers,
                        pcb_data=pcb_data,
                        config=rung_cfg,
                        track_width=rung_cfg.track_width,
                        track_via_clearance=track_via_clearance,
                        hole_to_hole_clearance=hole_to_hole_clearance)
                result, _iters = route_plane_connection_wide(
                    src, tgt,
                    plane_layer_idx=anchor_layer,
                    routing_layers=routing_layers,
                    base_obstacles=rung_obstacles,
                    config=rung_cfg,
                    net_vias=net_vias,
                    track_margin=0,
                    max_iterations=max_iterations,
                    verbose=verbose)
                if result:
                    used_via_size, used_via_drill = vs, vd
                    break
            used_width = config.track_width
            if result:
                # Width upgrade (join-style): the narrow route found the
                # corridor; a plane link should carry the widest copper that
                # fits (0.127 signal width on an open plane bridge is
                # needlessly thin). Same quantization-guarded margin as the
                # region joins; stop at the first width that no longer fits.
                from single_ended_routing import _track_margin_for_width
                # #1033: the NET's own requested width is a rung too -- a
                # 0.3 power net used to land at 0.2 whenever 0.4 did not
                # fit, below what it asked for. Same validated upgrade path.
                # Up to that width a wider way is taken whatever it costs: it
                # is what the net's current needs. Beyond it, only where it
                # asks for no via and no length more (asks_no_more).
                try:
                    _net_w = float(config.get_net_track_width(
                        net_id, config.layers[0]))
                except Exception:                           # noqa: BLE001
                    _net_w = used_width
                # (nor less than a rule of the board asks for: neck_refusal)
                _least = max(config.rule_width_bounds(net_id, l, 0.0)
                             for l in config.layers)
                _net_w = max(_net_w, _least)
                narrow = result
                for w in sorted({0.2, 0.4, 0.8, round(_net_w, 4),
                                 round(_least, 4)}):
                    if w <= used_width:
                        continue
                    # +1.0 = the #268 stamp-shell quantization guard (see the
                    # region-join caller in plane_region_connector); #156 made
                    # _track_margin_for_width itself exact/fractional. The #505
                    # lattice snap was tried here and reverted -- see that
                    # function's docstring: on the plane ladders it cost trunk
                    # copper and changed no DRC.
                    margin = 1.0 + _track_margin_for_width(
                        w, rung_cfg.track_width, rung_cfg.grid_step)
                    wider, _ = route_plane_connection_wide(
                        src, tgt,
                        plane_layer_idx=anchor_layer,
                        routing_layers=routing_layers,
                        base_obstacles=rung_obstacles,
                        config=rung_cfg,
                        net_vias=net_vias,
                        track_margin=margin,
                        max_iterations=max_iterations,
                        verbose=verbose)
                    if not wider:
                        break
                    # Seed cells are exemption-cleared (clone_fresh), so the
                    # margin cannot protect upgraded copper anchored on them
                    # -- verify the wide route's real geometry and refuse the
                    # upgrade on any conflict (orangecrab RAM-via overlaps,
                    # crkbd edge band). Narrow validated copper always wins.
                    from plane_region_connector import asks_no_more, wide_route_clear
                    if not wide_route_clear(
                            wider[0], w, pcb_data, net_id, rung_cfg,
                            board_edge_clearance=rung_cfg.board_edge_clearance):
                        break
                    if w > _net_w and not asks_no_more(
                            wider, narrow, w - config.track_width, rung_cfg.grid_step):
                        break
                    result, used_width = wider, w
            if not result:
                # ESCALATION (quickfeather U6-pocket class): the weld router
                # runs at the step's nominal parameters, and a sub-mm link
                # inside a dense escape field can be provably unroutable
                # there (0.15 track at 0.09 clearance cannot pass a 0.5mm
                # QFN pitch) while trivially routable at the rescue ladder's
                # fine grid / escalated fab floor. Reuse net_rescue's scoped
                # window machinery verbatim: bounded map, fenced A*, its own
                # rung ladder. Below-nominal clearance goes to the ledger so
                # check_drc grades at the true floor (#226).
                _esc, _in_mask = None, False
                try:
                    from net_rescue import attempt_edge_at_last
                    _gap = (math.hypot(bx - ax, by - ay), ax, ay, bx, by)
                    # #1137: the round's re-keyed class map (see above)
                    # Cluster mode already holds the exact clusters' seeds:
                    # route them to each other (see the exact tier).
                    _esc, _esc_cfg, _in_mask = attempt_edge_at_last(
                        pcb_data, net_id, _gap, config,
                        config.net_clearances or None,
                        strict_endpoints=True,
                        endpoints=(src, tgt) if _cluster_link else None)
                except Exception as _ee:
                    if verbose:
                        print(f"    (weld escalation unavailable: {_ee})")
                    _esc = None
                if _cluster_link and _esc and not _esc.get('failed') \
                        and not _weld_joins_seeds(
                            _esc.get('new_segments') or [],
                            _esc.get('new_vias') or [], src, tgt):
                    print(f"    {net_name}: weld escalation REJECTED "
                          f"(its copper does not reach both exact clusters "
                          f"on their layers -- #570/#648 false-claim guard)")
                    _esc = None
                if not _cluster_link and _esc and not _esc.get('failed') \
                        and not _copper_in_corridor(
                            _esc.get('new_segments') or [],
                            _esc.get('new_vias') or [], ax, ay, bx, by):
                    print(f"    {net_name}: weld escalation REJECTED "
                          f"(emitted copper outside the link corridor -- "
                          f"#570 false-claim guard)")
                    _esc = None
                if not _cluster_link and _esc and not _esc.get('failed') \
                        and not _weld_touches_endpoints(
                            _esc.get('new_segments') or [],
                            _esc.get('new_vias') or [], ax, ay, bx, by,
                            layers=(al, bl)):
                    print(f"    {net_name}: weld escalation REJECTED "
                          f"(copper reaches neither/only one gap endpoint "
                          f"on its layer -- unrelated fragment join, #648)")
                    _esc = None
                if _esc and not _esc.get('failed') and not rescue_copper_clear(
                        _esc.get('new_segments'), pcb_data, net_id, _esc_cfg,
                        vias=_esc.get('new_vias') or (), in_mask=_in_mask):
                    print(f"    {net_name}: weld escalation REJECTED "
                          f"(copper would violate clearance, #2004)")
                    _esc = None
                # #658: the rescue's scoped fine router has no layer-cost
                # plumbing, so a FORBIDDEN layer (cost -1, e.g. power
                # discipline banning the GND plane layer) is enforced on
                # its output instead. Soft multipliers stay advisory here
                # -- escalated welds are sub-mm and the discipline concern
                # is trunk-scale copper, which the main ladder now prices.
                if _esc and not _esc.get('failed'):
                    _fl658 = {i for i, _c in
                              enumerate(config.layer_costs or [])
                              if _c is not None and _c < 0}
                    if _fl658 and any(
                            layer_map.get(_s.layer) in _fl658
                            for _s in (_esc.get('new_segments') or [])):
                        print(f"    {net_name}: weld escalation REJECTED "
                              f"(copper on a layer forbidden for this "
                              f"net, #658)")
                        _esc = None
                # #649: the scoped-window escalation is LAYER-BLIND (its
                # gap is xy-only), so it can "close" a cross-layer link --
                # e.g. an F.Cu island <-> an In1 zone -- with same-layer
                # copper and no via, satisfying its own model while KiCad
                # re-reports the identical link every round (measured:
                # three rounds re-welding one GND link with 1 seg / 0
                # vias). A weld for a link whose endpoint layers differ
                # must carry at least one via; otherwise fail the link
                # honestly so the rip/custody ladders engage.
                if (_esc and not _esc.get('failed') and al and bl
                        and al != bl and not (_esc.get('new_vias') or [])):
                    print(f"    {net_name}: weld escalation REJECTED "
                          f"(link spans {al}<->{bl} but the weld has no "
                          f"via -- same-layer copper cannot join them, "
                          f"#649)")
                    _esc = None
                if _esc and not _esc.get('failed'):
                    _ko_esc = _keepout_why(_esc.get('new_segments') or [],
                                           _esc.get('new_vias') or [], _in_mask)
                    if _ko_esc:
                        print(f"    {net_name}: weld escalation REJECTED "
                              f"({_ko_esc}, #1778)")
                        _esc = None
                # #649b: an xy-coincident cross-layer ZONE link is the
                # stitching-via case -- both fills cover this point, so
                # ONE legal through-via joins them (measured: the last
                # GND splits on the campaign boards were exactly this,
                # re-reported every round while the guard correctly
                # refused the vialess weld and nothing tried the via).
                if ((_esc is None or _esc.get('failed')) and al and bl
                        and al != bl and abs(ax - bx) < 0.2
                        and abs(ay - by) < 0.2):
                    _vx, _vy = (ax + bx) / 2.0, (ay + by) / 2.0
                    from kicad_parser import Via as _Via649

                    def _via649(x, y):
                        return _Via649(x=x, y=y, size=config.via_size,
                                       drill=config.via_drill,
                                       layers=['F.Cu', 'B.Cu'],
                                       net_id=net_id)
                    # The coincident endpoint is the islands' NEAREST-
                    # APPROACH anchor (often the board corner) -- neither
                    # fill necessarily covers it (measured: a via there is
                    # itself unconnected AND violates edge clearance). Walk
                    # toward a point BOTH fills actually cover.
                    try:
                        # #648: KiCad's EXACT fill islands are the truth --
                        # the raster model covers corner slivers the real
                        # fill (pullback/clearance rules) does not
                        # (measured: a both-models-covered point whose via
                        # still missed the F.Cu fill). Use the oracle's
                        # already-fetched exact map; raster is the fallback.
                        _exm649 = None
                        try:
                            _exm649 = _exact_islands_map()
                        except Exception:
                            _exm649 = None
                        if _exm649 is not None:
                            from kicad_exact_fill import point_in_poly \
                                as _pip649
                            _pa649 = [pp for (nn, ll), ps in _exm649.items()
                                      if nn == net_name and ll == al
                                      for pp in ps]
                            _pb649 = [pp for (nn, ll), ps in _exm649.items()
                                      if nn == net_name and ll == bl
                                      for pp in ps]

                            class _PolyProbe:
                                def __init__(self, polys):
                                    self._p = polys

                                def query_component(self, x, y, size=0.0):
                                    r = size / 2.0 * 0.8
                                    pts = [(x, y), (x + r, y), (x - r, y),
                                           (x, y + r), (x, y - r)]
                                    for i, poly in enumerate(self._p):
                                        if all(_pip649(px, py, poly)
                                               for px, py in pts):
                                            return i + 1
                                    return 0
                            _ma = [_PolyProbe(_pa649)] if _pa649 else []
                            _mb = [_PolyProbe(_pb649)] if _pb649 else []
                        else:
                            from plane_fill_model import get_fill_models
                            _ma = get_fill_models(pcb_data, net_id).get(al, [])
                            _mb = get_fill_models(pcb_data, net_id).get(bl, [])
                        _bb = pcb_data.board_info.board_bounds
                        _bec = getattr(config, 'board_edge_clearance', 0.3) \
                            + config.via_size / 2.0
                        _found = stitch_via_site(
                            _vx, _vy, _bb, _bec,
                            lambda _px, _py: any(
                                (m.query_component(_px, _py,
                                                   size=config.via_size) or 0) > 0
                                for m in _ma) and any(
                                (m.query_component(_px, _py,
                                                   size=config.via_size) or 0) > 0
                                for m in _mb),
                            # #1778: a spot inside a keep-out that forbids
                            # vias is no spot; the search tries the next
                            lambda _px, _py: not _keepout_why(
                                vias=[_via649(_px, _py)]))
                        if _found:
                            _vx, _vy = _found
                    except Exception:
                        pass
                    _h2h = getattr(config, 'hole_to_hole_clearance', 0.2)
                    # Direct stitching bypasses A*: retain the same pad/paste
                    # keep-out as the region router (same-net pad clearance).
                    _ok649 = (_stitch_via_clear(pcb_data, net_id, _vx, _vy,
                                                config, _h2h)
                              and not _same_net_pad_via_blocked(
                                  config, base_obstacles, _vx, _vy))
                    if _ok649:
                        # the spot the search fell back to (none found, or
                        # the search failed) is judged the same way
                        _why = _keepout_why(vias=[_via649(_vx, _vy)])
                        if _why:
                            _ok649 = False
                            print(f"    {net_name}: stitching via REFUSED at "
                                  f"({_vx:.2f},{_vy:.2f}) ({_why}, #1778)")
                    if _ok649:
                        _esc = {'failed': False, 'new_segments': [],
                                'new_vias': [_via649(_vx, _vy)]}
                        _esc_cfg = config
                        print(f"    {net_name}: stitching via placed at "
                              f"({_vx:.2f},{_vy:.2f}) joining "
                              f"{al}<->{bl} (#649b)")
                # #648/#666: a sub-mm SAME-LAYER pinch the A* and the rescue
                # ladder could not thread -- the corridor is off-grid (#589
                # champion: a 0.092mm lane between 0.5mm-pitch BGA pads).
                # Lay the direct exact-checked weld segment across the gap.
                # Deliberately EXEMPT from the #658 forbidden-layer guard:
                # an island join has no layer freedom (the gap dictates it,
                # like the #649b via), so a forbid here could only strand
                # the island, never redirect the copper.
                if ((_esc is None or _esc.get('failed')) and al and bl
                        and al == bl
                        and math.hypot(bx - ax, by - ay) < 1.0):
                    _ws = None
                    try:
                        _ws = _direct_sliver_weld(
                            pcb_data, net_id, ax, ay, bx, by, al, config,
                            islands_map=_exact_islands_map(),
                            net_name=net_name)
                    except Exception as _we:
                        if verbose:
                            print(f"    (sliver weld error: {_we})")
                        _ws = None
                    if _ws is not None:
                        _why = _keepout_why(segs=[_ws])
                        if _why:
                            print(f"    {net_name}: sliver weld REFUSED "
                                  f"({_why}, #1778)")
                            _ws = None
                    if _ws is not None:
                        _esc = {'failed': False, 'new_segments': [_ws],
                                'new_vias': []}
                        _esc_cfg = config
                        print(f"    {net_name}: sliver weld laid "
                              f"({_ws.start_x:.2f},{_ws.start_y:.2f})->"
                              f"({_ws.end_x:.2f},{_ws.end_y:.2f}) on {al} "
                              f"(#648)")
                if _esc and not _esc.get('failed'):
                    _off3 = neck_refusal(
                        [(_s.start_x, _s.start_y, _s.end_x, _s.end_y,
                          _s.layer, _s.width)
                         for _s in (_esc.get('new_segments') or [])],
                        [], 0.0, pcb_data, net_id, config)
                    if _off3:
                        print(f"    {net_name}: escalated weld REJECTED "
                              f"({_off3})")
                        _esc = None
                if _esc and not _esc.get('failed'):
                    _esegs = _esc.get('new_segments') or []
                    _evias = _esc.get('new_vias') or []
                    from plane_pad_tap import note_clearance_used
                    note_clearance_used(pcb_data, _esc_cfg.clearance,
                                        net_id=net_id,
                                        requested=config.clearance,
                                        site='oracle rescue')
                    for _s in _esegs:
                        new_sexprs.append(generate_segment_sexpr(
                            (_s.start_x, _s.start_y), (_s.end_x, _s.end_y),
                            _s.width, _s.layer, net_id,
                            net_name if v10 else None))
                        pcb_data.segments.append(_s)
                        emitted_segments.append(_s)
                    for _v in _evias:
                        new_sexprs.append(generate_via_sexpr(
                            _v.x, _v.y, _v.size, _v.drill,
                            ['F.Cu', 'B.Cu'], net_id,
                            net_name=net_name if v10 else None,
                            tenting_attrs=_new_via_attrs,
                            via_type=_v.via_type))
                        pcb_data.vias.append(_v)
                        emitted_vias.append(_v)
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  OK (escalated: grid "
                          f"{_esc_cfg.grid_step}, clearance "
                          f"{_esc_cfg.clearance:.4g}, track "
                          f"{_esc_cfg.track_width:.4g}; {len(_esegs)} "
                          f"seg(s), {len(_evias)} via(s))")
                    if _rk is not None:
                        _round_welded.add(_rk)
                    routed += 1
                    progress = True
                    continue
                # STRANDED-FRAGMENT DELETION (quickfeather XTAL_O class):
                # a link whose cluster is PAD-LESS copper (rip/reroute debris
                # the connectivity verdict never counts -- "connected" is
                # pads-only -- and cleanup never removes when it is input
                # copper) can never be graded broken by our checker, so no
                # router pass ever touches it, and KiCad demands the link
                # forever. Deleting the dead fragment resolves the link
                # exactly: no cluster, no ratsnest demand. Authoritative
                # graph decides pad-less-ness (vias/zone credit included);
                # graphics-art components are never touched.
                _deleted = _delete_stranded_link_fragment(
                    pcb_data, net_id, (ax, ay), (bx, by))
                if _deleted:
                    _dsegs, _dvias = _deleted
                    from kicad_writer import (remove_segments_from_content,
                                              remove_vias_from_content)
                    # #508 finding 4: the fragment may include copper EMITTED
                    # EARLIER THIS ROUND, whose sexprs are still pending in
                    # new_sexprs (spliced into content only at round end) --
                    # a text removal against `content` cannot see them, so
                    # the round-end splice would resurrect the deleted
                    # copper. Flush the pending emissions first so the
                    # removal below operates on the complete text.
                    if new_sexprs:
                        _idx = content.rfind(')')
                        # '\n'-join + trailing '\n' (#523): the sexprs start
                        # with '\t(' and end with '\t)', so a bare ''.join
                        # emitted ')\t(segment' joined lines and a '\t))'
                        # final line -- legal s-expr that KiCad reads, but it
                        # broke every line-based text walker downstream
                        # (filter_nets_from_content swallowed to EOF and ate
                        # the root paren).
                        content = (content[:_idx] + '\n'.join(new_sexprs)
                                   + '\n' + content[_idx:])
                        new_sexprs = []
                        content_dirty = True
                    content, _nrs = remove_segments_from_content(
                        content, _dsegs,
                        net_id_to_name={net_id: net_name} if v10 else None)
                    if _dvias:
                        content, _nrv = remove_vias_from_content(
                            content, _dvias,
                            net_id_to_name={net_id: net_name} if v10 else None)
                    _ds_ids = {id(x) for x in _dsegs}
                    _dv_ids = {id(x) for x in _dvias}
                    pcb_data.segments[:] = [s for s in pcb_data.segments
                                            if id(s) not in _ds_ids]
                    pcb_data.vias[:] = [v for v in pcb_data.vias
                                        if id(v) not in _dv_ids]
                    # Mirror the deletion into the RESULT emit lists too --
                    # the GUI applies new_segments/new_vias to the live
                    # board, and a deleted object left there ships copper
                    # pcb_data no longer has (#508 findings 4+15).
                    emitted_segments[:] = [s for s in emitted_segments
                                           if id(s) not in _ds_ids]
                    emitted_vias[:] = [v for v in emitted_vias
                                       if id(v) not in _dv_ids]
                    removed_board_segments.extend(_dsegs)
                    removed_board_vias.extend(_dvias)
                    content_dirty = True
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  RESOLVED (deleted "
                          f"stranded pad-less fragment: {len(_dsegs)} "
                          f"seg(s), {len(_dvias)} via(s))")
                    if _rk is not None:
                        _round_welded.add(_rk)
                    routed += 1
                    progress = True
                    continue
                if _cluster_link:
                    # Cluster mode already owns the TRUE gap; the tier's
                    # anchor re-derivation is strictly worse geometry.
                    print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                          f"<->({bx:.2f},{by:.2f})  FAILED (cluster-mode "
                          f"gap unroutable)")
                    failed += 1
                    continue
                _outcome, _payload = _try_exact_tier()
                if _outcome in ('exempt', 'welded'):
                    continue
                if _outcome == 'route':
                    result, rung_cfg, rung_obstacles = _payload
                    used_via_size = rung_cfg.via_size
                    used_via_drill = rung_cfg.via_drill
                    # fall through to the shared emission path below
                else:
                    failed += 1
                    continue
            route_points, via_positions = result
            if len(route_points) < 2 and not via_positions:
                # Degenerate 'success' (source and target expansion overlap:
                # an over-flooded island trace, or a stale report): no copper
                # would be emitted. Retry once with the RAW reported points
                # before giving up -- a point-to-point bridge is better than
                # a silent no-op marked as success.
                raw_src = [(ax, ay, al)] if al else [(ax, ay)]
                raw_tgt = [(bx, by, bl)] if bl else [(bx, by)]
                result2, _ = route_plane_connection_wide(
                    raw_src, raw_tgt,
                    plane_layer_idx=anchor_layer,
                    routing_layers=routing_layers,
                    base_obstacles=rung_obstacles,
                    config=rung_cfg,
                    net_vias=net_vias,
                    track_margin=0,
                    max_iterations=max_iterations,
                    verbose=verbose)
                if result2 and (len(result2[0]) >= 2 or result2[1]):
                    result = result2
                    route_points, via_positions = result
                else:
                    # The degenerate path is how over-flooded island traces
                    # die (source and target expansion overlap) -- exactly
                    # the shape the exact-fill tier resolves. Try it before
                    # giving up; previously this exit bypassed the tier
                    # entirely (scalenode/corax56 never reached it).
                    if _cluster_link:
                        print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                              f"<->({bx:.2f},{by:.2f})  FAILED "
                              f"(cluster-mode gap degenerate)")
                        failed += 1
                        continue
                    _outcome, _payload = _try_exact_tier()
                    if _outcome in ('exempt', 'welded'):
                        continue
                    if _outcome == 'route':
                        result, rung_cfg, rung_obstacles = _payload
                        used_via_size = rung_cfg.via_size
                        used_via_drill = rung_cfg.via_drill
                        route_points, via_positions = result
                    else:
                        print(f"    {net_name}: ({ax:.2f},{ay:.2f})"
                              f"<->({bx:.2f},{by:.2f})  FAILED (degenerate)")
                        failed += 1
                        continue
            # Same-net drill guard (#282 class): the link's obstacle map
            # excludes the net's OWN copper, so a new via can land within
            # hole-to-hole of an existing same-net via (0.355mm overlaps on
            # splitflap GND). Reuse the existing via instead: skip the new
            # hole and bridge to the existing barrel with short connectors
            # on the two layers the path changes between (#340 style). The
            # link's own new vias are held to the same floor below.
            _own_vias = [v for v in pcb_data.vias if v.net_id == net_id]
            # #479 reuse-audit gap 1: same-net PAD barrels are drill holes
            # too -- a new via within hole-to-hole of one is the same #282
            # class (KiCad's hole_to_hole is net-independent). Weld to the
            # barrel exactly like an existing via; its annular ring carries
            # the connectors on every layer.
            from types import SimpleNamespace as _SN
            from kicad_parser import pad_is_plated_through as _pipt2
            for _p in pcb_data.pads_by_net.get(net_id, []):
                if _pipt2(_p):
                    _own_vias.append(_SN(
                        x=(_p.hole_x if _p.hole_x is not None else _p.global_x),
                        y=(_p.hole_y if _p.hole_y is not None else _p.global_y),
                        drill=_p.drill))
            _extra_conn = []
            _kept_vias = []
            for vx, vy in via_positions:
                _near = None
                for _ev in _own_vias:
                    _lim = used_via_drill / 2.0 + _via_drill_radius(
                        _ev, used_via_drill) + hole_to_hole_clearance
                    if math.hypot(vx - _ev.x, vy - _ev.y) < _lim:
                        _near = _ev
                        break
                if _near is None:
                    # The link's OWN new holes keep the same floor: the
                    # search never spaces its own drills (via_exclusion_radius
                    # 0), and a 0.8mm upgrade route shipped two GND vias one
                    # diagonal cell apart. A later hole too close to a kept
                    # one is folded into it, or bridged to it like a barrel.
                    for _kx, _ky in _kept_vias:
                        if math.hypot(vx - _kx, vy - _ky) < \
                                used_via_drill + hole_to_hole_clearance:
                            _near = _SN(x=_kx, y=_ky)
                            break
                    if _near is not None:
                        _fold = _fold_close_via_hop(
                            route_points, (_near.x, _near.y), (vx, vy))
                        if _fold is not None:
                            route_points, _k_still = _fold
                            if not _k_still:
                                _kept_vias.remove((_near.x, _near.y))
                            continue
                if _near is None or (abs(_near.x - vx) < 1e-6
                                     and abs(_near.y - vy) < 1e-6):
                    _kept_vias.append((vx, vy))
                    continue
                _extra_conn += [((vx, vy), (_near.x, _near.y), _l)
                                for _l in _layers_at(route_points, vx, vy)]
            via_positions = _kept_vias
            _via_keys = {(round(vx, 3), round(vy, 3)) for vx, vy in via_positions}
            route_points = _merge_collinear(route_points, keep=_via_keys)
            # #495/#496: the width ladder validates the route IT produced, which
            # is not always the route that ships (degenerate re-route, exact-fill
            # tier, unvalidated weld connectors). Re-check the exact copper about
            # to be written and step the width back down if it does not clear.
            used_width = clamp_emitted_width(
                route_points, _extra_conn, used_width, config.track_width,
                pcb_data, net_id, config)
            # Even at the nominal width the copper can graze: a `force_raw`
            # retry seeds the A* on KiCad's RAW reported point, and a
            # source/target cell is exemption-cleared in the obstacle map, so
            # the first segment out of that seed can sit inside the clearance
            # floor no matter how thin it is (rp2350: a GND link seeded 0.1414
            # from a +1V1 diagonal needing 0.1662, a 25um graze that survived
            # every width rung). Nothing thinner is left to fall back to, and
            # nudge_grazing_microshift rightly refuses to move the seed vertex
            # because that would detach the link from the island it must bond
            # to -- so DECLINE the link. KiCad already reports it unconnected;
            # shipping a short in its place trades a ratsnest line for a DRC
            # violation, which is the wrong way round (same call as #396's
            # rescue: decline cleanly rather than ship a false connection).
            if not emitted_copper_clear(route_points, _extra_conn, used_width,
                                        pcb_data, net_id, config):
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})<->({bx:.2f},{by:.2f})"
                      f"  DECLINED (copper would violate clearance at "
                      f"{used_width:.4g}mm; left unconnected)")
                failed += 1
                continue
            n_segs = 0
            # #1169: wide where the net's own width fits, narrow at the pinch.
            _legs = widen_link_legs(route_points, used_width, pcb_data,
                                    net_id, config)
            # #1778: the copper about to be written, against the keep-outs.
            # The weld maps stamp the rule areas, but the widened legs, the
            # barrel bridges and a seed's first cell are not the A*'s path;
            # a widened leg that reaches in ships at the link's own width.
            _ko_vias = [_Via(x=vx, y=vy, size=used_via_size,
                             drill=used_via_drill, layers=['F.Cu', 'B.Cu'],
                             net_id=net_id) for vx, vy in via_positions]
            _ko_extra = [_Seg(start_x=p1[0], start_y=p1[1], end_x=p2[0],
                              end_y=p2[1], width=used_width, layer=_l,
                              net_id=net_id) for (p1, p2, _l) in _extra_conn]

            def _ko_legs(legs):
                return [_Seg(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                             width=_lw, layer=l1, net_id=net_id)
                        for x1, y1, x2, y2, l1, _lw in legs]
            _why = _keepout_why(_ko_legs(_legs) + _ko_extra, _ko_vias)
            if _why and any(_l[5] > used_width + 1e-9 for _l in _legs):
                _narrow = [(x1, y1, x2, y2, l1, used_width)
                           for x1, y1, x2, y2, l1, _lw in _legs]
                if not _keepout_why(_ko_legs(_narrow) + _ko_extra, _ko_vias):
                    _legs, _why = _narrow, ''
            if _why:
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})<->({bx:.2f},{by:.2f})"
                      f"  DECLINED ({_why}; left unconnected, #1778)")
                failed += 1
                continue
            if not (_legs or _extra_conn or via_positions):
                # Nothing to write: the path only changed layer at an existing
                # barrel, or its points coincide (the exact tier's nearest
                # approach can be one point). KiCad has just reported these
                # clusters apart, so no-copper is no weld -- the #572 false-
                # weld fingerprint (a GND link reported "OK 0 seg(s),
                # 0 via(s)" and credited every round, link still open).
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})<->({bx:.2f},"
                      f"{by:.2f})  FAILED (the path lays no copper -- a "
                      f"zero-copper weld cannot join clusters KiCad reports "
                      f"apart, #572)")
                failed += 1
                continue
            _off = neck_refusal(_legs, _extra_conn, used_width,
                                           pcb_data, net_id, config)
            if _off:
                print(f"    {net_name}: ({ax:.2f},{ay:.2f})<->({bx:.2f},{by:.2f})"
                      f"  DECLINED ({_off}; left unconnected)")
                failed += 1
                continue
            for x1, y1, x2, y2, l1, _lw in _legs:
                new_sexprs.append(generate_segment_sexpr(
                    (x1, y1), (x2, y2), _lw, l1, net_id,
                    net_name if v10 else None))
                n_segs += 1
            for (p1, p2, _l) in _extra_conn:
                new_sexprs.append(generate_segment_sexpr(
                    p1, p2, used_width, _l, net_id,
                    net_name if v10 else None))
                _cobj = _Seg(start_x=p1[0], start_y=p1[1],
                             end_x=p2[0], end_y=p2[1],
                             width=used_width, layer=_l, net_id=net_id)
                pcb_data.segments.append(_cobj)
                emitted_segments.append(_cobj)
                n_segs += 1
            for vx, vy in via_positions:
                new_sexprs.append(generate_via_sexpr(
                    vx, vy, used_via_size, used_via_drill,
                    ['F.Cu', 'B.Cu'], net_id,
                    net_name=net_name if v10 else None,
                    tenting_attrs=_new_via_attrs,
                    via_type=None))   # a via the oracle adds: through
            if via_positions and used_via_size < config.via_size - 1e-9:
                # #1170: a smaller via is a descent, disclosed in
                # design_rules like every other site's.
                try:
                    from fab_tiers import note_narrowing
                    note_narrowing(net_id, 'via_diameter', config.via_size,
                                   used_via_size, 'oracle reconnect',
                                   count=len(via_positions), net_name=net_name)
                except Exception:                           # noqa: BLE001
                    pass
            # Same-round visibility (cross-net short fix): later links in
            # this round rebuild their obstacle maps from pcb_data, so the
            # copper just routed must exist there -- two different-net links
            # squeezing through one congested pocket otherwise cross.
            for x1, y1, x2, y2, l1, _lw in _legs:
                _sobj = _Seg(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                             width=_lw, layer=l1, net_id=net_id)
                pcb_data.segments.append(_sobj)
                emitted_segments.append(_sobj)
            for vx, vy in via_positions:
                _vobj = _Via(x=vx, y=vy, size=used_via_size,
                             drill=used_via_drill,
                             layers=['F.Cu', 'B.Cu'],
                             net_id=net_id)
                pcb_data.vias.append(_vobj)
                emitted_vias.append(_vobj)
            _ws = sorted({round(_l[5], 4) for _l in _legs}) or [used_width]
            print(f"    {net_name}: ({ax:.2f},{ay:.2f})<->({bx:.2f},{by:.2f})"
                  f"  OK {n_segs} seg(s), {len(via_positions)} via(s), "
                  f"w={_ws[0]:.2f}mm" + (f"..{_ws[-1]:.2f}mm" if len(_ws) > 1 else ''))
            # #1033/#1169: say so when the link ships below the net's own
            # requested width (a power net's --power-nets-widths), from what
            # actually ships -- either tier.
            try:
                from fab_tiers import note_narrowing
                note_narrowing(net_id, 'track_width',
                               config.get_net_track_width(net_id, config.layers[0]),
                               _ws[0], 'oracle reconnect')
            except Exception:                               # noqa: BLE001
                pass
            # Report the WELD, not just the intent. The per-link callback
            # above fires BEFORE the route and never says what happened, so a
            # GUI user watching a long leg sees "routing GND link (k/N)" and
            # no evidence any copper landed -- the counter moves, the outcome
            # never appears. This is the only place a weld is confirmed.
            if progress_callback:
                progress_callback(_w_idx + 1, len(work),
                                  f"KiCad-oracle round {rnd + 1}: welded "
                                  f"{net_name} ({n_segs} seg, "
                                  f"{len(via_positions)} via)")
            if _rk is not None:
                _round_welded.add(_rk)
            routed += 1
            progress = True

        _note_net_names(pcb_data)   # #1133: this round's ids, by name
        if new_sexprs or content_dirty:
            if new_sexprs:
                idx = content.rfind(')')
                # '\n'-join + trailing '\n' (#523), same as the flush above.
                content = (content[:idx] + '\n'.join(new_sexprs) + '\n'
                           + content[idx:])
            with open(board_file, 'w', encoding='utf-8') as f:
                f.write(content)
        if not progress:
            break
    else:
        # ran all rounds; get the final count (same source as the rounds)
        links = None
        try:
            from kicad_exact_fill import exact_unconnected
            links = exact_unconnected(board_file, names,
                                      project_from=project_from)
        except Exception:
            links = None
        if links is None:
            links = kicad_unconnected(board_file, kicad_cli,
                                       timed_out=_timed_out,
                                       project_from=project_from)
        if links is not None:
            remaining = len([l for l in links if l[0] in names])
        else:
            # A FAILED fetch is not an all-clear (audit finding). Without
            # this the caller sees remaining_links == [] -- empty, not None --
            # and route.py's `_has_custody = (_rl9 is None and remaining > 0)
            # or bool(_rl9)` reads falsy-not-None as "no links left", then
            # declares `_zone_complete9 = set(_zna)`: EVERY zone net marked
            # hands-off for the final reconciliation on the strength of a
            # tool failure. The flag exists precisely to stop that; this is
            # the one exit that forgot to set it.
            _links_unavailable = True

    # DEBRIS PASS (quickfeather XTAL_O class): remaining links on ANY net --
    # including nets outside this pass's scope -- whose cluster is pad-less
    # stranded copper. Deletion only, never routing (foreign nets belong to
    # their own steps; deleting provably-dead copper is net-safe): the
    # fragment is invisible to the pads-only "connected" verdict, protected
    # as input copper by every cleanup, so nothing else will EVER touch it
    # and KiCad demands the link on every future run.
    _debris_resolved = set()
    # Bind the board this pass reads (#678 fix-up). The rounds loop binds
    # pcb_data / name_to_id at the top of each round it RUNS, so on the
    # round-0 exit ("KiCad reports all processed nets complete") neither was
    # ever bound -- and `if links` below is true whenever the unioned link
    # report names ANY other net (an unrouted signal net, say). The block
    # then died on an unbound local, and because the plane finalize wraps
    # this whole call in one try, the FINALIZE died with it: "plane finalize
    # pass FAILED: cannot access local variable 'name_to_id'", every zone
    # net left unverified, custody empty. Reproduced on the #678 fixture (a
    # complete GND pour beside eight unrouted signal nets).
    if links and rounds == 0:
        pcb_data = parse_kicad_pcb(board_file)
        name_to_id = {net.name: nid for nid, net in pcb_data.nets.items()}
        _install_net_maps(pcb_data)
    # NOT `if rounds and links` (#659 audit): `rounds` counts rounds the weld
    # loop ran on ITS OWN scope nets, and it is 0 whenever those were already
    # complete -- the common healthy case. daisho step 9 printed "KiCad
    # reports all processed nets complete", swept nothing, and shipped a
    # 7.35mm pad-less fragment that then survived eleven chain steps. Debris
    # deletion has nothing to do with whether the weld had work to do.
    if links:
        _stranded_deleted = 0
        _content2 = None
        for lk in links:
            _lnet = lk[0]
            _lax, _lay = lk[1][0], lk[1][1]
            _lbx, _lby = lk[2][0], lk[2][1]
            _lnid = name_to_id.get(_lnet)
            if _lnid is None:
                continue
            _del = _delete_stranded_link_fragment(
                pcb_data, _lnid, (_lax, _lay), (_lbx, _lby))
            if not _del:
                continue
            _dsegs, _dvias = _del
            from kicad_writer import (remove_segments_from_content,
                                      remove_vias_from_content)
            if _content2 is None:
                with open(board_file, 'r', encoding='utf-8') as f:
                    _content2 = f.read()
                # The dialect of the file this sweep edits, read off that
                # file (#1549): the rounds loop's `v10` is bound only in a
                # round that RAN, so the round-0 exit died on it here.
                _name_nets2 = board_uses_name_nets(_content2)
            _nm_map = {_lnid: _lnet} if _name_nets2 else None
            _content2, _n1 = remove_segments_from_content(
                _content2, _dsegs, net_id_to_name=_nm_map)
            if _dvias:
                _content2, _n2 = remove_vias_from_content(
                    _content2, _dvias, net_id_to_name=_nm_map)
            _ds = {id(x) for x in _dsegs}
            _dv = {id(x) for x in _dvias}
            pcb_data.segments[:] = [s for s in pcb_data.segments
                                    if id(s) not in _ds]
            pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in _dv]
            # #508 finding 15: a deleted fragment can include copper this
            # oracle run emitted in an earlier round -- the GUI applies the
            # returned new_segments/new_vias to the live board, so leaving
            # the deleted objects in the emit lists ships copper pcb_data
            # (and the file, stripped above) no longer has.
            emitted_segments[:] = [s for s in emitted_segments
                                   if id(s) not in _ds]
            emitted_vias[:] = [v for v in emitted_vias if id(v) not in _dv]
            removed_board_segments.extend(_dsegs)
            removed_board_vias.extend(_dvias)
            _stranded_deleted += 1
            print(f"    {_lnet}: link resolved by deleting stranded "
                  f"pad-less fragment ({len(_dsegs)} seg(s), "
                  f"{len(_dvias)} via(s))")
            if _lnet in names:
                remaining = max(0, remaining - 1)
                _debris_resolved.add(id(lk))
        if _content2 is not None:
            with open(board_file, 'w', encoding='utf-8') as f:
                f.write(_content2)
        _note_net_names(pcb_data)   # #1133

    # #1133: hand every returned object back on the CALLER's net ids. The
    # GUI applies them to its live board by id (SetNetCode), and the staged
    # save's parse numbers nets afresh, so a parse id there is another net.
    _out_lists = (emitted_segments, emitted_vias, removed_board_segments,
                  removed_board_vias)
    if net_ids_by_name is not None:
        _dropped_ids = 0
        for _lst in _out_lists:
            _keep = []
            for _o in _lst:
                _cid = net_ids_by_name.get(_obj_net_names.get(id(_o)))
                if _cid is None:
                    _dropped_ids += 1
                    continue
                _o.net_id = _cid
                _keep.append(_o)
            _lst[:] = _keep
        if _dropped_ids:
            print(f"  KiCad-oracle recheck: {_dropped_ids} returned copper "
                  f"item(s) whose net the caller's board does not carry -- "
                  f"dropped from the result, not shipped on a guessed net")

    if remaining > 0 and (rounds or off_board_links):
        _xb = ", ".join(
            ([f"{cross_board} cross-board exempt"] if cross_board else [])
            + ([f"{off_board_links} off-board exempt"]
               if off_board_links else []))
        _xb = f" ({_xb})" if _xb else ""
        print(f"  KiCad-oracle recheck: {remaining} link(s) still "
              f"unconnected per KiCad after {rounds} round(s){_xb}")
    return {'available': True,
            'reason': 'timed_out' if _timed_out else 'ok',
            # A leg that RAN but lost its kicad-cli source to the clock part
            # way through is not the same as one that ran clean, and the
            # difference was previously invisible to every consumer.
            'why': ('kicad-cli DRC timed out during this call; the remaining '
                    'rounds used the exact-fill source only'
                    if _timed_out else 'the oracle ran'),
            'rounds': rounds, 'links_routed': routed,
            'links_failed': failed, 'remaining': remaining,
            # Duplicate work entries dropped before the link loop -- disclosed
            # rather than silently swallowed, since `links_failed` used to
            # carry them (one link counted once per duplicate).
            'collapsed_duplicate_links': collapsed_dups,
            # Repeated welds of one rebound gap skipped this call.
            'dedup_welded_skipped': _dedup_welded,
            # #562 order swap: the FINAL flagged links with net names, so the
            # caller can scope custody to exactly the stubborn nets and keep
            # the reconcile's hands off KiCad-verified-complete plane nets
            # (ux pf7: a stale failure bucket re-touched gate-connected +3V3
            # and broke it).
            'remaining_links': (None if _links_unavailable else
                                [l for l in (links or [])
                                 if l[0] in names
                                 and id(l) not in _debris_resolved
                                 and _link_key(l) not in exempt_keys]),
            'cross_board': cross_board,
            'off_board': off_board_links,
            'new_segments': emitted_segments, 'new_vias': emitted_vias,
            # #508 finding 15: stranded-fragment copper deleted from the
            # file/pcb_data; a live-board caller must delete it too.
            'removed_segments': removed_board_segments,
            'removed_vias': removed_board_vias}
